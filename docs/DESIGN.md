# jrt_laser — Design Document

Blocking UART driver for the **JRT B87A series laser rangefinder module**
(Chengdu JRT Meter Technology), targeted at ESP32 with ESP-IDF.

## 1. Goals

- Plain C, state-machine based frame parsing.
- Blocking client API that returns **measurements, device errors and
  timeouts** deterministically.
- Reset function and **automatic power-down on persistent communication
  loss**.
- Functions to configure and read module parameters.
- Testable without hardware, so new features can't silently break stable
  behavior.

## 2. Protocol summary (from the B87A user manual)

### UART & control flow (manual 6.1, 6.2)

- 8 data bits, 1 stop bit, no parity, no flow control, **auto-baud**.
- Power-up sequence: PWREN high → ~100 ms self-boot → master sends `0x55`
  → module replies one byte containing its own address → command phase.
- Pins: PWREN active **high**, nRST active **low** (optional), TXD/RXD are
  **open-drain** (external pull-ups required).

### Frame format (manual 6.3)

```
[head][R/W|addr][reg hi][reg lo][cnt hi][cnt lo][payload ...][checksum]
```

- `head` — `0xAA` normal, `0xEE` error reply from the module.
- `R/W|addr` — bit7: 1 = master read, 0 = master write; bits6..0 address
  (default `0x00`, broadcast `0x7F`).
- `reg` / `cnt` — big-endian u16; `cnt` counts 16-bit payload words.
  Read *commands* omit `cnt`/payload; every module *reply* carries them.
- `checksum` — sum of all bytes except head and checksum, modulo 256.

### Registers (manual table 6-2)

| Register | Name           | Function                        |
|---------:|----------------|---------------------------------|
| `0x0000` | REG_ERR_CODE   | system status code              |
| `0x0006` | REG_BAT_VLTG   | input voltage (BCD, mV)         |
| `0x000A` | REG_HW_VERSION | hardware version                |
| `0x000C` | REG_SW_VERSION | software version                |
| `0x000E` | REG_SERIAL_NO  | serial number                   |
| `0x0010` | REG_ADDRESS    | module address                  |
| `0x0012` | REG_OFFSET     | measure result offset (int16 mm)|
| `0x0020` | REG_MEA_START  | initiate measure                |
| `0x0022` | REG_MEA_RESULT | measure result                  |
| `0x01BE` | REG_CTRL_LD    | laser diode control             |

### Measure result frame (manual table 6-14)

`AA 00 00 22 00 03 [dist u32 BE, mm] [signal quality u16] [cs]` —
measurement takes 0.1 to 4 seconds.

### ⚠ Values assumed from JRT's standard protocol

The uploaded manual PDF is truncated after page 13 (sections 6.4.7–6.4.18,
6.5 and 6.6 are cut off). The following values follow JRT's standard
M8xx/B87 protocol documentation and **should be verified against the full
manual** for your firmware revision:

- `REG_MEA_START` payload: `0x0000` 1-shot auto (confirmed by table 6-1),
  `0x0001` 1-shot slow, `0x0002` 1-shot fast, `0x0004` continuous auto,
  `0x0005` continuous slow, `0x0006` continuous fast.
- Exit continuous measurement: single byte `0x58` ('X').
- Laser diode control: write `0x0001` on / `0x0000` off to `0x01BE`.
- Status code table (`jrt_device_status_t` in `jrt_laser.h`).
- Default baud rate 19200 (configurable in `jrt_esp32_bus_config_t`).

## 3. Architecture

```
┌──────────────────────────────────────────────────────────┐
│ application (blocking calls)                             │
├──────────────────────────────────────────────────────────┤
│ jrt_laser.c      driver state machine: power/handshake,  │
│                  transactions, timeouts, failure counting,│
│                  auto-recovery, power-down policy         │
├──────────────────────────────────────────────────────────┤
│ jrt_protocol.c   pure codec: frame build, checksum,       │
│                  byte-fed RX parser state machine         │
├──────────────────────────────────────────────────────────┤
│ jrt_hal_t        injected function table                  │
│   ├── jrt_laser_esp32.c  (ESP-IDF UART + GPIO + timer)    │
│   └── tests/host/fake_hal.c (scripted fake, virtual clock)│
└──────────────────────────────────────────────────────────┘
```

The core (`jrt_protocol.c` + `jrt_laser.c`) has **zero platform
dependencies** — that is what makes the full behavioral test suite run on
a desktop.

### RX parser state machine

```
WAIT_HEAD ──0xAA/0xEE──► RW_ADDR ─► REG_HI ─► REG_LO ─► CNT_HI ─► CNT_LO
    ▲                                                        │
    │            count > 16 words → ERR_LENGTH (resync)      │
    ├────────────────────────────────────────────────────────┤
    │                                                   PAYLOAD (2×cnt)
    │  checksum mismatch → ERR_CHECKSUM (resync)             │
    └───────────────────────◄─────────────────────── CHECKSUM
                     match → FRAME delivered
```

Any error re-enters `WAIT_HEAD` and hunts for the next `0xAA`/`0xEE`, so a
corrupt byte never desynchronizes the stream permanently. Frames for
unexpected registers (e.g. command echoes) are skipped by the driver's
receive loop, not by the parser.

### Driver state & recovery policy

```
        power_on()                      handshake ok
 OFF ────────────────► BOOTING ─────────────────────► READY ⇄ CONTINUOUS
  ▲                        │ handshake fail             │
  │                        ▼                            │ N consecutive
  │◄────────────────── OFF (PWREN low)                  │ timeouts
  │                                                     ▼
  │        all resets fail                     RECOVERING (nRST pulse +
  └◄────────────────────────────────────────── re-handshake, ≤ M tries)
        returns JRT_ERR_COMM_LOST                       │ success
                                                        ▼
                                                      READY
```

- A **device error frame (0xEE)** proves the link works → failure counter
  is cleared and `JRT_ERR_DEVICE` returned with the module's status code.
- **Timeouts** increment the counter. Reaching
  `max_failures_before_recovery` (default 3) triggers up to
  `max_reset_attempts` (default 2) resets: nRST pulse when wired,
  otherwise a PWREN power cycle, each followed by boot delay + handshake.
- If every reset fails, the driver drives PWREN low and returns
  `JRT_ERR_COMM_LOST`; all further calls return `JRT_ERR_NOT_READY` until
  the application calls `jrt_laser_power_on()` again.
- Set `max_failures_before_recovery = 0` to disable auto-recovery.

### Timeouts (all configurable)

| Config field            | Default | Guards                          |
|-------------------------|--------:|---------------------------------|
| `boot_delay_ms`         |  120 ms | power-up / reset self-boot      |
| `handshake_timeout_ms`  |  500 ms | 0x55 auto-baud reply            |
| `cmd_timeout_ms`        |  500 ms | register read/write replies     |
| `measure_timeout_ms`    | 5000 ms | measurement (module max 4 s)    |

The receive loop polls the HAL in ≤50 ms slices against a wrap-around-safe
millisecond deadline, so a blocking call never overshoots its budget by
more than one slice.

## 4. Test strategy

- **Host suite** (`tests/host`, Unity + fake HAL, runs in CI on every
  push): byte-exact frame vectors from the manual, parser resync paths,
  measurement decode, device-error propagation, timeout budgets on a
  virtual clock, nRST/power-cycle recovery, power-down on persistent
  loss, parameter read/write transactions, continuous mode.
- **On-target tests** (`components/jrt_laser/test`): protocol vectors
  runnable through the ESP-IDF unit test app on real hardware.
- The fake HAL advances a virtual clock inside `delay_ms` and blocking
  reads, so timing behavior is tested deterministically in milliseconds
  of real runtime.

## 5. Extending safely

1. Add the register/command constant to `jrt_protocol.h`.
2. Add the API function to `jrt_laser.c` using `read_reg_u16` /
   `write_reg_u16` (or a new transaction helper).
3. Add a host test with the frame vector and a fake-HAL responder.
4. `ctest` must stay green — CI enforces this on every push.
