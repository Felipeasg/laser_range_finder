# laser_range_finder

ESP-IDF library for the **JRT B87A series laser rangefinder module**,
communicating with an ESP32 over UART. Plain C, blocking API, frame-parser
state machine, automatic recovery (reset → power-down) on communication
loss, and a hardware-free unit test suite.

See [docs/DESIGN.md](docs/DESIGN.md) for the protocol summary, architecture
and state machine diagrams.

## Repository layout

```
components/jrt_laser/        ESP-IDF component (the library)
  include/jrt_laser.h        public blocking API
  include/jrt_laser_esp32.h  ESP32 binding (UART + GPIO)
  include/jrt_protocol.h     frame codec + parser state machine
  include/jrt_hal.h          HAL injection point (host-testable core)
  test/                      on-target Unity tests
examples/basic_measure/      example application
tests/host/                  host unit tests (no hardware, runs in CI)
docs/DESIGN.md               design document / protocol notes
```

## Wiring (manual table 4-1)

| Module pin | Signal | ESP32 (example) | Notes                          |
|-----------:|--------|-----------------|--------------------------------|
| 5          | nRST   | GPIO5           | active low, optional           |
| 7          | TXD    | GPIO16 (RX)     | **open-drain — pull-up to 3V3**|
| 8          | RXD    | GPIO17 (TX)     | **open-drain — pull-up to 3V3**|
| 9          | VCC    | 3V3             | 2.5–3.3 V, 300 mA+             |
| 10         | PWREN  | GPIO4           | active high                    |
| 11         | GND    | GND             |                                |

## Quick start

Add `components/jrt_laser` to your project (e.g. via
`EXTRA_COMPONENT_DIRS`), then:

```c
#include "jrt_laser_esp32.h"

static jrt_laser_t laser;
static jrt_esp32_ctx_t laser_ctx;

void app_main(void)
{
    jrt_esp32_bus_config_t bus = {
        .uart_num = UART_NUM_1,
        .tx_gpio = 17, .rx_gpio = 16,
        .baud_rate = 0,          /* 0 = default 19200 */
        .pwren_gpio = 4,
        .nrst_gpio = 5,          /* -1 if not wired */
    };
    jrt_laser_esp32_init(&laser, &laser_ctx, &bus, NULL);
    jrt_laser_power_on(&laser);  /* PWREN + boot + 0x55 handshake */

    jrt_measurement_t m;
    jrt_err_t err = jrt_laser_measure(&laser, JRT_MEASURE_ONESHOT_AUTO, &m);
    if (err == JRT_OK) {
        printf("distance: %lu mm\n", (unsigned long)m.distance_mm);
    } else if (err == JRT_ERR_DEVICE) {
        printf("module error: %s\n",
               jrt_device_error_str(jrt_laser_last_device_error(&laser)));
    } else {
        printf("failed: %s\n", jrt_strerror(err));
    }
}
```

### API overview

| Function | Purpose |
|---|---|
| `jrt_laser_power_on / power_off / reset` | power & reset management |
| `jrt_laser_measure` | blocking one-shot measurement (auto/slow/fast) |
| `jrt_laser_start/read/stop_continuous` | continuous measurement stream |
| `jrt_laser_set_laser` | aiming beam on/off |
| `jrt_laser_set_address / set_offset` | module configuration |
| `jrt_laser_read_status / hw / sw / serial / voltage_mv` | parameter reads |
| `jrt_laser_last_device_error / consecutive_failures` | diagnostics |

Errors: `JRT_OK`, `JRT_ERR_TIMEOUT`, `JRT_ERR_DEVICE` (module error frame —
query the status code), `JRT_ERR_COMM_LOST` (persistent loss: the driver
already tried resets and **powered the module down**; call
`jrt_laser_power_on()` to recover), plus argument/state errors.

## Running the tests

Host suite (no hardware, gcc/cmake only):

```sh
cmake -S tests/host -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

CI runs this suite on every push (`.github/workflows/host-tests.yml`), so
stable behavior is protected while new features are developed.

On-target tests live in `components/jrt_laser/test` and run through the
standard ESP-IDF unit test app.

Example app:

```sh
cd examples/basic_measure
idf.py set-target esp32
idf.py build flash monitor
```

## ⚠ Manual truncation notice

The B87A manual PDF used to build this library was truncated at page 13.
Frame format, registers, checksum rule, control flow and the frames in
sections 6.4.1–6.4.6 come straight from the manual; measure-mode values,
the exit-continuous byte (`0x58`), laser on/off payloads and the status
code table follow JRT's standard M8xx/B87 protocol. Verify those against
the complete manual for your firmware revision (details in
docs/DESIGN.md §2).
