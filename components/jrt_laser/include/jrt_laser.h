/*
 * jrt_laser.h — Blocking driver for the JRT B87A series laser rangefinder
 * module (UART slave protocol, manual section 6).
 *
 * The driver is stateful and platform independent: all I/O goes through the
 * injected jrt_hal_t. On ESP32 use jrt_laser_esp32_init() (jrt_laser_esp32.h)
 * which wires the HAL to the ESP-IDF UART driver and GPIOs.
 *
 * Typical usage:
 *
 *   jrt_laser_t dev;
 *   jrt_laser_config_t cfg;
 *   jrt_laser_config_default(&cfg);
 *   jrt_laser_init(&dev, &hal, &cfg);
 *   jrt_laser_power_on(&dev);                 // PWREN + boot + 0x55 handshake
 *   jrt_measurement_t m;
 *   jrt_err_t err = jrt_laser_measure(&dev, JRT_MEASURE_ONESHOT_AUTO, &m);
 *
 * Error model:
 *   - JRT_ERR_TIMEOUT   : no (valid) reply within the deadline
 *   - JRT_ERR_DEVICE    : module answered with an error frame (head 0xEE);
 *                         query jrt_laser_last_device_error() for the code
 *   - JRT_ERR_COMM_LOST : persistent communication loss; the driver already
 *                         attempted reset recovery, gave up and powered the
 *                         module down. Call jrt_laser_power_on() to retry.
 *
 * Recovery policy (configurable): device error frames count as healthy
 * communication. After `max_failures_before_recovery` consecutive
 * timeouts/frame errors the driver resets the module (nRST pulse, or power
 * cycle when nRST is not wired) and re-runs the auto-baud handshake, up to
 * `max_reset_attempts` times. If every attempt fails the module is powered
 * down and JRT_ERR_COMM_LOST is returned.
 */
#ifndef JRT_LASER_H
#define JRT_LASER_H

#include "jrt_hal.h"
#include "jrt_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    JRT_OK = 0,
    JRT_ERR_INVALID_ARG,  /* bad parameter */
    JRT_ERR_NOT_READY,    /* not initialized / not powered on */
    JRT_ERR_TIMEOUT,      /* no valid reply within the deadline */
    JRT_ERR_FRAME,        /* reply frame malformed (unexpected payload) */
    JRT_ERR_DEVICE,       /* module replied an error frame (head 0xEE) */
    JRT_ERR_COMM_LOST,    /* persistent loss — module was powered down */
    JRT_ERR_IO,           /* HAL reported an I/O error */
    JRT_ERR_BUSY,         /* continuous measurement in progress */
} jrt_err_t;

/*
 * Module status codes (JRT_REG_ERR_CODE / error frame payload).
 * NOTE: table 6-24 is missing from the truncated manual PDF; these values
 * follow JRT's standard M8xx/B87 status code table — verify against the
 * full manual for your firmware revision.
 */
typedef enum {
    JRT_STATUS_OK                = 0x0000,
    JRT_STATUS_VCC_TOO_LOW       = 0x0001,
    JRT_STATUS_INTERNAL_ERROR    = 0x0002,
    JRT_STATUS_TEMP_TOO_LOW      = 0x0003,
    JRT_STATUS_TEMP_TOO_HIGH     = 0x0004,
    JRT_STATUS_OUT_OF_RANGE      = 0x0005,
    JRT_STATUS_INVALID_RESULT    = 0x0006,
    JRT_STATUS_BACKGROUND_LIGHT  = 0x0007,
    JRT_STATUS_SIGNAL_TOO_WEAK   = 0x0008,
    JRT_STATUS_SIGNAL_TOO_STRONG = 0x0009,
    JRT_STATUS_INVALID_FRAME     = 0x0081,
} jrt_device_status_t;

typedef struct {
    uint32_t distance_mm;     /* distance in millimetres */
    uint16_t signal_quality;  /* raw signal quality word */
} jrt_measurement_t;

typedef struct {
    uint8_t  address;                      /* module address (default 0x00) */
    uint32_t boot_delay_ms;                /* PWREN/reset -> ready (>=100) */
    uint32_t power_cycle_low_ms;           /* PWREN low time on power cycle */
    uint32_t handshake_timeout_ms;         /* wait for 0x55 handshake reply */
    uint32_t cmd_timeout_ms;               /* register read/write replies */
    uint32_t measure_timeout_ms;           /* measure takes 0.1..4 s */
    uint8_t  max_failures_before_recovery; /* 0 disables auto recovery */
    uint8_t  max_reset_attempts;           /* resets tried before power down */
    bool     ignore_handshake_reply_addr;  /* multi-slave: don't adopt addr */
} jrt_laser_config_t;

/* Driver state — treat as opaque, allocate statically or on the stack. */
typedef struct {
    jrt_hal_t          hal;
    jrt_laser_config_t cfg;
    jrt_parser_t       parser;
    uint8_t            addr;
    bool               initialized;
    bool               powered;
    bool               continuous;
    uint8_t            consecutive_failures;
    uint16_t           last_device_error;
} jrt_laser_t;

/* Fill `cfg` with safe defaults (see .c for the values). */
void jrt_laser_config_default(jrt_laser_config_t *cfg);

/* Bind HAL + configuration. `cfg` may be NULL to use defaults. */
jrt_err_t jrt_laser_init(jrt_laser_t *dev, const jrt_hal_t *hal,
                         const jrt_laser_config_t *cfg);

/*
 * Power up (PWREN high), wait for boot, then perform the auto-baud
 * handshake (send 0x55, module replies its address). On handshake failure
 * the module is powered back down and an error returned.
 */
jrt_err_t jrt_laser_power_on(jrt_laser_t *dev);

/* Drive PWREN low and mark the device unpowered. Always succeeds. */
jrt_err_t jrt_laser_power_off(jrt_laser_t *dev);

/*
 * Reset the module: pulse nRST when wired, otherwise power cycle via PWREN;
 * then re-run the boot delay and auto-baud handshake.
 */
jrt_err_t jrt_laser_reset(jrt_laser_t *dev);

bool jrt_laser_is_powered(const jrt_laser_t *dev);

/* ---- Measurement (blocking) ---- */

/*
 * One-shot measurement. `mode` must be one of the JRT_MEASURE_ONESHOT_*
 * modes. Blocks until a result or error frame arrives, or
 * cfg.measure_timeout_ms elapses.
 */
jrt_err_t jrt_laser_measure(jrt_laser_t *dev, jrt_measure_mode_t mode,
                            jrt_measurement_t *out);

/* Start continuous measurement (JRT_MEASURE_CONT_* modes). */
jrt_err_t jrt_laser_start_continuous(jrt_laser_t *dev,
                                     jrt_measure_mode_t mode);

/* Block until the next continuous-mode result arrives. */
jrt_err_t jrt_laser_read_continuous(jrt_laser_t *dev, jrt_measurement_t *out);

/* Leave continuous mode (sends the exit byte and drains the UART). */
jrt_err_t jrt_laser_stop_continuous(jrt_laser_t *dev);

/* ---- Parameter configuration / status ---- */

/* Turn the laser diode on or off (aiming beam). */
jrt_err_t jrt_laser_set_laser(jrt_laser_t *dev, bool on);

/* Change the module address (0x00..0x7E). Updates the driver's address. */
jrt_err_t jrt_laser_set_address(jrt_laser_t *dev, uint8_t new_addr);

/* Set the distance offset applied by the module, in millimetres. */
jrt_err_t jrt_laser_set_offset(jrt_laser_t *dev, int16_t offset_mm);

/* Read the module status register (jrt_device_status_t values). */
jrt_err_t jrt_laser_read_status(jrt_laser_t *dev, uint16_t *status);

jrt_err_t jrt_laser_read_hw_version(jrt_laser_t *dev, uint16_t *version);
jrt_err_t jrt_laser_read_sw_version(jrt_laser_t *dev, uint16_t *version);
jrt_err_t jrt_laser_read_serial(jrt_laser_t *dev, uint16_t *serial);

/* Input voltage in millivolts (module reports BCD, decoded here). */
jrt_err_t jrt_laser_read_voltage_mv(jrt_laser_t *dev, uint16_t *voltage_mv);

/* ---- Diagnostics ---- */

/* Status code carried by the last 0xEE error frame received. */
uint16_t jrt_laser_last_device_error(const jrt_laser_t *dev);

/* Consecutive comm-failure count feeding the recovery policy. */
uint8_t jrt_laser_consecutive_failures(const jrt_laser_t *dev);

const char *jrt_strerror(jrt_err_t err);
const char *jrt_device_error_str(uint16_t status);

#ifdef __cplusplus
}
#endif

#endif /* JRT_LASER_H */
