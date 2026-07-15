/*
 * jrt_hal.h — Hardware abstraction layer for the JRT laser driver.
 *
 * The core driver (jrt_laser.c) performs all I/O through this table of
 * function pointers, which keeps it platform independent and fully
 * unit-testable on the host with a fake implementation. The ESP32
 * implementation lives in jrt_laser_esp32.c.
 */
#ifndef JRT_HAL_H
#define JRT_HAL_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct jrt_hal {
    /* Write `len` bytes to the UART. Returns bytes written, < 0 on error. */
    int (*uart_write)(void *ctx, const uint8_t *data, size_t len);

    /*
     * Read up to `maxlen` bytes, blocking for at most `timeout_ms`.
     * Returns number of bytes read (0 on timeout), < 0 on error.
     */
    int (*uart_read)(void *ctx, uint8_t *buf, size_t maxlen,
                     uint32_t timeout_ms);

    /* Discard any pending received bytes. */
    void (*uart_flush_input)(void *ctx);

    /* Drive PWREN (active high). NULL when the pin is not wired. */
    void (*set_pwren)(void *ctx, bool level);

    /* Drive nRST (active low). NULL when the pin is not wired. */
    void (*set_nrst)(void *ctx, bool level);

    /* Blocking delay. */
    void (*delay_ms)(void *ctx, uint32_t ms);

    /* Monotonic milliseconds tick (wrap-around safe usage in the driver). */
    uint32_t (*millis)(void *ctx);

    void *ctx;
} jrt_hal_t;

#ifdef __cplusplus
}
#endif

#endif /* JRT_HAL_H */
