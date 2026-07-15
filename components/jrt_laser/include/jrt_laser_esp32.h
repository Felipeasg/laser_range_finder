/*
 * jrt_laser_esp32.h — ESP-IDF binding for the JRT laser driver.
 *
 * Wires the platform-independent driver (jrt_laser.h) to the ESP-IDF UART
 * driver and GPIOs. Only available when building with ESP-IDF.
 *
 * Wiring notes (manual table 4-1):
 *   - Module TXD/RXD are OPEN-DRAIN: external pull-ups to 3V3 are required
 *     (10 kΩ typical). The internal pull-up on the ESP32 RX pin is enabled
 *     here as a fallback, but external resistors are recommended.
 *   - PWREN is active HIGH (module power-up enable).
 *   - nRST is active LOW and optional; pass -1 when not wired.
 */
#ifndef JRT_LASER_ESP32_H
#define JRT_LASER_ESP32_H

#include "jrt_laser.h"

#ifdef ESP_PLATFORM

#include "driver/uart.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uart_port_t uart_num;
    int tx_gpio;          /* ESP32 TX -> module RXD */
    int rx_gpio;          /* ESP32 RX <- module TXD */
    int baud_rate;        /* 0 = default 19200 (module auto-bauds on 0x55) */
    int pwren_gpio;       /* -1 when not wired (module always powered) */
    int nrst_gpio;        /* -1 when not wired */
    int rx_buffer_size;   /* 0 = default 256 bytes */
} jrt_esp32_bus_config_t;

/* Runtime context for the ESP32 HAL; must live as long as the device. */
typedef struct {
    uart_port_t uart_num;
    int pwren_gpio;
    int nrst_gpio;
} jrt_esp32_ctx_t;

/*
 * Install the UART driver, configure the GPIOs and initialize `dev`.
 * `ctx` provides storage for the HAL context. `cfg` may be NULL for
 * defaults. Call jrt_laser_power_on() afterwards.
 */
jrt_err_t jrt_laser_esp32_init(jrt_laser_t *dev, jrt_esp32_ctx_t *ctx,
                               const jrt_esp32_bus_config_t *bus,
                               const jrt_laser_config_t *cfg);

/* Power the module down and delete the UART driver. */
void jrt_laser_esp32_deinit(jrt_laser_t *dev);

#ifdef __cplusplus
}
#endif

#endif /* ESP_PLATFORM */

#endif /* JRT_LASER_ESP32_H */
