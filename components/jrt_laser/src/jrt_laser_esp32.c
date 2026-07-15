/*
 * jrt_laser_esp32.c — ESP-IDF HAL implementation for the JRT laser driver.
 */
#ifdef ESP_PLATFORM

#include "jrt_laser_esp32.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

#define JRT_ESP32_DEFAULT_BAUD    19200
#define JRT_ESP32_DEFAULT_RX_BUF  256

static int esp32_uart_write(void *ctx, const uint8_t *data, size_t len)
{
    jrt_esp32_ctx_t *c = (jrt_esp32_ctx_t *)ctx;
    int n = uart_write_bytes(c->uart_num, (const char *)data, len);
    if (n < 0) {
        return -1;
    }
    if (uart_wait_tx_done(c->uart_num, pdMS_TO_TICKS(100)) != ESP_OK) {
        return -1;
    }
    return n;
}

static int esp32_uart_read(void *ctx, uint8_t *buf, size_t maxlen,
                           uint32_t timeout_ms)
{
    jrt_esp32_ctx_t *c = (jrt_esp32_ctx_t *)ctx;
    TickType_t ticks = pdMS_TO_TICKS(timeout_ms);
    if (timeout_ms > 0 && ticks == 0) {
        ticks = 1;
    }
    return uart_read_bytes(c->uart_num, buf, maxlen, ticks);
}

static void esp32_uart_flush_input(void *ctx)
{
    jrt_esp32_ctx_t *c = (jrt_esp32_ctx_t *)ctx;
    uart_flush_input(c->uart_num);
}

static void esp32_set_pwren(void *ctx, bool level)
{
    jrt_esp32_ctx_t *c = (jrt_esp32_ctx_t *)ctx;
    gpio_set_level((gpio_num_t)c->pwren_gpio, level ? 1 : 0);
}

static void esp32_set_nrst(void *ctx, bool level)
{
    jrt_esp32_ctx_t *c = (jrt_esp32_ctx_t *)ctx;
    gpio_set_level((gpio_num_t)c->nrst_gpio, level ? 1 : 0);
}

static void esp32_delay_ms(void *ctx, uint32_t ms)
{
    (void)ctx;
    TickType_t ticks = pdMS_TO_TICKS(ms);
    vTaskDelay(ticks > 0 ? ticks : 1);
}

static uint32_t esp32_millis(void *ctx)
{
    (void)ctx;
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static jrt_err_t init_output_gpio(int pin, int initial_level)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&io) != ESP_OK) {
        return JRT_ERR_IO;
    }
    gpio_set_level((gpio_num_t)pin, initial_level);
    return JRT_OK;
}

jrt_err_t jrt_laser_esp32_init(jrt_laser_t *dev, jrt_esp32_ctx_t *ctx,
                               const jrt_esp32_bus_config_t *bus,
                               const jrt_laser_config_t *cfg)
{
    if (dev == NULL || ctx == NULL || bus == NULL) {
        return JRT_ERR_INVALID_ARG;
    }

    ctx->uart_num = bus->uart_num;
    ctx->pwren_gpio = bus->pwren_gpio;
    ctx->nrst_gpio = bus->nrst_gpio;

    uart_config_t uart_cfg = {
        .baud_rate = (bus->baud_rate > 0) ? bus->baud_rate
                                          : JRT_ESP32_DEFAULT_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    int rx_buf = (bus->rx_buffer_size > 0) ? bus->rx_buffer_size
                                           : JRT_ESP32_DEFAULT_RX_BUF;

    if (uart_driver_install(bus->uart_num, rx_buf, 0, 0, NULL, 0) != ESP_OK) {
        return JRT_ERR_IO;
    }
    if (uart_param_config(bus->uart_num, &uart_cfg) != ESP_OK ||
        uart_set_pin(bus->uart_num, bus->tx_gpio, bus->rx_gpio,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        uart_driver_delete(bus->uart_num);
        return JRT_ERR_IO;
    }
    /* Module TXD is open-drain; help it out if no external pull-up. */
    gpio_set_pull_mode((gpio_num_t)bus->rx_gpio, GPIO_PULLUP_ONLY);

    if (bus->pwren_gpio >= 0 &&
        init_output_gpio(bus->pwren_gpio, 0) != JRT_OK) { /* off */
        uart_driver_delete(bus->uart_num);
        return JRT_ERR_IO;
    }
    if (bus->nrst_gpio >= 0 &&
        init_output_gpio(bus->nrst_gpio, 1) != JRT_OK) { /* de-asserted */
        uart_driver_delete(bus->uart_num);
        return JRT_ERR_IO;
    }

    jrt_hal_t hal = {
        .uart_write = esp32_uart_write,
        .uart_read = esp32_uart_read,
        .uart_flush_input = esp32_uart_flush_input,
        .set_pwren = (bus->pwren_gpio >= 0) ? esp32_set_pwren : NULL,
        .set_nrst = (bus->nrst_gpio >= 0) ? esp32_set_nrst : NULL,
        .delay_ms = esp32_delay_ms,
        .millis = esp32_millis,
        .ctx = ctx,
    };
    jrt_err_t err = jrt_laser_init(dev, &hal, cfg);
    if (err != JRT_OK) {
        uart_driver_delete(bus->uart_num);
    }
    return err;
}

void jrt_laser_esp32_deinit(jrt_laser_t *dev)
{
    if (dev == NULL || !dev->initialized) {
        return;
    }
    jrt_laser_power_off(dev);
    jrt_esp32_ctx_t *c = (jrt_esp32_ctx_t *)dev->hal.ctx;
    uart_driver_delete(c->uart_num);
    dev->initialized = false;
}

#endif /* ESP_PLATFORM */
