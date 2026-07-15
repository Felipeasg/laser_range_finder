/*
 * basic_measure — example application for the jrt_laser component.
 *
 * Wiring used here (adjust to your board):
 *   GPIO17 (TX)  -> module pin 8 RXD   (open-drain: pull-up to 3V3!)
 *   GPIO16 (RX)  <- module pin 7 TXD   (open-drain: pull-up to 3V3!)
 *   GPIO4        -> module pin 10 PWREN (active high)
 *   GPIO5        -> module pin 5 nRST   (active low, optional)
 *   3V3/GND      -> module pins 9/11
 */
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "jrt_laser_esp32.h"

static const char *TAG = "basic_measure";

static jrt_laser_t s_laser;
static jrt_esp32_ctx_t s_laser_ctx;

static bool laser_bring_up(void)
{
    jrt_err_t err = jrt_laser_power_on(&s_laser);
    if (err != JRT_OK) {
        ESP_LOGE(TAG, "power on failed: %s", jrt_strerror(err));
        return false;
    }

    uint16_t hw = 0, sw = 0, sn = 0, mv = 0;
    if (jrt_laser_read_hw_version(&s_laser, &hw) == JRT_OK &&
        jrt_laser_read_sw_version(&s_laser, &sw) == JRT_OK &&
        jrt_laser_read_serial(&s_laser, &sn) == JRT_OK &&
        jrt_laser_read_voltage_mv(&s_laser, &mv) == JRT_OK) {
        ESP_LOGI(TAG, "module up: hw=%04X sw=%04X sn=%04X vcc=%umV",
                 hw, sw, sn, mv);
    }
    return true;
}

void app_main(void)
{
    jrt_esp32_bus_config_t bus = {
        .uart_num = UART_NUM_1,
        .tx_gpio = 17,
        .rx_gpio = 16,
        .baud_rate = 0,     /* default 19200 */
        .pwren_gpio = 4,
        .nrst_gpio = 5,     /* set to -1 when nRST is not wired */
        .rx_buffer_size = 0,
    };

    ESP_ERROR_CHECK(jrt_laser_esp32_init(&s_laser, &s_laser_ctx, &bus, NULL)
                        == JRT_OK ? ESP_OK : ESP_FAIL);

    while (!laser_bring_up()) {
        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    /* Blink the aiming beam to show parameter commands working. */
    jrt_laser_set_laser(&s_laser, true);
    vTaskDelay(pdMS_TO_TICKS(500));
    jrt_laser_set_laser(&s_laser, false);

    for (;;) {
        jrt_measurement_t m;
        jrt_err_t err = jrt_laser_measure(&s_laser, JRT_MEASURE_ONESHOT_AUTO,
                                          &m);
        switch (err) {
        case JRT_OK:
            ESP_LOGI(TAG, "distance = %lu mm (quality %u)",
                     (unsigned long)m.distance_mm, m.signal_quality);
            break;

        case JRT_ERR_DEVICE:
            ESP_LOGW(TAG, "module error: %s",
                     jrt_device_error_str(
                         jrt_laser_last_device_error(&s_laser)));
            break;

        case JRT_ERR_TIMEOUT:
            ESP_LOGW(TAG, "measurement timed out (failures=%u)",
                     jrt_laser_consecutive_failures(&s_laser));
            break;

        case JRT_ERR_COMM_LOST:
            /* Driver already reset-retried and powered the module down. */
            ESP_LOGE(TAG, "communication lost, module powered down; "
                          "retrying bring-up in 5 s");
            vTaskDelay(pdMS_TO_TICKS(5000));
            laser_bring_up();
            break;

        default:
            ESP_LOGE(TAG, "measure failed: %s", jrt_strerror(err));
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
