/*
 * test_laser.c — host behavioral tests for the blocking driver: power
 * sequencing, measurement, device errors, timeouts, auto-recovery via
 * reset, and power-down on persistent communication loss. Runs against
 * the scripted fake HAL (virtual clock, no real hardware).
 */
#include "unity.h"
#include "jrt_laser.h"
#include "fake_hal.h"

#include <string.h>

static fake_hal_t s_fake;
static jrt_hal_t s_hal;
static jrt_laser_t s_dev;

void setUp(void)
{
    fake_hal_init(&s_fake, &s_hal);
    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_init(&s_dev, &s_hal, NULL));
}

void tearDown(void) {}

static void power_on_ok(void)
{
    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_power_on(&s_dev));
    s_fake.tx_len = 0; /* forget bring-up traffic */
}

/* Frame the fake module pushes as a measurement result: 3000 mm. */
static void push_result_3000mm(fake_hal_t *f)
{
    const uint16_t words[] = {0x0000, 0x0BB8, 0x0101};
    fake_hal_push_reply(f, JRT_FRAME_HEAD, 0x00, JRT_REG_MEA_RESULT,
                        words, 3);
}

/* on_tx responder: answer a measure-start write with a result frame. */
static void respond_measure(fake_hal_t *f, const uint8_t *data, size_t len)
{
    fake_hal_default_on_tx(f, data, len);
    if (len >= 4 && data[0] == JRT_FRAME_HEAD &&
        data[2] == 0x00 && data[3] == 0x20) {
        push_result_3000mm(f);
    }
}

/* on_tx responder: echo of the start command arrives before the result. */
static void respond_measure_with_echo(fake_hal_t *f, const uint8_t *data,
                                      size_t len)
{
    fake_hal_default_on_tx(f, data, len);
    if (len >= 4 && data[0] == JRT_FRAME_HEAD &&
        data[2] == 0x00 && data[3] == 0x20) {
        const uint16_t echo_word[] = {0x0000};
        fake_hal_push_reply(f, JRT_FRAME_HEAD, 0x00, JRT_REG_MEA_START,
                            echo_word, 1);
        push_result_3000mm(f);
    }
}

/* on_tx responder: module answers a measure command with an error frame. */
static void respond_measure_error(fake_hal_t *f, const uint8_t *data,
                                  size_t len)
{
    fake_hal_default_on_tx(f, data, len);
    if (len >= 4 && data[0] == JRT_FRAME_HEAD &&
        data[2] == 0x00 && data[3] == 0x20) {
        const uint16_t code[] = {JRT_STATUS_OUT_OF_RANGE};
        fake_hal_push_reply(f, JRT_FRAME_HEAD_ERROR, 0x00,
                            JRT_REG_MEA_RESULT, code, 1);
    }
}

/* on_tx responder: corrupted result frame first, then a clean one. */
static void respond_measure_corrupt_then_clean(fake_hal_t *f,
                                               const uint8_t *data,
                                               size_t len)
{
    fake_hal_default_on_tx(f, data, len);
    if (len >= 4 && data[0] == JRT_FRAME_HEAD &&
        data[2] == 0x00 && data[3] == 0x20) {
        const uint8_t bad[] = {0xAA, 0x00, 0x00, 0x22, 0x00, 0x03,
                               0x00, 0x00, 0x0B, 0xB8, 0x01, 0x01, 0x00};
        fake_hal_push_rx(f, bad, sizeof(bad)); /* wrong checksum */
        push_result_3000mm(f);
    }
}

/* on_tx responder: echo any write command back (parameter registers). */
static void respond_echo(fake_hal_t *f, const uint8_t *data, size_t len)
{
    fake_hal_default_on_tx(f, data, len);
    if (len >= 6 && data[0] == JRT_FRAME_HEAD &&
        (data[1] & JRT_RW_READ_BIT) == 0) {
        fake_hal_push_rx(f, data, len);
    }
}

/* ---- init ---------------------------------------------------------- */

static void test_init_rejects_bad_args(void)
{
    jrt_laser_t dev;
    TEST_ASSERT_EQUAL(JRT_ERR_INVALID_ARG, jrt_laser_init(&dev, NULL, NULL));

    jrt_hal_t broken = s_hal;
    broken.uart_read = NULL;
    TEST_ASSERT_EQUAL(JRT_ERR_INVALID_ARG,
                      jrt_laser_init(&dev, &broken, NULL));
}

static void test_calls_before_power_on_fail(void)
{
    jrt_measurement_t m;
    TEST_ASSERT_EQUAL(JRT_ERR_NOT_READY,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO, &m));
    TEST_ASSERT_EQUAL(JRT_ERR_NOT_READY,
                      jrt_laser_read_status(&s_dev, NULL));
}

/* ---- power on / handshake ------------------------------------------- */

static void test_power_on_sequences_pins_and_handshakes(void)
{
    s_fake.handshake_reply = 0x51; /* module reports its address */

    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_power_on(&s_dev));
    TEST_ASSERT_TRUE(jrt_laser_is_powered(&s_dev));
    TEST_ASSERT_TRUE(s_fake.pwren);
    TEST_ASSERT_EQUAL(1, s_fake.pwren_rises);

    /* the probe byte went out */
    TEST_ASSERT_EQUAL(1, (int)s_fake.tx_len);
    TEST_ASSERT_EQUAL_HEX8(JRT_AUTOBAUD_BYTE, s_fake.tx[0]);

    /* boot delay respected (>= configured 120 ms on the virtual clock) */
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(120, s_fake.now_ms);

    /* handshake reply address was adopted: next command carries 0x51 */
    s_fake.on_tx = respond_measure;
    jrt_measurement_t m;
    TEST_ASSERT_EQUAL(JRT_OK,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO, &m));
    TEST_ASSERT_EQUAL_HEX8(0x51, s_fake.tx[2]); /* [1]=0x55, [2]=addr byte */
}

static void test_power_on_handshake_timeout_powers_back_down(void)
{
    s_fake.handshake_reply = -1; /* module silent */

    TEST_ASSERT_EQUAL(JRT_ERR_TIMEOUT, jrt_laser_power_on(&s_dev));
    TEST_ASSERT_FALSE(jrt_laser_is_powered(&s_dev));
    TEST_ASSERT_FALSE(s_fake.pwren); /* left in a clean off state */
}

/* ---- one-shot measurement -------------------------------------------- */

static void test_measure_returns_distance(void)
{
    power_on_ok();
    s_fake.on_tx = respond_measure;

    jrt_measurement_t m;
    TEST_ASSERT_EQUAL(JRT_OK,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO, &m));
    TEST_ASSERT_EQUAL_UINT32(3000, m.distance_mm);
    TEST_ASSERT_EQUAL_UINT16(0x0101, m.signal_quality);
    TEST_ASSERT_EQUAL_UINT8(0, jrt_laser_consecutive_failures(&s_dev));

    /* command on the wire is the manual's table 6-1 frame (addr 0x00) */
    const uint8_t expect[] = {0xAA, 0x00, 0x00, 0x20, 0x00, 0x01,
                              0x00, 0x00, 0x21};
    TEST_ASSERT_EQUAL_size_t(sizeof(expect), s_fake.tx_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expect, s_fake.tx, sizeof(expect));
}

static void test_measure_rejects_continuous_mode_value(void)
{
    power_on_ok();
    jrt_measurement_t m;
    TEST_ASSERT_EQUAL(JRT_ERR_INVALID_ARG,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_CONT_AUTO, &m));
}

static void test_measure_skips_command_echo_before_result(void)
{
    power_on_ok();
    /* some firmware echoes the start command before the result frame */
    s_fake.on_tx = respond_measure_with_echo;

    jrt_measurement_t m;
    TEST_ASSERT_EQUAL(JRT_OK,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO, &m));
    TEST_ASSERT_EQUAL_UINT32(3000, m.distance_mm);
}

static void test_measure_device_error_reported(void)
{
    power_on_ok();
    /* module answers with an error frame: target out of range */
    s_fake.on_tx = respond_measure_error;

    jrt_measurement_t m;
    TEST_ASSERT_EQUAL(JRT_ERR_DEVICE,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO, &m));
    TEST_ASSERT_EQUAL_HEX16(JRT_STATUS_OUT_OF_RANGE,
                            jrt_laser_last_device_error(&s_dev));
    /* a device error is healthy comms — no failure accumulation */
    TEST_ASSERT_EQUAL_UINT8(0, jrt_laser_consecutive_failures(&s_dev));
}

static void test_measure_timeout_respects_deadline(void)
{
    power_on_ok();
    s_fake.on_tx = NULL; /* module never answers */

    uint32_t start = s_fake.now_ms;
    jrt_measurement_t m;
    TEST_ASSERT_EQUAL(JRT_ERR_TIMEOUT,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO, &m));
    uint32_t elapsed = s_fake.now_ms - start;

    /* blocked for the full measure timeout, but not much longer */
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(5000, elapsed);
    TEST_ASSERT_LESS_THAN_UINT32(5500, elapsed);
    TEST_ASSERT_EQUAL_UINT8(1, jrt_laser_consecutive_failures(&s_dev));
}

static void test_measure_corrupt_then_clean_frame(void)
{
    power_on_ok();
    /* corrupted result frame followed by a good one within one wait */
    s_fake.on_tx = respond_measure_corrupt_then_clean;

    jrt_measurement_t m;
    TEST_ASSERT_EQUAL(JRT_OK,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO, &m));
    TEST_ASSERT_EQUAL_UINT32(3000, m.distance_mm);
}

/* ---- auto recovery / power down on persistent loss ------------------- */

static void test_recovery_resets_module_after_threshold(void)
{
    jrt_laser_config_t cfg;
    jrt_laser_config_default(&cfg);
    cfg.max_failures_before_recovery = 2;
    cfg.max_reset_attempts = 1;
    cfg.measure_timeout_ms = 200; /* keep the virtual clock small */
    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_init(&s_dev, &s_hal, &cfg));
    power_on_ok();

    /* module stops answering measure commands but still handshakes */
    s_fake.on_tx = fake_hal_default_on_tx;

    jrt_measurement_t m;
    TEST_ASSERT_EQUAL(JRT_ERR_TIMEOUT,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO, &m));
    TEST_ASSERT_EQUAL(0, s_fake.nrst_pulses);

    /* second consecutive timeout hits the threshold -> nRST recovery */
    TEST_ASSERT_EQUAL(JRT_ERR_TIMEOUT,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO, &m));
    TEST_ASSERT_EQUAL(1, s_fake.nrst_pulses);
    TEST_ASSERT_TRUE(jrt_laser_is_powered(&s_dev));
    TEST_ASSERT_EQUAL_UINT8(0, jrt_laser_consecutive_failures(&s_dev));

    /* after recovery the device works again */
    s_fake.on_tx = respond_measure;
    TEST_ASSERT_EQUAL(JRT_OK,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO, &m));
}

static void test_persistent_loss_powers_module_down(void)
{
    jrt_laser_config_t cfg;
    jrt_laser_config_default(&cfg);
    cfg.max_failures_before_recovery = 2;
    cfg.max_reset_attempts = 2;
    cfg.measure_timeout_ms = 200;
    cfg.handshake_timeout_ms = 100;
    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_init(&s_dev, &s_hal, &cfg));
    power_on_ok();

    /* module goes completely silent — not even the handshake works */
    s_fake.on_tx = NULL;
    s_fake.handshake_reply = -1;

    jrt_measurement_t m;
    TEST_ASSERT_EQUAL(JRT_ERR_TIMEOUT,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO, &m));
    TEST_ASSERT_EQUAL(JRT_ERR_COMM_LOST,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO, &m));

    /* both reset attempts happened, then the module was powered down */
    TEST_ASSERT_EQUAL(2, s_fake.nrst_pulses);
    TEST_ASSERT_FALSE(jrt_laser_is_powered(&s_dev));
    TEST_ASSERT_FALSE(s_fake.pwren);

    /* further calls refuse to touch the wire until power_on succeeds */
    TEST_ASSERT_EQUAL(JRT_ERR_NOT_READY,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO, &m));

    /* explicit power_on brings it back once the module answers again */
    s_fake.handshake_reply = JRT_ADDR_DEFAULT;
    s_fake.on_tx = fake_hal_default_on_tx;
    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_power_on(&s_dev));
    TEST_ASSERT_TRUE(jrt_laser_is_powered(&s_dev));
}

static void test_recovery_disabled_when_configured_off(void)
{
    jrt_laser_config_t cfg;
    jrt_laser_config_default(&cfg);
    cfg.max_failures_before_recovery = 0; /* disable auto recovery */
    cfg.measure_timeout_ms = 100;
    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_init(&s_dev, &s_hal, &cfg));
    power_on_ok();

    s_fake.on_tx = NULL;
    jrt_measurement_t m;
    for (int i = 0; i < 5; i++) {
        TEST_ASSERT_EQUAL(JRT_ERR_TIMEOUT,
                          jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO,
                                            &m));
    }
    TEST_ASSERT_EQUAL(0, s_fake.nrst_pulses);
    TEST_ASSERT_TRUE(jrt_laser_is_powered(&s_dev));
}

static void test_manual_reset_pulses_nrst_and_rehandshakes(void)
{
    power_on_ok();
    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_reset(&s_dev));
    TEST_ASSERT_EQUAL(1, s_fake.nrst_pulses);
    TEST_ASSERT_TRUE(jrt_laser_is_powered(&s_dev));
}

static void test_reset_without_nrst_power_cycles(void)
{
    /* HAL without an nRST line falls back to a PWREN power cycle */
    jrt_hal_t hal = s_hal;
    hal.set_nrst = NULL;
    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_init(&s_dev, &hal, NULL));
    power_on_ok();

    int falls_before = s_fake.pwren_falls;
    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_reset(&s_dev));
    TEST_ASSERT_EQUAL(falls_before + 1, s_fake.pwren_falls);
    TEST_ASSERT_TRUE(s_fake.pwren);
}

/* ---- parameter configuration ------------------------------------------ */

static void test_set_laser_on_sends_manual_frame(void)
{
    power_on_ok();
    s_fake.on_tx = respond_echo;

    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_set_laser(&s_dev, true));
    const uint8_t expect[] = {0xAA, 0x00, 0x01, 0xBE, 0x00, 0x01,
                              0x00, 0x01, 0xC1};
    TEST_ASSERT_EQUAL_size_t(sizeof(expect), s_fake.tx_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expect, s_fake.tx, sizeof(expect));

    s_fake.tx_len = 0;
    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_set_laser(&s_dev, false));
    TEST_ASSERT_EQUAL_HEX8(0x00, s_fake.tx[7]); /* payload = off */
}

static void test_set_address_updates_driver_state(void)
{
    power_on_ok();
    s_fake.on_tx = respond_echo;

    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_set_address(&s_dev, 0x12));

    /* subsequent commands must carry the new address */
    s_fake.tx_len = 0;
    s_fake.on_tx = respond_measure;
    jrt_measurement_t m;
    TEST_ASSERT_EQUAL(JRT_OK,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO, &m));
    TEST_ASSERT_EQUAL_HEX8(0x12, s_fake.tx[1]);

    TEST_ASSERT_EQUAL(JRT_ERR_INVALID_ARG,
                      jrt_laser_set_address(&s_dev, JRT_ADDR_BROADCAST));
}

static void test_set_offset_encodes_negative_values(void)
{
    power_on_ok();
    s_fake.on_tx = respond_echo;

    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_set_offset(&s_dev, -25));
    /* -25 = 0xFFE7 two's complement, big endian in the payload */
    TEST_ASSERT_EQUAL_HEX8(0xFF, s_fake.tx[6]);
    TEST_ASSERT_EQUAL_HEX8(0xE7, s_fake.tx[7]);
    TEST_ASSERT_EQUAL_HEX8(0x00, s_fake.tx[2]); /* reg 0x0012 */
    TEST_ASSERT_EQUAL_HEX8(0x12, s_fake.tx[3]);
}

/* ---- parameter reads ---------------------------------------------------- */

static void respond_reads(fake_hal_t *f, const uint8_t *data, size_t len)
{
    fake_hal_default_on_tx(f, data, len);
    if (len != JRT_READ_FRAME_LEN || data[0] != JRT_FRAME_HEAD ||
        (data[1] & JRT_RW_READ_BIT) == 0) {
        return;
    }
    uint16_t reg = (uint16_t)((data[2] << 8) | data[3]);
    uint16_t word = 0;
    switch (reg) {
    case JRT_REG_ERR_CODE:   word = JRT_STATUS_OK; break;
    case JRT_REG_HW_VERSION: word = 0x0102; break;
    case JRT_REG_SW_VERSION: word = 0x0304; break;
    case JRT_REG_SERIAL_NO:  word = 0x5678; break;
    case JRT_REG_BAT_VLTG:   word = 0x3219; break; /* BCD -> 3219 mV */
    default: return;
    }
    fake_hal_push_reply(f, JRT_FRAME_HEAD, data[1], reg, &word, 1);
}

static void test_parameter_reads(void)
{
    power_on_ok();
    s_fake.on_tx = respond_reads;

    uint16_t v = 0xFFFF;
    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_read_status(&s_dev, &v));
    TEST_ASSERT_EQUAL_HEX16(JRT_STATUS_OK, v);

    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_read_hw_version(&s_dev, &v));
    TEST_ASSERT_EQUAL_HEX16(0x0102, v);

    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_read_sw_version(&s_dev, &v));
    TEST_ASSERT_EQUAL_HEX16(0x0304, v);

    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_read_serial(&s_dev, &v));
    TEST_ASSERT_EQUAL_HEX16(0x5678, v);

    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_read_voltage_mv(&s_dev, &v));
    TEST_ASSERT_EQUAL_UINT16(3219, v); /* BCD decoded */
}

/* ---- continuous mode ----------------------------------------------------- */

static void test_continuous_measure_flow(void)
{
    power_on_ok();
    s_fake.on_tx = fake_hal_default_on_tx;

    TEST_ASSERT_EQUAL(JRT_OK,
                      jrt_laser_start_continuous(&s_dev,
                                                 JRT_MEASURE_CONT_AUTO));
    /* start command carries mode 0x0004 */
    TEST_ASSERT_EQUAL_HEX8(0x00, s_fake.tx[6]);
    TEST_ASSERT_EQUAL_HEX8(0x04, s_fake.tx[7]);

    /* one-shot API is locked out while streaming */
    jrt_measurement_t m;
    TEST_ASSERT_EQUAL(JRT_ERR_BUSY,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO, &m));
    TEST_ASSERT_EQUAL(JRT_ERR_BUSY, jrt_laser_read_status(&s_dev, NULL));

    /* three streamed results */
    for (int i = 0; i < 3; i++) {
        push_result_3000mm(&s_fake);
        TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_read_continuous(&s_dev, &m));
        TEST_ASSERT_EQUAL_UINT32(3000, m.distance_mm);
    }

    s_fake.tx_len = 0;
    TEST_ASSERT_EQUAL(JRT_OK, jrt_laser_stop_continuous(&s_dev));
    TEST_ASSERT_EQUAL(1, (int)s_fake.tx_len);
    TEST_ASSERT_EQUAL_HEX8(JRT_EXIT_CONTINUOUS_BYTE, s_fake.tx[0]);

    /* one-shot works again after stopping */
    s_fake.on_tx = respond_measure;
    TEST_ASSERT_EQUAL(JRT_OK,
                      jrt_laser_measure(&s_dev, JRT_MEASURE_ONESHOT_AUTO, &m));
}

static void test_continuous_requires_continuous_mode_value(void)
{
    power_on_ok();
    TEST_ASSERT_EQUAL(JRT_ERR_INVALID_ARG,
                      jrt_laser_start_continuous(&s_dev,
                                                 JRT_MEASURE_ONESHOT_AUTO));
    TEST_ASSERT_EQUAL(JRT_ERR_NOT_READY,
                      jrt_laser_read_continuous(&s_dev, NULL));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_rejects_bad_args);
    RUN_TEST(test_calls_before_power_on_fail);
    RUN_TEST(test_power_on_sequences_pins_and_handshakes);
    RUN_TEST(test_power_on_handshake_timeout_powers_back_down);
    RUN_TEST(test_measure_returns_distance);
    RUN_TEST(test_measure_rejects_continuous_mode_value);
    RUN_TEST(test_measure_skips_command_echo_before_result);
    RUN_TEST(test_measure_device_error_reported);
    RUN_TEST(test_measure_timeout_respects_deadline);
    RUN_TEST(test_measure_corrupt_then_clean_frame);
    RUN_TEST(test_recovery_resets_module_after_threshold);
    RUN_TEST(test_persistent_loss_powers_module_down);
    RUN_TEST(test_recovery_disabled_when_configured_off);
    RUN_TEST(test_manual_reset_pulses_nrst_and_rehandshakes);
    RUN_TEST(test_reset_without_nrst_power_cycles);
    RUN_TEST(test_set_laser_on_sends_manual_frame);
    RUN_TEST(test_set_address_updates_driver_state);
    RUN_TEST(test_set_offset_encodes_negative_values);
    RUN_TEST(test_parameter_reads);
    RUN_TEST(test_continuous_measure_flow);
    RUN_TEST(test_continuous_requires_continuous_mode_value);
    return UNITY_END();
}
