/*
 * test_protocol.c — host unit tests for the frame codec and the RX parser
 * state machine. Frame byte sequences marked "manual" are taken verbatim
 * from the B87A user manual tables.
 */
#include "unity.h"
#include "jrt_protocol.h"

#include <string.h>

void setUp(void) {}
void tearDown(void) {}

/* ---- checksum -------------------------------------------------------- */

static void test_checksum_manual_vectors(void)
{
    /* manual table 6-1: AA 51 00 20 00 01 00 00 -> 0x72 */
    const uint8_t f1[] = {0xAA, 0x51, 0x00, 0x20, 0x00, 0x01, 0x00, 0x00};
    TEST_ASSERT_EQUAL_HEX8(0x72, jrt_checksum(f1, sizeof(f1)));

    /* manual table 6-3: AA 80 00 00 -> 0x80 */
    const uint8_t f2[] = {0xAA, 0x80, 0x00, 0x00};
    TEST_ASSERT_EQUAL_HEX8(0x80, jrt_checksum(f2, sizeof(f2)));

    /* overflow is ignored (mod 256) */
    const uint8_t f3[] = {0xAA, 0xFF, 0xFF, 0x03};
    TEST_ASSERT_EQUAL_HEX8(0x01, jrt_checksum(f3, sizeof(f3)));
}

/* ---- frame builders ---------------------------------------------------- */

static void expect_read_frame(uint16_t reg, const uint8_t *expect)
{
    uint8_t buf[JRT_READ_FRAME_LEN];
    size_t n = jrt_build_read(0x00, reg, buf);
    TEST_ASSERT_EQUAL_size_t(JRT_READ_FRAME_LEN, n);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expect, buf, n);
}

static void test_build_read_manual_vectors(void)
{
    /* manual tables 6-3, 6-5, 6-7, 6-9, 6-11, 6-13 */
    expect_read_frame(JRT_REG_ERR_CODE,
                      (const uint8_t[]){0xAA, 0x80, 0x00, 0x00, 0x80});
    expect_read_frame(JRT_REG_HW_VERSION,
                      (const uint8_t[]){0xAA, 0x80, 0x00, 0x0A, 0x8A});
    expect_read_frame(JRT_REG_SW_VERSION,
                      (const uint8_t[]){0xAA, 0x80, 0x00, 0x0C, 0x8C});
    expect_read_frame(JRT_REG_SERIAL_NO,
                      (const uint8_t[]){0xAA, 0x80, 0x00, 0x0E, 0x8E});
    expect_read_frame(JRT_REG_BAT_VLTG,
                      (const uint8_t[]){0xAA, 0x80, 0x00, 0x06, 0x86});
    expect_read_frame(JRT_REG_MEA_RESULT,
                      (const uint8_t[]){0xAA, 0x80, 0x00, 0x22, 0xA2});
}

static void test_build_read_sets_address_and_read_bit(void)
{
    uint8_t buf[JRT_READ_FRAME_LEN];
    jrt_build_read(0x51, JRT_REG_ERR_CODE, buf);
    TEST_ASSERT_EQUAL_HEX8(0xD1, buf[1]); /* 0x80 | 0x51 */
}

static void test_build_write_measure_start_manual_vector(void)
{
    /* manual table 6-1: 1-shot measure request to slave 0x51 */
    uint8_t buf[16];
    uint16_t v = JRT_MEASURE_ONESHOT_AUTO;
    size_t n = jrt_build_write(0x51, JRT_REG_MEA_START, &v, 1, buf);
    const uint8_t expect[] = {0xAA, 0x51, 0x00, 0x20, 0x00, 0x01,
                              0x00, 0x00, 0x72};
    TEST_ASSERT_EQUAL_size_t(sizeof(expect), n);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expect, buf, n);
}

static void test_build_write_laser_on(void)
{
    uint8_t buf[16];
    uint16_t v = JRT_LASER_ON;
    size_t n = jrt_build_write(0x00, JRT_REG_CTRL_LD, &v, 1, buf);
    const uint8_t expect[] = {0xAA, 0x00, 0x01, 0xBE, 0x00, 0x01,
                              0x00, 0x01, 0xC1};
    TEST_ASSERT_EQUAL_size_t(sizeof(expect), n);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expect, buf, n);
}

static void test_build_write_rejects_oversized_payload(void)
{
    uint8_t buf[JRT_MAX_FRAME_LEN + 64];
    uint16_t words[JRT_MAX_PAYLOAD_WORDS + 1] = {0};
    TEST_ASSERT_EQUAL_size_t(
        0, jrt_build_write(0x00, 0x0000, words,
                           JRT_MAX_PAYLOAD_WORDS + 1, buf));
    TEST_ASSERT_EQUAL_size_t(0, jrt_build_write(0x00, 0x0000, NULL, 1, buf));
}

/* ---- parser ------------------------------------------------------------- */

static jrt_parse_result_t feed_all(jrt_parser_t *p, const uint8_t *data,
                                   size_t len)
{
    jrt_parse_result_t last = JRT_PARSE_NONE;
    for (size_t i = 0; i < len; i++) {
        last = jrt_parser_feed(p, data[i]);
        if (i + 1 < len) {
            /* no frame may complete before the last byte */
            TEST_ASSERT_EQUAL(JRT_PARSE_NONE, last);
        }
    }
    return last;
}

/* manual table 6-14: distance 3000 mm (0x00000BB8), quality 0x0101 */
static const uint8_t RESULT_FRAME[] = {0xAA, 0x00, 0x00, 0x22, 0x00, 0x03,
                                       0x00, 0x00, 0x0B, 0xB8, 0x01, 0x01,
                                       0xEA};

static void test_parser_decodes_measure_result(void)
{
    jrt_parser_t p;
    jrt_parser_reset(&p);

    TEST_ASSERT_EQUAL(JRT_PARSE_FRAME,
                      feed_all(&p, RESULT_FRAME, sizeof(RESULT_FRAME)));
    TEST_ASSERT_EQUAL_HEX8(JRT_FRAME_HEAD, p.frame.head);
    TEST_ASSERT_FALSE(jrt_frame_is_error(&p.frame));
    TEST_ASSERT_EQUAL_HEX16(JRT_REG_MEA_RESULT, p.frame.reg);
    TEST_ASSERT_EQUAL_UINT16(6, p.frame.payload_len);
    TEST_ASSERT_EQUAL_UINT32(3000, jrt_frame_u32(&p.frame, 0));
    TEST_ASSERT_EQUAL_HEX16(0x0101, jrt_frame_word(&p.frame, 2));
}

static void test_parser_decodes_status_reply(void)
{
    /* manual table 6-4: reply to read module status, code 0x0000 */
    const uint8_t raw[] = {0xAA, 0x80, 0x00, 0x00, 0x00, 0x01,
                           0x00, 0x00, 0x81};
    jrt_parser_t p;
    jrt_parser_reset(&p);
    TEST_ASSERT_EQUAL(JRT_PARSE_FRAME, feed_all(&p, raw, sizeof(raw)));
    TEST_ASSERT_EQUAL_HEX16(JRT_REG_ERR_CODE, p.frame.reg);
    TEST_ASSERT_EQUAL_HEX16(0x0000, jrt_frame_word(&p.frame, 0));
}

static void test_parser_flags_error_frame(void)
{
    /* error reply: head 0xEE, payload = status code (out of range) */
    uint8_t raw[] = {0xEE, 0x00, 0x00, 0x22, 0x00, 0x01, 0x00, 0x05, 0x00};
    raw[8] = jrt_checksum(raw, 8);

    jrt_parser_t p;
    jrt_parser_reset(&p);
    TEST_ASSERT_EQUAL(JRT_PARSE_FRAME, feed_all(&p, raw, sizeof(raw)));
    TEST_ASSERT_TRUE(jrt_frame_is_error(&p.frame));
    TEST_ASSERT_EQUAL_HEX16(0x0005, jrt_frame_word(&p.frame, 0));
}

static void test_parser_skips_leading_garbage(void)
{
    const uint8_t noise[] = {0x00, 0x13, 0x37, 0xFF};
    jrt_parser_t p;
    jrt_parser_reset(&p);
    for (size_t i = 0; i < sizeof(noise); i++) {
        TEST_ASSERT_EQUAL(JRT_PARSE_NONE, jrt_parser_feed(&p, noise[i]));
    }
    TEST_ASSERT_EQUAL(JRT_PARSE_FRAME,
                      feed_all(&p, RESULT_FRAME, sizeof(RESULT_FRAME)));
}

static void test_parser_detects_bad_checksum_and_resyncs(void)
{
    uint8_t bad[sizeof(RESULT_FRAME)];
    memcpy(bad, RESULT_FRAME, sizeof(bad));
    bad[sizeof(bad) - 1] ^= 0xFF; /* corrupt the checksum */

    jrt_parser_t p;
    jrt_parser_reset(&p);
    jrt_parse_result_t last = JRT_PARSE_NONE;
    for (size_t i = 0; i < sizeof(bad); i++) {
        last = jrt_parser_feed(&p, bad[i]);
    }
    TEST_ASSERT_EQUAL(JRT_PARSE_ERR_CHECKSUM, last);

    /* the very next well-formed frame must parse */
    TEST_ASSERT_EQUAL(JRT_PARSE_FRAME,
                      feed_all(&p, RESULT_FRAME, sizeof(RESULT_FRAME)));
}

static void test_parser_rejects_oversized_count_and_resyncs(void)
{
    /* count 0x7FFF words would overflow any buffer */
    const uint8_t evil[] = {0xAA, 0x00, 0x00, 0x22, 0x7F, 0xFF};
    jrt_parser_t p;
    jrt_parser_reset(&p);
    jrt_parse_result_t last = JRT_PARSE_NONE;
    for (size_t i = 0; i < sizeof(evil); i++) {
        last = jrt_parser_feed(&p, evil[i]);
    }
    TEST_ASSERT_EQUAL(JRT_PARSE_ERR_LENGTH, last);

    TEST_ASSERT_EQUAL(JRT_PARSE_FRAME,
                      feed_all(&p, RESULT_FRAME, sizeof(RESULT_FRAME)));
}

static void test_parser_handles_back_to_back_frames(void)
{
    jrt_parser_t p;
    jrt_parser_reset(&p);
    TEST_ASSERT_EQUAL(JRT_PARSE_FRAME,
                      feed_all(&p, RESULT_FRAME, sizeof(RESULT_FRAME)));
    TEST_ASSERT_EQUAL(JRT_PARSE_FRAME,
                      feed_all(&p, RESULT_FRAME, sizeof(RESULT_FRAME)));
}

/* ---- payload accessors / BCD ------------------------------------------- */

static void test_frame_accessors_bounds(void)
{
    jrt_frame_t f;
    memset(&f, 0, sizeof(f));
    f.payload_len = 2;
    f.payload[0] = 0x12;
    f.payload[1] = 0x34;
    TEST_ASSERT_EQUAL_HEX16(0x1234, jrt_frame_word(&f, 0));
    TEST_ASSERT_EQUAL_HEX16(0, jrt_frame_word(&f, 1));   /* out of range */
    TEST_ASSERT_EQUAL_UINT32(0, jrt_frame_u32(&f, 0));   /* needs 4 bytes */
}

static void test_bcd_decode(void)
{
    /* manual table 6-12: payload 0x32 0x19 -> 3219 mV */
    TEST_ASSERT_EQUAL_UINT16(3219, jrt_bcd_to_u16(0x3219));
    TEST_ASSERT_EQUAL_UINT16(0, jrt_bcd_to_u16(0x0000));
    TEST_ASSERT_EQUAL_UINT16(9999, jrt_bcd_to_u16(0x9999));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_checksum_manual_vectors);
    RUN_TEST(test_build_read_manual_vectors);
    RUN_TEST(test_build_read_sets_address_and_read_bit);
    RUN_TEST(test_build_write_measure_start_manual_vector);
    RUN_TEST(test_build_write_laser_on);
    RUN_TEST(test_build_write_rejects_oversized_payload);
    RUN_TEST(test_parser_decodes_measure_result);
    RUN_TEST(test_parser_decodes_status_reply);
    RUN_TEST(test_parser_flags_error_frame);
    RUN_TEST(test_parser_skips_leading_garbage);
    RUN_TEST(test_parser_detects_bad_checksum_and_resyncs);
    RUN_TEST(test_parser_rejects_oversized_count_and_resyncs);
    RUN_TEST(test_parser_handles_back_to_back_frames);
    RUN_TEST(test_frame_accessors_bounds);
    RUN_TEST(test_bcd_decode);
    return UNITY_END();
}
