/*
 * On-target Unity tests for the protocol codec (run with the ESP-IDF
 * unit test app). The full behavioral suite runs on the host, see
 * tests/host/ in the repository root.
 */
#include "unity.h"
#include "jrt_protocol.h"

/* Manual table 6-3: read module status */
TEST_CASE("build read status frame matches manual", "[jrt_protocol]")
{
    uint8_t buf[JRT_READ_FRAME_LEN];
    size_t n = jrt_build_read(0x00, JRT_REG_ERR_CODE, buf);
    const uint8_t expect[] = {0xAA, 0x80, 0x00, 0x00, 0x80};
    TEST_ASSERT_EQUAL_size_t(sizeof(expect), n);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expect, buf, n);
}

/* Manual table 6-1: 1-shot measure request to slave 0x51 */
TEST_CASE("build one-shot measure frame matches manual", "[jrt_protocol]")
{
    uint8_t buf[16];
    uint16_t v = JRT_MEASURE_ONESHOT_AUTO;
    size_t n = jrt_build_write(0x51, JRT_REG_MEA_START, &v, 1, buf);
    const uint8_t expect[] = {0xAA, 0x51, 0x00, 0x20, 0x00, 0x01,
                              0x00, 0x00, 0x72};
    TEST_ASSERT_EQUAL_size_t(sizeof(expect), n);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expect, buf, n);
}

/* Manual table 6-14: measure result reply */
TEST_CASE("parser decodes measure result frame", "[jrt_protocol]")
{
    const uint8_t raw[] = {0xAA, 0x00, 0x00, 0x22, 0x00, 0x03,
                           0x00, 0x00, 0x0B, 0xB8, 0x01, 0x01, 0xEA};
    jrt_parser_t p;
    jrt_parser_reset(&p);
    jrt_parse_result_t r = JRT_PARSE_NONE;
    for (size_t i = 0; i < sizeof(raw); i++) {
        r = jrt_parser_feed(&p, raw[i]);
    }
    TEST_ASSERT_EQUAL(JRT_PARSE_FRAME, r);
    TEST_ASSERT_EQUAL_HEX16(JRT_REG_MEA_RESULT, p.frame.reg);
    TEST_ASSERT_EQUAL_UINT32(3000, jrt_frame_u32(&p.frame, 0));
    TEST_ASSERT_EQUAL_HEX16(0x0101, jrt_frame_word(&p.frame, 2));
}
