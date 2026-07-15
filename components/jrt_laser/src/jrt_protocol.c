/*
 * jrt_protocol.c — frame codec and RX parser state machine.
 * Platform independent; see jrt_protocol.h for the frame layout.
 */
#include "jrt_protocol.h"

#include <string.h>

/* Parser states */
enum {
    ST_WAIT_HEAD = 0,
    ST_RW_ADDR,
    ST_REG_HI,
    ST_REG_LO,
    ST_CNT_HI,
    ST_CNT_LO,
    ST_PAYLOAD,
    ST_CHECKSUM,
};

void jrt_parser_reset(jrt_parser_t *p)
{
    memset(p, 0, sizeof(*p));
    p->state = ST_WAIT_HEAD;
}

jrt_parse_result_t jrt_parser_feed(jrt_parser_t *p, uint8_t byte)
{
    switch (p->state) {
    case ST_WAIT_HEAD:
        if (byte == JRT_FRAME_HEAD || byte == JRT_FRAME_HEAD_ERROR) {
            p->frame.head = byte;
            p->sum = 0;
            p->state = ST_RW_ADDR;
        }
        return JRT_PARSE_NONE;

    case ST_RW_ADDR:
        p->frame.rw_addr = byte;
        p->sum = (uint8_t)(p->sum + byte);
        p->state = ST_REG_HI;
        return JRT_PARSE_NONE;

    case ST_REG_HI:
        p->frame.reg = (uint16_t)(byte << 8);
        p->sum = (uint8_t)(p->sum + byte);
        p->state = ST_REG_LO;
        return JRT_PARSE_NONE;

    case ST_REG_LO:
        p->frame.reg |= byte;
        p->sum = (uint8_t)(p->sum + byte);
        p->state = ST_CNT_HI;
        return JRT_PARSE_NONE;

    case ST_CNT_HI:
        p->frame.count = (uint16_t)(byte << 8);
        p->sum = (uint8_t)(p->sum + byte);
        p->state = ST_CNT_LO;
        return JRT_PARSE_NONE;

    case ST_CNT_LO:
        p->frame.count |= byte;
        p->sum = (uint8_t)(p->sum + byte);
        if (p->frame.count > JRT_MAX_PAYLOAD_WORDS) {
            p->state = ST_WAIT_HEAD;
            return JRT_PARSE_ERR_LENGTH;
        }
        p->frame.payload_len = (uint16_t)(2u * p->frame.count);
        p->pos = 0;
        p->state = (p->frame.payload_len > 0) ? ST_PAYLOAD : ST_CHECKSUM;
        return JRT_PARSE_NONE;

    case ST_PAYLOAD:
        p->frame.payload[p->pos++] = byte;
        p->sum = (uint8_t)(p->sum + byte);
        if (p->pos >= p->frame.payload_len) {
            p->state = ST_CHECKSUM;
        }
        return JRT_PARSE_NONE;

    case ST_CHECKSUM:
        p->state = ST_WAIT_HEAD;
        return (byte == p->sum) ? JRT_PARSE_FRAME : JRT_PARSE_ERR_CHECKSUM;

    default:
        p->state = ST_WAIT_HEAD;
        return JRT_PARSE_NONE;
    }
}

uint8_t jrt_checksum(const uint8_t *frame, size_t len)
{
    uint8_t sum = 0;
    for (size_t i = 1; i < len; i++) {
        sum = (uint8_t)(sum + frame[i]);
    }
    return sum;
}

size_t jrt_build_read(uint8_t addr, uint16_t reg, uint8_t *buf)
{
    buf[0] = JRT_FRAME_HEAD;
    buf[1] = (uint8_t)(JRT_RW_READ_BIT | (addr & 0x7Fu));
    buf[2] = (uint8_t)(reg >> 8);
    buf[3] = (uint8_t)(reg & 0xFFu);
    buf[4] = jrt_checksum(buf, 4);
    return JRT_READ_FRAME_LEN;
}

size_t jrt_build_write(uint8_t addr, uint16_t reg,
                       const uint16_t *words, uint16_t count, uint8_t *buf)
{
    if (count > JRT_MAX_PAYLOAD_WORDS || (count > 0 && words == NULL)) {
        return 0;
    }
    size_t n = 0;
    buf[n++] = JRT_FRAME_HEAD;
    buf[n++] = (uint8_t)(addr & 0x7Fu);
    buf[n++] = (uint8_t)(reg >> 8);
    buf[n++] = (uint8_t)(reg & 0xFFu);
    buf[n++] = (uint8_t)(count >> 8);
    buf[n++] = (uint8_t)(count & 0xFFu);
    for (uint16_t i = 0; i < count; i++) {
        buf[n++] = (uint8_t)(words[i] >> 8);
        buf[n++] = (uint8_t)(words[i] & 0xFFu);
    }
    buf[n] = jrt_checksum(buf, n);
    return n + 1;
}

uint16_t jrt_frame_word(const jrt_frame_t *f, uint16_t idx)
{
    uint16_t off = (uint16_t)(2u * idx);
    if ((uint16_t)(off + 2u) > f->payload_len) {
        return 0;
    }
    return (uint16_t)((f->payload[off] << 8) | f->payload[off + 1]);
}

uint32_t jrt_frame_u32(const jrt_frame_t *f, uint16_t off)
{
    if ((uint16_t)(off + 4u) > f->payload_len) {
        return 0;
    }
    return ((uint32_t)f->payload[off] << 24) |
           ((uint32_t)f->payload[off + 1] << 16) |
           ((uint32_t)f->payload[off + 2] << 8) |
           (uint32_t)f->payload[off + 3];
}

uint16_t jrt_bcd_to_u16(uint16_t bcd)
{
    return (uint16_t)(((bcd >> 12) & 0xFu) * 1000u +
                      ((bcd >> 8) & 0xFu) * 100u +
                      ((bcd >> 4) & 0xFu) * 10u +
                      (bcd & 0xFu));
}
