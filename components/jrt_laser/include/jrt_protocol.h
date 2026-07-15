/*
 * jrt_protocol.h — Frame codec and RX parser state machine for the
 * JRT B87A series laser rangefinder UART protocol.
 *
 * Platform independent (plain C99, no OS / ESP-IDF dependencies) so it can
 * be unit-tested on the host.
 *
 * Frame layout (manual section 6.3):
 *
 *   [head] [R/W|addr] [reg hi] [reg lo] ([cnt hi] [cnt lo] [payload...]) [checksum]
 *
 *   head      0xAA for normal frames, 0xEE for error replies from the slave
 *   R/W|addr  bit7 = 1 for master-read, 0 for master-write; bits6..0 address
 *   reg       16-bit register address, big endian
 *   cnt       16-bit payload word count, big endian (absent in read commands)
 *   payload   2*cnt bytes, big endian words
 *   checksum  sum of every byte except head and checksum itself, modulo 256
 */
#ifndef JRT_PROTOCOL_H
#define JRT_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define JRT_FRAME_HEAD           0xAAu
#define JRT_FRAME_HEAD_ERROR     0xEEu
#define JRT_RW_READ_BIT          0x80u

#define JRT_ADDR_DEFAULT         0x00u  /* factory default module address */
#define JRT_ADDR_BROADCAST       0x7Fu  /* reserved broadcast address */

#define JRT_AUTOBAUD_BYTE        0x55u  /* auto baud rate handshake byte */
#define JRT_EXIT_CONTINUOUS_BYTE 0x58u  /* 'X' — exit continuous measure */

/* Control registers (manual table 6-2) */
#define JRT_REG_ERR_CODE         0x0000u /* system status code */
#define JRT_REG_BAT_VLTG         0x0006u /* input voltage, BCD encoded mV */
#define JRT_REG_HW_VERSION       0x000Au
#define JRT_REG_SW_VERSION       0x000Cu
#define JRT_REG_SERIAL_NO        0x000Eu
#define JRT_REG_ADDRESS          0x0010u /* module address */
#define JRT_REG_OFFSET           0x0012u /* measure result offset, int16 mm */
#define JRT_REG_MEA_START        0x0020u /* initiate measure */
#define JRT_REG_MEA_RESULT       0x0022u /* measure result */
#define JRT_REG_CTRL_LD          0x01BEu /* laser diode control */

/*
 * Values written to JRT_REG_MEA_START. The one-shot auto value 0x0000 is
 * confirmed by manual table 6-1; the remaining values follow JRT's standard
 * M8xx/B87 protocol (sections 6.4.11..6.4.15 of the full manual).
 */
typedef enum {
    JRT_MEASURE_ONESHOT_AUTO = 0x0000,
    JRT_MEASURE_ONESHOT_SLOW = 0x0001,
    JRT_MEASURE_ONESHOT_FAST = 0x0002,
    JRT_MEASURE_CONT_AUTO    = 0x0004,
    JRT_MEASURE_CONT_SLOW    = 0x0005,
    JRT_MEASURE_CONT_FAST    = 0x0006,
} jrt_measure_mode_t;

/* Laser diode control payloads (JRT_REG_CTRL_LD) */
#define JRT_LASER_ON             0x0001u
#define JRT_LASER_OFF            0x0000u

/*
 * Largest payload a well-formed reply carries is 3 words (measure result);
 * allow headroom so future registers do not require a parser change while
 * still rejecting corrupt length fields quickly.
 */
#define JRT_MAX_PAYLOAD_WORDS    16u
#define JRT_MAX_PAYLOAD_BYTES    (2u * JRT_MAX_PAYLOAD_WORDS)
/* head + rw/addr + reg(2) + cnt(2) + payload + checksum */
#define JRT_MAX_FRAME_LEN        (7u + JRT_MAX_PAYLOAD_BYTES)

/* A decoded slave→master frame. */
typedef struct {
    uint8_t  head;        /* JRT_FRAME_HEAD or JRT_FRAME_HEAD_ERROR */
    uint8_t  rw_addr;     /* raw R/W|address byte as received */
    uint16_t reg;         /* register address */
    uint16_t count;       /* payload word count */
    uint8_t  payload[JRT_MAX_PAYLOAD_BYTES];
    uint16_t payload_len; /* payload length in bytes (2 * count) */
} jrt_frame_t;

typedef enum {
    JRT_PARSE_NONE = 0,     /* byte consumed, frame not complete yet */
    JRT_PARSE_FRAME,        /* a complete valid frame is in parser->frame */
    JRT_PARSE_ERR_CHECKSUM, /* frame discarded: checksum mismatch */
    JRT_PARSE_ERR_LENGTH,   /* frame discarded: payload count out of range */
} jrt_parse_result_t;

/* Byte-fed parser state machine. Zero/reset before use. */
typedef struct {
    uint8_t     state;
    uint8_t     sum;   /* running checksum */
    uint16_t    pos;   /* payload write position */
    jrt_frame_t frame;
} jrt_parser_t;

void jrt_parser_reset(jrt_parser_t *p);

/*
 * Feed one received byte. Returns JRT_PARSE_FRAME when parser->frame holds a
 * complete frame with a valid checksum. On any error result the parser has
 * already resynchronized (it hunts for the next head byte).
 */
jrt_parse_result_t jrt_parser_feed(jrt_parser_t *p, uint8_t byte);

/*
 * Checksum over frame[1..len-1] (i.e. every byte after the head), modulo 256.
 * `len` is the frame length WITHOUT the checksum byte.
 */
uint8_t jrt_checksum(const uint8_t *frame, size_t len);

/*
 * Build a master-read command: AA (80|addr) reg_hi reg_lo cs.
 * `buf` must hold at least JRT_READ_FRAME_LEN bytes. Returns frame length.
 */
#define JRT_READ_FRAME_LEN 5u
size_t jrt_build_read(uint8_t addr, uint16_t reg, uint8_t *buf);

/*
 * Build a master-write command:
 *   AA addr reg_hi reg_lo cnt_hi cnt_lo word0_hi word0_lo ... cs
 * `buf` must hold at least 7 + 2*count bytes and count must be
 * <= JRT_MAX_PAYLOAD_WORDS (returns 0 otherwise). Returns frame length.
 */
size_t jrt_build_write(uint8_t addr, uint16_t reg,
                       const uint16_t *words, uint16_t count, uint8_t *buf);

static inline bool jrt_frame_is_error(const jrt_frame_t *f)
{
    return f->head == JRT_FRAME_HEAD_ERROR;
}

/* Big-endian u16 payload word at word index `idx` (0 when out of range). */
uint16_t jrt_frame_word(const jrt_frame_t *f, uint16_t idx);

/* Big-endian u32 at payload byte offset `off` (0 when out of range). */
uint32_t jrt_frame_u32(const jrt_frame_t *f, uint16_t off);

/* BCD decode, e.g. 0x3219 -> 3219 (used by JRT_REG_BAT_VLTG, mV). */
uint16_t jrt_bcd_to_u16(uint16_t bcd);

#ifdef __cplusplus
}
#endif

#endif /* JRT_PROTOCOL_H */
