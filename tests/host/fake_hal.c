#include "fake_hal.h"
#include "jrt_protocol.h"

#include <string.h>

static fake_hal_t *ctx_of(void *ctx) { return (fake_hal_t *)ctx; }

static int fake_uart_write(void *ctx, const uint8_t *data, size_t len)
{
    fake_hal_t *f = ctx_of(ctx);
    if (f->tx_len + len <= sizeof(f->tx)) {
        memcpy(f->tx + f->tx_len, data, len);
        f->tx_len += len;
    }
    if (f->on_tx != NULL) {
        f->on_tx(f, data, len);
    }
    return (int)len;
}

static int fake_uart_read(void *ctx, uint8_t *buf, size_t maxlen,
                          uint32_t timeout_ms)
{
    fake_hal_t *f = ctx_of(ctx);
    size_t avail = f->rx_len - f->rx_pos;
    if (avail == 0) {
        /* blocked for the full timeout without data */
        f->now_ms += timeout_ms;
        return 0;
    }
    size_t n = (avail < maxlen) ? avail : maxlen;
    memcpy(buf, f->rx + f->rx_pos, n);
    f->rx_pos += n;
    f->now_ms += 1; /* reception takes a little time */
    return (int)n;
}

static void fake_uart_flush_input(void *ctx)
{
    fake_hal_t *f = ctx_of(ctx);
    f->rx_pos = f->rx_len;
    f->flush_count++;
}

static void fake_set_pwren(void *ctx, bool level)
{
    fake_hal_t *f = ctx_of(ctx);
    if (level && !f->pwren) {
        f->pwren_rises++;
    }
    if (!level && f->pwren) {
        f->pwren_falls++;
    }
    f->pwren = level;
}

static void fake_set_nrst(void *ctx, bool level)
{
    fake_hal_t *f = ctx_of(ctx);
    if (level && !f->nrst) {
        f->nrst_pulses++;
    }
    f->nrst = level;
}

static void fake_delay_ms(void *ctx, uint32_t ms)
{
    ctx_of(ctx)->now_ms += ms;
}

static uint32_t fake_millis(void *ctx)
{
    return ctx_of(ctx)->now_ms;
}

void fake_hal_default_on_tx(fake_hal_t *f, const uint8_t *data, size_t len)
{
    if (len == 1 && data[0] == JRT_AUTOBAUD_BYTE && f->handshake_reply >= 0) {
        uint8_t reply = (uint8_t)f->handshake_reply;
        fake_hal_push_rx(f, &reply, 1);
    }
}

void fake_hal_init(fake_hal_t *f, jrt_hal_t *hal)
{
    memset(f, 0, sizeof(*f));
    f->nrst = true; /* de-asserted */
    f->on_tx = fake_hal_default_on_tx;
    f->handshake_reply = JRT_ADDR_DEFAULT;

    hal->uart_write = fake_uart_write;
    hal->uart_read = fake_uart_read;
    hal->uart_flush_input = fake_uart_flush_input;
    hal->set_pwren = fake_set_pwren;
    hal->set_nrst = fake_set_nrst;
    hal->delay_ms = fake_delay_ms;
    hal->millis = fake_millis;
    hal->ctx = f;
}

void fake_hal_push_rx(fake_hal_t *f, const uint8_t *data, size_t len)
{
    if (f->rx_len + len <= sizeof(f->rx)) {
        memcpy(f->rx + f->rx_len, data, len);
        f->rx_len += len;
    }
}

void fake_hal_push_reply(fake_hal_t *f, uint8_t head, uint8_t rw_addr,
                         uint16_t reg, const uint16_t *words, uint16_t count)
{
    uint8_t frame[JRT_MAX_FRAME_LEN];
    size_t n = 0;
    frame[n++] = head;
    frame[n++] = rw_addr;
    frame[n++] = (uint8_t)(reg >> 8);
    frame[n++] = (uint8_t)(reg & 0xFFu);
    frame[n++] = (uint8_t)(count >> 8);
    frame[n++] = (uint8_t)(count & 0xFFu);
    for (uint16_t i = 0; i < count; i++) {
        frame[n++] = (uint8_t)(words[i] >> 8);
        frame[n++] = (uint8_t)(words[i] & 0xFFu);
    }
    frame[n] = jrt_checksum(frame, n);
    n++;
    fake_hal_push_rx(f, frame, n);
}
