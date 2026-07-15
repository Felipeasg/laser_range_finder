/*
 * fake_hal.h — scripted fake implementation of jrt_hal_t for host tests.
 *
 * Provides a virtual millisecond clock (advanced by delay_ms and by
 * blocking reads on an empty queue), an RX byte queue, a TX capture
 * buffer, pin state tracking, and an on_tx hook so tests can emulate the
 * module answering commands.
 */
#ifndef FAKE_HAL_H
#define FAKE_HAL_H

#include "jrt_hal.h"

#define FAKE_BUF_SIZE 4096

typedef struct fake_hal {
    /* RX queue: bytes the "module" has sent to the ESP32 */
    uint8_t rx[FAKE_BUF_SIZE];
    size_t  rx_len;
    size_t  rx_pos;

    /* TX capture: everything the driver wrote to the UART */
    uint8_t tx[FAKE_BUF_SIZE];
    size_t  tx_len;

    /* virtual clock */
    uint32_t now_ms;

    /* pin state */
    bool pwren;
    bool nrst;
    int  pwren_rises;
    int  pwren_falls;
    int  nrst_pulses;   /* completed low->high pulses */
    int  flush_count;

    /*
     * Called after every uart_write with the written bytes. Set by tests
     * to emulate module behavior. fake_hal_default_on_tx answers the
     * 0x55 auto-baud probe with `handshake_reply`.
     */
    void (*on_tx)(struct fake_hal *f, const uint8_t *data, size_t len);

    /* -1 = module silent on 0x55; otherwise byte replied to the probe */
    int handshake_reply;
} fake_hal_t;

/* Reset `f` and fill `hal` (with pwren/nrst wired). */
void fake_hal_init(fake_hal_t *f, jrt_hal_t *hal);

/* Queue bytes as if the module transmitted them. */
void fake_hal_push_rx(fake_hal_t *f, const uint8_t *data, size_t len);

/* Build a slave reply frame and queue it. */
void fake_hal_push_reply(fake_hal_t *f, uint8_t head, uint8_t rw_addr,
                         uint16_t reg, const uint16_t *words, uint16_t count);

/* Default on_tx: answers the auto-baud probe. */
void fake_hal_default_on_tx(fake_hal_t *f, const uint8_t *data, size_t len);

#endif /* FAKE_HAL_H */
