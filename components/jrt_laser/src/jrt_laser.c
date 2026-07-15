/*
 * jrt_laser.c — blocking, stateful driver for the JRT B87A laser
 * rangefinder. Platform independent: all I/O goes through jrt_hal_t.
 */
#include "jrt_laser.h"

#include <string.h>

#define RX_CHUNK          32u   /* bytes pulled from the HAL per read */
#define RX_SLICE_MS       50u   /* max blocking time per HAL read */
#define NRST_PULSE_MS     20u   /* nRST low time on reset */

/* ---- small helpers -------------------------------------------------- */

static uint32_t now_ms(jrt_laser_t *dev)
{
    return dev->hal.millis(dev->hal.ctx);
}

/* wrap-around safe "now >= deadline" */
static bool time_reached(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

static jrt_err_t send_bytes(jrt_laser_t *dev, const uint8_t *data, size_t len)
{
    int n = dev->hal.uart_write(dev->hal.ctx, data, len);
    return (n == (int)len) ? JRT_OK : JRT_ERR_IO;
}

static void set_pwren(jrt_laser_t *dev, bool level)
{
    if (dev->hal.set_pwren) {
        dev->hal.set_pwren(dev->hal.ctx, level);
    }
}

/* ---- configuration --------------------------------------------------- */

void jrt_laser_config_default(jrt_laser_config_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->address = JRT_ADDR_DEFAULT;
    cfg->boot_delay_ms = 120;          /* manual: ~100 ms self boot */
    cfg->power_cycle_low_ms = 50;
    cfg->handshake_timeout_ms = 500;
    cfg->cmd_timeout_ms = 500;
    cfg->measure_timeout_ms = 5000;    /* manual: measure takes 0.1..4 s */
    cfg->max_failures_before_recovery = 3;
    cfg->max_reset_attempts = 2;
    cfg->ignore_handshake_reply_addr = false;
}

jrt_err_t jrt_laser_init(jrt_laser_t *dev, const jrt_hal_t *hal,
                         const jrt_laser_config_t *cfg)
{
    if (dev == NULL || hal == NULL || hal->uart_write == NULL ||
        hal->uart_read == NULL || hal->uart_flush_input == NULL ||
        hal->delay_ms == NULL || hal->millis == NULL) {
        return JRT_ERR_INVALID_ARG;
    }
    memset(dev, 0, sizeof(*dev));
    dev->hal = *hal;
    if (cfg != NULL) {
        dev->cfg = *cfg;
    } else {
        jrt_laser_config_default(&dev->cfg);
    }
    dev->addr = dev->cfg.address & 0x7Fu;
    jrt_parser_reset(&dev->parser);
    dev->initialized = true;
    return JRT_OK;
}

/* ---- power / handshake / reset --------------------------------------- */

/*
 * Auto baud rate handshake (manual 6.2): master sends 0x55, the module
 * answers with one byte carrying its own address.
 */
static jrt_err_t handshake(jrt_laser_t *dev)
{
    dev->hal.uart_flush_input(dev->hal.ctx);

    const uint8_t probe = JRT_AUTOBAUD_BYTE;
    jrt_err_t err = send_bytes(dev, &probe, 1);
    if (err != JRT_OK) {
        return err;
    }

    uint8_t reply = 0;
    int n = dev->hal.uart_read(dev->hal.ctx, &reply, 1,
                               dev->cfg.handshake_timeout_ms);
    if (n < 0) {
        return JRT_ERR_IO;
    }
    if (n == 0) {
        return JRT_ERR_TIMEOUT;
    }
    /* In single-module setups adopt the address the module reported. */
    if (!dev->cfg.ignore_handshake_reply_addr && reply <= JRT_ADDR_BROADCAST) {
        dev->addr = reply;
    }
    return JRT_OK;
}

jrt_err_t jrt_laser_power_on(jrt_laser_t *dev)
{
    if (dev == NULL || !dev->initialized) {
        return JRT_ERR_NOT_READY;
    }
    if (dev->powered) {
        return JRT_OK;
    }

    if (dev->hal.set_nrst) {
        dev->hal.set_nrst(dev->hal.ctx, true); /* de-assert reset */
    }
    set_pwren(dev, true);
    dev->hal.delay_ms(dev->hal.ctx, dev->cfg.boot_delay_ms);

    jrt_err_t err = handshake(dev);
    if (err != JRT_OK) {
        set_pwren(dev, false); /* leave a clean, powered-down state */
        return err;
    }

    dev->powered = true;
    dev->continuous = false;
    dev->consecutive_failures = 0;
    return JRT_OK;
}

jrt_err_t jrt_laser_power_off(jrt_laser_t *dev)
{
    if (dev == NULL || !dev->initialized) {
        return JRT_ERR_NOT_READY;
    }
    set_pwren(dev, false);
    dev->powered = false;
    dev->continuous = false;
    return JRT_OK;
}

jrt_err_t jrt_laser_reset(jrt_laser_t *dev)
{
    if (dev == NULL || !dev->initialized) {
        return JRT_ERR_NOT_READY;
    }

    if (dev->hal.set_nrst) {
        dev->hal.set_nrst(dev->hal.ctx, false);
        dev->hal.delay_ms(dev->hal.ctx, NRST_PULSE_MS);
        dev->hal.set_nrst(dev->hal.ctx, true);
    } else if (dev->hal.set_pwren) {
        set_pwren(dev, false);
        dev->hal.delay_ms(dev->hal.ctx, dev->cfg.power_cycle_low_ms);
        set_pwren(dev, true);
    }
    /* Without either pin the best we can do is re-run the handshake. */

    dev->hal.delay_ms(dev->hal.ctx, dev->cfg.boot_delay_ms);
    dev->continuous = false;

    jrt_err_t err = handshake(dev);
    if (err == JRT_OK) {
        dev->powered = true;
        dev->consecutive_failures = 0;
    }
    return err;
}

bool jrt_laser_is_powered(const jrt_laser_t *dev)
{
    return dev != NULL && dev->initialized && dev->powered;
}

/* ---- failure accounting / auto recovery ------------------------------ */

/*
 * Called on every communication failure (timeout / persistent framing
 * problem). Implements the recovery policy described in jrt_laser.h.
 * Returns the error the API should propagate.
 */
static jrt_err_t note_comm_failure(jrt_laser_t *dev, jrt_err_t err)
{
    if (dev->consecutive_failures < 0xFFu) {
        dev->consecutive_failures++;
    }

    if (dev->cfg.max_failures_before_recovery == 0 ||
        dev->consecutive_failures < dev->cfg.max_failures_before_recovery) {
        return err;
    }

    for (uint8_t i = 0; i < dev->cfg.max_reset_attempts; i++) {
        if (jrt_laser_reset(dev) == JRT_OK) {
            /* Link recovered; caller may simply retry its operation. */
            return err;
        }
    }

    /* Persistent communication loss: power the module down. */
    jrt_laser_power_off(dev);
    return JRT_ERR_COMM_LOST;
}

static void note_comm_success(jrt_laser_t *dev)
{
    dev->consecutive_failures = 0;
}

/* ---- frame reception -------------------------------------------------- */

/*
 * Block until a frame addressed to register `want_reg` or an error frame
 * (head 0xEE) arrives, or `timeout_ms` elapses. Frames for other registers
 * (e.g. write echoes) are skipped; corrupt bytes cause a parser resync.
 */
static jrt_err_t wait_frame(jrt_laser_t *dev, uint16_t want_reg,
                            uint32_t timeout_ms, jrt_frame_t *out)
{
    uint32_t deadline = now_ms(dev) + timeout_ms;
    jrt_parser_reset(&dev->parser);

    for (;;) {
        uint32_t now = now_ms(dev);
        if (time_reached(now, deadline)) {
            return JRT_ERR_TIMEOUT;
        }
        uint32_t remaining = deadline - now;
        uint32_t slice = (remaining < RX_SLICE_MS) ? remaining : RX_SLICE_MS;

        uint8_t buf[RX_CHUNK];
        int n = dev->hal.uart_read(dev->hal.ctx, buf, sizeof(buf), slice);
        if (n < 0) {
            return JRT_ERR_IO;
        }
        for (int i = 0; i < n; i++) {
            jrt_parse_result_t r = jrt_parser_feed(&dev->parser, buf[i]);
            if (r != JRT_PARSE_FRAME) {
                continue; /* incomplete, or corrupt (parser resyncs) */
            }
            const jrt_frame_t *f = &dev->parser.frame;
            if (jrt_frame_is_error(f)) {
                dev->last_device_error = jrt_frame_word(f, 0);
                return JRT_ERR_DEVICE;
            }
            if (f->reg == want_reg) {
                if (out != NULL) {
                    *out = *f;
                }
                return JRT_OK;
            }
            /* different register (e.g. command echo) — keep waiting */
        }
    }
}

/* ---- transactions ------------------------------------------------------ */

static jrt_err_t guard_ready(jrt_laser_t *dev)
{
    if (dev == NULL || !dev->initialized) {
        return JRT_ERR_INVALID_ARG;
    }
    if (!dev->powered) {
        return JRT_ERR_NOT_READY;
    }
    return JRT_OK;
}

/* Read a register; expects at least one payload word in the reply. */
static jrt_err_t read_reg_u16(jrt_laser_t *dev, uint16_t reg, uint16_t *value)
{
    jrt_err_t err = guard_ready(dev);
    if (err != JRT_OK) {
        return err;
    }
    if (dev->continuous) {
        return JRT_ERR_BUSY;
    }

    uint8_t cmd[JRT_READ_FRAME_LEN];
    size_t len = jrt_build_read(dev->addr, reg, cmd);

    dev->hal.uart_flush_input(dev->hal.ctx);
    err = send_bytes(dev, cmd, len);
    if (err != JRT_OK) {
        return err;
    }

    jrt_frame_t frame;
    err = wait_frame(dev, reg, dev->cfg.cmd_timeout_ms, &frame);
    if (err == JRT_ERR_TIMEOUT) {
        return note_comm_failure(dev, err);
    }
    if (err != JRT_OK) {
        if (err == JRT_ERR_DEVICE) {
            note_comm_success(dev); /* the link itself works */
        }
        return err;
    }
    if (frame.payload_len < 2u) {
        return note_comm_failure(dev, JRT_ERR_FRAME);
    }

    note_comm_success(dev);
    if (value != NULL) {
        *value = jrt_frame_word(&frame, 0);
    }
    return JRT_OK;
}

/*
 * Write one word to a register and wait for the module to echo the write
 * back (replies mirror the command frame).
 */
static jrt_err_t write_reg_u16(jrt_laser_t *dev, uint16_t reg, uint16_t value)
{
    jrt_err_t err = guard_ready(dev);
    if (err != JRT_OK) {
        return err;
    }
    if (dev->continuous) {
        return JRT_ERR_BUSY;
    }

    uint8_t cmd[JRT_MAX_FRAME_LEN];
    size_t len = jrt_build_write(dev->addr, reg, &value, 1, cmd);

    dev->hal.uart_flush_input(dev->hal.ctx);
    err = send_bytes(dev, cmd, len);
    if (err != JRT_OK) {
        return err;
    }

    err = wait_frame(dev, reg, dev->cfg.cmd_timeout_ms, NULL);
    if (err == JRT_ERR_TIMEOUT) {
        return note_comm_failure(dev, err);
    }
    if (err == JRT_ERR_DEVICE) {
        note_comm_success(dev);
        return err;
    }
    if (err == JRT_OK) {
        note_comm_success(dev);
    }
    return err;
}

/* Decode a measure-result frame: distance u32 (mm) + signal quality u16. */
static jrt_err_t decode_measurement(jrt_laser_t *dev, const jrt_frame_t *f,
                                    jrt_measurement_t *out)
{
    if (f->payload_len < 6u) {
        return note_comm_failure(dev, JRT_ERR_FRAME);
    }
    note_comm_success(dev);
    if (out != NULL) {
        out->distance_mm = jrt_frame_u32(f, 0);
        out->signal_quality = jrt_frame_word(f, 2);
    }
    return JRT_OK;
}

/* ---- measurement API ---------------------------------------------------- */

jrt_err_t jrt_laser_measure(jrt_laser_t *dev, jrt_measure_mode_t mode,
                            jrt_measurement_t *out)
{
    jrt_err_t err = guard_ready(dev);
    if (err != JRT_OK) {
        return err;
    }
    if (dev->continuous) {
        return JRT_ERR_BUSY;
    }
    if (mode != JRT_MEASURE_ONESHOT_AUTO && mode != JRT_MEASURE_ONESHOT_SLOW &&
        mode != JRT_MEASURE_ONESHOT_FAST) {
        return JRT_ERR_INVALID_ARG;
    }

    uint16_t value = (uint16_t)mode;
    uint8_t cmd[JRT_MAX_FRAME_LEN];
    size_t len = jrt_build_write(dev->addr, JRT_REG_MEA_START, &value, 1, cmd);

    dev->hal.uart_flush_input(dev->hal.ctx);
    err = send_bytes(dev, cmd, len);
    if (err != JRT_OK) {
        return err;
    }

    jrt_frame_t frame;
    err = wait_frame(dev, JRT_REG_MEA_RESULT, dev->cfg.measure_timeout_ms,
                     &frame);
    if (err == JRT_ERR_TIMEOUT) {
        return note_comm_failure(dev, err);
    }
    if (err == JRT_ERR_DEVICE) {
        note_comm_success(dev);
        return err;
    }
    if (err != JRT_OK) {
        return err;
    }
    return decode_measurement(dev, &frame, out);
}

jrt_err_t jrt_laser_start_continuous(jrt_laser_t *dev, jrt_measure_mode_t mode)
{
    jrt_err_t err = guard_ready(dev);
    if (err != JRT_OK) {
        return err;
    }
    if (dev->continuous) {
        return JRT_ERR_BUSY;
    }
    if (mode != JRT_MEASURE_CONT_AUTO && mode != JRT_MEASURE_CONT_SLOW &&
        mode != JRT_MEASURE_CONT_FAST) {
        return JRT_ERR_INVALID_ARG;
    }

    uint16_t value = (uint16_t)mode;
    uint8_t cmd[JRT_MAX_FRAME_LEN];
    size_t len = jrt_build_write(dev->addr, JRT_REG_MEA_START, &value, 1, cmd);

    dev->hal.uart_flush_input(dev->hal.ctx);
    err = send_bytes(dev, cmd, len);
    if (err != JRT_OK) {
        return err;
    }
    dev->continuous = true;
    return JRT_OK;
}

jrt_err_t jrt_laser_read_continuous(jrt_laser_t *dev, jrt_measurement_t *out)
{
    jrt_err_t err = guard_ready(dev);
    if (err != JRT_OK) {
        return err;
    }
    if (!dev->continuous) {
        return JRT_ERR_NOT_READY;
    }

    jrt_frame_t frame;
    err = wait_frame(dev, JRT_REG_MEA_RESULT, dev->cfg.measure_timeout_ms,
                     &frame);
    if (err == JRT_ERR_TIMEOUT) {
        err = note_comm_failure(dev, err);
        if (err == JRT_ERR_COMM_LOST) {
            dev->continuous = false;
        }
        return err;
    }
    if (err == JRT_ERR_DEVICE) {
        note_comm_success(dev);
        return err;
    }
    if (err != JRT_OK) {
        return err;
    }
    return decode_measurement(dev, &frame, out);
}

jrt_err_t jrt_laser_stop_continuous(jrt_laser_t *dev)
{
    jrt_err_t err = guard_ready(dev);
    if (err != JRT_OK) {
        return err;
    }
    if (!dev->continuous) {
        return JRT_OK;
    }

    const uint8_t exit_byte = JRT_EXIT_CONTINUOUS_BYTE;
    err = send_bytes(dev, &exit_byte, 1);
    dev->continuous = false;

    /* Let an in-flight result frame land, then discard it. */
    dev->hal.delay_ms(dev->hal.ctx, 50);
    dev->hal.uart_flush_input(dev->hal.ctx);
    return err;
}

/* ---- parameters / status ------------------------------------------------ */

jrt_err_t jrt_laser_set_laser(jrt_laser_t *dev, bool on)
{
    return write_reg_u16(dev, JRT_REG_CTRL_LD,
                         on ? JRT_LASER_ON : JRT_LASER_OFF);
}

jrt_err_t jrt_laser_set_address(jrt_laser_t *dev, uint8_t new_addr)
{
    if (new_addr >= JRT_ADDR_BROADCAST) { /* 0x7F reserved for broadcast */
        return JRT_ERR_INVALID_ARG;
    }
    jrt_err_t err = write_reg_u16(dev, JRT_REG_ADDRESS, new_addr);
    if (err == JRT_OK) {
        dev->addr = new_addr;
    }
    return err;
}

jrt_err_t jrt_laser_set_offset(jrt_laser_t *dev, int16_t offset_mm)
{
    return write_reg_u16(dev, JRT_REG_OFFSET, (uint16_t)offset_mm);
}

jrt_err_t jrt_laser_read_status(jrt_laser_t *dev, uint16_t *status)
{
    return read_reg_u16(dev, JRT_REG_ERR_CODE, status);
}

jrt_err_t jrt_laser_read_hw_version(jrt_laser_t *dev, uint16_t *version)
{
    return read_reg_u16(dev, JRT_REG_HW_VERSION, version);
}

jrt_err_t jrt_laser_read_sw_version(jrt_laser_t *dev, uint16_t *version)
{
    return read_reg_u16(dev, JRT_REG_SW_VERSION, version);
}

jrt_err_t jrt_laser_read_serial(jrt_laser_t *dev, uint16_t *serial)
{
    return read_reg_u16(dev, JRT_REG_SERIAL_NO, serial);
}

jrt_err_t jrt_laser_read_voltage_mv(jrt_laser_t *dev, uint16_t *voltage_mv)
{
    uint16_t bcd = 0;
    jrt_err_t err = read_reg_u16(dev, JRT_REG_BAT_VLTG, &bcd);
    if (err == JRT_OK && voltage_mv != NULL) {
        *voltage_mv = jrt_bcd_to_u16(bcd);
    }
    return err;
}

/* ---- diagnostics --------------------------------------------------------- */

uint16_t jrt_laser_last_device_error(const jrt_laser_t *dev)
{
    return dev->last_device_error;
}

uint8_t jrt_laser_consecutive_failures(const jrt_laser_t *dev)
{
    return dev->consecutive_failures;
}

const char *jrt_strerror(jrt_err_t err)
{
    switch (err) {
    case JRT_OK:              return "ok";
    case JRT_ERR_INVALID_ARG: return "invalid argument";
    case JRT_ERR_NOT_READY:   return "not ready (not powered/initialized)";
    case JRT_ERR_TIMEOUT:     return "timeout";
    case JRT_ERR_FRAME:       return "malformed frame";
    case JRT_ERR_DEVICE:      return "device error frame";
    case JRT_ERR_COMM_LOST:   return "communication lost (powered down)";
    case JRT_ERR_IO:          return "I/O error";
    case JRT_ERR_BUSY:        return "busy (continuous mode active)";
    default:                  return "unknown error";
    }
}

const char *jrt_device_error_str(uint16_t status)
{
    switch (status) {
    case JRT_STATUS_OK:                return "no error";
    case JRT_STATUS_VCC_TOO_LOW:       return "input voltage too low";
    case JRT_STATUS_INTERNAL_ERROR:    return "internal error";
    case JRT_STATUS_TEMP_TOO_LOW:      return "module temperature too low";
    case JRT_STATUS_TEMP_TOO_HIGH:     return "module temperature too high";
    case JRT_STATUS_OUT_OF_RANGE:      return "target out of measure range";
    case JRT_STATUS_INVALID_RESULT:    return "invalid measure result";
    case JRT_STATUS_BACKGROUND_LIGHT:  return "background light too strong";
    case JRT_STATUS_SIGNAL_TOO_WEAK:   return "laser signal too weak";
    case JRT_STATUS_SIGNAL_TOO_STRONG: return "laser signal too strong";
    case JRT_STATUS_INVALID_FRAME:     return "invalid command frame";
    default:                           return "unknown device status";
    }
}
