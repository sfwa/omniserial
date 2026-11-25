#include "esc_telem.h"

#if OMNI_ESC_TELEM

#include "crc.h"
#include "util.h"

const omni_uart_config_t omni_esc_telem_uart = {OMNI_ESC_TELEM_BAUD, OMNI_PARITY_NONE, 1, 0, OMNI_RX};

int omni_esc_telem_decode(const uint8_t p[OMNI_ESC_TELEM_SIZE], omni_esc_telem_t* out)
{
    if (!p || !out) return OMNI_E_ARGUMENT;
    if (omni_crc8_07(0, p, 9) != p[9]) return OMNI_E_RANGE;
    out->temperature = p[0];
    out->voltage = omni_be16(&p[1]);
    out->current = omni_be16(&p[3]);
    out->consumption = omni_be16(&p[5]);
    out->erpm = omni_be16(&p[7]);
    out->source = OMNI_ESC_UNKNOWN;
    return OMNI_OK;
}

int omni_esc_telem_encode(const omni_esc_telem_t* t, uint8_t out[OMNI_ESC_TELEM_SIZE])
{
    if (!t || !out) return OMNI_E_ARGUMENT;
    out[0] = t->temperature;
    omni_put_be16(&out[1], t->voltage);
    omni_put_be16(&out[3], t->current);
    omni_put_be16(&out[5], t->consumption);
    omni_put_be16(&out[7], t->erpm);
    out[9] = omni_crc8_07(0, out, 9);
    return OMNI_OK;
}

void omni_esc_reset(omni_esc_parser_t* p)
{
    omni_zero(p, sizeof(*p));
    p->pending = OMNI_ESC_UNKNOWN;
    p->window_ms = 10;
}

void omni_esc_requested(omni_esc_parser_t* p, uint8_t esc, uint32_t now_ms)
{
    p->pending = esc;
    p->asked_ms = now_ms;
}

bool omni_esc_parse(omni_esc_parser_t* p, uint8_t byte, uint8_t flags, uint32_t now_ms, omni_esc_telem_t* out)
{
    if (flags & (OMNI_RX_OVERRUN | OMNI_RX_RESTART)) {
        if (flags & OMNI_RX_OVERRUN) OMNI_COUNT(p->diag.overruns);
        if (p->n) OMNI_COUNT(p->diag.discontinuities);
        p->n = 0;
        p->locked = 0;
    }
    if (flags & OMNI_RX_IDLE) {
        if (p->n) OMNI_COUNT(p->diag.framing_errors);
        p->n = 0;
        p->damaged = 0;
        p->idle_seen = 1;
    }
    if (flags & OMNI_RX_ERRORS) p->damaged = 1;
    if (p->n == OMNI_ESC_TELEM_SIZE) {
        /* Without gaps, hunt by sliding one byte at a time until the CRC matches. */
        omni_shift(p->buf, 1, OMNI_ESC_TELEM_SIZE - 1U);
        p->n--;
        OMNI_COUNT(p->diag.resyncs);
    }
    p->buf[p->n++] = byte;
    if (p->n < OMNI_ESC_TELEM_SIZE) return false;
    const bool damaged = p->damaged;
    p->damaged = 0;
    if (!damaged && omni_esc_telem_decode(p->buf, out) == OMNI_OK) {
        OMNI_COUNT(p->diag.frames);
        p->n = 0;
        p->locked = 1;
        if (p->pending != OMNI_ESC_UNKNOWN && (uint32_t)(now_ms - p->asked_ms) <= p->window_ms) out->source = p->pending;
        p->pending = OMNI_ESC_UNKNOWN;
        return true;
    }
    if (damaged) OMNI_COUNT(p->diag.framing_errors);
    else OMNI_COUNT(p->diag.checksum_errors);
    if (p->idle_seen || p->locked) {
        /* Framed by gaps, or aligned by the previous packet: this one is bad, start again. */
        p->n = 0;
        p->locked = 0;
    }
    return false;
}

#endif
