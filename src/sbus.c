#include "sbus.h"

#if OMNI_SBUS

#include "util.h"

const omni_uart_config_t omni_sbus_uart = {OMNI_SBUS_BAUD, OMNI_PARITY_EVEN, 2, 1, OMNI_RX};
const omni_uart_config_t omni_sbus_fast_uart = {OMNI_SBUS_FAST_BAUD, OMNI_PARITY_EVEN, 2, 1, OMNI_RX};

static bool footer_ok(uint8_t f) { return f == 0x00U || ((f & 0x0FU) == 0x04U && f <= 0x34U); }

int omni_sbus_decode(const uint8_t* frame, omni_sbus_frame_t* out)
{
    if (!frame || !out) return OMNI_E_ARGUMENT;
    if (frame[0] != 0x0FU || !footer_ok(frame[24])) return OMNI_E_RANGE;
    omni_zero(out, sizeof(*out));
    for (unsigned i = 0; i < 16U; i++) out->ch.value[i] = omni_get11(&frame[1], i);
    const uint8_t flags = frame[23];
    out->ch.value[16] = flags & OMNI_SBUS_CH17 ? 1U : 0U;
    out->ch.value[17] = flags & OMNI_SBUS_CH18 ? 1U : 0U;
    out->ch.present = 0x3FFFFU;
    out->ch.digital = 0x30000U;
    out->ch.count = 18;
    out->ch.encoding = OMNI_ENC_SBUS;
    out->ch.failsafe = flags & OMNI_SBUS_FAILSAFE ? OMNI_YES : OMNI_NO;
    out->ch.frame_lost = flags & OMNI_SBUS_FRAME_LOST ? OMNI_YES : OMNI_NO;
    out->footer = frame[24];
    out->sbus2 = frame[24] != 0x00U;
    return OMNI_OK;
}

int omni_sbus_encode(const uint16_t channels[16], uint8_t flags, uint8_t footer, uint8_t out[OMNI_SBUS_SIZE])
{
    if (!channels || !out) return OMNI_E_ARGUMENT;
    if (!footer_ok(footer) || (flags & 0xF0U)) return OMNI_E_RANGE;
    for (unsigned i = 0; i < 16U; i++) {
        if (channels[i] > 0x7FFU) return OMNI_E_RANGE;
    }
    omni_zero(out, OMNI_SBUS_SIZE);
    out[0] = 0x0FU;
    for (unsigned i = 0; i < 16U; i++) omni_put11(&out[1], i, channels[i]);
    out[23] = flags;
    out[24] = footer;
    return OMNI_OK;
}

void omni_sbus_reset(omni_sbus_parser_t* p) { omni_zero(p, sizeof(*p)); }

/* Drop the first byte and continue from the next 0x0F already buffered. */
static void resync(omni_sbus_parser_t* p)
{
    uint8_t i = 1;
    while (i < p->n && p->buf[i] != 0x0FU) i++;
    OMNI_COUNT(p->diag.resyncs);
    omni_shift(p->buf, i, (size_t)(p->n - i));
    p->n = (uint8_t)(p->n - i);
}

bool omni_sbus_parse(omni_sbus_parser_t* p, uint8_t byte, uint8_t flags, omni_sbus_frame_t* out)
{
    if (flags & (OMNI_RX_IDLE | OMNI_RX_OVERRUN | OMNI_RX_RESTART)) {
        /* SBUS frames are sent whole: a gap, lost bytes or a new configuration ends one. */
        if (p->n && (flags & OMNI_RX_IDLE)) OMNI_COUNT(p->diag.framing_errors);
        else if (p->n) OMNI_COUNT(p->diag.discontinuities);
        if (flags & OMNI_RX_OVERRUN) OMNI_COUNT(p->diag.overruns);
        p->n = 0;
        p->damaged = 0;
    }
    if (p->n == 0U && byte != 0x0FU) {
        OMNI_COUNT(p->diag.resyncs);
        return false;
    }
    if (flags & OMNI_RX_ERRORS) p->damaged = 1;
    p->buf[p->n++] = byte;
    if (p->n < OMNI_SBUS_SIZE) return false;
    if (p->damaged) {
        OMNI_COUNT(p->diag.framing_errors);
        p->n = 0;
        p->damaged = 0;
        return false;
    }
    if (omni_sbus_decode(p->buf, out) == OMNI_OK) {
        OMNI_COUNT(p->diag.frames);
        p->n = 0;
        return true;
    }
    OMNI_COUNT(p->diag.framing_errors);
    resync(p);
    return false;
}

#endif
