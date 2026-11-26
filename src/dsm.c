#include "dsm.h"

#if OMNI_DSM

#include "util.h"

const omni_uart_config_t omni_dsm_uart = {OMNI_DSM_BAUD, OMNI_PARITY_NONE, 1, 0, OMNI_RX};
const omni_uart_config_t omni_dsm_spektrum_uart = {OMNI_DSM_SPEKTRUM_BAUD, OMNI_PARITY_NONE, 1, 0, OMNI_RX};

void omni_dsm_split(const uint8_t frame[OMNI_DSM_SIZE], omni_dsm_frame_t* out)
{
    out->fades = frame[0];
    out->system = frame[1];
    for (unsigned i = 0; i < 7U; i++) out->word[i] = omni_be16(&frame[2U + 2U * i]);
}

int omni_dsm_channels(const omni_dsm_frame_t* f, uint8_t resolution, omni_channels_t* out)
{
    if (!f || !out || (resolution != OMNI_DSM_10BIT && resolution != OMNI_DSM_11BIT)) return OMNI_E_ARGUMENT;
    omni_zero(out, sizeof(*out));
    const unsigned shift = resolution;
    for (unsigned i = 0; i < 7U; i++) {
        const uint16_t w = f->word[i];
        if (w == 0xFFFFU) continue;
        const unsigned id = (w >> shift) & 0x0FU;
        out->value[id] = (uint16_t)(w & ((1U << shift) - 1U));
        out->present |= 1U << id;
        if (id + 1U > out->count) out->count = (uint8_t)(id + 1U);
    }
    out->encoding = resolution == OMNI_DSM_10BIT ? OMNI_ENC_DSM10 : OMNI_ENC_DSM11;
    out->failsafe = OMNI_UNAVAILABLE;      /* fades count losses; there is no failsafe flag */
    out->frame_lost = OMNI_UNAVAILABLE;
    return OMNI_OK;
}

int omni_dsm_encode(uint8_t fades, uint8_t system, uint8_t resolution, const uint8_t* ids, const uint16_t* values,
                    unsigned n, uint8_t out[OMNI_DSM_SIZE])
{
    if (!out || (n && (!ids || !values)) || n > 7U) return OMNI_E_ARGUMENT;
    if (resolution != OMNI_DSM_10BIT && resolution != OMNI_DSM_11BIT) return OMNI_E_ARGUMENT;
    out[0] = fades;
    out[1] = system;
    for (unsigned i = 0; i < 7U; i++) {
        uint16_t w = 0xFFFFU;
        if (i < n) {
            if (ids[i] > 15U || values[i] >> resolution) return OMNI_E_RANGE;
            w = (uint16_t)(ids[i] << resolution | values[i]);
        }
        omni_put_be16(&out[2U + 2U * i], w);
    }
    return OMNI_OK;
}

/* Channel sets a transmitter produces: the first n channels. */
static bool contiguous(uint32_t ids) { return ids != 0U && ((ids + 1U) & ids) == 0U; }

uint8_t omni_dsm_resolve(omni_dsm_resolver_t* r, const omni_dsm_frame_t* f)
{
    if (r->resolution) return r->resolution;
    for (unsigned i = 0; i < 7U; i++) {
        const uint16_t w = f->word[i];
        if (w == 0xFFFFU) continue;
        if (w & 0xC000U) r->not10 = 1;
        r->ids10 |= 1U << ((w >> 10) & 0x0FU);
        r->ids11 |= 1U << ((w >> 11) & 0x0FU);
    }
    if (r->frames < 255U) r->frames++;
    if (r->frames < 5U) return OMNI_DSM_UNKNOWN;
    /* As ArduPilot's dsm_guess_format: the reading whose channel IDs form 0..n-1 wins, unless both
     * or neither do.  A word with bits 15-14 set cannot be the 10-bit format. */
    const bool ok10 = !r->not10 && contiguous(r->ids10), ok11 = contiguous(r->ids11);
    if (ok10 != ok11) r->resolution = ok10 ? OMNI_DSM_10BIT : OMNI_DSM_11BIT;
    else if (r->frames >= 50U) {
        /* Still undecided after a second of frames: start over in case the first ones were from
         * a transmitter being switched on. */
        omni_zero(r, sizeof(*r));
    }
    return r->resolution;
}

void omni_dsm_reset(omni_dsm_parser_t* p) { omni_zero(p, sizeof(*p)); }

bool omni_dsm_parse(omni_dsm_parser_t* p, uint8_t byte, uint8_t flags, omni_dsm_frame_t* out)
{
    if (flags & (OMNI_RX_OVERRUN | OMNI_RX_RESTART)) {
        if (flags & OMNI_RX_OVERRUN) OMNI_COUNT(p->diag.overruns);
        if (p->n) OMNI_COUNT(p->diag.discontinuities);
        p->n = 0;
        p->synced = 0;
    }
    if (flags & OMNI_RX_IDLE) {
        if (p->n) OMNI_COUNT(p->diag.framing_errors);   /* a short frame */
        p->n = 0;
        p->damaged = 0;
        p->synced = 1;
    }
    if (!p->synced) {
        OMNI_COUNT(p->diag.resyncs);
        return false;
    }
    if (flags & OMNI_RX_ERRORS) p->damaged = 1;
    p->buf[p->n++] = byte;
    if (p->n < OMNI_DSM_SIZE) return false;
    p->n = 0;
    /* The next frame must again follow a gap: bytes run on only if the alignment is wrong. */
    p->synced = 0;
    if (p->damaged) {
        p->damaged = 0;
        OMNI_COUNT(p->diag.framing_errors);
        return false;
    }
    OMNI_COUNT(p->diag.frames);
    omni_dsm_split(p->buf, out);
    return true;
}

#endif
