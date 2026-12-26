#include "dshot.h"

#if OMNI_DSHOT

#include "util.h"

/* ---- Command frames ------------------------------------------------------------------------ */

static uint16_t checksum(uint16_t v12) { return (uint16_t)((v12 ^ (v12 >> 4) ^ (v12 >> 8)) & 0x0FU); }

uint16_t omni_dshot_frame(uint16_t value, bool telemetry, bool bidir)
{
    const uint16_t v12 = (uint16_t)((value & 0x7FFU) << 1 | (telemetry ? 1U : 0U));
    uint16_t c = checksum(v12);
    if (bidir) c = (uint16_t)(~(unsigned)c & 0x0FU);
    return (uint16_t)(v12 << 4 | c);
}

int omni_dshot_unpack(uint16_t frame, bool bidir, omni_dshot_cmd_t* out)
{
    if (!out) return OMNI_E_ARGUMENT;
    const uint16_t v12 = frame >> 4;
    uint16_t c = checksum(v12);
    if (bidir) c = (uint16_t)(~(unsigned)c & 0x0FU);
    out->value = v12 >> 1;
    out->telemetry = v12 & 1U;
    out->kind = out->value == 0U ? OMNI_DSHOT_STOP : out->value < OMNI_DSHOT_MIN_THROTTLE ? OMNI_DSHOT_COMMAND
                                                                                          : OMNI_DSHOT_THROTTLE;
    return c == (frame & 0x0FU) ? OMNI_OK : OMNI_E_RANGE;
}

int omni_dshot_timing(uint16_t rate, uint32_t timer_hz, uint16_t zero, uint16_t one, omni_dshot_timing_t* out)
{
    if (!out || (rate != OMNI_DSHOT150 && rate != OMNI_DSHOT300 && rate != OMNI_DSHOT600)) return OMNI_E_ARGUMENT;
    if (zero < 100U || zero >= one || one > 900U) return OMNI_E_ARGUMENT;
    const uint32_t bit = (timer_hz + rate * 500U) / (rate * 1000U);
    if (bit < 8U || bit > 0xFFFFU) return OMNI_E_RANGE;
    out->bit = (uint16_t)bit;
    out->zero = (uint16_t)((bit * zero + 500U) / 1000U);
    out->one = (uint16_t)((bit * one + 500U) / 1000U);
    return OMNI_OK;
}

void omni_dshot_waveform(const omni_dshot_timing_t* t, uint16_t frame, uint16_t out[17])
{
    for (unsigned i = 0; i < 16U; i++) out[i] = frame & (0x8000U >> i) ? t->one : t->zero;
    out[16] = 0;
}

/* ---- Receiving command frames -------------------------------------------------------------- */

void omni_dshot_rx_reset(omni_dshot_rx_t* r) { omni_zero(r, sizeof(*r)); }

static uint16_t rate_of(const omni_clock_t* c, uint32_t period)
{
    static const uint16_t rates[3] = {OMNI_DSHOT150, OMNI_DSHOT300, OMNI_DSHOT600};
    for (unsigned i = 0; i < 3U; i++) {
        const uint32_t nominal = c->hz / (rates[i] * 1000U);
        if (period * 100U >= nominal * 88U && period * 100U <= nominal * 112U) return rates[i];
    }
    return 0;
}

/* The longest a line stays idle inside a frame, in ticks. */
static uint32_t gap_ticks(const omni_dshot_rx_t* r, const omni_clock_t* c)
{
    if (r->pulses >= 2U) return 2U * r->second;
    return (uint32_t)((uint64_t)c->hz * 8U / 1000000U);        /* 8 us: over 1 bit at DShot150 */
}

static bool finish(omni_dshot_rx_t* r, const omni_clock_t* c, omni_dshot_rx_frame_t* out)
{
    const uint8_t pulses = r->pulses;
    r->pulses = 0;
    if (pulses != 16U) {
        if (pulses) OMNI_DIAG(r, framing_errors);
        return false;
    }
    const uint32_t period = (r->latest + 7U) / 15U;
    const uint16_t rate = rate_of(c, period);
    uint16_t frame = 0;
    for (unsigned i = 0; i < 16U; i++) {
        /* 37.5 % or 75 %, each within 12.5 % of the bit time. */
        const uint32_t w8 = (uint32_t)r->width[i] * 8U;
        const bool one = w8 > period * 9U / 2U;
        if (one ? (w8 < period * 5U || w8 > period * 7U) : (w8 < period * 2U || w8 > period * 4U)) {
            OMNI_DIAG(r, framing_errors);
            return false;
        }
        frame = (uint16_t)((unsigned)frame << 1 | (one ? 1U : 0U));
    }
    if (!rate) {
        OMNI_DIAG(r, framing_errors);
        return false;
    }
    out->frame = frame;
    out->rate = rate;
    out->inverted = r->active == 0U;
    out->checksum_ok = omni_dshot_unpack(frame, out->inverted, &out->cmd) == OMNI_OK;
    if (out->checksum_ok) OMNI_DIAG(r, frames);
    else OMNI_DIAG(r, checksum_errors);
    return true;
}

bool omni_dshot_rx_edge(omni_dshot_rx_t* r, const omni_clock_t* c, const omni_edge_t* e, omni_dshot_rx_frame_t* out)
{
    bool done = false;
    if (e->flags & OMNI_EDGE_DISCONTINUITY) {
        if (r->pulses || r->in_pulse) OMNI_DIAG(r, discontinuities);
        r->pulses = 0;
        r->in_pulse = 0;
        r->synced = 0;
        r->have_last = 1;
        r->last = e->ticks;
        return false;
    }
    if (r->have_last && ((e->flags & OMNI_EDGE_GAP) || omni_ticks(c, r->last, e->ticks) > gap_ticks(r, c))) {
        if (r->in_pulse) {
            /* A "pulse" as long as a gap: the line was idle at that level. */
            if (r->pulses) OMNI_DIAG(r, framing_errors);
            r->pulses = 0;
            r->in_pulse = 0;
        } else {
            done = finish(r, c, out);
        }
        /* After a gap the line was idle, so this edge starts a pulse: that names the polarity. */
        r->synced = 1;
        r->active = e->level;
    }
    r->have_last = 1;
    r->last = e->ticks;
    if (!r->synced) return done;
    if (e->level == r->active) {
        if (r->pulses >= 16U || r->in_pulse) {
            OMNI_DIAG(r, framing_errors);      /* a seventeenth pulse: wait for the next gap */
            r->pulses = 0;
            r->in_pulse = 0;
            r->synced = 0;
            return done;
        }
        if (r->pulses == 0U) r->base = e->ticks;
        r->latest = omni_ticks(c, r->base, e->ticks);
        if (r->pulses == 1U) r->second = r->latest;
        r->in_pulse = 1;
    } else if (r->in_pulse) {
        const uint32_t w = omni_ticks(c, r->base, e->ticks) - r->latest;
        r->width[r->pulses] = w > 0xFFFFU ? 0xFFFFU : (uint16_t)w;
        r->pulses++;
        r->in_pulse = 0;
    }
    return done;
}

bool omni_dshot_rx_idle(omni_dshot_rx_t* r, const omni_clock_t* c, omni_dshot_rx_frame_t* out)
{
    if (r->in_pulse) return false;
    return finish(r, c, out);
}

/* ---- Bidirectional replies ----------------------------------------------------------------- */

static const uint8_t gcr_encode[16] = {0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15, 0x16, 0x17,
                                       0x1A, 0x09, 0x0A, 0x0B, 0x1E, 0x0D, 0x0E, 0x0F};

static int gcr_decode(uint8_t code)
{
    for (int i = 0; i < 16; i++) {
        if (gcr_encode[i] == code) return i;
    }
    return -1;
}

uint32_t omni_dshot_reply_levels(uint16_t value12)
{
    const uint16_t payload = (uint16_t)((value12 & 0x0FFFU) << 4 | (~(unsigned)checksum(value12 & 0x0FFFU) & 0x0FU));
    uint32_t gcr = 0;
    for (int i = 3; i >= 0; i--) gcr = gcr << 5 | gcr_encode[(payload >> (4 * i)) & 0x0FU];
    uint32_t levels = 0, level = 0;          /* bit 20: the start bit, low */
    for (int i = 19; i >= 0; i--) {
        level ^= (gcr >> i) & 1U;
        levels = levels << 1 | level;
    }
    return levels;                           /* bit 20 is 0 */
}

int omni_dshot_reply_unpack(uint32_t levels, uint16_t* value12)
{
    if (!value12) return OMNI_E_ARGUMENT;
    if (levels & (1U << 20)) return OMNI_E_RANGE;
    uint32_t gcr = 0, prev = 0;
    for (int i = 19; i >= 0; i--) {
        const uint32_t level = (levels >> i) & 1U;
        gcr = gcr << 1 | (level ^ prev);
        prev = level;
    }
    uint16_t payload = 0;
    for (int i = 3; i >= 0; i--) {
        const int nibble = gcr_decode((uint8_t)((gcr >> (5 * i)) & 0x1FU));
        if (nibble < 0) return OMNI_E_RANGE;
        payload = (uint16_t)(payload << 4 | (uint16_t)nibble);
    }
    const uint16_t x = (uint16_t)(payload ^ (payload >> 8));
    if (((x ^ (x >> 4)) & 0x0FU) != 0x0FU) return OMNI_E_RANGE;
    *value12 = payload >> 4;
    return OMNI_OK;
}

int omni_dshot_reply_decode(const omni_edge_t* edges, unsigned n, const omni_clock_t* c, uint32_t bit_ticks,
                            uint16_t* value12)
{
    if (!edges || !c || !value12 || !bit_ticks) return OMNI_E_ARGUMENT;
    if (n == 0U || edges[0].level != 0U) return OMNI_E_RANGE;
    uint32_t levels = 0;
    unsigned bits = 0;
    for (unsigned i = 1; i < n && bits < 21U; i++) {
        if (edges[i].flags) return OMNI_E_RANGE;
        const uint32_t run = omni_ticks(c, edges[i - 1].ticks, edges[i].ticks);
        uint32_t k = (run + bit_ticks / 2U) / bit_ticks;
        if (k == 0U || bits + k > 21U) return OMNI_E_RANGE;
        while (k--) {
            levels = levels << 1 | edges[i - 1].level;
            bits++;
        }
    }
    /* The rest of the 21 bits hold the last level (the line then returns to idle). */
    while (bits < 21U) {
        levels = levels << 1 | edges[n - 1U].level;
        bits++;
    }
    return omni_dshot_reply_unpack(levels, value12);
}

void omni_dshot_telem(uint16_t v, bool edt, omni_dshot_telem_t* out)
{
    v &= 0x0FFFU;
    const unsigned prefix = v >> 8;
    if (!edt || (prefix & 1U) || prefix == 0U) {
        out->type = OMNI_DSHOT_ERPM;
        if (v == 0x0FFFU) {
            out->value = 0;                  /* stopped */
        } else {
            const uint32_t period = (uint32_t)(v & 0x1FFU) << (v >> 9);
            out->value = period > 0xFFFFU ? 0xFFFFU : (uint16_t)period;
        }
        return;
    }
    out->type = (uint8_t)(prefix >> 1);
    out->value = v & 0xFFU;
}

uint32_t omni_dshot_erpm(uint16_t period_us) { return period_us ? (6000000U / 10U + period_us / 2U) / period_us : 0U; }

uint16_t omni_dshot_encode_period(uint32_t p)
{
    if (p > 0xFFFFU) return 0x0FFFU;
    unsigned e = 0;
    while ((p >> e) > 0x1FFU) e++;
    return (uint16_t)(e << 9 | (p >> e));
}

uint16_t omni_dshot_encode_edt(uint8_t type, uint8_t value)
{
    return (uint16_t)((type & 7U) << 9 | value);
}

void omni_edt_sent(omni_edt_t* e, uint16_t value)
{
    if (value == OMNI_DSHOT_CMD_EDT_ENABLE && e->state != OMNI_EDT_ON) e->state = OMNI_EDT_REQUESTED;
    if (value == OMNI_DSHOT_CMD_EDT_DISABLE && e->state != OMNI_EDT_OFF) e->state = OMNI_EDT_DISABLING;
}

void omni_edt_reply(omni_edt_t* e, uint16_t v)
{
    OMNI_COUNT(e->replies);
    if ((v >> 8) != 0x0EU) return;
    if (v == 0x0EFFU) {
        if (e->state == OMNI_EDT_DISABLING) e->state = OMNI_EDT_OFF;
    } else if (e->state == OMNI_EDT_REQUESTED) {
        e->state = OMNI_EDT_ON;
        e->version = (uint8_t)v;
    }
}

void omni_edt_esc_command(omni_edt_esc_t* e, uint16_t value)
{
    if (value == e->last) {
        if (e->run < 255U) e->run++;
    } else {
        e->last = value;
        e->run = 1;
    }
    if (e->run == 6U && value == OMNI_DSHOT_CMD_EDT_ENABLE) {
        e->enabled = 1;
        e->announce = 1;
    } else if (e->run == 6U && value == OMNI_DSHOT_CMD_EDT_DISABLE) {
        e->enabled = 0;
        e->announce = 2;
    }
}

uint16_t omni_edt_esc_reply(omni_edt_esc_t* e, uint8_t version, uint16_t normal)
{
    const uint8_t a = e->announce;
    e->announce = 0;
    if (a == 1U) return (uint16_t)(0x0E00U | version);
    if (a == 2U) return 0x0EFFU;
    return normal;
}

#endif
