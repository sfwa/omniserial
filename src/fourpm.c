#include "fourpm.h"

#if OMNI_FOURPM

#include "crc.h"
#include "util.h"

/* Sync bounds in 49 MHz reference cycles: [98..157] is [2.000..3.204] us at scale 1 (covers
 * > +/-20 % clock drift while remaining disjoint from DShot600). */
#define SYNC_MIN_CYCLES 98U
#define SYNC_MAX_CYCLES 157U
/* Minimum idle-high gap separating frames before T_sync is measured (3.265 us at scale 1: strictly
 * above SYNC_MAX_CYCLES = 3.204 us and well below t_turn_min = 4.0 us). */
#define GAP_MIN_CYCLES 160U

/* ---- Command & telemetry packing ----------------------------------------------------------- */

void omni_fourpm_pack_cmd(const omni_fourpm_cmd_t* cmd, uint8_t out[OMNI_FOURPM_CMD_SIZE])
{
    out[0] = (uint8_t)(((unsigned)(cmd->mode & 3U) << 6) | ((unsigned)(cmd->dir ? 1U : 0U) << 5) |
                       ((unsigned)(cmd->seq ? 1U : 0U) << 4) | (((unsigned)cmd->value >> 8) & 0x0FU));
    out[1] = (uint8_t)(cmd->value & 0xFFU);
    out[2] = omni_crc8_2f(0, out, 2U);
}

int omni_fourpm_unpack_cmd(const uint8_t frame[OMNI_FOURPM_CMD_SIZE], omni_fourpm_cmd_t* out)
{
    if (!frame || !out) return OMNI_E_ARGUMENT;
    out->mode = (uint8_t)(frame[0] >> 6);
    out->dir = (uint8_t)((frame[0] >> 5) & 1U);
    out->seq = (uint8_t)((frame[0] >> 4) & 1U);
    out->value = (uint16_t)(((unsigned)(frame[0] & 0x0FU) << 8) | frame[1]);
    return omni_crc8_2f(0, frame, 2U) == frame[2] ? OMNI_OK : OMNI_E_RANGE;
}

uint16_t omni_fourpm_encode_period(uint32_t p)
{
    if (p == 0U || p > 0xFFFFU) return 0x0FFFU;
    unsigned e = 0;
    while ((p >> e) > 0x1FFU) e++;
    return (uint16_t)((e << 9) | (p >> e));
}

uint16_t omni_fourpm_decode_period(uint16_t code)
{
    code &= 0x0FFFU;
    if (code == 0x0FFFU) return 0U;
    const uint32_t period = (uint32_t)(code & 0x1FFU) << (code >> 9);
    return period > 0xFFFFU ? 0xFFFFU : (uint16_t)period;
}

uint32_t omni_fourpm_erpm(uint16_t period_us)
{
    return period_us ? (600000U + period_us / 2U) / period_us : 0U;
}

void omni_fourpm_pack_telem(const omni_fourpm_telem_t* telem, uint8_t out[OMNI_FOURPM_TELEM_SIZE])
{
    const uint16_t code = telem->period_code & 0x0FFFU;
    out[0] = (uint8_t)(((unsigned)(telem->fault ? 1U : 0U) << 7) | ((unsigned)(telem->aux_id & 7U) << 4) |
                       ((unsigned)(code >> 8) & 0x0FU));
    out[1] = (uint8_t)(code & 0xFFU);
    out[2] = telem->aux_val;
    out[3] = omni_crc8_2f(0, out, 3U);
}

int omni_fourpm_unpack_telem(const uint8_t frame[OMNI_FOURPM_TELEM_SIZE], omni_fourpm_telem_t* out)
{
    if (!frame || !out) return OMNI_E_ARGUMENT;
    out->fault = (uint8_t)(frame[0] >> 7);
    out->aux_id = (uint8_t)((frame[0] >> 4) & 7U);
    out->period_code = (uint16_t)(((unsigned)(frame[0] & 0x0FU) << 8) | frame[1]);
    out->period_us = omni_fourpm_decode_period(out->period_code);
    out->aux_val = frame[2];
    return omni_crc8_2f(0, frame, 3U) == frame[3] ? OMNI_OK : OMNI_E_RANGE;
}

/* ---- Wire timing & symmetric encode / decode ----------------------------------------------- */

static uint32_t ref_to_ticks(uint32_t hz, uint32_t cycles, uint8_t scale)
{
    const uint64_t ticks = ((uint64_t)hz * cycles * scale + OMNI_FOURPM_REF_HZ / 2U) / OMNI_FOURPM_REF_HZ;
    return ticks > 0xFFFFFFFFU ? 0xFFFFFFFFU : (uint32_t)ticks;
}

static void sync_bounds(uint32_t hz, uint8_t scale, uint32_t* min_out, uint32_t* max_out)
{
    const uint64_t lo = ((uint64_t)hz * SYNC_MIN_CYCLES * scale) / OMNI_FOURPM_REF_HZ;
    const uint64_t hi = ((uint64_t)hz * SYNC_MAX_CYCLES * scale + OMNI_FOURPM_REF_HZ - 1U) / OMNI_FOURPM_REF_HZ;
    *min_out = lo == 0U ? 1U : (lo > 0x1FFFFFFFU ? 0x1FFFFFFFU : (uint32_t)lo);
    *max_out = hi > 0x1FFFFFFFU ? 0x1FFFFFFFU : (uint32_t)hi;
}

int omni_fourpm_timing(uint32_t timer_hz, uint8_t scale, omni_fourpm_timing_t* out)
{
    if (!out || timer_hz == 0U || scale < 1U || scale > OMNI_FOURPM_SCALE_MAX) return OMNI_E_ARGUMENT;
    const uint32_t sync = ref_to_ticks(timer_hz, OMNI_FOURPM_SYNC_CYCLES, scale);
    uint32_t bin[4];
    for (unsigned i = 0; i < 4U; i++) bin[i] = ref_to_ticks(timer_hz, 40U + 16U * i, scale);
    if (bin[0] < 8U || bin[1] - bin[0] < 4U || sync > 0x1FFFFFFFU) return OMNI_E_RANGE;
    out->sync = sync;
    for (unsigned i = 0; i < 4U; i++) out->bin[i] = bin[i];
    sync_bounds(timer_hz, scale, &out->sync_min, &out->sync_max);
    out->scale = scale;
    return OMNI_OK;
}

int omni_fourpm_encode_intervals(const omni_fourpm_timing_t* t, const uint8_t* frame, uint8_t n_bytes, uint32_t* out)
{
    if (!t || !frame || !out || n_bytes == 0U || n_bytes > OMNI_FOURPM_MAX_BYTES) return OMNI_E_ARGUMENT;
    out[0] = t->sync;
    unsigned k = 1U;
    for (uint8_t i = 0; i < n_bytes; i++) {
        const uint8_t g = omni_fourpm_gray(frame[i]);
        out[k++] = t->bin[(g >> 6) & 3U];
        out[k++] = t->bin[(g >> 4) & 3U];
        out[k++] = t->bin[(g >> 2) & 3U];
        out[k++] = t->bin[g & 3U];
    }
    return OMNI_OK;
}

/* Decode raw bytes from edge timestamps without checking CRC (lets the streaming receiver count
 * framing and checksum errors separately). */
static int decode_timestamps(const uint32_t* ts, unsigned n_edges, const omni_clock_t* c, const omni_fourpm_timing_t* t,
                             uint8_t* frame_out, uint8_t expected_bytes)
{
    if (n_edges != 4U * (unsigned)expected_bytes + 2U) return OMNI_E_RANGE;
    const uint32_t s = omni_ticks(c, ts[0], ts[1]);
    uint32_t smin, smax;
    if (t) {
        smin = t->sync_min;
        smax = t->sync_max;
    } else {
        sync_bounds(c->hz, OMNI_FOURPM_SCALE_DEFAULT, &smin, &smax);
    }
    if (s == 0U || s < smin || s > smax || s > 0x1FFFFFFFU) return OMNI_E_RANGE;
    const uint32_t s2 = 2U * s;
    const uint32_t s3 = 3U * s;
    const uint32_t s4 = 4U * s;
    const uint32_t s5 = 5U * s;
    const uint32_t s6 = 6U * s;
    for (uint8_t i = 0; i < expected_bytes; i++) {
        uint8_t g = 0;
        for (unsigned d = 0; d < 4U; d++) {
            const uint32_t dt = omni_ticks(c, ts[1U + 4U * i + d], ts[2U + 4U * i + d]);
            if (dt > 0x1FFFFFFFU) return OMNI_E_RANGE;
            const uint32_t x = dt << 3;
            if (x < s2 || x >= s6) return OMNI_E_RANGE;
            const uint8_t bin = x >= s4 ? (x >= s5 ? 3U : 2U) : (x >= s3 ? 1U : 0U);
            g = (uint8_t)(((unsigned)g << 2) | bin);
        }
        frame_out[i] = omni_fourpm_gray(g);
    }
    return OMNI_OK;
}

int omni_fourpm_decode_edges(const omni_edge_t* edges, unsigned n_edges, const omni_clock_t* c,
                             const omni_fourpm_timing_t* t, uint8_t* frame_out, uint8_t expected_bytes)
{
    if (!edges || !c || !frame_out || c->hz == 0U || expected_bytes < 2U || expected_bytes > OMNI_FOURPM_MAX_BYTES)
        return OMNI_E_ARGUMENT;
    if (n_edges != 4U * (unsigned)expected_bytes + 2U) return OMNI_E_RANGE;
    uint32_t ts[OMNI_FOURPM_MAX_EDGES];
    for (unsigned k = 0; k < n_edges; k++) {
        if (edges[k].level != (k & 1U)) return OMNI_E_RANGE;
        if (k > 0U && edges[k].flags != 0U) return OMNI_E_RANGE;
        ts[k] = edges[k].ticks;
    }
    if (decode_timestamps(ts, n_edges, c, t, frame_out, expected_bytes) != OMNI_OK) return OMNI_E_RANGE;
    if (omni_crc8_2f(0, frame_out, (size_t)(expected_bytes - 1U)) != frame_out[expected_bytes - 1U]) return OMNI_E_RANGE;
    return OMNI_OK;
}

/* ---- Streaming edge receiver --------------------------------------------------------------- */

void omni_fourpm_rx_reset(omni_fourpm_rx_t* r, uint8_t scale)
{
    omni_zero(r, sizeof(*r));
    r->scale = (scale >= 1U && scale <= OMNI_FOURPM_SCALE_MAX) ? scale : OMNI_FOURPM_SCALE_DEFAULT;
}

static uint32_t gap_ticks(const omni_fourpm_rx_t* r, const omni_clock_t* c)
{
    if (r->count >= 2U) {
        const uint32_t s = omni_ticks(c, r->ts[0], r->ts[1]);
        /* Data intervals stay below 0.75 * T_sync; t_turn >= 4.0 us (> 1.25 * T_sync_max). */
        return s - (s >> 3);
    }
    return ref_to_ticks(c->hz, GAP_MIN_CYCLES, r->scale ? r->scale : OMNI_FOURPM_SCALE_DEFAULT);
}

static bool finish(omni_fourpm_rx_t* r, const omni_clock_t* c, omni_fourpm_rx_frame_t* out)
{
    const uint8_t n = r->count;
    const uint8_t overflow = r->overflow;
    r->count = 0;
    r->overflow = 0;
    if (overflow || n == 0U) return false;
    uint8_t n_bytes;
    if (n == OMNI_FOURPM_CMD_EDGES) {
        n_bytes = OMNI_FOURPM_CMD_SIZE;
    } else if (n == OMNI_FOURPM_TELEM_EDGES) {
        n_bytes = OMNI_FOURPM_TELEM_SIZE;
    } else {
        OMNI_COUNT(r->diag.framing_errors);
        return false;
    }
    const uint8_t scale = r->scale ? r->scale : OMNI_FOURPM_SCALE_DEFAULT;
    omni_fourpm_timing_t t;
    if (omni_fourpm_timing(c->hz, scale, &t) != OMNI_OK) {
        OMNI_COUNT(r->diag.framing_errors);
        return false;
    }
    uint8_t raw[OMNI_FOURPM_MAX_BYTES];
    omni_zero(raw, sizeof(raw));
    if (decode_timestamps(r->ts, n, c, &t, raw, n_bytes) != OMNI_OK) {
        OMNI_COUNT(r->diag.framing_errors);
        return false;
    }
    omni_zero(out, sizeof(*out));
    out->scale = scale;
    for (uint8_t i = 0; i < n_bytes; i++) out->raw[i] = raw[i];
    if (n_bytes == OMNI_FOURPM_CMD_SIZE) {
        out->kind = OMNI_FOURPM_KIND_CMD;
        out->crc_ok = omni_fourpm_unpack_cmd(raw, &out->cmd) == OMNI_OK;
    } else {
        out->kind = OMNI_FOURPM_KIND_TELEM;
        out->crc_ok = omni_fourpm_unpack_telem(raw, &out->telem) == OMNI_OK;
    }
    if (out->crc_ok) OMNI_COUNT(r->diag.frames);
    else OMNI_COUNT(r->diag.checksum_errors);
    return true;
}

bool omni_fourpm_rx_edge(omni_fourpm_rx_t* r, const omni_clock_t* c, const omni_edge_t* e, omni_fourpm_rx_frame_t* out)
{
    if (e->flags & OMNI_EDGE_DISCONTINUITY) {
        if (r->count) OMNI_COUNT(r->diag.discontinuities);
        r->count = 0;
        r->overflow = 0;
        r->synced = 0;
        r->have_last = 1;
        r->last = e->ticks;
        return false;
    }
    if (!r->have_last) {
        r->have_last = 1;
        r->last = e->ticks;
        if (e->level == 0U) {
            r->synced = 1;
            r->ts[0] = e->ticks;
            r->count = 1;
        }
        return false;
    }
    const uint32_t dt = omni_ticks(c, r->last, e->ticks);
    const bool is_gap = (e->flags & OMNI_EDGE_GAP) != 0U || dt > gap_ticks(r, c);
    r->last = e->ticks;
    if (is_gap) {
        const bool done = finish(r, c, out);
        if (e->level == 0U) {
            r->synced = 1;
            r->ts[0] = e->ticks;
            r->count = 1;
            r->overflow = 0;
        } else {
            r->synced = 0;
            r->count = 0;
            r->overflow = 0;
        }
        return done;
    }
    if (!r->synced || r->overflow) return false;
    if (r->count >= OMNI_FOURPM_MAX_EDGES || e->level != (r->count & 1U)) {
        OMNI_COUNT(r->diag.framing_errors);
        r->count = 0;
        r->overflow = 1;
        return false;
    }
    r->ts[r->count++] = e->ticks;
    return false;
}

bool omni_fourpm_rx_idle(omni_fourpm_rx_t* r, const omni_clock_t* c, omni_fourpm_rx_frame_t* out)
{
    return finish(r, c, out);
}

#endif /* OMNI_FOURPM */
