#include "detect.h"

#include "util.h"

#if OMNI_DETECT || OMNI_PORTS

const omni_uart_config_t omni_uart_profiles[OMNI_UART_PROFILES] = {
    {100000, OMNI_PARITY_EVEN, 2, 1, OMNI_RX},
    {200000, OMNI_PARITY_EVEN, 2, 1, OMNI_RX},
    {115200, OMNI_PARITY_NONE, 1, 0, OMNI_RX},
    {125000, OMNI_PARITY_NONE, 1, 0, OMNI_RX},
    {400000, OMNI_PARITY_NONE, 1, 0, OMNI_RX},
    {416666, OMNI_PARITY_NONE, 1, 0, OMNI_RX},
    {420000, OMNI_PARITY_NONE, 1, 0, OMNI_RX},
};

uint32_t omni_uart_profile_protocols(uint8_t profile)
{
    switch (profile) {
    case OMNI_UART_SBUS:
    case OMNI_UART_SBUS_FAST:
        return OMNI_PROTO_BIT(OMNI_PROTO_SBUS);
    case OMNI_UART_115200:
        return OMNI_PROTO_BIT(OMNI_PROTO_IBUS_RC) | OMNI_PROTO_BIT(OMNI_PROTO_IBUS_TELEM) |
               OMNI_PROTO_BIT(OMNI_PROTO_DSM) | OMNI_PROTO_BIT(OMNI_PROTO_SRXL2) | OMNI_PROTO_BIT(OMNI_PROTO_ESC_TELEM);
    case OMNI_UART_125000:
        return OMNI_PROTO_BIT(OMNI_PROTO_DSM);
    case OMNI_UART_400000:
        return OMNI_PROTO_BIT(OMNI_PROTO_SRXL2);
    case OMNI_UART_CRSF:
    case OMNI_UART_ELRS:
        return OMNI_PROTO_BIT(OMNI_PROTO_CRSF);
    default:
        return 0;
    }
}

/* Valid frames needed to identify each protocol (docs/design.md, starting evidence thresholds). */
static const uint8_t threshold[OMNI_PROTO_COUNT] = {
    0,  /* none */
    4,  /* PWM */
    4,  /* OneShot125 */
    3,  /* PPM: complete frames of a consistent channel count */
    4,  /* DShot */
    4,  /* bidirectional DShot */
    4,  /* SBUS */
    3,  /* CRSF */
    3,  /* iBUS */
    3,  /* iBUS sensor */
    5,  /* DSM, and a decided resolution */
    3,  /* SRXL2 */
    3,  /* ESC telemetry, framed by gaps */
    4,  /* 4PM */
};

#define EDGE_DWELL_PULSE_MS 120U    /* five 50 Hz PWM pulses */
#define EDGE_DWELL_MS 30U
#define EDGE_SAMPLES 48U            /* edges enough to time UART bits */

/* Scan order: 115200 most often (SRXL2 handshakes come early and only for a while). */
static const uint8_t scan[] = {OMNI_UART_115200, OMNI_UART_SBUS, OMNI_UART_CRSF, OMNI_UART_115200,
                               OMNI_UART_SBUS_FAST, OMNI_UART_400000, OMNI_UART_125000};

static bool profile_usable(const omni_detect_t* d, uint8_t p)
{
    if (!(d->caps & OMNI_CAN_UART) || !(omni_uart_profile_protocols(p) & d->allowed)) return false;
    const bool invert = omni_uart_profiles[p].invert ^ ((d->caps & OMNI_HW_INVERTED) ? 1U : 0U);
    return !invert || (d->caps & OMNI_CAN_INVERT);
}

static bool edges_useful(const omni_detect_t* d)
{
    return (d->caps & OMNI_CAN_CAPTURE) && (d->allowed & (OMNI_PROTOS_TIMER | OMNI_PROTOS_UART));
}

static void reset_parsers(omni_detect_t* d, uint8_t listen, uint8_t profile)
{
    omni_zero(&d->u, sizeof(d->u));
    if (listen == OMNI_LISTEN_EDGES) {
#if OMNI_PULSE
        omni_pulse_rx_reset(&d->u.edge.pulse, &omni_pwm_profile, OMNI_ACTIVE_AUTO);
        omni_ppm_rx_reset(&d->u.edge.ppm[0], &omni_ppm_profile, 1);
        omni_ppm_rx_reset(&d->u.edge.ppm[1], &omni_ppm_profile, 0);
#endif
#if OMNI_DSHOT
        omni_dshot_rx_reset(&d->u.edge.dshot);
#endif
#if OMNI_FOURPM
        omni_fourpm_rx_reset(&d->u.edge.fourpm, d->fourpm_scale);
#endif
        d->u.edge.bit_min_ns[0] = d->u.edge.bit_min_ns[1] = 0xFFFFFFFFU;
        return;
    }
    if (listen != OMNI_LISTEN_UART) return;
    switch (profile) {
    case OMNI_UART_SBUS:
    case OMNI_UART_SBUS_FAST:
#if OMNI_SBUS
        omni_sbus_reset(&d->u.sbus);
#endif
        break;
    case OMNI_UART_CRSF:
    case OMNI_UART_ELRS:
#if OMNI_CRSF
        omni_crsf_reset(&d->u.crsf);
#endif
        break;
    default:
#if OMNI_IBUS
        omni_ibus_reset(&d->u.u115200.ibus);
#endif
#if OMNI_DSM
        omni_dsm_reset(&d->u.u115200.dsm);
#endif
#if OMNI_SRXL2
        omni_srxl2_reset(&d->u.u115200.srxl2);
#endif
#if OMNI_ESC_TELEM
        omni_esc_reset(&d->u.u115200.esc);
#endif
        break;
    }
}

void omni_detect_start(omni_detect_t* d, uint32_t allowed, uint8_t caps, uint32_t now_ms)
{
    const uint8_t variant = d->ibus_variant;
    const uint8_t fourpm_scale = d->fourpm_scale;
    const uint8_t uart_first = d->uart_first;
    omni_zero(d, sizeof(*d));
    d->ibus_variant = variant;
    d->fourpm_scale = fourpm_scale;
    d->uart_first = uart_first;
    d->allowed = allowed;
    d->caps = caps;
    d->state = OMNI_DETECT_UNKNOWN;
    d->suggested = 0xFF;
    d->since = now_ms;
    reset_parsers(d, OMNI_LISTEN_NONE, 0);
}

void omni_detect_fixed(omni_detect_t* d, uint8_t protocol, uint8_t profile, uint8_t caps, uint32_t now_ms)
{
    omni_detect_start(d, OMNI_PROTO_BIT(protocol), caps, now_ms);
    d->protocol = protocol;
    d->profile = profile;
    d->state = OMNI_DETECT_IDENTIFIED;
    d->locked = 1;
    const uint8_t expected_listen =
        (OMNI_PROTO_BIT(protocol) & OMNI_PROTOS_TIMER) ? OMNI_LISTEN_EDGES : OMNI_LISTEN_UART;
    reset_parsers(d, expected_listen, profile);
}

void omni_detect_lock(omni_detect_t* d, uint8_t protocol)
{
    d->protocol = protocol;
    d->state = OMNI_DETECT_IDENTIFIED;
    d->locked = 1;
    d->pending = 0;
}

/* One more valid frame of protocol p. */
static void credit(omni_detect_t* d, uint8_t p)
{
    if (d->locked || !(d->allowed & OMNI_PROTO_BIT(p))) return;
    if (d->evidence[p] < 0xFFFFU) d->evidence[p]++;
    if (d->evidence[p] < threshold[p]) {
        if (d->state == OMNI_DETECT_UNKNOWN || d->state == OMNI_DETECT_LOST) {
            d->state = OMNI_DETECT_CANDIDATE;
            d->protocol = p;
        }
        return;
    }
    d->protocol = p;
    for (uint8_t q = 1; q < OMNI_PROTO_COUNT; q++) {
        if (q != p && d->evidence[q] * 2U >= threshold[q] && d->evidence[q]) {
            d->state = OMNI_DETECT_AMBIGUOUS;
            return;
        }
    }
    d->state = OMNI_DETECT_IDENTIFIED;
    d->locked = 1;
}

static void forget(omni_detect_t* d, uint32_t protocols)
{
    if (d->locked) return;
    for (uint8_t q = 1; q < OMNI_PROTO_COUNT; q++) {
        if (protocols & OMNI_PROTO_BIT(q)) d->evidence[q] = 0;
    }
    bool any = false;
    for (uint8_t q = 1; q < OMNI_PROTO_COUNT; q++) any = any || d->evidence[q];
    if (!any) d->state = OMNI_DETECT_UNKNOWN;
}

static bool active(const omni_detect_t* d, uint8_t p)
{
    if (!(d->allowed & OMNI_PROTO_BIT(p))) return false;
    if (d->locked) return d->protocol == p;
    return true;
}

static void frame_checks(omni_frame_t* out, uint8_t kind, uint8_t protocol, uint8_t checks)
{
    out->kind = kind;
    out->protocol = protocol;
    out->checks = out->passed = checks;
}

bool omni_detect_byte(omni_detect_t* d, uint8_t byte, uint8_t flags, uint32_t now_ms, omni_frame_t* out)
{
    out->kind = OMNI_FRAME_NONE;
    if (d->listen != OMNI_LISTEN_UART && !(d->locked && !(OMNI_PROTO_BIT(d->protocol) & OMNI_PROTOS_TIMER)))
        return false;
    const uint32_t carried = omni_uart_profile_protocols(d->profile);
    bool done = false;
    (void)carried;
    (void)byte;
    (void)now_ms;
#if OMNI_SBUS
    if ((carried & OMNI_PROTO_BIT(OMNI_PROTO_SBUS)) && active(d, OMNI_PROTO_SBUS)) {
        omni_sbus_frame_t f;
        if (omni_sbus_parse(&d->u.sbus, byte, flags, &f)) {
            credit(d, OMNI_PROTO_SBUS);
            frame_checks(out, OMNI_FRAME_CHANNELS, OMNI_PROTO_SBUS,
                         OMNI_CHECK_FRAMING | OMNI_CHECK_PARITY | OMNI_CHECK_MARKERS);
            out->ch = f.ch;
            done = true;
        }
    }
#endif
#if OMNI_CRSF
    if ((carried & OMNI_PROTO_BIT(OMNI_PROTO_CRSF)) && active(d, OMNI_PROTO_CRSF)) {
        omni_crsf_frame_t f;
        if (omni_crsf_parse(&d->u.crsf, byte, flags, &f)) {
            credit(d, OMNI_PROTO_CRSF);
            frame_checks(out, OMNI_FRAME_CRSF, OMNI_PROTO_CRSF, OMNI_CHECK_FRAMING | OMNI_CHECK_CRC | OMNI_CHECK_LENGTH);
            out->u.crsf = f;
            if (omni_crsf_channels(&f, &out->ch) == OMNI_OK) out->kind = OMNI_FRAME_CHANNELS;
            done = true;
        }
    }
#endif
#if OMNI_IBUS
    if ((carried & (OMNI_PROTO_BIT(OMNI_PROTO_IBUS_RC) | OMNI_PROTO_BIT(OMNI_PROTO_IBUS_TELEM))) &&
        (active(d, OMNI_PROTO_IBUS_RC) || active(d, OMNI_PROTO_IBUS_TELEM))) {
        omni_ibus_packet_t pk;
        const int kind = omni_ibus_parse(&d->u.u115200.ibus, byte, flags, &pk);
        if (kind == OMNI_IBUS_RC && active(d, OMNI_PROTO_IBUS_RC)) {
            if (omni_ibus_rc_decode(d->u.u115200.ibus.buf, d->ibus_variant, &out->ch) == OMNI_OK) {
                credit(d, OMNI_PROTO_IBUS_RC);
                frame_checks(out, OMNI_FRAME_CHANNELS, OMNI_PROTO_IBUS_RC,
                             OMNI_CHECK_FRAMING | OMNI_CHECK_SUM | OMNI_CHECK_LENGTH);
                done = true;
            }
        } else if ((kind == OMNI_IBUS_POLL || kind == OMNI_IBUS_REPLY) && active(d, OMNI_PROTO_IBUS_TELEM)) {
            credit(d, OMNI_PROTO_IBUS_TELEM);
            frame_checks(out, kind == OMNI_IBUS_POLL ? OMNI_FRAME_IBUS_POLL : OMNI_FRAME_IBUS_REPLY,
                         OMNI_PROTO_IBUS_TELEM, OMNI_CHECK_FRAMING | OMNI_CHECK_SUM | OMNI_CHECK_LENGTH);
            out->u.ibus = pk;
            done = true;
        }
    }
#endif
#if OMNI_SRXL2
    if ((carried & OMNI_PROTO_BIT(OMNI_PROTO_SRXL2)) && active(d, OMNI_PROTO_SRXL2)) {
        const uint8_t n = omni_srxl2_parse(&d->u.u115200.srxl2, byte, flags);
        if (n) {
            credit(d, OMNI_PROTO_SRXL2);
            frame_checks(out, OMNI_FRAME_SRXL2, OMNI_PROTO_SRXL2,
                         OMNI_CHECK_FRAMING | OMNI_CHECK_CRC | OMNI_CHECK_LENGTH | OMNI_CHECK_MARKERS);
            out->u.srxl2.packet = d->u.u115200.srxl2.buf;
            out->u.srxl2.length = n;
            uint8_t cmd, reply;
            if (omni_srxl2_control(d->u.u115200.srxl2.buf, n, &cmd, &reply, &out->ch, 0, 0) == OMNI_OK &&
                (cmd == OMNI_SRXL2_CMD_CHANNEL || cmd == OMNI_SRXL2_CMD_FAILSAFE))
                out->kind = OMNI_FRAME_CHANNELS;
            done = true;
        }
    }
#endif
    /* DSM and ESC telemetry have no header: a frame counts as evidence only once the gap after it
     * shows it was whole (16 or 10 bytes, not the start of something longer). */
    if (d->pending) {
        if (flags & OMNI_RX_IDLE) {
            for (uint8_t q = 1; q < OMNI_PROTO_COUNT; q++) {
                if (d->pending & OMNI_PROTO_BIT(q)) credit(d, q);
            }
        } else {
            forget(d, d->pending);
        }
        d->pending = 0;
    }
#if OMNI_DSM
    if ((carried & OMNI_PROTO_BIT(OMNI_PROTO_DSM)) && active(d, OMNI_PROTO_DSM)) {
        omni_dsm_frame_t f;
        if (omni_dsm_parse(&d->u.u115200.dsm, byte, flags, &f)) {
            /* Resolved once, configured or detected; a configured port resolves from its first frames. */
            const uint8_t res = d->u.u115200.dsm_res.resolution
                                    ? d->u.u115200.dsm_res.resolution
                                    : omni_dsm_resolve(&d->u.u115200.dsm_res, &f);
            if (!d->locked) d->pending |= OMNI_PROTO_BIT(OMNI_PROTO_DSM);
            if (res && !done && omni_dsm_channels(&f, res, &out->ch) == OMNI_OK) {
                frame_checks(out, OMNI_FRAME_CHANNELS, OMNI_PROTO_DSM, OMNI_CHECK_FRAMING | OMNI_CHECK_TIMING);
                done = true;
            }
        }
    }
#endif
#if OMNI_ESC_TELEM
    if ((carried & OMNI_PROTO_BIT(OMNI_PROTO_ESC_TELEM)) && active(d, OMNI_PROTO_ESC_TELEM)) {
        omni_esc_telem_t t;
        if (omni_esc_parse(&d->u.u115200.esc, byte, flags, now_ms, &t)) {
            if (!d->locked) d->pending |= OMNI_PROTO_BIT(OMNI_PROTO_ESC_TELEM);
            if (!done) {
                frame_checks(out, OMNI_FRAME_ESC, OMNI_PROTO_ESC_TELEM, OMNI_CHECK_FRAMING | OMNI_CHECK_CRC);
                out->u.esc = t;
                done = true;
            }
        }
    }
#endif
    return done;
}

/* ---- Edges --------------------------------------------------------------------------------- */

/* UART bit timing: the shortest intervals between edges are one bit; the line's idle level is the
 * level during the longest. */
static void time_bits(omni_detect_t* d, const omni_clock_t* c, const omni_edge_t* e)
{
    if (e->flags & OMNI_EDGE_DISCONTINUITY) d->u.edge.have_edge = 0;
    if (d->u.edge.have_edge) {
        const uint32_t ns = (e->flags & OMNI_EDGE_GAP) ? 0xFFFFFFFFU : omni_ticks_ns(c, omni_ticks(c, d->u.edge.last_edge, e->ticks));
        if (ns < d->u.edge.bit_min_ns[0]) {
            d->u.edge.bit_min_ns[1] = d->u.edge.bit_min_ns[0];
            d->u.edge.bit_min_ns[0] = ns;
        } else if (ns < d->u.edge.bit_min_ns[1]) {
            d->u.edge.bit_min_ns[1] = ns;
        }
        if (ns >= d->u.edge.idle_longest_ns) {
            d->u.edge.idle_longest_ns = ns;
            d->u.edge.idle_level = (uint8_t)(e->level ? 0U : 1U);      /* the level before this edge */
        }
        if (d->u.edge.bit_edges < 0xFFFFU) d->u.edge.bit_edges++;
    }
    d->u.edge.have_edge = 1;
    d->u.edge.last_edge = e->ticks;
}

/* The UART profile the bit timing points to, or 0xFF. */
static uint8_t suggest(const omni_detect_t* d)
{
    if (d->u.edge.bit_edges < EDGE_SAMPLES || d->u.edge.idle_longest_ns < 4U * d->u.edge.bit_min_ns[1]) return 0xFF;
    /* The second shortest interval, so that one glitch does not set the rate. */
    const uint32_t bit = d->u.edge.bit_min_ns[1];
    if (bit == 0U || bit > 12000U) return 0xFF;
    const uint32_t baud = 1000000000U / bit;
    uint8_t p = 0xFF;
    if (baud >= 92000U && baud < 108000U) p = OMNI_UART_SBUS;
    else if (baud >= 108000U && baud < 120000U) p = OMNI_UART_115200;
    else if (baud >= 120000U && baud < 135000U) p = OMNI_UART_125000;
    else if (baud >= 184000U && baud < 216000U) p = OMNI_UART_SBUS_FAST;
    else if (baud >= 370000U && baud < 408000U) p = OMNI_UART_400000;
    else if (baud >= 408000U && baud < 445000U) p = OMNI_UART_CRSF;
    if (p == 0xFF || !profile_usable(d, p)) return 0xFF;
    /* Idle level at the pin: high for a plain UART, low when the signal arrives inverted. */
    const uint8_t idle_high = (uint8_t)((omni_uart_profiles[p].invert ^ ((d->caps & OMNI_HW_INVERTED) ? 1U : 0U)) ? 0U : 1U);
    return d->u.edge.idle_level == idle_high ? p : 0xFF;
}

bool omni_detect_edge(omni_detect_t* d, const omni_clock_t* c, const omni_edge_t* e, omni_frame_t* out)
{
    bool done = false;
    out->kind = OMNI_FRAME_NONE;
    if (d->listen != OMNI_LISTEN_EDGES && !(d->locked && (OMNI_PROTO_BIT(d->protocol) & OMNI_PROTOS_TIMER)))
        return false;
    if (!d->locked) time_bits(d, c, e);
#if OMNI_DSHOT
    if (active(d, OMNI_PROTO_DSHOT) || active(d, OMNI_PROTO_DSHOT_BIDIR)) {
        omni_dshot_rx_frame_t f;
        if (omni_dshot_rx_edge(&d->u.edge.dshot, c, e, &f) && f.checksum_ok) {
            const uint8_t p = f.inverted ? OMNI_PROTO_DSHOT_BIDIR : OMNI_PROTO_DSHOT;
            /* A configured port takes its rate from the first valid frame. */
            if (!d->locked || d->dshot_rate == 0U || d->dshot_rate == f.rate) {
                credit(d, p);
                if (!d->locked || d->protocol == p) {
                    d->dshot_rate = f.rate;
                    frame_checks(out, OMNI_FRAME_DSHOT, p, OMNI_CHECK_TIMING | OMNI_CHECK_SUM);
                    out->u.dshot = f;
                    done = true;
                }
            }
        }
    }
#endif
#if OMNI_FOURPM
    if (active(d, OMNI_PROTO_FOURPM)) {
        omni_fourpm_rx_frame_t f;
        if (omni_fourpm_rx_edge(&d->u.edge.fourpm, c, e, &f) && f.crc_ok) {
            credit(d, OMNI_PROTO_FOURPM);
            if (!done && (!d->locked || d->protocol == OMNI_PROTO_FOURPM)) {
                frame_checks(out, f.kind == OMNI_FOURPM_KIND_CMD ? OMNI_FRAME_FOURPM_CMD : OMNI_FRAME_FOURPM_TELEM,
                             OMNI_PROTO_FOURPM, OMNI_CHECK_TIMING | OMNI_CHECK_CRC);
                out->u.fourpm = f;
                done = true;
            }
        }
    }
#endif
#if OMNI_PULSE
    if (active(d, OMNI_PROTO_PWM) || active(d, OMNI_PROTO_ONESHOT125)) {
        omni_pulse_t pl;
        if (omni_pulse_rx_edge(&d->u.edge.pulse, c, e, &pl)) {
            const uint32_t us = pl.width_ns / 1000U;
            uint8_t p = 0;
            const omni_pulse_profile_t* prof = 0;
            if (us >= omni_pwm_profile.min_width && us <= omni_pwm_profile.max_width) {
                p = OMNI_PROTO_PWM;
                prof = &omni_pwm_profile;
            } else if (us >= omni_oneshot125_profile.min_width && us <= omni_oneshot125_profile.max_width) {
                p = OMNI_PROTO_ONESHOT125;
                prof = &omni_oneshot125_profile;
            }
            if (!p || !active(d, p)) d->u.edge.pulse_prev_ok = 0;
            if (p && active(d, p)) {
                pl.width_ok = 1;
                pl.period_ok = pl.period_ns >= prof->min_period * 1000U && pl.period_ns <= prof->max_period * 1000U;
                /* The first pulse has no period; later ones must have a plausible one twice running
                 * (in PPM-sum only the pulse after the sync gap has a PWM-like period). */
                const uint32_t was = d->u.edge.pulse_period_ns;
                const uint32_t change = pl.period_ns > was ? pl.period_ns - was : was - pl.period_ns;
                const bool steady = pl.period_ok && d->u.edge.pulse_prev_ok && change <= was / 16U;
                d->u.edge.pulse_period_ns = pl.period_ns;
                /* Evidence is a run of steady pulses: one that is not starts it again. */
                if (!steady && !d->locked) d->evidence[p] = 0;
                d->u.edge.pulse_prev_ok = pl.period_ok;
                if (steady || pl.period_ns == 0U) {
                    if (steady) credit(d, p);
                    d->u.edge.pulse_inverted = d->u.edge.pulse.active == OMNI_ACTIVE_LOW;
                    frame_checks(out, OMNI_FRAME_PULSE, p, OMNI_CHECK_TIMING);
                    out->passed = steady ? OMNI_CHECK_TIMING : 0U;
                    out->u.pulse = pl;
                    omni_zero(&out->ch, sizeof(out->ch));
                    out->ch.value[0] = (uint16_t)((pl.width_ns + 50U) / 100U);
                    out->ch.present = 1;
                    out->ch.count = 1;
                    out->ch.encoding = OMNI_ENC_PULSE;
                    done = true;
                }
            }
        }
    }
    if (active(d, OMNI_PROTO_PPM)) {
        for (unsigned i = 0; i < 2U; i++) {
            omni_channels_t ch;
            bool consistent = false;
            if (!omni_ppm_rx_edge(&d->u.edge.ppm[i], c, e, &ch, &consistent)) continue;
            /* Only one polarity has markers of constant width; both give the same intervals, so
             * credit once per frame, from the rising-edge decoder, when the frame repeats. */
            if (i == 0U && consistent) credit(d, OMNI_PROTO_PPM);
            if (i == 0U && !done) {
                frame_checks(out, OMNI_FRAME_CHANNELS, OMNI_PROTO_PPM, OMNI_CHECK_TIMING);
                out->ch = ch;
                done = true;
            }
        }
    }
#endif
    return done;
}

bool omni_detect_quiet(omni_detect_t* d, const omni_clock_t* c, omni_frame_t* out)
{
    out->kind = OMNI_FRAME_NONE;
    if (d->listen != OMNI_LISTEN_EDGES && !(d->locked && (OMNI_PROTO_BIT(d->protocol) & OMNI_PROTOS_TIMER)))
        return false;
#if OMNI_DSHOT
    {
        omni_dshot_rx_frame_t f;
        if ((active(d, OMNI_PROTO_DSHOT) || active(d, OMNI_PROTO_DSHOT_BIDIR)) &&
            omni_dshot_rx_idle(&d->u.edge.dshot, c, &f) && f.checksum_ok) {
            const uint8_t p = f.inverted ? OMNI_PROTO_DSHOT_BIDIR : OMNI_PROTO_DSHOT;
            credit(d, p);
            if (!d->locked || d->protocol == p) {
                d->dshot_rate = f.rate;
                frame_checks(out, OMNI_FRAME_DSHOT, p, OMNI_CHECK_TIMING | OMNI_CHECK_SUM);
                out->u.dshot = f;
                return true;
            }
        }
    }
#endif
#if OMNI_FOURPM
    {
        omni_fourpm_rx_frame_t f;
        if (active(d, OMNI_PROTO_FOURPM) && omni_fourpm_rx_idle(&d->u.edge.fourpm, c, &f) && f.crc_ok) {
            credit(d, OMNI_PROTO_FOURPM);
            if (!d->locked || d->protocol == OMNI_PROTO_FOURPM) {
                frame_checks(out, f.kind == OMNI_FOURPM_KIND_CMD ? OMNI_FRAME_FOURPM_CMD : OMNI_FRAME_FOURPM_TELEM,
                             OMNI_PROTO_FOURPM, OMNI_CHECK_TIMING | OMNI_CHECK_CRC);
                out->u.fourpm = f;
                return true;
            }
        }
    }
#endif
#if !OMNI_DSHOT && !OMNI_FOURPM
    (void)d;
    (void)c;
#endif
    return false;
}

/* ---- Schedule ------------------------------------------------------------------------------ */

static bool evidence_in(const omni_detect_t* d, uint32_t protocols)
{
    for (uint8_t q = 1; q < OMNI_PROTO_COUNT; q++) {
        if ((protocols & OMNI_PROTO_BIT(q)) && d->evidence[q]) return true;
    }
    return false;
}

static void switch_to(omni_detect_t* d, uint8_t listen, uint8_t profile, uint32_t now_ms)
{
    /* Leaving a configuration discards its partial frames and its evidence (a discontinuity). */
    if (d->listen == OMNI_LISTEN_UART) forget(d, omni_uart_profile_protocols(d->profile));
    if (d->listen == OMNI_LISTEN_EDGES) forget(d, OMNI_PROTOS_TIMER);
    d->pending = 0;
    reset_parsers(d, listen, profile);
    d->listen = listen;
    d->profile = profile;
    d->since = now_ms;
}

bool omni_detect_poll(omni_detect_t* d, uint32_t now_ms, uint8_t* listen, uint8_t* profile)
{
    const uint32_t dwell = (uint32_t)(now_ms - d->since);
    if (d->locked) {
        if (d->listen != OMNI_LISTEN_NONE) return false;
        /* A configured protocol: listen the way it needs. */
        d->listen = (OMNI_PROTO_BIT(d->protocol) & OMNI_PROTOS_TIMER) ? OMNI_LISTEN_EDGES : OMNI_LISTEN_UART;
        *listen = d->listen;
        *profile = d->profile;
        return true;
    }
    if (d->listen == OMNI_LISTEN_NONE && edges_useful(d) && !d->uart_first) {
        /* Edges first (docs/design.md, Passive acquisition, step 1): pulse protocols identify
         * there, and UART traffic shows its bit time and idle level. */
        switch_to(d, OMNI_LISTEN_EDGES, 0, now_ms);
        *listen = d->listen;
        *profile = d->profile;
        return true;
    }
    bool move = d->listen == OMNI_LISTEN_NONE;
    if (d->listen == OMNI_LISTEN_EDGES) {
        const uint8_t s = suggest(d);
        if (s != 0xFF) {
            d->suggested = s;
            move = true;
        } else if (evidence_in(d, OMNI_PROTOS_TIMER)) {
            move = dwell >= 4U * EDGE_DWELL_PULSE_MS;          /* a pulse protocol is accumulating */
        } else {
            move = dwell >= ((d->allowed & OMNI_PROTOS_TIMER) ? EDGE_DWELL_PULSE_MS : EDGE_DWELL_MS);
        }
    } else if (d->listen == OMNI_LISTEN_UART) {
        const uint32_t here = omni_uart_profile_protocols(d->profile);
        const uint32_t limit = OMNI_DETECT_DWELL_MS * (d->profile == d->suggested ? 4U : 1U);
        move = evidence_in(d, here) ? dwell >= 8U * limit : dwell >= limit;
    }
    if (!move) return false;
    /* Next: a suggested UART profile, else the scan, with an edge window once per cycle. */
    if (d->listen == OMNI_LISTEN_EDGES && d->suggested != 0xFF) {
        switch_to(d, OMNI_LISTEN_UART, d->suggested, now_ms);
    } else {
        uint8_t next = 0xFF;
        for (unsigned tries = 0; tries < sizeof(scan) + 1U && next == 0xFF; tries++) {
            if (d->next_profile >= sizeof(scan)) {
                d->next_profile = 0;
                if (edges_useful(d) && d->listen != OMNI_LISTEN_EDGES) break;
            }
            const uint8_t p = scan[d->next_profile++];
            if (profile_usable(d, p)) next = p;
        }
        if (next == 0xFF) {
            if (!edges_useful(d)) return false;
            if (d->listen == OMNI_LISTEN_EDGES) {
                /* Edges are the only way to listen: stay, keeping the evidence. */
                d->since = now_ms;
                return false;
            }
            d->suggested = 0xFF;
            switch_to(d, OMNI_LISTEN_EDGES, 0, now_ms);
        } else {
            switch_to(d, OMNI_LISTEN_UART, next, now_ms);
        }
    }
    *listen = d->listen;
    *profile = d->profile;
    return true;
}

#endif
