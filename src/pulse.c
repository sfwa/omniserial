#include "pulse.h"

#if OMNI_PULSE

#include "util.h"

const omni_pulse_profile_t omni_pwm_profile = {800, 2200, 2100, 30000};
const omni_pulse_profile_t omni_oneshot125_profile = {110, 270, 250, 30000};
const omni_ppm_profile_t omni_ppm_profile = {700, 2300, 2700, 4};

/* A phase as long as a PWM or OneShot125 pulse could be. */
static bool pulse_like(const omni_pulse_profile_t* p, uint32_t ns)
{
    const uint32_t us = ns / 1000U;
    return (us >= p->min_width && us <= p->max_width) ||
           (us >= omni_pwm_profile.min_width && us <= omni_pwm_profile.max_width) ||
           (us >= omni_oneshot125_profile.min_width && us <= omni_oneshot125_profile.max_width);
}

void omni_pulse_rx_reset(omni_pulse_rx_t* r, const omni_pulse_profile_t* profile, uint8_t active)
{
    omni_zero(r, sizeof(*r));
    r->profile = profile;
    r->active = active;
}

bool omni_pulse_rx_edge(omni_pulse_rx_t* r, const omni_clock_t* c, const omni_edge_t* e, omni_pulse_t* out)
{
    if (e->flags & OMNI_EDGE_DISCONTINUITY) {
        OMNI_COUNT(r->diag.discontinuities);
        r->have_edge = r->have_lead = r->have_prev = 0;
    }
    if (e->flags & OMNI_EDGE_GAP) r->have_lead = r->have_prev = 0;   /* no width or period across it */
    if (r->have_edge && !(e->flags & OMNI_EDGE_GAP)) {
        /* The phase that just ended was at the other level. */
        const uint32_t ns = omni_ticks_ns(c, omni_ticks(c, r->edge, e->ticks));
        if (e->level) r->low_ns = ns;
        else r->high_ns = ns;
    }
    r->have_edge = 1;
    r->edge = e->ticks;
    if (r->active == OMNI_ACTIVE_AUTO) {
        /* The pulse is the phase with a pulse's width; when both have one (a fast frame rate),
         * active high, as RC outputs are unless inverted.  Settled once, from a full cycle. */
        if (!r->high_ns || !r->low_ns) return false;
        const bool high = pulse_like(r->profile, r->high_ns), low = pulse_like(r->profile, r->low_ns);
        if (!high && !low) return false;
        r->active = high ? OMNI_ACTIVE_HIGH : OMNI_ACTIVE_LOW;
    }
    if (e->level == r->active) {
        r->have_prev = r->have_lead;
        r->prev_lead = r->lead;
        r->lead = e->ticks;
        r->have_lead = 1;
        return false;
    }
    if (!r->have_lead) return false;
    const omni_pulse_profile_t* p = r->profile;
    out->width_ns = omni_ticks_ns(c, omni_ticks(c, r->lead, e->ticks));
    out->period_ns = r->have_prev ? omni_ticks_ns(c, omni_ticks(c, r->prev_lead, r->lead)) : 0U;
    out->width_ok = out->width_ns >= p->min_width * 1000UL && out->width_ns <= p->max_width * 1000UL;
    out->period_ok = out->period_ns >= p->min_period * 1000UL && out->period_ns <= p->max_period * 1000UL &&
                     out->period_ns > out->width_ns;
    if (out->width_ok) OMNI_COUNT(r->diag.frames);
    else OMNI_COUNT(r->diag.framing_errors);
    return true;
}

void omni_ppm_rx_reset(omni_ppm_rx_t* r, const omni_ppm_profile_t* profile, uint8_t edge_level)
{
    omni_zero(r, sizeof(*r));
    r->profile = profile;
    r->edge_level = edge_level;
}

bool omni_ppm_rx_edge(omni_ppm_rx_t* r, const omni_clock_t* c, const omni_edge_t* e, omni_channels_t* out,
                      bool* consistent)
{
    if (e->flags & OMNI_EDGE_DISCONTINUITY) {
        if (r->n) OMNI_COUNT(r->diag.discontinuities);
        r->started = 0;
        r->n = 0;
        r->have_last = 0;
    }
    if (e->level != r->edge_level) {
        if (r->have_last) r->marker_ns = omni_ticks_ns(c, omni_ticks(c, r->marker_start, e->ticks));
        return false;
    }
    r->marker_start = e->ticks;
    if (!r->have_last) {
        r->have_last = 1;
        r->last = e->ticks;
        return false;
    }
    const uint32_t us = (e->flags & OMNI_EDGE_GAP) ? 0xFFFFFFFFU
                                                   : (omni_ticks_ns(c, omni_ticks(c, r->last, e->ticks)) + 50U) / 100U;
    r->last = e->ticks;
    const omni_ppm_profile_t* p = r->profile;
    bool done = false;
    if (us >= p->sync * 10UL) {
        if (r->started && r->n >= p->min_channels) {
            omni_zero(out, sizeof(*out));
            for (unsigned i = 0; i < r->n; i++) out->value[i] = r->value[i];
            out->count = r->n;
            out->present = (r->n >= 32U) ? 0xFFFFFFFFU : (1U << r->n) - 1U;
            out->encoding = OMNI_ENC_PULSE;
            out->failsafe = OMNI_UNAVAILABLE;
            out->frame_lost = OMNI_UNAVAILABLE;
            *consistent = r->n == r->last_count;
            r->last_count = r->n;
            OMNI_COUNT(r->diag.frames);
            done = true;
        } else if (r->started) {
            OMNI_COUNT(r->diag.framing_errors);
        }
        r->started = 1;
        r->n = 0;
        return done;
    }
    if (!r->started) return false;
    if (us < p->min_channel * 10UL || us > p->max_channel * 10UL || r->n >= OMNI_PPM_MAX_CHANNELS) {
        /* Not a channel: wait for the next sync gap. */
        OMNI_COUNT(r->diag.framing_errors);
        r->started = 0;
        r->n = 0;
        return false;
    }
    r->value[r->n++] = (uint16_t)us;
    return false;
}

int omni_ppm_encode(const uint16_t* us, unsigned n, uint16_t marker_us, uint32_t frame_us, uint16_t sync_us,
                    uint32_t* out, size_t size)
{
    if (!us || !out || n == 0U) return OMNI_E_ARGUMENT;
    if (size < 2U * (n + 1U)) return OMNI_E_SPACE;
    uint32_t t = 0;
    for (unsigned i = 0; i < n; i++) {
        if (us[i] <= marker_us) return OMNI_E_RANGE;
        out[2U * i] = t;
        out[2U * i + 1U] = t + marker_us;
        t += us[i];
    }
    out[2U * n] = t;
    out[2U * n + 1U] = t + marker_us;
    if (t + sync_us > frame_us) return OMNI_E_RANGE;
    return OMNI_OK;
}

#endif
