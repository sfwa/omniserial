/*
 * Ports: configuration checks, the interrupt-to-poll rings, sessions and events (src/port.h).
 */
#include "port.h"

#include "util.h"

#if OMNI_PORTS

#define CAPTURE_FAST_HZ 20000000U   /* DShot600 pulses and UART bit times to about 2 % */
#define CAPTURE_SLOW_HZ 1000000U    /* pulse protocols alone */
#define DEFAULT_PWM_PERIOD_US 20000U
#define DEFAULT_ONESHOT_PERIOD_US 2500U

/* ---- Roles and wiring ---------------------------------------------------------------------- */

static uint32_t role_detects(uint8_t role)
{
    switch (role) {
    case OMNI_ROLE_RC_INPUT:
        return OMNI_PROTOS_RC_INPUT;
    case OMNI_ROLE_CONSUMER:
        return OMNI_PROTOS_RC_INPUT | OMNI_PROTOS_DSHOT | OMNI_PROTO_BIT(OMNI_PROTO_FOURPM);
    case OMNI_ROLE_SENSOR:
        return OMNI_PROTO_BIT(OMNI_PROTO_IBUS_TELEM) | OMNI_PROTO_BIT(OMNI_PROTO_SRXL2);
    case OMNI_ROLE_OBSERVER:
        return OMNI_PROTOS_TIMER | OMNI_PROTOS_UART;
    default:
        return 0;               /* actuators and sources are configured */
    }
}

/* Protocols a role may be configured with. */
static uint32_t role_protocols(uint8_t role)
{
    switch (role) {
    case OMNI_ROLE_ACTUATOR:
        return OMNI_PROTO_BIT(OMNI_PROTO_PWM) | OMNI_PROTO_BIT(OMNI_PROTO_ONESHOT125) | OMNI_PROTOS_DSHOT |
               OMNI_PROTO_BIT(OMNI_PROTO_FOURPM);
    case OMNI_ROLE_SOURCE:
        return OMNI_PROTO_BIT(OMNI_PROTO_SBUS) | OMNI_PROTO_BIT(OMNI_PROTO_CRSF) | OMNI_PROTO_BIT(OMNI_PROTO_IBUS_RC) |
               OMNI_PROTO_BIT(OMNI_PROTO_DSM) | OMNI_PROTO_BIT(OMNI_PROTO_ESC_TELEM) | OMNI_PROTO_BIT(OMNI_PROTO_FOURPM);
    case OMNI_ROLE_RC_INPUT:
        return OMNI_PROTOS_RC_INPUT | OMNI_PROTO_BIT(OMNI_PROTO_ESC_TELEM);
    default:
        return role_detects(role) | OMNI_PROTO_BIT(OMNI_PROTO_ESC_TELEM);
    }
}

/* Protocols this build includes. */
static uint32_t built(void)
{
    uint32_t m = 0;
#if OMNI_PULSE
    m |= OMNI_PROTOS_PULSE;
#endif
#if OMNI_DSHOT
    m |= OMNI_PROTOS_DSHOT;
#endif
#if OMNI_FOURPM
    m |= OMNI_PROTO_BIT(OMNI_PROTO_FOURPM);
#endif
#if OMNI_SBUS
    m |= OMNI_PROTO_BIT(OMNI_PROTO_SBUS);
#endif
#if OMNI_CRSF
    m |= OMNI_PROTO_BIT(OMNI_PROTO_CRSF);
#endif
#if OMNI_IBUS
    m |= OMNI_PROTO_BIT(OMNI_PROTO_IBUS_RC) | OMNI_PROTO_BIT(OMNI_PROTO_IBUS_TELEM);
#endif
#if OMNI_DSM
    m |= OMNI_PROTO_BIT(OMNI_PROTO_DSM);
#endif
#if OMNI_SRXL2
    m |= OMNI_PROTO_BIT(OMNI_PROTO_SRXL2);
#endif
#if OMNI_ESC_TELEM
    m |= OMNI_PROTO_BIT(OMNI_PROTO_ESC_TELEM);
#endif
    return m;
}

static uint8_t caps_of(const omni_port_hw_t* hw)
{
    uint8_t c = (uint8_t)(hw->flags & OMNI_HW_INVERTED);
    if (hw->usart != 0U && (hw->rx_pin != OMNI_NO_PIN || hw->tx_pin != OMNI_NO_PIN)) c |= OMNI_CAN_UART;
    if (hw->timer != 0U && hw->timer_pin != OMNI_NO_PIN) c |= OMNI_CAN_CAPTURE;
    if (OMNI_HAL_CAN_INVERT) c |= OMNI_CAN_INVERT;
    return c;
}

/* Without an RX pin: transmit only for a source, else single wire on TX; receive only when there
 * is no TX pin. */
static uint8_t duplex_of(const omni_port_hw_t* hw, uint8_t role)
{
    if (hw->rx_pin == OMNI_NO_PIN) return role == OMNI_ROLE_SOURCE ? OMNI_TX : OMNI_HALF_DUPLEX;
    if (hw->tx_pin == OMNI_NO_PIN) return OMNI_RX;
    return OMNI_FULL_DUPLEX;
}

/* The UART profile a configured protocol listens with. */
static uint8_t profile_of(const omni_port_config_t* c)
{
    switch (c->protocol) {
    case OMNI_PROTO_SBUS:
        return c->variant == OMNI_VARIANT_SBUS_FAST ? OMNI_UART_SBUS_FAST : OMNI_UART_SBUS;
    case OMNI_PROTO_CRSF:
        return c->variant == OMNI_VARIANT_CRSF_ELRS ? OMNI_UART_ELRS : OMNI_UART_CRSF;
    default:
        return OMNI_UART_115200;
    }
}

static bool profile_wired(uint8_t caps, uint8_t profile)
{
    if (!(caps & OMNI_CAN_UART)) return false;
    const bool invert = omni_uart_profiles[profile].invert ^ ((caps & OMNI_HW_INVERTED) ? 1U : 0U);
    return !invert || (caps & OMNI_CAN_INVERT);
}

static bool is_timer_output(const omni_port_config_t* c)
{
    return c->role == OMNI_ROLE_ACTUATOR || (c->role == OMNI_ROLE_SOURCE && c->protocol == OMNI_PROTO_FOURPM);
}

/* The protocols a port with input state detects among.  Without it (a timer output, a port whose
 * set-up failed or never ran): none. */
static uint32_t candidates(const omni_port_t* p)
{
    return p->in ? p->in->det.allowed : 0U;
}

/* Whether the port uses its USART, its timer (for the resource check). */
static bool uses_uart(const omni_port_t* p)
{
    if (p->cfg.protocol != OMNI_PROTO_NONE) return (OMNI_PROTO_BIT(p->cfg.protocol) & OMNI_PROTOS_UART) != 0U;
    return (p->caps & OMNI_CAN_UART) && (candidates(p) & OMNI_PROTOS_UART);
}

static bool uses_timer(const omni_port_t* p)
{
    if (p->cfg.protocol != OMNI_PROTO_NONE) return (OMNI_PROTO_BIT(p->cfg.protocol) & OMNI_PROTOS_TIMER) != 0U;
    return (p->caps & OMNI_CAN_CAPTURE) && (candidates(p) & (OMNI_PROTOS_TIMER | OMNI_PROTOS_UART));
}

/* The capture clock the port asks for: fast enough for DShot, 4PM and UART bit times if it may hear them. */
static uint32_t capture_hz(const omni_port_t* p)
{
    return (candidates(p) & (OMNI_PROTOS_DSHOT | OMNI_PROTO_BIT(OMNI_PROTO_FOURPM) | OMNI_PROTOS_UART))
               ? CAPTURE_FAST_HZ
               : CAPTURE_SLOW_HZ;
}

/* What the port needs its timer's counter to be: ports sharing a timer must agree. */
static uint32_t timebase(const omni_port_t* p)
{
    if (is_timer_output(&p->cfg)) {
        if (p->cfg.protocol == OMNI_PROTO_FOURPM) return 0x30000000U;
        if (OMNI_PROTO_BIT(p->cfg.protocol) & OMNI_PROTOS_DSHOT) return 0x20000000U | p->cfg.rate;
        return 0x10000000U | p->cfg.period_us;
    }
    return capture_hz(p);       /* capture */
}

omni_port_config_t omni_port_defaults(uint8_t role)
{
    omni_port_config_t c;
    omni_zero(&c, sizeof(c));
    c.role = role;
    c.allowed = role_detects(role);
    c.ibus_variant = OMNI_IBUS_14CH;
    c.link_timeout_ms = OMNI_LINK_TIMEOUT_MS;
    c.srxl2_policy = OMNI_SRXL2_PASSIVE;
#if OMNI_DSHOT
    c.dshot_zero = OMNI_DSHOT_ZERO_DEFAULT;
    c.dshot_one = OMNI_DSHOT_ONE_DEFAULT;
#endif
    return c;
}

/* ---- Events -------------------------------------------------------------------------------- */

static omni_event_t* event(omni_port_t* p, uint8_t type, uint32_t now_ms)
{
    static omni_event_t discard;
    if ((uint8_t)(p->ev_head - p->ev_tail) >= OMNI_EVENT_QUEUE) {
        OMNI_COUNT(p->ev_lost);
        return &discard;
    }
    omni_event_t* e = &p->events[p->ev_head % OMNI_EVENT_QUEUE];
    p->ev_head++;
    omni_zero(e, sizeof(*e));
    e->type = type;
    e->protocol = p->status.protocol;
    e->time_ms = now_ms;
    return e;
}

bool omni_port_event(omni_port_t* p, omni_event_t* out)
{
    if (p->ev_lost != 0U) {
        /* The loss is reported first, ahead of what remains queued. */
        omni_zero(out, sizeof(*out));
        out->type = OMNI_EV_OVERRUN;
        out->protocol = p->status.protocol;
        out->u.lost = p->ev_lost;
        p->ev_lost = 0;
        return true;
    }
    if (p->ev_head == p->ev_tail) return false;
    *out = p->events[p->ev_tail % OMNI_EVENT_QUEUE];
    p->ev_tail++;
    return true;
}

/* ---- Hardware ------------------------------------------------------------------------------ */

static void hal_error(omni_port_t* p, int r, uint32_t now_ms)
{
    event(p, OMNI_EV_HAL_ERROR, now_ms)->u.result = r;
}

static void discard_rx(omni_port_t* p)
{
    p->rx_tail = p->rx_head;
    p->rx_overflow = 0;
    p->edge_tail = p->edge_head;
    p->edge_overflow = 0;
}

static int listen_to(omni_port_t* p, uint8_t listen, uint8_t profile, uint32_t now_ms)
{
    const omni_port_hw_t* hw = p->hw;
    if (p->listen == OMNI_LISTEN_UART && listen != OMNI_LISTEN_UART) omni_hal_uart_stop(hw);
    /* Restarting or stopping the UART ends a transmission in flight: no tx_done() follows. */
    if (p->listen == OMNI_LISTEN_UART) p->tx_finished = p->tx_started;
    if (p->listen == OMNI_LISTEN_EDGES) omni_hal_capture_stop(hw);
    p->listen = OMNI_LISTEN_NONE;
    discard_rx(p);
    p->listen = listen;
    p->profile = profile;
    p->status.baud = 0;
    int r = OMNI_OK;
    if (listen == OMNI_LISTEN_UART) {
        omni_uart_config_t c = omni_uart_profiles[profile];
        c.invert = (uint8_t)(c.invert ^ ((p->caps & OMNI_HW_INVERTED) ? 1U : 0U));
        c.duplex = duplex_of(hw, p->cfg.role);
        r = omni_hal_uart_start(hw, &c);
        if (r == OMNI_OK) p->status.baud = c.baud;
    } else if (listen == OMNI_LISTEN_EDGES) {
        r = omni_hal_capture_start(hw, capture_hz(p), &p->clock);
        /* 1 MHz and faster: under 2^30, so any 32-bit count stays under 2^62. */
        p->clock.ns_q20 = p->clock.hz >= 1000000U ? (uint32_t)((((uint64_t)1000000000U << 20) + p->clock.hz / 2U) / p->clock.hz) : 0U;
    }
    if (r != OMNI_OK) {
        p->listen = OMNI_LISTEN_NONE;
        hal_error(p, r, now_ms);
    }
    return r;
}

static bool tx_busy(const omni_port_t* p)
{
    return p->tx_started != p->tx_finished;
}

static int send_bytes(omni_port_t* p, const uint8_t* data, uint16_t n)
{
    if (p->cfg.role == OMNI_ROLE_OBSERVER || !p->in || p->listen != OMNI_LISTEN_UART)
        return OMNI_E_STATE;
    if (n == 0U) return OMNI_E_ARGUMENT;
    if (n > sizeof(p->in->tx)) return OMNI_E_SPACE;
    if (tx_busy(p)) return OMNI_E_BUSY;
    if (data != p->in->tx) omni_copy(p->in->tx, data, n);
    p->tx_started++;
    const int r = omni_hal_uart_send(p->hw, p->in->tx, n);
    if (r != OMNI_OK) p->tx_started--;
    return r;
}

/* ---- Received frames ----------------------------------------------------------------------- */

static void link_up(omni_port_t* p, uint32_t now_ms)
{
    p->status.last_frame_ms = now_ms;
    OMNI_COUNT(p->status.frames);
    if (p->status.link != OMNI_LINK_UP) {
        p->status.link = OMNI_LINK_UP;
        event(p, OMNI_EV_LINK, now_ms)->u.link = 1;
    }
}

static void merge(omni_port_t* p, const omni_channels_t* ch, uint32_t now_ms)
{
    if (p->in->ch.encoding != ch->encoding) {
        omni_zero(&p->in->ch, sizeof(p->in->ch));
        p->in->ch.encoding = ch->encoding;
    }
    for (uint8_t i = 0; i < OMNI_MAX_CHANNELS; i++) {
        if (!(ch->present & (1U << i))) continue;
        p->in->ch.value[i] = ch->value[i];
        p->in->ch_ms[i] = now_ms;
    }
    p->in->ch.present |= ch->present;
    p->in->ch.digital = (p->in->ch.digital & ~ch->present) | (ch->digital & ch->present);
    if (ch->count > p->in->ch.count) p->in->ch.count = ch->count;
    p->in->ch.failsafe = ch->failsafe;
    p->in->ch.frame_lost = ch->frame_lost;
    p->status.failsafe = ch->failsafe;
    p->status.frame_lost = ch->frame_lost;
    p->in->ch_seq++;
    event(p, OMNI_EV_CHANNELS, now_ms);
}

#if OMNI_SRXL2
static bool srxl2_may_join(const omni_port_t* p)
{
    return p->cfg.srxl2_policy == OMNI_SRXL2_DEVICE && p->cfg.role != OMNI_ROLE_OBSERVER &&
           p->cfg.role != OMNI_ROLE_ACTUATOR && p->cfg.role != OMNI_ROLE_SOURCE;
}

static void srxl2_act(omni_port_t* p, const omni_srxl2_action_t* act, uint32_t now_ms)
{
    if (act->length != 0U) (void)send_bytes(p, act->send, act->length);
    if (act->baud != 0U) {
        /* Normally no reply is in flight (the rate changes on a broadcast, or on silence); if one
         * is, the rate changes once it has gone. */
        p->pending_profile = act->baud == OMNI_SRXL2_FAST_BAUD ? OMNI_UART_400000 : OMNI_UART_115200;
    }
    if (p->in->srxl2_master != p->in->sess.srxl2.master || act->baud != 0U) {
        p->in->srxl2_master = p->in->sess.srxl2.master;
        omni_event_t* e = event(p, OMNI_EV_SRXL2, now_ms);
        e->u.srxl2.master = p->in->sess.srxl2.master;
        e->u.srxl2.baud = p->in->sess.srxl2.baud;
    }
}

static void srxl2_start(omni_port_t* p, bool attach, uint32_t now_ms)
{
    omni_srxl2_session_start(&p->in->sess.srxl2, OMNI_SRXL2_DEVICE, p->cfg.srxl2_id, p->cfg.srxl2_uid, now_ms);
    /* Announcing is for a port configured as SRXL2, never for one that only detected it. */
    p->in->sess.srxl2.announce = p->cfg.protocol == OMNI_PROTO_SRXL2;
    if (attach) omni_srxl2_session_attach(&p->in->sess.srxl2, omni_uart_profiles[p->profile].baud, now_ms);
    p->in->srxl2_on = 1;
}

static void srxl2_packet(omni_port_t* p, const uint8_t* pkt, uint8_t n, uint32_t now_ms)
{
    if (!p->in->srxl2_on && srxl2_may_join(p) && p->in->det.protocol == OMNI_PROTO_SRXL2 && p->in->det.locked)
        srxl2_start(p, true, now_ms);
    if (!p->in->srxl2_on && srxl2_may_join(p) && !p->in->det.locked) {
        /* A valid handshake identifies the bus at once, so that its first exchange is answered
         * (docs/design.md, Passive acquisition, SRXL2). */
        omni_srxl2_handshake_t h;
        if (omni_srxl2_handshake(pkt, n, &h) == OMNI_OK && n == 14U) {
            omni_detect_lock(&p->in->det, OMNI_PROTO_SRXL2);
            srxl2_start(p, true, now_ms);
        }
    }
    if (!p->in->srxl2_on) return;
    omni_srxl2_action_t act;
    omni_srxl2_session_packet(&p->in->sess.srxl2, pkt, n, now_ms, &act);
    srxl2_act(p, &act, now_ms);
}
#endif

static void frame(omni_port_t* p, omni_frame_t* f, uint32_t now_ms)
{
    /* PWM, PPM and DSM frames carry no check, so stray edges or bytes can look like one: nothing
     * from them until the protocol is identified. */
    if (!p->in->det.locked && (OMNI_PROTO_BIT(f->protocol) & (OMNI_PROTOS_PULSE | OMNI_PROTO_BIT(OMNI_PROTO_DSM))))
        return;
    p->status.protocol = f->protocol;      /* events from this frame carry its protocol */
    p->in->heard_ms = now_ms;
    /* A receiver that has lost its transmitter goes on sending link statistics and handshakes: only
     * channels keep an RC input's link up (unless it was given a protocol that has none). */
    if (f->kind == OMNI_FRAME_CHANNELS || f->kind == OMNI_FRAME_PULSE || p->cfg.role != OMNI_ROLE_RC_INPUT ||
        p->cfg.protocol == OMNI_PROTO_ESC_TELEM)
        link_up(p, now_ms);
    else
        OMNI_COUNT(p->status.frames);
    if (f->kind == OMNI_FRAME_CHANNELS || f->kind == OMNI_FRAME_PULSE) merge(p, &f->ch, now_ms);
    switch (f->protocol) {
#if OMNI_SRXL2
    case OMNI_PROTO_SRXL2:
        srxl2_packet(p, f->u.srxl2.packet, f->u.srxl2.length, now_ms);
        return;
#endif
#if OMNI_CRSF
    case OMNI_PROTO_CRSF: {
        if (f->kind == OMNI_FRAME_CHANNELS) return;
        const omni_crsf_frame_t* c = &f->u.crsf;
        omni_event_t* e;
        switch (c->type) {
        case OMNI_CRSF_LINK_STATS:
            e = event(p, OMNI_EV_CRSF_LINK, now_ms);
            if (omni_crsf_link(c, &e->u.crsf_link) == OMNI_OK) return;
            break;
        case OMNI_CRSF_BATTERY:
            e = event(p, OMNI_EV_CRSF_BATTERY, now_ms);
            if (omni_crsf_battery(c, &e->u.crsf_battery) == OMNI_OK) return;
            break;
        case OMNI_CRSF_GPS:
            e = event(p, OMNI_EV_CRSF_GPS, now_ms);
            if (omni_crsf_gps(c, &e->u.crsf_gps) == OMNI_OK) return;
            break;
        case OMNI_CRSF_ATTITUDE:
            e = event(p, OMNI_EV_CRSF_ATTITUDE, now_ms);
            if (omni_crsf_attitude(c, &e->u.crsf_attitude) == OMNI_OK) return;
            break;
        default:
            e = event(p, OMNI_EV_CRSF_OTHER, now_ms);
            break;
        }
        /* A known type with a payload of the wrong size: still a valid frame, reported as other. */
        omni_zero(&e->u, sizeof(e->u));
        e->type = OMNI_EV_CRSF_OTHER;
        e->u.crsf_type = c->type;
        return;
    }
#endif
#if OMNI_IBUS
    case OMNI_PROTO_IBUS_TELEM:
        if (f->kind == OMNI_FRAME_IBUS_POLL && p->cfg.role == OMNI_ROLE_SENSOR && p->in->det.locked) {
            uint8_t out[OMNI_IBUS_MAX];
            size_t n = 0;
            if (omni_ibus_sensor_reply(&p->in->sess.ibus, &f->u.ibus, out, sizeof(out), &n) == OMNI_OK && n != 0U)
                (void)send_bytes(p, out, (uint16_t)n);
        }
        return;
#endif
    default:
        break;
    }
    switch (f->kind) {
    case OMNI_FRAME_ESC:
        event(p, OMNI_EV_ESC_TELEM, now_ms)->u.esc = f->u.esc;
        break;
    case OMNI_FRAME_DSHOT:
        p->status.dshot_rate = f->u.dshot.rate;
        event(p, OMNI_EV_DSHOT, now_ms)->u.dshot = f->u.dshot;
        break;
    case OMNI_FRAME_PULSE:
        event(p, OMNI_EV_PULSE, now_ms)->u.pulse = f->u.pulse;
        break;
    case OMNI_FRAME_FOURPM_CMD:
        event(p, OMNI_EV_FOURPM_CMD, now_ms)->u.fourpm_cmd = f->u.fourpm.cmd;
        break;
    case OMNI_FRAME_FOURPM_TELEM:
        event(p, OMNI_EV_FOURPM_TELEM, now_ms)->u.fourpm_telem = f->u.fourpm.telem;
        break;
    default:
        break;
    }
}

/* ---- Bidirectional DShot and 4PM replies ------------------------------------------------- */

static omni_edge_t edge_at(const omni_port_t* p, uint16_t i)
{
    const uint16_t at = (uint16_t)(i & p->edge_mask);
    const omni_edge_t e = {p->edge_ticks[at], (uint8_t)(p->edge_meta[at] & 1U), (uint8_t)(p->edge_meta[at] >> 1)};
    return e;
}

#if OMNI_DSHOT || OMNI_FOURPM
/* Take a reply's edges out of the ring: those before head, up to max of them. */
static unsigned take_reply(omni_port_t* p, uint16_t head, omni_edge_t* e, unsigned max)
{
    unsigned n = 0;
    while (p->edge_tail != head && n < max) {
        e[n++] = edge_at(p, p->edge_tail);
        p->edge_tail++;
    }
    return n;
}
#endif

#if OMNI_DSHOT
static void dshot_reply(omni_port_t* p, uint16_t head, uint32_t now_ms)
{
    omni_edge_t e[24];
    const unsigned n = take_reply(p, head, e, 24U);
    p->edge_tail = head;
    uint16_t v;
    if (n == 0U || omni_dshot_reply_decode(e, n, &p->clock, p->out->proto.dshot.timing.bit * 4U / 5U, &v) != OMNI_OK)
        return;
    const uint8_t before = p->out->proto.dshot.edt.state;
    omni_edt_reply(&p->out->proto.dshot.edt, v);
    link_up(p, now_ms);
    omni_event_t* ev = event(p, OMNI_EV_DSHOT_TELEM, now_ms);
    omni_dshot_telem(v, p->out->proto.dshot.edt.state == OMNI_EDT_ON, &ev->u.dshot_telem);
    if (p->out->proto.dshot.edt.state != before) event(p, OMNI_EV_EDT, now_ms)->u.edt = p->out->proto.dshot.edt;
}
#endif

#if OMNI_FOURPM
static void fourpm_replies(omni_port_t* p, uint32_t now_ms)
{
    omni_edge_t e[OMNI_FOURPM_TELEM_EDGES];
    while ((uint16_t)(p->edge_head - p->edge_tail) >= OMNI_FOURPM_TELEM_EDGES) {
        uint8_t raw[OMNI_FOURPM_TELEM_SIZE];
        omni_fourpm_telem_t telem;
        const unsigned n = take_reply(p, p->edge_head, e, OMNI_FOURPM_TELEM_EDGES);
        if (omni_fourpm_decode_edges(e, n, &p->clock, &p->out->proto.fourpm.timing, raw, OMNI_FOURPM_TELEM_SIZE) !=
                OMNI_OK ||
            omni_fourpm_unpack_telem(raw, &telem) != OMNI_OK)
            continue;
        link_up(p, now_ms);
        event(p, OMNI_EV_FOURPM_TELEM, now_ms)->u.fourpm_telem = telem;
    }
}
#endif

/* ---- Set-up -------------------------------------------------------------------------------- */

/* The protocols a detecting port can actually use: built, allowed for its role, reachable with its
 * hardware (a capture timer, a USART that can take the polarity, a TX pin to answer polls on). */
static uint32_t detectable(const omni_port_hw_t* hw, const omni_port_config_t* c, uint8_t caps)
{
    uint32_t m = c->allowed & role_detects(c->role) & built();
    if (!(caps & OMNI_CAN_CAPTURE)) m &= ~OMNI_PROTOS_TIMER;
    uint32_t wired = 0;
    for (uint8_t q = 0; q < OMNI_UART_PROFILES; q++) {
        if (profile_wired(caps, q)) wired |= omni_uart_profile_protocols(q);
    }
    m &= ~(OMNI_PROTOS_UART & ~wired);
    if (c->role == OMNI_ROLE_SENSOR && hw->tx_pin == OMNI_NO_PIN) m &= ~OMNI_PROTO_BIT(OMNI_PROTO_IBUS_TELEM);
    return m;
}

static int check(const omni_port_hw_t* hw, const omni_port_config_t* c, uint8_t caps)
{
    if (c->role < OMNI_ROLE_RC_INPUT || c->role > OMNI_ROLE_SOURCE) return OMNI_E_ARGUMENT;
    if (c->ibus_variant != OMNI_IBUS_14CH && c->ibus_variant != OMNI_IBUS_18CH) return OMNI_E_ARGUMENT;
    if (c->fourpm_scale > OMNI_FOURPM_SCALE_MAX) return OMNI_E_ARGUMENT;
    if (c->protocol == OMNI_PROTO_NONE) {
        if (c->role == OMNI_ROLE_ACTUATOR || c->role == OMNI_ROLE_SOURCE) return OMNI_E_ARGUMENT;
        if ((c->allowed & OMNI_PROTO_BIT(OMNI_PROTO_SRXL2)) && c->srxl2_policy == OMNI_SRXL2_DEVICE &&
            hw->tx_pin == OMNI_NO_PIN)
            return OMNI_E_UNSUPPORTED;
        return detectable(hw, c, caps) ? OMNI_OK : OMNI_E_UNSUPPORTED;
    }
    if (c->protocol >= OMNI_PROTO_COUNT || !(OMNI_PROTO_BIT(c->protocol) & role_protocols(c->role) & built()))
        return OMNI_E_UNSUPPORTED;
    const uint32_t bit = OMNI_PROTO_BIT(c->protocol);
    if (bit & OMNI_PROTOS_UART) {
        if (!profile_wired(caps, profile_of(c))) return OMNI_E_UNSUPPORTED;
        const bool sends = c->role == OMNI_ROLE_SOURCE || c->role == OMNI_ROLE_SENSOR ||
                           (c->protocol == OMNI_PROTO_SRXL2 && c->srxl2_policy == OMNI_SRXL2_DEVICE);
        if (sends && hw->tx_pin == OMNI_NO_PIN) return OMNI_E_UNSUPPORTED;
    } else {
        if (!(caps & OMNI_CAN_CAPTURE)) return OMNI_E_UNSUPPORTED;
        if (c->role == OMNI_ROLE_ACTUATOR || (c->role == OMNI_ROLE_SOURCE && c->protocol == OMNI_PROTO_FOURPM)) {
            if ((bit & OMNI_PROTOS_DSHOT) && (c->rate != OMNI_DSHOT150 && c->rate != OMNI_DSHOT300 && c->rate != OMNI_DSHOT600))
                return OMNI_E_ARGUMENT;
            if ((bit & OMNI_PROTOS_DSHOT) && !(c->dshot_zero == 0U && c->dshot_one == 0U) &&
                (c->dshot_zero < 100U || c->dshot_zero >= c->dshot_one || c->dshot_one > 900U))
                return OMNI_E_ARGUMENT;
            if ((bit & (OMNI_PROTOS_DSHOT | OMNI_PROTO_BIT(OMNI_PROTO_FOURPM))) && hw->dma == 0U)
                return OMNI_E_UNSUPPORTED;
        }
    }
    return OMNI_OK;
}

static int start_output(omni_port_t* p)
{
    const omni_port_config_t* c = &p->cfg;
    (void)c;
#if OMNI_DSHOT
    if (OMNI_PROTO_BIT(c->protocol) & OMNI_PROTOS_DSHOT) {
        const bool bidir = c->protocol == OMNI_PROTO_DSHOT_BIDIR;
        int r = omni_hal_waveform_start(p->hw, 1000000U / c->rate, bidir, &p->clock);
        if (r != OMNI_OK) return r;
        const bool defaults = c->dshot_zero == 0U && c->dshot_one == 0U;
        r = omni_dshot_timing(c->rate, p->clock.hz, defaults ? OMNI_DSHOT_ZERO_DEFAULT : c->dshot_zero,
                              defaults ? OMNI_DSHOT_ONE_DEFAULT : c->dshot_one, &p->out->proto.dshot.timing);
        if (r == OMNI_OK) p->status.dshot_rate = c->rate;
        else omni_hal_waveform_stop(p->hw);
        return r;
    }
#endif
#if OMNI_FOURPM
    if (c->protocol == OMNI_PROTO_FOURPM) {
        const uint8_t scale = c->fourpm_scale ? c->fourpm_scale : OMNI_FOURPM_SCALE_DEFAULT;
        int r = omni_hal_edges_start(p->hw, true, &p->clock);
        if (r != OMNI_OK) return r;
        r = omni_fourpm_timing(p->clock.hz, scale, &p->out->proto.fourpm.timing);
        if (r != OMNI_OK) omni_hal_edges_stop(p->hw);
        return r;
    }
#endif
#if OMNI_PULSE
    if (c->protocol == OMNI_PROTO_PWM || c->protocol == OMNI_PROTO_ONESHOT125) {
        uint32_t period = c->period_us;
        if (period == 0U) period = c->protocol == OMNI_PROTO_PWM ? DEFAULT_PWM_PERIOD_US : DEFAULT_ONESHOT_PERIOD_US;
        p->cfg.period_us = period;
        return omni_hal_pulse_start(p->hw, period * 1000U, false, &p->clock);
    }
#endif
    return OMNI_E_UNSUPPORTED;
}

/* in: storage for a port that listens or has a UART, 0 in an omni_output_port_t. */
static int init(omni_port_t* p, omni_port_in_t* in, omni_port_out_t* out, const omni_port_hw_t* hw,
                const omni_port_config_t* cfg, uint32_t now_ms)
{
    omni_zero(p, sizeof(*p));
    if (hw == 0 || cfg == 0) return OMNI_E_ARGUMENT;
    p->hw = hw;
    p->cfg = *cfg;
    if (p->cfg.link_timeout_ms == 0U) p->cfg.link_timeout_ms = OMNI_LINK_TIMEOUT_MS;
    p->caps = caps_of(hw);
    const int r = check(hw, &p->cfg, p->caps);
    if (r != OMNI_OK) return r;
    p->pending_profile = 0xFF;
    if (is_timer_output(&p->cfg)) {
        omni_zero(out, sizeof(*out));
        p->out = out;
        p->edge_ticks = out->edge.ticks;
        p->edge_meta = out->edge.meta;
        p->edge_mask = OMNI_REPLY_RING - 1U;
        p->status.detection = p->last_state = OMNI_DETECT_IDENTIFIED;
        p->status.protocol = p->last_protocol = cfg->protocol;
        const int o = start_output(p);
        if (o != OMNI_OK) return o;
        p->output = 1;
    } else {
        if (!in) return OMNI_E_ARGUMENT;
        omni_zero(in, sizeof(*in));
        p->in = in;
        p->edge_ticks = in->ring.edge.ticks;
        p->edge_meta = in->ring.edge.meta;
        p->edge_mask = OMNI_EDGE_RING - 1U;
        p->in->det.ibus_variant = cfg->ibus_variant;
        p->in->det.fourpm_scale = cfg->fourpm_scale;
#if OMNI_SRXL2
        p->in->det.uart_first =
            (uint8_t)(srxl2_may_join(p) && (cfg->allowed & OMNI_PROTO_BIT(OMNI_PROTO_SRXL2)) != 0U);
#endif
        if (cfg->protocol != OMNI_PROTO_NONE) {
            omni_detect_fixed(&p->in->det, cfg->protocol, profile_of(cfg), p->caps, now_ms);
        } else {
            omni_detect_start(&p->in->det, detectable(hw, &p->cfg, p->caps), p->caps, now_ms);
        }
        p->status.detection = p->last_state = p->in->det.state;
        p->status.protocol = p->last_protocol = p->in->det.protocol;
        if (cfg->protocol != OMNI_PROTO_NONE) {
            /* A configured protocol listens (and a source can send) from here. */
            uint8_t listen, profile;
            if (omni_detect_poll(&p->in->det, now_ms, &listen, &profile)) {
                const int l = listen_to(p, listen, profile, now_ms);
                if (l != OMNI_OK && cfg->role == OMNI_ROLE_SOURCE) return l;
            }
        }
#if OMNI_SRXL2
        if (cfg->protocol == OMNI_PROTO_SRXL2 && srxl2_may_join(p)) {
            p->profile = OMNI_UART_115200;
            srxl2_start(p, false, now_ms);
        }
#endif
    }
    p->started = 1;
    return OMNI_OK;
}

int omni_port_init(omni_full_port_t* p, const omni_port_hw_t* hw, const omni_port_config_t* cfg, uint32_t now_ms)
{
    return p ? init(&p->port, &p->m.in, &p->m.out, hw, cfg, now_ms) : OMNI_E_ARGUMENT;
}

int omni_output_port_init(omni_output_port_t* p, const omni_port_hw_t* hw, const omni_port_config_t* cfg,
                          uint32_t now_ms)
{
    return p ? init(&p->port, 0, &p->out, hw, cfg, now_ms) : OMNI_E_ARGUMENT;
}

void omni_port_stop(omni_port_t* p)
{
    if (!p->started) return;
    (void)listen_to(p, OMNI_LISTEN_NONE, 0, 0);
    if (p->output) {
#if OMNI_DSHOT
        if (OMNI_PROTO_BIT(p->cfg.protocol) & OMNI_PROTOS_DSHOT) omni_hal_waveform_stop(p->hw);
#endif
#if OMNI_FOURPM
        if (p->cfg.protocol == OMNI_PROTO_FOURPM) omni_hal_edges_stop(p->hw);
#endif
#if OMNI_PULSE
        if (p->cfg.protocol == OMNI_PROTO_PWM || p->cfg.protocol == OMNI_PROTO_ONESHOT125)
            omni_hal_pulse_stop(p->hw);
#endif
        p->tx_finished = p->tx_started;
    }
    p->output = 0;
    p->started = 0;
}

void omni_port_redetect(omni_port_t* p, uint32_t now_ms)
{
    if (!p->started || !p->in) return;
    p->pending_profile = 0xFF;
    if (p->cfg.protocol != OMNI_PROTO_NONE) {
        omni_detect_fixed(&p->in->det, p->cfg.protocol, profile_of(&p->cfg), p->caps, now_ms);
    } else {
        omni_detect_start(&p->in->det, p->in->det.allowed, p->caps, now_ms);
    }
#if OMNI_SRXL2
    if (p->in->srxl2_on) {
        p->in->srxl2_on = 0;
        omni_zero(&p->in->sess, sizeof(p->in->sess));
    }
    if (p->cfg.protocol == OMNI_PROTO_SRXL2 && srxl2_may_join(p)) srxl2_start(p, false, now_ms);
#endif
    (void)listen_to(p, OMNI_LISTEN_NONE, 0, now_ms);
    omni_zero(&p->in->ch, sizeof(p->in->ch));
    p->status.link = OMNI_LINK_NONE;
}

static bool pins_clash(uint16_t a, uint16_t b)
{
    return a != OMNI_NO_PIN && b != OMNI_NO_PIN && (a >> 4) == (b >> 4);
}

static bool clash(const omni_port_t* a, const omni_port_t* b)
{
    const omni_port_hw_t* x = a->hw;
    const omni_port_hw_t* y = b->hw;
    const bool ua = uses_uart(a), ub = uses_uart(b), ta = uses_timer(a), tb = uses_timer(b);
    uint16_t pa[3] = {ua ? x->rx_pin : 0U, ua ? x->tx_pin : 0U, ta ? x->timer_pin : 0U};
    uint16_t pb[3] = {ub ? y->rx_pin : 0U, ub ? y->tx_pin : 0U, tb ? y->timer_pin : 0U};
    for (unsigned i = 0; i < 3U; i++) {
        for (unsigned j = 0; j < 3U; j++) {
            if (pins_clash(pa[i], pb[j])) return true;
        }
    }
    if (ua && ub && x->usart == y->usart) return true;
    if (ta && tb && x->timer == y->timer) {
        if (x->channel == y->channel || timebase(a) != timebase(b)) return true;
    }
    if (a->output && b->output && x->dma != 0U && x->dma == y->dma) return true;
    return false;
}

int omni_ports_check(omni_port_t* const* ports, unsigned n, unsigned* culprit)
{
    for (unsigned j = 1; j < n; j++) {
        for (unsigned i = 0; i < j; i++) {
            if (clash(ports[i], ports[j])) {
                if (culprit) *culprit = j;
                return OMNI_E_CONFLICT;
            }
        }
    }
    return OMNI_OK;
}

/* ---- Running ------------------------------------------------------------------------------- */

static void bytes(omni_port_t* p, uint32_t now_ms)
{
    if (p->rx_lost) {
        p->rx_lost = 0;
        OMNI_COUNT(p->status.rx_overruns);
    }
    for (unsigned budget = OMNI_RX_RING; budget != 0U && p->rx_tail != p->rx_head; budget--) {
        const uint16_t i = p->rx_tail % OMNI_RX_RING;
        const uint8_t b = p->in->ring.rx.byte[i];
        const uint8_t fl = p->in->ring.rx.flags[i];
        p->rx_tail++;
        if (p->listen != OMNI_LISTEN_UART) continue;
        omni_frame_t f;
        if (omni_detect_byte(&p->in->det, b, fl, now_ms, &f)) frame(p, &f, now_ms);
    }
}

static void edges(omni_port_t* p, uint32_t now_ms)
{
    if (p->edge_lost) {
        p->edge_lost = 0;
        OMNI_COUNT(p->status.edge_overruns);
    }
    const uint16_t head = p->edge_head;
    if (head != p->edge_seen) {
        p->edge_seen = head;
        p->edge_ms = now_ms;
    }
    /* However often this is polled, only time makes a line quiet: two polls within one frame must
     * not cut it in two.  Two ticks on, at least one whole millisecond has passed without an edge,
     * so a frame or reply that ends with a gap has ended. */
    const bool quiet = now_ms - p->edge_ms >= 2U;
#if OMNI_DSHOT || OMNI_FOURPM
    if (p->output) {
#if OMNI_FOURPM
        if (p->cfg.protocol == OMNI_PROTO_FOURPM && p->cfg.role == OMNI_ROLE_ACTUATOR) {
            fourpm_replies(p, now_ms);
            if (quiet && p->edge_head == head) p->edge_tail = head;     /* an incomplete one */
            return;
        }
#endif
#if OMNI_DSHOT
        if (OMNI_PROTO_BIT(p->cfg.protocol) & OMNI_PROTOS_DSHOT) {
            if (quiet) dshot_reply(p, head, now_ms);
            return;
        }
#endif
        p->edge_tail = head;                            /* no replies to listen for */
        return;
    }
#endif
    if (p->listen != OMNI_LISTEN_EDGES) {
        p->edge_tail = head;
        return;
    }
    omni_frame_t f;
    if (p->edge_tail == head) {
        if (quiet && omni_detect_quiet(&p->in->det, &p->clock, &f)) frame(p, &f, now_ms);
        return;
    }
    while (p->edge_tail != head && p->listen == OMNI_LISTEN_EDGES) {
        const omni_edge_t e = edge_at(p, p->edge_tail);
        p->edge_tail++;
        if (omni_detect_edge(&p->in->det, &p->clock, &e, &f)) frame(p, &f, now_ms);
    }
}

void omni_port_poll(omni_port_t* p, uint32_t now_ms)
{
    if (!p->started) return;
    if (!p->in) {
        edges(p, now_ms);
        if (p->status.link == OMNI_LINK_UP && (uint32_t)(now_ms - p->status.last_frame_ms) > p->cfg.link_timeout_ms) {
            p->status.link = OMNI_LINK_LOST;
            event(p, OMNI_EV_LINK, now_ms)->u.link = 0;
        }
        return;
    }
    bytes(p, now_ms);
    edges(p, now_ms);
    if (!tx_busy(p) && p->pending_profile != 0xFFU) {
        p->in->det.profile = p->pending_profile;
        (void)listen_to(p, OMNI_LISTEN_UART, p->pending_profile, now_ms);
        p->pending_profile = 0xFF;
    }
#if OMNI_SRXL2
    if (p->in->srxl2_on) {
        omni_srxl2_action_t act;
        omni_srxl2_session_poll(&p->in->sess.srxl2, now_ms, &act);
        srxl2_act(p, &act, now_ms);
    }
#endif
    /* Link timeout: identity is kept, unless the port is set to detect again and hears nothing valid
     * at all (without channels, a CRSF receiver's link statistics still say what it is). */
    if (p->status.link == OMNI_LINK_UP && (uint32_t)(now_ms - p->status.last_frame_ms) > p->cfg.link_timeout_ms) {
        p->status.link = OMNI_LINK_LOST;
        event(p, OMNI_EV_LINK, now_ms)->u.link = 0;
    }
    if (p->cfg.redetect && p->cfg.protocol == OMNI_PROTO_NONE && p->in->det.locked && p->status.link != OMNI_LINK_UP &&
        (uint32_t)(now_ms - p->in->heard_ms) > p->cfg.link_timeout_ms)
        omni_port_redetect(p, now_ms);
    {
        uint8_t listen, profile;
        if (omni_detect_poll(&p->in->det, now_ms, &listen, &profile)) (void)listen_to(p, listen, profile, now_ms);
    }
    p->status.detection = p->in->det.state;
    p->status.protocol = p->in->det.protocol;
    if (p->in->det.state != p->last_state || p->in->det.protocol != p->last_protocol) {
        p->last_state = p->in->det.state;
        p->last_protocol = p->in->det.protocol;
        omni_event_t* e = event(p, OMNI_EV_DETECTION, now_ms);
        e->u.detection.state = p->in->det.state;
        e->u.detection.protocol = p->in->det.protocol;
#if OMNI_SRXL2
        if (p->in->det.locked && p->in->det.protocol == OMNI_PROTO_SRXL2 && !p->in->srxl2_on && srxl2_may_join(p))
            srxl2_start(p, true, now_ms);
#endif
    }
}

const omni_port_status_t* omni_port_status(const omni_port_t* p)
{
    return &p->status;
}

void omni_port_channels(const omni_port_t* p, omni_channels_t* out, uint32_t* seq)
{
    if (!p->in) {
        omni_zero(out, sizeof(*out));
        if (seq) *seq = 0U;
        return;
    }
    *out = p->in->ch;
    if (seq) *seq = p->in->ch_seq;
}

uint32_t omni_port_channel_age(const omni_port_t* p, uint8_t slot, uint32_t now_ms)
{
    if (!p->in || slot >= OMNI_MAX_CHANNELS || !(p->in->ch.present & (1U << slot)))
        return 0xFFFFFFFFU;
    return now_ms - p->in->ch_ms[slot];
}

/* ---- Output -------------------------------------------------------------------------------- */

int omni_port_pulse(omni_port_t* p, uint32_t width_ns)
{
    if (!p->output || (p->cfg.protocol != OMNI_PROTO_PWM && p->cfg.protocol != OMNI_PROTO_ONESHOT125))
        return OMNI_E_STATE;
    if (width_ns >= p->cfg.period_us * 1000U) return OMNI_E_RANGE;
    omni_hal_pulse_set(p->hw, omni_ns_ticks(width_ns, p->clock.hz));
    return OMNI_OK;
}

int omni_port_dshot(omni_port_t* p, uint16_t value, bool telemetry, uint32_t now_ms)
{
#if OMNI_DSHOT
    if (!p->output || !(OMNI_PROTO_BIT(p->cfg.protocol) & OMNI_PROTOS_DSHOT)) return OMNI_E_STATE;
    if (value > 2047U) return OMNI_E_RANGE;
    const bool bidir = p->cfg.protocol == OMNI_PROTO_DSHOT_BIDIR;
    if (bidir) {
        /* The previous reply, if the application sends faster than it polls. */
        dshot_reply(p, p->edge_head, now_ms);
    }
    omni_dshot_waveform(&p->out->proto.dshot.timing, omni_dshot_frame(value, telemetry, bidir),
                        p->out->proto.dshot.compare);
    const int r = omni_hal_waveform_send(p->hw, p->out->proto.dshot.compare, 17, bidir);
    if (r != OMNI_OK) return r;
    if (bidir) {
        /* If the HAL handed over the previous reply while leaving its window, decode it. */
        dshot_reply(p, p->edge_head, now_ms);
        const uint8_t before = p->out->proto.dshot.edt.state;
        omni_edt_sent(&p->out->proto.dshot.edt, value);
        if (p->out->proto.dshot.edt.state != before) event(p, OMNI_EV_EDT, now_ms)->u.edt = p->out->proto.dshot.edt;
    }
    return OMNI_OK;
#else
    (void)p;
    (void)value;
    (void)telemetry;
    (void)now_ms;
    return OMNI_E_UNSUPPORTED;
#endif
}

int omni_port_fourpm(omni_port_t* p, const omni_fourpm_cmd_t* cmd, uint32_t now_ms)
{
#if OMNI_FOURPM
    if (!p || !cmd) return OMNI_E_ARGUMENT;
    if (!p->output || p->cfg.protocol != OMNI_PROTO_FOURPM) return OMNI_E_STATE;
    if (cmd->mode > OMNI_FOURPM_MODE_CONTROL || cmd->value > 0x0FFFU) return OMNI_E_RANGE;
    if (tx_busy(p)) return OMNI_E_BUSY;
    const bool listen_reply = p->cfg.role == OMNI_ROLE_ACTUATOR;
    if (listen_reply) {
        /* Drain any completed reply if the application sends faster than it polls. */
        fourpm_replies(p, now_ms);
        p->edge_tail = p->edge_head;
    }
    uint8_t frame_bytes[OMNI_FOURPM_CMD_SIZE];
    omni_fourpm_pack_cmd(cmd, frame_bytes);
    int r = omni_fourpm_encode_intervals(&p->out->proto.fourpm.timing, frame_bytes, OMNI_FOURPM_CMD_SIZE,
                                         p->out->proto.fourpm.intervals);
    if (r != OMNI_OK) return r;
    p->tx_started++;
    r = omni_hal_edges_send(p->hw, p->out->proto.fourpm.intervals, OMNI_FOURPM_CMD_INTERVALS,
                            listen_reply ? OMNI_FOURPM_TELEM_EDGES : 0U);
    if (r != OMNI_OK) {
        p->tx_started--;
        return r;
    }
    if (listen_reply) {
        /* If the HAL flushed a just-completed previous reply while cancelling capture, deliver it. */
        fourpm_replies(p, now_ms);
        p->edge_tail = p->edge_head;
    }
    return OMNI_OK;
#else
    (void)p;
    (void)cmd;
    (void)now_ms;
    return OMNI_E_UNSUPPORTED;
#endif
}

int omni_port_fourpm_telem(omni_port_t* p, const omni_fourpm_telem_t* telem)
{
#if OMNI_FOURPM
    if (!p || !telem) return OMNI_E_ARGUMENT;
    if (!p->output || p->cfg.role != OMNI_ROLE_SOURCE || p->cfg.protocol != OMNI_PROTO_FOURPM) return OMNI_E_STATE;
    if (telem->aux_id > 7U || telem->period_code > 0x0FFFU) return OMNI_E_RANGE;
    if (tx_busy(p)) return OMNI_E_BUSY;
    uint8_t frame_bytes[OMNI_FOURPM_TELEM_SIZE];
    omni_fourpm_pack_telem(telem, frame_bytes);
    int r = omni_fourpm_encode_intervals(&p->out->proto.fourpm.timing, frame_bytes, OMNI_FOURPM_TELEM_SIZE,
                                         p->out->proto.fourpm.intervals);
    if (r != OMNI_OK) return r;
    p->tx_started++;
    r = omni_hal_edges_send(p->hw, p->out->proto.fourpm.intervals, OMNI_FOURPM_TELEM_INTERVALS, 0U);
    if (r != OMNI_OK) p->tx_started--;
    return r;
#else
    (void)p;
    (void)telem;
    return OMNI_E_UNSUPPORTED;
#endif
}

int omni_port_send_channels(omni_port_t* p, const uint16_t* values, uint8_t n, uint8_t flags)
{
    if (p->cfg.role != OMNI_ROLE_SOURCE || !p->in) return OMNI_E_STATE;
    if (tx_busy(p)) return OMNI_E_BUSY;
    uint16_t v[18];
    for (unsigned i = 0; i < 18U; i++) v[i] = i < n ? values[i] : 0U;
    size_t len = 0;
    int r = OMNI_E_UNSUPPORTED;
    switch (p->cfg.protocol) {
#if OMNI_SBUS
    case OMNI_PROTO_SBUS:
        if (n > 16U) return OMNI_E_RANGE;
        r = omni_sbus_encode(v, flags, 0x00, p->in->tx);
        len = OMNI_SBUS_SIZE;
        break;
#endif
#if OMNI_CRSF
    case OMNI_PROTO_CRSF:
        if (n > 16U) return OMNI_E_RANGE;
        r = omni_crsf_encode_channels(OMNI_CRSF_ADDR_FC, v, p->in->tx, sizeof(p->in->tx), &len);
        break;
#endif
#if OMNI_IBUS
    case OMNI_PROTO_IBUS_RC:
        if (n > (p->cfg.ibus_variant == OMNI_IBUS_18CH ? 18U : 14U)) return OMNI_E_RANGE;
        for (unsigned i = n; i < 18U; i++) v[i] = 1500;
        r = omni_ibus_rc_encode(v, p->cfg.ibus_variant, p->in->tx);
        len = OMNI_IBUS_RC_SIZE;
        break;
#endif
#if OMNI_DSM
    case OMNI_PROTO_DSM: {
        /* 11-bit, 22 ms: up to seven channels per frame, channel IDs from 0. */
        if (n > 7U) return OMNI_E_RANGE;
        const uint8_t ids[7] = {0, 1, 2, 3, 4, 5, 6};
        r = omni_dsm_encode(0, 0xA2, OMNI_DSM_11BIT, ids, v, n, p->in->tx);
        len = OMNI_DSM_SIZE;
        break;
    }
#endif
    default:
        break;
    }
    (void)v;
    (void)flags;
    if (r != OMNI_OK) return r;
    return send_bytes(p, p->in->tx, (uint16_t)len);
}

int omni_port_send(omni_port_t* p, const uint8_t* data, uint16_t n)
{
    if (!p->in || !p->in->det.locked || !(OMNI_PROTO_BIT(p->in->det.protocol) & OMNI_PROTOS_UART))
        return OMNI_E_STATE;
    return send_bytes(p, data, n);
}

#if OMNI_SRXL2
void omni_port_srxl2_telemetry(omni_port_t* p, const uint8_t data[16])
{
    if (!p->in || !p->in->srxl2_on) return;
    omni_srxl2_session_telemetry(&p->in->sess.srxl2, data);
}
#endif

#if OMNI_IBUS
omni_ibus_sensors_t* omni_port_ibus_sensors(omni_port_t* p)
{
    if (!p->in) return 0;
#if OMNI_SRXL2
    if (p->in->srxl2_on) return 0;
#endif
    return &p->in->sess.ibus;
}
#endif

#if OMNI_ESC_TELEM
void omni_port_esc_requested(omni_port_t* p, uint8_t esc, uint32_t now_ms)
{
    if (!p->in) return;
    if (p->in->det.locked ? p->in->det.protocol != OMNI_PROTO_ESC_TELEM
                           : (p->in->det.listen != OMNI_LISTEN_UART || p->in->det.profile != OMNI_UART_115200))
        return;
    omni_esc_requested(&p->in->det.u.u115200.esc, esc, now_ms);
}
#endif

/* ---- From interrupt handlers --------------------------------------------------------------- */

void omni_port_rx_byte(omni_port_t* p, uint8_t byte, uint8_t flags)
{
    if (p->listen != OMNI_LISTEN_UART) return;
    const uint16_t head = p->rx_head;
    if ((uint16_t)(head - p->rx_tail) >= OMNI_RX_RING) {
        p->rx_lost = 1;
        p->rx_overflow = 1;
        return;
    }
    if (p->rx_overflow) {
        flags |= OMNI_RX_OVERRUN;
        p->rx_overflow = 0;
    }
    p->in->ring.rx.byte[head % OMNI_RX_RING] = byte;
    p->in->ring.rx.flags[head % OMNI_RX_RING] = flags;
    p->rx_head = (uint16_t)(head + 1U);
}

void omni_port_rx_edge(omni_port_t* p, uint32_t ticks, uint8_t level, uint8_t flags)
{
    if (p->listen != OMNI_LISTEN_EDGES && !p->output) return;
    uint16_t head = p->edge_head;
    /* After an overflow the last dropped edge goes in first, marked as a discontinuity, so that
     * the interval to this one (an idle line, often) is still measured. */
    const uint16_t need = p->edge_overflow ? 2U : 1U;
    if ((uint16_t)(head - p->edge_tail) > (uint16_t)(p->edge_mask + 1U - need)) {
        p->edge_lost = 1;
        p->edge_overflow = 1;
        p->edge_drop_ticks = ticks;
        p->edge_drop_level = level;
        p->edge_drop_flags = flags;
        return;
    }
    if (p->edge_overflow) {
        p->edge_ticks[head & p->edge_mask] = p->edge_drop_ticks;
        p->edge_meta[head & p->edge_mask] =
            (uint8_t)(p->edge_drop_level | (unsigned)(p->edge_drop_flags | OMNI_EDGE_DISCONTINUITY) << 1);
        head++;
        p->edge_overflow = 0;
    }
    p->edge_ticks[head & p->edge_mask] = ticks;
    p->edge_meta[head & p->edge_mask] = (uint8_t)(level | (unsigned)flags << 1);
    p->edge_head = (uint16_t)(head + 1U);
}

void omni_port_tx_done(omni_port_t* p)
{
    p->tx_finished = p->tx_started;
}

#endif /* OMNI_PORTS */
