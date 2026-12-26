/*
 * Ports: one connector each, with a role, a protocol (configured, or detected among those
 * allowed), the session that protocol needs, and the application's view of what arrived.
 *
 *     static omni_full_port_t rcin;                                  // board_rcin_hw.user = &rcin.port
 *     omni_port_config_t cfg = omni_port_defaults(OMNI_ROLE_RC_INPUT);
 *     omni_port_init(&rcin, &board_rcin_hw, &cfg, now_ms);          // validates; no output yet
 *     ...
 *     void USART6_IRQHandler(void) { omni_stm32_uart_irq(6); }      // the HAL feeds the port
 *     ...
 *     omni_port_poll(&rcin.port, now_ms);                            // often: 1 kHz or more
 *     omni_event_t ev;
 *     while (omni_port_event(&rcin.port, &ev)) { ... }
 *
 * Interrupt handlers call omni_port_rx_byte(), omni_port_rx_edge() and omni_port_tx_done(); all
 * else runs in one thread (the one calling omni_port_poll()).  The port answers buses
 * (SRXL2 device, iBUS sensor) from omni_port_poll(), so its latency bounds the reply time:
 * SRXL2 and iBUS masters wait a few milliseconds for an answer.
 *
 * Transmission follows docs/design.md: an observer never transmits; a receiver input answers only
 * an SRXL2 master, and only with the SRXL2 device policy; announcing to an SRXL2 bus needs SRXL2
 * configured as the port's protocol; a sensor answers polls only once its bus is identified;
 * actuator protocols are always configured, never detected.  No detection result starts output.
 */
#ifndef OMNI_PORT_H
#define OMNI_PORT_H

#include "omni.h"
#include "detect.h"
#include "omni_hal.h"

#if OMNI_PORTS

/* ---- Configuration ------------------------------------------------------------------------- */

enum {
    OMNI_VARIANT_DEFAULT = 0,
    OMNI_VARIANT_SBUS_FAST = 1,     /* 200000 baud SBUS */
    OMNI_VARIANT_CRSF_ELRS = 1,     /* 420000 baud CRSF (ExpressLRS) */
};

typedef struct {
    uint8_t role;              /* OMNI_ROLE_* */
    uint8_t protocol;          /* OMNI_PROTO_*: configured; OMNI_PROTO_NONE: detect among allowed */
    uint8_t variant;           /* OMNI_VARIANT_* for SBUS and CRSF */
    uint8_t ibus_variant;      /* OMNI_IBUS_14CH (default) or OMNI_IBUS_18CH: not detectable */
    uint32_t allowed;          /* detection's candidates, OMNI_PROTO_BIT mask (the role's default) */
    uint16_t rate;             /* DShot output: 150, 300 or 600 */
    uint16_t dshot_zero;       /* DShot output pulse widths, per mille of the bit (OMNI_DSHOT_ZERO_* and */
    uint16_t dshot_one;        /* _ONE_*, src/dshot.h); both 0: the defaults */
    uint32_t period_us;        /* PWM and OneShot125 output period */
    uint8_t fourpm_scale;        /* 4PM timing scale: 0 or 1 = Standard 4PM, 2..16 = scaled */
    uint8_t srxl2_policy;      /* OMNI_SRXL2_PASSIVE, or OMNI_SRXL2_DEVICE to join as srxl2_id */
    uint8_t srxl2_id;          /* device ID: high nibble the type, low nibble the unit */
    uint32_t srxl2_uid;
    uint16_t link_timeout_ms;  /* no valid frame (RC input: none with channels) for this long: link lost */
    uint8_t redetect;          /* detect again after a lost link, once nothing valid is heard either
                                * (configured protocols never do) */
} omni_port_config_t;

/* The defaults for a role: the role's candidate protocols, passive SRXL2, the usual timeouts. */
omni_port_config_t omni_port_defaults(uint8_t role);

/* ---- Events -------------------------------------------------------------------------------- */

enum {
    OMNI_EV_NONE = 0,
    OMNI_EV_DETECTION = 1,     /* u.detection: detection state or protocol changed */
    OMNI_EV_LINK = 2,          /* u.link: valid frames (an RC input: channels) started, or stopped for
                                * the link timeout */
    OMNI_EV_CHANNELS = 3,      /* channel values arrived: omni_port_channels() */
    OMNI_EV_CRSF_LINK = 4,     /* u.crsf_link */
    OMNI_EV_CRSF_BATTERY = 5,  /* u.crsf_battery */
    OMNI_EV_CRSF_GPS = 6,      /* u.crsf_gps */
    OMNI_EV_CRSF_ATTITUDE = 7, /* u.crsf_attitude */
    OMNI_EV_CRSF_OTHER = 8,    /* u.crsf_type: a valid frame of another type (not kept) */
    OMNI_EV_ESC_TELEM = 9,     /* u.esc: KISS / BLHeli_32 UART telemetry */
    OMNI_EV_DSHOT = 10,        /* u.dshot: a command received (consumer, observer) */
    OMNI_EV_DSHOT_TELEM = 11,  /* u.dshot_telem: a bidirectional reply to our command */
    OMNI_EV_EDT = 12,          /* u.edt: EDT negotiation changed state */
    OMNI_EV_PULSE = 13,        /* u.pulse: a PWM or OneShot125 pulse (also in the channels) */
    OMNI_EV_SRXL2 = 14,        /* u.srxl2: our device session changed (joined, baud) */
    OMNI_EV_HAL_ERROR = 15,    /* u.result: the HAL refused a configuration */
    OMNI_EV_OVERRUN = 16,      /* u.lost: events dropped because the queue was full */
    OMNI_EV_FOURPM_CMD = 17,     /* u.fourpm_cmd: a 4PM command received (consumer, observer) */
    OMNI_EV_FOURPM_TELEM = 18,   /* u.fourpm_telem: a 4PM telemetry reply (actuator, observer) */
};

typedef struct {
    uint8_t type;              /* OMNI_EV_* */
    uint8_t protocol;
    uint32_t time_ms;
    union {
        struct {
            uint8_t state;     /* OMNI_DETECT_* */
            uint8_t protocol;
        } detection;
        uint8_t link;          /* 1 up, 0 lost */
        omni_crsf_link_t crsf_link;
        omni_crsf_battery_t crsf_battery;
        omni_crsf_gps_t crsf_gps;
        omni_crsf_attitude_t crsf_attitude;
        uint8_t crsf_type;
        omni_esc_telem_t esc;
        omni_dshot_rx_frame_t dshot;
        omni_dshot_telem_t dshot_telem;
        omni_edt_t edt;
        omni_pulse_t pulse;
        omni_fourpm_cmd_t fourpm_cmd;
        omni_fourpm_telem_t fourpm_telem;
        struct {
            uint8_t master;    /* 0 until a master has addressed us */
            uint32_t baud;
        } srxl2;
        int result;
        uint32_t lost;
    } u;
} omni_event_t;

/* ---- The port ------------------------------------------------------------------------------ */

enum { OMNI_LINK_NONE = 0, OMNI_LINK_UP = 1, OMNI_LINK_LOST = 2 };

typedef struct {
    uint8_t detection;         /* OMNI_DETECT_* */
    uint8_t protocol;          /* identified or configured; the leading candidate while detecting */
    uint8_t link;              /* OMNI_LINK_*; an RC input's follows its channels, not telemetry */
    uint8_t failsafe;          /* OMNI_UNAVAILABLE / OMNI_NO / OMNI_YES, from the last frame */
    uint8_t frame_lost;        /* likewise */
    uint32_t baud;             /* the UART's rate, 0 when not listening with it */
    uint16_t dshot_rate;       /* recognised or configured */
    uint32_t last_frame_ms;
    uint32_t frames;
    uint32_t rx_overruns;      /* bytes lost between interrupt and poll */
    uint32_t edge_overruns;
} omni_port_status_t;

/* A port's storage is in two parts: omni_port_t, which every port has and every function takes, and
 * the state its use needs, one of the two below.  Their fields are the port layer's own; declare
 * one of the types that hold both, omni_full_port_t or omni_output_port_t. */

/* A port that listens (RC input, consumer, sensor, observer) or sends on a UART. */
typedef struct {
    union {
        struct {
            uint8_t byte[OMNI_RX_RING];
            uint8_t flags[OMNI_RX_RING];
        } rx;
        struct {
            uint32_t ticks[OMNI_EDGE_RING];
            uint8_t meta[OMNI_EDGE_RING];
        } edge;
    } ring;
    omni_detect_t det;
    /* channels: the latest value of each slot and when it came */
    omni_channels_t ch;
    uint32_t ch_ms[OMNI_MAX_CHANNELS];
    uint32_t ch_seq;
    uint32_t heard_ms;         /* the last valid frame of any kind */
#if OMNI_SRXL2
    uint8_t srxl2_on;
    uint8_t srxl2_master;      /* as last reported */
#endif
#if OMNI_SRXL2 || OMNI_IBUS
    union {
#if OMNI_SRXL2
        omni_srxl2_session_t srxl2;
#endif
#if OMNI_IBUS
        omni_ibus_sensors_t ibus;
#endif
    } sess;
#endif
    uint8_t tx[OMNI_TX_BUFFER];
} omni_port_in_t;

/* A timer output: PWM, OneShot125, DShot or 4PM. */
#define OMNI_REPLY_RING 32             /* a power of two: one bidirectional reply is up to 22 edges */
typedef struct {
    union {
#if OMNI_DSHOT
        struct {
            omni_dshot_timing_t timing;
            omni_edt_t edt;
            uint16_t compare[17];
        } dshot;
#endif
#if OMNI_FOURPM
        struct {
            omni_fourpm_timing_t timing;
            uint32_t intervals[OMNI_FOURPM_MAX_INTERVALS];
        } fourpm;
#endif
        uint8_t none;
    } proto;
    struct {
        uint32_t ticks[OMNI_REPLY_RING];
        uint8_t meta[OMNI_REPLY_RING];
    } edge;
} omni_port_out_t;

typedef struct omni_port {
    const omni_port_hw_t* hw;
    omni_port_config_t cfg;
    omni_port_in_t* in;        /* one of these two, by what the port is configured as */
    omni_port_out_t* out;
    uint8_t caps;
    uint8_t started;
    volatile uint8_t listen;   /* OMNI_LISTEN_* applied to the hardware (read by RX ISRs) */
    uint8_t profile;
    volatile uint8_t output;   /* a timer output (PWM, DShot, 4PM) is running (read by edge ISR) */
    uint8_t last_state, last_protocol;
    uint8_t pending_profile;   /* UART profile to change to once the reply in flight has gone */
    uint8_t tx_started;        /* sends started (poll) ... */
    volatile uint8_t tx_finished;  /* ... and finished (interrupt) */
    omni_port_status_t status;
    omni_clock_t clock;
    /* interrupt to poll: UART byte ring and timer edge ring are mutually exclusive by listen mode */
    volatile uint16_t rx_head, rx_tail;
    volatile uint8_t rx_lost;  /* set by the interrupt, cleared by the poll */
    uint8_t rx_overflow;       /* the interrupt's: flag the next byte */
    volatile uint16_t edge_head, edge_tail;
    volatile uint8_t edge_lost;
    uint8_t edge_overflow;     /* edges were dropped; the last one is kept to time the next from */
    uint8_t edge_drop_level, edge_drop_flags;
    uint32_t edge_drop_ticks;
    uint32_t* edge_ticks;      /* the edge ring, in the state below ... */
    uint8_t* edge_meta;        /* ... level, and flags << 1 */
    uint16_t edge_mask;
    uint16_t edge_seen;        /* edge_head as the poll last saw it, and when it last had moved */
    uint32_t edge_ms;
    /* events to the application */
    uint8_t ev_head, ev_tail;
    uint32_t ev_lost;
    omni_event_t events[OMNI_EVENT_QUEUE];
} omni_port_t;

/* A port for any role.  Everything but omni_port_init() takes &x.port, and so do the hardware's
 * user field and the interrupt handlers. */
typedef struct {
    omni_port_t port;          /* first: &x and &x.port are one address */
    union {
        omni_port_in_t in;
        omni_port_out_t out;
    } m;
} omni_full_port_t;

/* A port that only drives a timer output: an actuator (a motor or a servo) or a 4PM source.  Well
 * under half the size, and used the same way. */
typedef struct {
    omni_port_t port;
    omni_port_out_t out;
} omni_output_port_t;

/* Validate the configuration against the hardware and set the port up.  Outputs (actuator, source)
 * and a configured protocol's listening start here; detection starts at the first omni_port_poll().
 * OMNI_E_UNSUPPORTED when the role cannot use the protocol or the wiring cannot carry it,
 * OMNI_E_ARGUMENT for a bad configuration, or one an omni_output_port_t has no state for. */
int omni_port_init(omni_full_port_t* p, const omni_port_hw_t* hw, const omni_port_config_t* cfg, uint32_t now_ms);
int omni_output_port_init(omni_output_port_t* p, const omni_port_hw_t* hw, const omni_port_config_t* cfg,
                          uint32_t now_ms);
void omni_port_stop(omni_port_t* p);

/* A set of ports may not share pins, USARTs, timer channels or DMA routes, and ports on one timer
 * must agree on its timebase.  OMNI_E_CONFLICT names the second port of the first clash in
 * *culprit.  Call it once every port is initialised, before enabling interrupts or sending: a port
 * that is not initialised yet names no resources, so it always passes. */
int omni_ports_check(omni_port_t* const* ports, unsigned n, unsigned* culprit);

/* Drain what the interrupts delivered, run sessions and the detector, queue events. */
void omni_port_poll(omni_port_t* p, uint32_t now_ms);

bool omni_port_event(omni_port_t* p, omni_event_t* out);
const omni_port_status_t* omni_port_status(const omni_port_t* p);
/* The latest value of every slot (present marks slots ever received since the link came up) and
 * the time each arrived; *seq increments with every frame. */
void omni_port_channels(const omni_port_t* p, omni_channels_t* out, uint32_t* seq);
/* Milliseconds since slot last arrived, or 0xFFFFFFFF if it never has. */
uint32_t omni_port_channel_age(const omni_port_t* p, uint8_t slot, uint32_t now_ms);
/* Discard identity and evidence and detect again (configured protocols: restart the session). */
void omni_port_redetect(omni_port_t* p, uint32_t now_ms);

/* ---- Output -------------------------------------------------------------------------------- */

/* Actuator, PWM or OneShot125: the next pulse's width. */
int omni_port_pulse(omni_port_t* p, uint32_t width_ns);
/* Actuator, DShot: one frame (value 0 stop, 1..47 commands, 48..2047 throttle).  Bidirectional
 * ports then listen for the reply, which arrives as OMNI_EV_DSHOT_TELEM. */
int omni_port_dshot(omni_port_t* p, uint16_t value, bool telemetry, uint32_t now_ms);
/* Actuator or source, 4PM: send one 3-byte command frame.  On an actuator port, listens for the
 * 4-byte telemetry reply, which arrives as OMNI_EV_FOURPM_TELEM. */
int omni_port_fourpm(omni_port_t* p, const omni_fourpm_cmd_t* cmd, uint32_t now_ms);
/* Source, 4PM: send one 4-byte telemetry frame. */
int omni_port_fourpm_telem(omni_port_t* p, const omni_fourpm_telem_t* telem);
/* Source: channel values in the protocol's own encoding (SBUS, CRSF: 172..1811 nominal; iBUS:
 * microseconds; DSM: 11-bit).  flags: SBUS flag byte. */
int omni_port_send_channels(omni_port_t* p, const uint16_t* values, uint8_t n, uint8_t flags);
/* Any role but observer, on an identified UART protocol: bytes as they are (CRSF telemetry to a
 * receiver, for instance).  OMNI_E_BUSY while the previous send is in progress. */
int omni_port_send(omni_port_t* p, const uint8_t* data, uint16_t n);

/* Sessions' prepared answers: never assembled while a master waits.  omni_port_ibus_sensors()
 * returns NULL on timer-output ports or while an SRXL2 session is active on the port. */
#if OMNI_SRXL2
void omni_port_srxl2_telemetry(omni_port_t* p, const uint8_t data[16]);
#endif
#if OMNI_IBUS
omni_ibus_sensors_t* omni_port_ibus_sensors(omni_port_t* p);
#endif
#if OMNI_ESC_TELEM
/* The application asked ESC esc for UART telemetry (DShot telemetry bit) on another port. */
void omni_port_esc_requested(omni_port_t* p, uint8_t esc, uint32_t now_ms);
#endif

/* ---- From interrupt handlers --------------------------------------------------------------- */

void omni_port_rx_byte(omni_port_t* p, uint8_t byte, uint8_t flags);
void omni_port_rx_edge(omni_port_t* p, uint32_t ticks, uint8_t level, uint8_t flags);
void omni_port_tx_done(omni_port_t* p);

#endif /* OMNI_PORTS */
#endif /* OMNI_PORT_H */
