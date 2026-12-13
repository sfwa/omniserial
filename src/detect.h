/*
 * The receive engine: every enabled codec's parser and recogniser, the evidence that identifies a
 * protocol, and the passive detector's listening schedule.  No hardware: the port layer applies
 * the listening mode it asks for and feeds it bytes and edges.
 *
 * The detector never transmits.  It listens in two ways, because a pin is routed to one
 * peripheral at a time: capturing edges with a timer (pulse protocols, DShot, and the bit time and
 * idle level of UART traffic), and receiving with the UART at one configuration at a time.  Edge
 * timing names a UART configuration when it can; otherwise the allowed configurations are tried in
 * turn, 115200 baud (SRXL2 start-up, iBUS, DSM) most often.
 *
 * Evidence (docs/design.md, Passive acquisition): a protocol is IDENTIFIED when it has its
 * threshold of valid frames and no other protocol has half of its own; AMBIGUOUS while two do.
 * Repeated identical frames and failsafe frames count.  Once identified, the detector stops moving
 * and keeps the identity: silence is a lost link, not a different protocol (omni_detect_start()
 * again to re-detect).
 */
#ifndef OMNI_DETECT_H
#define OMNI_DETECT_H

#include "omni.h"
#include "crsf.h"
#include "dsm.h"
#include "dshot.h"
#include "esc_telem.h"
#include "fourpm.h"
#include "ibus.h"
#include "pulse.h"
#include "sbus.h"
#include "srxl2.h"

/* UART configurations the detector can listen with. */
enum {
    OMNI_UART_SBUS = 0,        /* 100000 8E2 inverted */
    OMNI_UART_SBUS_FAST = 1,   /* 200000 8E2 inverted */
    OMNI_UART_115200 = 2,      /* iBUS, DSM, SRXL2 start, ESC telemetry */
    OMNI_UART_125000 = 3,      /* DSM at Spektrum's rate */
    OMNI_UART_400000 = 4,      /* SRXL2 once negotiated */
    OMNI_UART_CRSF = 5,        /* 416666 (accepts ExpressLRS's 420000) */
    OMNI_UART_ELRS = 6,        /* 420000, when configured (not scanned) */
    OMNI_UART_PROFILES = 7,
};

extern const omni_uart_config_t omni_uart_profiles[OMNI_UART_PROFILES];
/* Protocols each profile can carry (OMNI_PROTO_BIT mask). */
uint32_t omni_uart_profile_protocols(uint8_t profile);

/* Detection state. */
enum {
    OMNI_DETECT_UNKNOWN = 0,   /* nothing valid heard */
    OMNI_DETECT_CANDIDATE = 1, /* valid frames, short of the threshold */
    OMNI_DETECT_IDENTIFIED = 2,
    OMNI_DETECT_AMBIGUOUS = 3, /* two protocols both have evidence */
    OMNI_DETECT_LOST = 4,      /* identified, then silent for longer than the link timeout */
};

/* What the detector wants the hardware to do. */
enum { OMNI_LISTEN_NONE = 0, OMNI_LISTEN_EDGES = 1, OMNI_LISTEN_UART = 2 };

/* A decoded frame from the engine. */
enum {
    OMNI_FRAME_NONE = 0,
    OMNI_FRAME_CHANNELS = 1,   /* ch */
    OMNI_FRAME_CRSF = 2,       /* crsf (any CRSF frame; channels also give OMNI_FRAME_CHANNELS) */
    OMNI_FRAME_IBUS_POLL = 3,  /* ibus */
    OMNI_FRAME_IBUS_REPLY = 4, /* ibus */
    OMNI_FRAME_SRXL2 = 5,      /* srxl2: a CRC-valid packet (channels also give OMNI_FRAME_CHANNELS) */
    OMNI_FRAME_ESC = 6,        /* esc */
    OMNI_FRAME_DSHOT = 7,      /* dshot */
    OMNI_FRAME_PULSE = 8,      /* pulse (PWM, OneShot125) */
    OMNI_FRAME_FOURPM_CMD = 9,   /* fourpm (command frame, 3 bytes) */
    OMNI_FRAME_FOURPM_TELEM = 10,/* fourpm (telemetry reply, 4 bytes) */
};

typedef struct {
    uint8_t kind;              /* OMNI_FRAME_* */
    uint8_t protocol;
    uint8_t checks;            /* OMNI_CHECK_* the format offers ... */
    uint8_t passed;            /* ... and this frame passed */
    omni_channels_t ch;
    union {
        omni_crsf_frame_t crsf;
        omni_ibus_packet_t ibus;
        struct {
            const uint8_t* packet;
            uint8_t length;
        } srxl2;
        omni_esc_telem_t esc;
        omni_dshot_rx_frame_t dshot;
        omni_pulse_t pulse;
        omni_fourpm_rx_frame_t fourpm;
    } u;
} omni_frame_t;

typedef struct {
    uint32_t allowed;          /* protocols that may be recognised */
    uint8_t caps;              /* OMNI_CAN_* */
    uint8_t state;             /* OMNI_DETECT_* */
    uint8_t protocol;          /* the identified (or leading candidate) protocol */
    uint8_t profile;           /* UART profile in use or identified */
    uint8_t listen;            /* OMNI_LISTEN_* in use */
    uint8_t locked;            /* identified: listening no longer moves */
    uint8_t next_profile;      /* scan position */
    uint8_t suggested;         /* profile named by edge timing, or 0xFF */
    uint8_t ibus_variant;      /* OMNI_IBUS_14CH unless configured (it cannot be detected) */
    uint8_t fourpm_scale;        /* 0 or 1: Standard 4PM; 2..16: scaled profile */
    uint8_t uart_first;        /* start at the first UART profile, not edges (an SRXL2 device must
                                  hear a master's start-up handshakes at 115200) */
    uint16_t dshot_rate;
    uint32_t since;            /* ms: current listening mode started */
    uint32_t pending;          /* header-less frames waiting for the gap that shows they were whole */
    uint16_t evidence[OMNI_PROTO_COUNT];
    /* Mutually exclusive parser state for the active listening mode / UART profile. */
    union {
#if OMNI_SBUS
        omni_sbus_parser_t sbus;
#endif
#if OMNI_CRSF
        omni_crsf_parser_t crsf;
#endif
#if OMNI_IBUS || OMNI_DSM || OMNI_SRXL2 || OMNI_ESC_TELEM
        /* 115200 (and 125k DSM / 400k SRXL2): protocols that share a UART profile */
        struct {
#if OMNI_IBUS
            omni_ibus_parser_t ibus;
#endif
#if OMNI_DSM
            omni_dsm_parser_t dsm;
            omni_dsm_resolver_t dsm_res;
#endif
#if OMNI_SRXL2
            omni_srxl2_parser_t srxl2;
#endif
#if OMNI_ESC_TELEM
            omni_esc_parser_t esc;
#endif
        } u115200;
#endif
        /* Edge capture: pulse / PPM / DShot / 4PM recognisers plus UART bit timing */
        struct {
#if OMNI_PULSE
            omni_pulse_rx_t pulse;
            omni_ppm_rx_t ppm[2];      /* measured from rising, from falling edges */
            uint32_t pulse_period_ns;
            uint8_t pulse_kind;        /* OMNI_PROTO_PWM or ONESHOT125 once seen */
            uint8_t pulse_inverted;
            uint8_t pulse_prev_ok;     /* the last pulse had a plausible period */
#endif
#if OMNI_DSHOT
            omni_dshot_rx_t dshot;
#endif
#if OMNI_FOURPM
            omni_fourpm_rx_t fourpm;
#endif
            uint32_t bit_min_ns[2];    /* two shortest intervals between edges */
            uint16_t bit_edges;
            uint8_t idle_level;        /* level during the longest interval seen */
            uint32_t idle_longest_ns;
            uint32_t last_edge;
            uint8_t have_edge;
        } edge;
    } u;
} omni_detect_t;

/* Begin (or restart) detection: allowed protocols, the wire's capabilities. */
void omni_detect_start(omni_detect_t* d, uint32_t allowed, uint8_t caps, uint32_t now_ms);
/* Begin already identified (a configured protocol): no scanning, evidence not needed. */
void omni_detect_fixed(omni_detect_t* d, uint8_t protocol, uint8_t profile, uint8_t caps, uint32_t now_ms);

/* Feed traffic.  Each returns true with *out set when a frame completed. */
bool omni_detect_byte(omni_detect_t* d, uint8_t byte, uint8_t flags, uint32_t now_ms, omni_frame_t* out);
bool omni_detect_edge(omni_detect_t* d, const omni_clock_t* c, const omni_edge_t* e, omni_frame_t* out);
/* Edge recognisers whose frames end with a quiet line (DShot, 4PM, PPM) need to hear it. */
bool omni_detect_quiet(omni_detect_t* d, const omni_clock_t* c, omni_frame_t* out);

/* Identify protocol now, listening as it is (an SRXL2 handshake to answer at once). */
void omni_detect_lock(omni_detect_t* d, uint8_t protocol);

/* Advance the schedule.  True when the listening mode should change: *listen and *profile name it.
 * Detection state changes are visible in d->state. */
bool omni_detect_poll(omni_detect_t* d, uint32_t now_ms, uint8_t* listen, uint8_t* profile);

#endif /* OMNI_DETECT_H */
