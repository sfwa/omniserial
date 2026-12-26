/*
 * DShot150/300/600, bidirectional DShot and extended DShot telemetry (EDT).
 *
 * Command frame, 16 bits MSB first: 11-bit value, telemetry-request bit, 4-bit checksum (XOR of the
 * three nibbles above it; inverted for bidirectional DShot).  Value 0 is stop, 1-47 are commands,
 * 48-2047 throttle.  The telemetry bit asks for UART telemetry; it does not switch on bidirectional
 * signalling.  Each bit is a pulse of nominally 37.5 % (0) or 75 % (1) of the bit time; what is
 * sent is configurable (OMNI_DSHOT_ZERO_* below), 35 % and 70 % by default.  Ordinary DShot idles
 * low with high pulses, bidirectional DShot idles high with low pulses.
 *
 * Bidirectional reply, about 30 us after the command: 21 bits at 5/4 of the command bit rate, the
 * line idling high.  The 16-bit payload (12-bit value, checksum such that the four nibbles XOR to
 * 0xF) is GCR coded nibble by nibble to 20 bits, then sent as transitions: a 1 is a level change.
 * The first bit is a fall from idle.
 *
 * The 12-bit value is eeem mmmm mmmm: an eRPM period of m << e microseconds, or, once EDT is
 * enabled, an extended frame when bit 8 is 0 and the exponent is not 0 (EDT specification 2.1.1).
 * EDT is enabled by command 13 sent six times; the ESC answers 1110 vvvv vvvv with its version.
 * Command 14 six times disables it; the answer is 0xEFF.
 */
#ifndef OMNI_DSHOT_H
#define OMNI_DSHOT_H

#include "omni.h"

enum { OMNI_DSHOT150 = 150, OMNI_DSHOT300 = 300, OMNI_DSHOT600 = 600 };

#define OMNI_DSHOT_CMD_EDT_ENABLE 13U
#define OMNI_DSHOT_CMD_EDT_DISABLE 14U
#define OMNI_DSHOT_MIN_THROTTLE 48U

/* Pulse widths sent, per mille of the bit (omni_port_config_t.dshot_zero and dshot_one).  ESC
 * firmware decodes them against fixed thresholds of its own, so the widths that work depend on it:
 *
 *   DEFAULT       350, 700   Betaflight's (7/20, 14/20 of the bit).  BLHeli_S and Bluejay need a zero
 *                            this short at DShot600: disarmed, they time the pulse with their 24.5 MHz
 *                            clock and read a 1 from 16 counts (653 ns), so a 625 ns zero (15.3
 *                            counts) reads as 15 or 16 by phase and most frames fail their checksum.
 *                            Verified with Bluejay 0.21.1-RC1 (EFM8BB51), plain and bidirectional.
 *   SPEC          375, 750   The DShot description's 625 / 1250 ns at DShot600, and ArduPilot's
 *                            default for BLHeli_32, AM32 and KISS ESCs.  Bluejay 0.21.1-RC1 does not
 *                            arm on it at DShot600 (it does at DShot300, where the margin doubles).
 *   ARDUPILOT_S   364, 727   ArduPilot's widths for BLHeli_S ESCs (4/11, 8/11).
 *
 * A configuration may give others: the zero from 10 % to below the one, the one up to 90 %. */
#define OMNI_DSHOT_ZERO_DEFAULT 350U
#define OMNI_DSHOT_ONE_DEFAULT 700U
#define OMNI_DSHOT_ZERO_SPEC 375U
#define OMNI_DSHOT_ONE_SPEC 750U
#define OMNI_DSHOT_ZERO_ARDUPILOT_S 364U
#define OMNI_DSHOT_ONE_ARDUPILOT_S 727U

/* ---- Command frames ------------------------------------------------------------------------ */

uint16_t omni_dshot_frame(uint16_t value, bool telemetry, bool bidir);

enum { OMNI_DSHOT_STOP = 0, OMNI_DSHOT_COMMAND = 1, OMNI_DSHOT_THROTTLE = 2 };

typedef struct {
    uint16_t value;            /* 0..2047 */
    uint8_t telemetry;
    uint8_t kind;              /* OMNI_DSHOT_STOP / _COMMAND / _THROTTLE */
} omni_dshot_cmd_t;

/* OMNI_E_RANGE if the checksum is wrong for that convention. */
int omni_dshot_unpack(uint16_t frame, bool bidir, omni_dshot_cmd_t* out);

/* Ticks per bit and pulse widths at a timer clock. */
typedef struct {
    uint16_t bit, zero, one;
} omni_dshot_timing_t;

/* zero and one in per mille of the bit (OMNI_DSHOT_ZERO_* / _ONE_*); OMNI_E_ARGUMENT outside
 * 100 <= zero < one <= 900. */
int omni_dshot_timing(uint16_t rate, uint32_t timer_hz, uint16_t zero, uint16_t one, omni_dshot_timing_t* out);
/* Compare values for a PWM channel loaded by DMA at each update: 16 pulses then 0 (no pulse) so
 * the line stays idle after the frame.  Polarity (bidirectional inversion) is the timer's. */
void omni_dshot_waveform(const omni_dshot_timing_t* t, uint16_t frame, uint16_t out[17]);

/* Receiving commands from edges (an ESC, or an observer).  The rate is recognised from the bit
 * period (within 12 %), the polarity from the idle level before a frame; a frame is 16 pulses of
 * 37.5 % or 75 % (each within 12.5 % of a bit) followed by a gap of more than two bit times.  The
 * first frame after a reset or a discontinuity is used only to find the gap. */
typedef struct {
    uint16_t frame;
    uint16_t rate;             /* OMNI_DSHOT150/300/600 */
    uint8_t inverted;          /* idle high: bidirectional signalling */
    uint8_t checksum_ok;       /* for the convention the polarity implies */
    omni_dshot_cmd_t cmd;
} omni_dshot_rx_frame_t;

typedef struct {
    uint32_t base;             /* ticks of the frame's first leading edge */
    uint32_t second, latest;   /* leading edges of the second and the latest pulse, from base */
    uint16_t width[16];        /* ticks, saturating */
    uint32_t last;             /* ticks of the previous edge */
    uint8_t pulses;
    uint8_t active;            /* level of a pulse: 1 for ordinary DShot, 0 for bidirectional */
    uint8_t in_pulse;
    uint8_t synced;            /* a gap has been seen: edges are at known alignment */
    uint8_t have_last;
#if OMNI_DIAGNOSTICS
    omni_diag_t diag;
#endif
} omni_dshot_rx_t;

void omni_dshot_rx_reset(omni_dshot_rx_t* r);
/* Feed edges in order.  A frame completes when the gap after its 16th pulse is seen, so call
 * omni_dshot_rx_idle() when the line has been quiet (or feed the next frame's first edge). */
bool omni_dshot_rx_edge(omni_dshot_rx_t* r, const omni_clock_t* c, const omni_edge_t* e, omni_dshot_rx_frame_t* out);
bool omni_dshot_rx_idle(omni_dshot_rx_t* r, const omni_clock_t* c, omni_dshot_rx_frame_t* out);

/* ---- Bidirectional replies ----------------------------------------------------------------- */

/* The 21 line levels of a reply, first bit in bit 20 (always 0: the fall from idle). */
uint32_t omni_dshot_reply_levels(uint16_t value12);
/* From 21 levels (bit 20 first) back to the 12-bit value: OMNI_E_RANGE on a GCR or checksum error. */
int omni_dshot_reply_unpack(uint32_t levels, uint16_t* value12);
/* From captured edges of one reply, starting with the falling edge that begins it.  bit_ticks is
 * the reply bit time (4/5 of the command bit time) in capture ticks. */
int omni_dshot_reply_decode(const omni_edge_t* edges, unsigned n, const omni_clock_t* c, uint32_t bit_ticks,
                            uint16_t* value12);

enum {
    OMNI_DSHOT_ERPM = 0,
    OMNI_DSHOT_TEMPERATURE = 1,    /* degrees C */
    OMNI_DSHOT_VOLTAGE = 2,        /* 0.25 V */
    OMNI_DSHOT_CURRENT = 3,        /* A */
    OMNI_DSHOT_DEBUG1 = 4,
    OMNI_DSHOT_DEBUG2 = 5,
    OMNI_DSHOT_STRESS = 6,
    OMNI_DSHOT_STATUS = 7,         /* also the EDT version (after enable) and disable answers */
};

typedef struct {
    uint8_t type;              /* OMNI_DSHOT_* */
    uint16_t value;            /* eRPM: period in us (0 stopped, saturating at 65535); else 8 bits */
} omni_dshot_telem_t;

/* Classify a 12-bit reply.  Before EDT is confirmed every value is an eRPM period. */
void omni_dshot_telem(uint16_t value12, bool edt, omni_dshot_telem_t* out);
/* eRPM / 100 from a period in us (0 when stopped). */
uint32_t omni_dshot_erpm(uint16_t period_us);
/* An ESC's encoders: a normalised eRPM period (65535 or more: stopped), and an EDT frame. */
uint16_t omni_dshot_encode_period(uint32_t period_us);
uint16_t omni_dshot_encode_edt(uint8_t type, uint8_t value);

/* EDT negotiation as the FC sees it: requested, confirmed and the version, kept separately from
 * whether bidirectional replies arrive at all. */
enum { OMNI_EDT_OFF = 0, OMNI_EDT_REQUESTED = 1, OMNI_EDT_ON = 2, OMNI_EDT_DISABLING = 3 };

typedef struct {
    uint8_t state;
    uint8_t version;
    uint32_t replies;          /* valid bidirectional replies: the ESC does bidirectional DShot */
} omni_edt_t;

/* Call with each command value sent and each valid 12-bit reply. */
void omni_edt_sent(omni_edt_t* e, uint16_t value);
void omni_edt_reply(omni_edt_t* e, uint16_t value12);

/* The ESC side: count consecutive enable/disable commands (six switch). */
typedef struct {
    uint8_t enabled;
    uint8_t run;               /* consecutive copies of the current command */
    uint16_t last;
    uint8_t announce;          /* reply with the version (1) or the disabled frame (2) next */
} omni_edt_esc_t;

void omni_edt_esc_command(omni_edt_esc_t* e, uint16_t value);
/* The next reply's 12-bit value: an announcement if due, else normal (as given). */
uint16_t omni_edt_esc_reply(omni_edt_esc_t* e, uint8_t version, uint16_t normal);

#endif /* OMNI_DSHOT_H */
