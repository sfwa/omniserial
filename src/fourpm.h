/*
 * 4PM: symmetric 4-level pulse-interval modulation for bidirectional ESC links.
 *
 * Physical layer:
 *   Idle high, switched push-pull active drive (<= 3.3 V).  Every N-byte frame transmits 4N + 2
 *   alternating edges (4N + 1 intervals): a falling start edge, a sync pulse T_sync = 8 * delta
 *   (LOW), then 4N Gray-coded dibit intervals (byte 0 first, MSB dibit first), ending on a rising
 *   edge back to idle high.  Standard timing is defined in 49 MHz EFM8 cycles with delta = 16
 *   cycles (326.53 ns):
 *
 *     T_sync = 128 cycles = 2612.24 ns (8.0 * delta)
 *     T_00   =  40 cycles =  816.33 ns (2.5 * delta)   bin 0 -> dibit 00
 *     T_01   =  56 cycles = 1142.86 ns (3.5 * delta)   bin 1 -> dibit 01
 *     T_11   =  72 cycles = 1469.39 ns (4.5 * delta)   bin 2 -> dibit 11
 *     T_10   =  88 cycles = 1795.92 ns (5.5 * delta)   bin 3 -> dibit 10
 *
 *   A timing scale >= 1 multiplies all intervals by that integer (1: Standard 4PM; 2..16 for
 *   slower MCUs).  The receiver calibrates symbol bins from each frame's own T_sync (8 * dt
 *   against [2, 3, 4, 5, 6] * T_sync), tracking ESC oscillator drift beyond +/-12 %.
 *
 * Data-link layer (CRC-8/AUTOSAR, poly 0x2F, init 0x00, HD = 4):
 *   FC -> ESC command (3 bytes, 14 edges, 13 intervals):
 *     byte 0: MODE[7:6] | DIR[5] | SEQ[4] | VAL[11:8]
 *     byte 1: VAL[7:0]
 *     byte 2: CRC8(byte 0..1)
 *
 *   ESC -> FC telemetry reply (4 bytes, 18 edges, 17 intervals):
 *     byte 0: FAULT[7] | AUX_ID[6:4] | PERIOD[11:8]
 *     byte 1: PERIOD[7:0]
 *     byte 2: AUX_VAL[7:0]
 *     byte 3: CRC8(byte 0..2)
 */
#ifndef OMNI_FOURPM_H
#define OMNI_FOURPM_H

#include "omni.h"

#define OMNI_FOURPM_CMD_SIZE 3U
#define OMNI_FOURPM_CMD_INTERVALS 13U
#define OMNI_FOURPM_CMD_EDGES 14U

#define OMNI_FOURPM_TELEM_SIZE 4U
#define OMNI_FOURPM_TELEM_INTERVALS 17U
#define OMNI_FOURPM_TELEM_EDGES 18U

#define OMNI_FOURPM_MAX_BYTES OMNI_FOURPM_TELEM_SIZE
#define OMNI_FOURPM_MAX_INTERVALS OMNI_FOURPM_TELEM_INTERVALS
#define OMNI_FOURPM_MAX_EDGES OMNI_FOURPM_TELEM_EDGES

#define OMNI_FOURPM_REF_HZ 49000000U
#define OMNI_FOURPM_SYNC_CYCLES 128U
#define OMNI_FOURPM_SCALE_DEFAULT 1U
#define OMNI_FOURPM_SCALE_MAX 16U

/* Command modes (MODE[7:6]). */
enum {
    OMNI_FOURPM_MODE_STOP = 0,       /* disarm / stop */
    OMNI_FOURPM_MODE_DUTY = 1,       /* open-loop duty, 0..4095 */
    OMNI_FOURPM_MODE_BRAKE = 2,      /* active brake / reverse-brake */
    OMNI_FOURPM_MODE_CONTROL = 3,    /* control command (VAL[11:8] = sub-opcode, VAL[7:0] = param) */
};

/* Control command sub-opcodes (MODE == OMNI_FOURPM_MODE_CONTROL). */
#define OMNI_FOURPM_CTRL_BEACON 0x0U
#define OMNI_FOURPM_CTRL_PIN_AUX 0x1U
#define OMNI_FOURPM_CTRL_PROFILE 0x2U
#define OMNI_FOURPM_CTRL_SAVE 0xDU
#define OMNI_FOURPM_CTRL_BOOTLOADER 0xEU
#define OMNI_FOURPM_CTRL_DSHOT 0xFU

#define OMNI_FOURPM_MAGIC_SAVE 0x5AU
#define OMNI_FOURPM_MAGIC_BOOTLOADER 0xA5U

#define OMNI_FOURPM_CTRL_VAL(op, param) ((uint16_t)(((uint32_t)((op) & 0x0FU) << 8) | ((uint32_t)(param) & 0xFFU)))

/* Auxiliary telemetry channels (AUX_ID[6:4]), rotating 0..7 on every reply. */
enum {
    OMNI_FOURPM_AUX_FINE_ERPM_ADV = 0,  /* [7:4] rev-period sub-bits; [3:0] advance (0..30 deg in 2 deg steps) */
    OMNI_FOURPM_AUX_TEMP_C = 1,         /* die temperature, deg C */
    OMNI_FOURPM_AUX_VOLTAGE = 2,        /* bus voltage, 0.25 V / LSB */
    OMNI_FOURPM_AUX_STRESS = 3,         /* demag stress EWMA (120..255) */
    OMNI_FOURPM_AUX_DEMAG_DEG = 4,      /* measured demag duration (0..60 deg electrical) */
    OMNI_FOURPM_AUX_STATUS = 5,         /* [7:5] demag/desync/stall flags (clears FAULT); [3:0] peak-stress nibble */
    OMNI_FOURPM_AUX_DUTY_APPLIED = 6,   /* post-limit applied PWM duty (0..255 = 0..100 %) */
    OMNI_FOURPM_AUX_RESYNC_CNT = 7,     /* saturating resync count since start */
};

/* Self-inverse byte-level 2-bit Gray map: 00->00, 01->01, 10->11, 11->10 (and inverse). */
static inline uint8_t omni_fourpm_gray(uint8_t byte)
{
    return (uint8_t)(byte ^ ((byte & 0xAAU) >> 1));
}

/* ---- Command & telemetry payloads ---------------------------------------------------------- */

typedef struct {
    uint8_t mode;              /* OMNI_FOURPM_MODE_* (0..3) */
    uint8_t dir;               /* 0 normal, 1 reversed */
    uint8_t seq;               /* 1-bit alternating sequence toggle */
    uint16_t value;            /* 12-bit setpoint (0..4095) or OMNI_FOURPM_CTRL_VAL() */
} omni_fourpm_cmd_t;

typedef struct {
    uint8_t fault;             /* sticky fault flag (0 or 1) */
    uint8_t aux_id;            /* OMNI_FOURPM_AUX_* (0..7) */
    uint8_t aux_val;           /* 8-bit auxiliary payload */
    uint16_t period_code;      /* raw 12-bit eee mmmmmmmmm (0xFFF = stopped); used by pack_telem */
    uint16_t period_us;        /* decoded eRPM period in us (0 stopped, saturating at 65535) */
} omni_fourpm_telem_t;

void omni_fourpm_pack_cmd(const omni_fourpm_cmd_t* cmd, uint8_t out[OMNI_FOURPM_CMD_SIZE]);
/* OMNI_E_RANGE if CRC-8/AUTOSAR (0x2F) fails. */
int omni_fourpm_unpack_cmd(const uint8_t frame[OMNI_FOURPM_CMD_SIZE], omni_fourpm_cmd_t* out);

void omni_fourpm_pack_telem(const omni_fourpm_telem_t* telem, uint8_t out[OMNI_FOURPM_TELEM_SIZE]);
/* OMNI_E_RANGE if CRC-8/AUTOSAR (0x2F) fails.  Fills both period_code and period_us. */
int omni_fourpm_unpack_telem(const uint8_t frame[OMNI_FOURPM_TELEM_SIZE], omni_fourpm_telem_t* out);

/* 12-bit log eRPM period encoding (eee mmmmmmmmm, identical to bidirectional DShot): 0 or > 65535
 * encodes as 0xFFF (stopped). */
uint16_t omni_fourpm_encode_period(uint32_t period_us);
uint16_t omni_fourpm_decode_period(uint16_t period_code);
/* eRPM / 100 from a period in us (0 when stopped). */
uint32_t omni_fourpm_erpm(uint16_t period_us);

/* ---- Wire timing & symmetric encode / decode ----------------------------------------------- */

typedef struct {
    uint32_t sync;             /* T_sync in timer ticks (8 * delta) */
    uint32_t bin[4];           /* Gray bins 0..3 (2.5, 3.5, 4.5, 5.5 * delta) in timer ticks */
    uint32_t sync_min;         /* lower bound on received T_sync in timer ticks */
    uint32_t sync_max;         /* upper bound on received T_sync in timer ticks */
    uint8_t scale;             /* timing multiplier (1..OMNI_FOURPM_SCALE_MAX) */
} omni_fourpm_timing_t;

/* Compute timer tick intervals for timer_hz and scale (1..OMNI_FOURPM_SCALE_MAX).
 * OMNI_E_RANGE if timer_hz is too slow to resolve the four symbol bins. */
int omni_fourpm_timing(uint32_t timer_hz, uint8_t scale, omni_fourpm_timing_t* out);

/* Encode an N-byte frame (1..OMNI_FOURPM_MAX_BYTES) into 1 + 4N relative interval durations in timer
 * ticks: out[0] = T_sync, out[1..4N] = Gray-coded dibit intervals. */
int omni_fourpm_encode_intervals(const omni_fourpm_timing_t* t, const uint8_t* frame, uint8_t n_bytes, uint32_t* out);

/* Decode a complete frame of 4N + 2 captured alternating edges (starting with the falling start
 * edge, level == 0) into expected_bytes (3 or 4), verifying T_sync bounds, symbol bins and
 * CRC-8/AUTOSAR (0x2F).  t may be NULL to check against Standard 1x bounds derived from c->hz. */
int omni_fourpm_decode_edges(const omni_edge_t* edges, unsigned n_edges, const omni_clock_t* c,
                             const omni_fourpm_timing_t* t, uint8_t* frame_out, uint8_t expected_bytes);

/* ---- Streaming edge receiver (consumer, observer, detector) -------------------------------- */

enum { OMNI_FOURPM_KIND_CMD = 0, OMNI_FOURPM_KIND_TELEM = 1 };

typedef struct {
    uint8_t kind;              /* OMNI_FOURPM_KIND_CMD (3 B) or OMNI_FOURPM_KIND_TELEM (4 B) */
    uint8_t scale;             /* timing scale used to validate T_sync */
    uint8_t crc_ok;
    uint8_t raw[OMNI_FOURPM_MAX_BYTES];
    omni_fourpm_cmd_t cmd;       /* filled when kind == OMNI_FOURPM_KIND_CMD */
    omni_fourpm_telem_t telem;   /* filled when kind == OMNI_FOURPM_KIND_TELEM */
} omni_fourpm_rx_frame_t;

typedef struct {
    uint32_t ts[OMNI_FOURPM_MAX_EDGES];
    uint32_t last;
    uint8_t count;
    uint8_t synced;
    uint8_t have_last;
    uint8_t overflow;
    uint8_t scale;             /* 0 or 1: Standard 1x; 2..16: scaled profile */
#if OMNI_DIAGNOSTICS
    omni_diag_t diag;
#endif
} omni_fourpm_rx_t;

void omni_fourpm_rx_reset(omni_fourpm_rx_t* r, uint8_t scale);
/* Feed edges in order.  Frames complete on the inter-frame idle-high gap (> 7/8 * T_sync) or
 * when omni_fourpm_rx_idle() is called while the line is quiet. */
bool omni_fourpm_rx_edge(omni_fourpm_rx_t* r, const omni_clock_t* c, const omni_edge_t* e, omni_fourpm_rx_frame_t* out);
bool omni_fourpm_rx_idle(omni_fourpm_rx_t* r, const omni_clock_t* c, omni_fourpm_rx_frame_t* out);

#endif /* OMNI_FOURPM_H */
