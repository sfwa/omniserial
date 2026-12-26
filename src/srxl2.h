/*
 * Spektrum SRXL2: non-inverted 8N1 on a single-wire half-duplex bus, 115200 baud at start and
 * 400000 once the bus master says so.
 *
 *   0xA6 <type> <length> <payload> <CRC-16 XMODEM over everything before it, big endian>
 *
 * length is the whole packet, 5 to 80 bytes.  Payload fields are little endian.  Types: 0x21
 * handshake, 0x41 bind, 0x50 parameter, 0x55 signal quality, 0x80 telemetry, 0xCD control (channel
 * data, failsafe channel data, VTX, forward programming).
 *
 * The session (omni_srxl2_session_t) is the device side of the specification's handshake (7.2.1),
 * as µBL's: it never transmits in OMNI_SRXL2_PASSIVE; in OMNI_SRXL2_DEVICE it listens 50 ms, then,
 * if its unit ID nibble is 0, announces itself with a handshake to device 0 every 50 ms for 200 ms,
 * answers handshakes addressed to it, follows the master's baud rate, answers a control packet whose
 * reply ID is its own with the telemetry the application prepared, and returns to 115200 when the
 * master has been silent for 50 ms.
 */
#ifndef OMNI_SRXL2_H
#define OMNI_SRXL2_H

#include "omni.h"

#define OMNI_SRXL2_ID 0xA6U
#define OMNI_SRXL2_MAX 80U
#define OMNI_SRXL2_BAUD 115200U
#define OMNI_SRXL2_FAST_BAUD 400000U

#define OMNI_SRXL2_HANDSHAKE 0x21U
#define OMNI_SRXL2_BIND 0x41U
#define OMNI_SRXL2_PARAMETER 0x50U
#define OMNI_SRXL2_RSSI 0x55U
#define OMNI_SRXL2_TELEMETRY 0x80U
#define OMNI_SRXL2_CONTROL 0xCDU

#define OMNI_SRXL2_CMD_CHANNEL 0x00U
#define OMNI_SRXL2_CMD_FAILSAFE 0x01U
#define OMNI_SRXL2_CMD_VTX 0x02U
#define OMNI_SRXL2_CMD_FWDPGM 0x03U

/* Default device IDs: receivers 0x21, flight controllers 0x30, ESCs 0x40, servos 0x60. */
#define OMNI_SRXL2_DEV_RECEIVER 0x21U
#define OMNI_SRXL2_DEV_FC 0x30U

extern const omni_uart_config_t omni_srxl2_uart;       /* 115200 8N1 half duplex */
extern const omni_uart_config_t omni_srxl2_fast_uart;  /* 400000 8N1 half duplex */

typedef struct {
    uint8_t src, dest, priority;
    uint8_t baud;              /* bit 0: 400000 supported (handshake) / selected (to 0xFF) */
    uint8_t info;
    uint32_t uid;
} omni_srxl2_handshake_t;

/* A CRC-valid packet in buf[0..n): OMNI_E_RANGE otherwise. */
int omni_srxl2_check(const uint8_t* buf, size_t n);
int omni_srxl2_handshake(const uint8_t* pkt, size_t n, omni_srxl2_handshake_t* out);
/* Control packet: command, reply ID, and for channel data the channels (OMNI_ENC_SRXL2), RSSI and
 * frame losses.  A failsafe channel packet reports failsafe YES. */
int omni_srxl2_control(const uint8_t* pkt, size_t n, uint8_t* command, uint8_t* reply_id, omni_channels_t* ch,
                       int8_t* rssi, uint16_t* losses);

/* Encoders write the CRC; *n is the packet length. */
int omni_srxl2_encode_handshake(const omni_srxl2_handshake_t* h, uint8_t* out, size_t size, size_t* n);
/* Channel data (command OMNI_SRXL2_CMD_CHANNEL or _FAILSAFE) for the slots in ch->present. */
int omni_srxl2_encode_channels(uint8_t command, uint8_t reply_id, int8_t rssi, uint16_t losses,
                               const omni_channels_t* ch, uint8_t* out, size_t size, size_t* n);
int omni_srxl2_encode_telemetry(uint8_t dest, const uint8_t data[16], uint8_t* out, size_t size, size_t* n);

typedef struct {
    uint8_t buf[OMNI_SRXL2_MAX];
    uint8_t n;
    uint8_t consumed;
    uint8_t damaged;
#if OMNI_DIAGNOSTICS
    omni_diag_t diag;
#endif
} omni_srxl2_parser_t;

void omni_srxl2_reset(omni_srxl2_parser_t* p);
/* The packet length when buf[0..length) holds a new CRC-valid packet (until the next call), else 0. */
uint8_t omni_srxl2_parse(omni_srxl2_parser_t* p, uint8_t byte, uint8_t flags);

/* ---- Device session ------------------------------------------------------------------------ */

enum { OMNI_SRXL2_PASSIVE = 0, OMNI_SRXL2_DEVICE = 1 };

typedef struct {
    uint8_t policy;            /* OMNI_SRXL2_PASSIVE / _DEVICE */
    uint8_t id;                /* our device ID */
    uint8_t priority;          /* telemetry priority requested in the handshake */
    uint8_t info;
    uint8_t fast;              /* we support 400000 baud */
    uint8_t announce;          /* may announce itself (7.2.1 step 2) when unit nibble 0 */
    uint32_t uid;
    /* state */
    uint8_t state;
    uint8_t heard;
    uint8_t master;            /* the master's ID once known */
    uint8_t telemetry_ready;
    uint32_t baud;
    uint32_t started, next_announce, last_rx;  /* ms */
    uint8_t telemetry[16];
    uint8_t out[OMNI_SRXL2_MAX];
} omni_srxl2_session_t;

/* What the session wants done.  send is valid until the next session call. */
typedef struct {
    const uint8_t* send;
    uint8_t length;
    uint32_t baud;             /* nonzero: switch the UART to this baud rate (after any send) */
} omni_srxl2_action_t;

/* Priority 10, info 0, 400000 baud supported and announcing allowed unless changed after this call. */
void omni_srxl2_session_start(omni_srxl2_session_t* s, uint8_t policy, uint8_t id, uint32_t uid, uint32_t now_ms);
/* Join a bus heard running at baud: no listening period, no announcement now. */
void omni_srxl2_session_attach(omni_srxl2_session_t* s, uint32_t baud, uint32_t now_ms);
/* Telemetry for the next time the master asks us (16 bytes, the reference's payload). */
void omni_srxl2_session_telemetry(omni_srxl2_session_t* s, const uint8_t data[16]);
void omni_srxl2_session_packet(omni_srxl2_session_t* s, const uint8_t* pkt, uint8_t n, uint32_t now_ms,
                               omni_srxl2_action_t* act);
void omni_srxl2_session_poll(omni_srxl2_session_t* s, uint32_t now_ms, omni_srxl2_action_t* act);

#endif /* OMNI_SRXL2_H */
