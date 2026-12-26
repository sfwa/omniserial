/*
 * Airborne CRSF: full-duplex, non-inverted 8N1, 416666 baud in the TBS specification (420000 with
 * ExpressLRS).
 *
 *   <sync> <length> <type> [<destination> <origin>] <payload> <CRC-8 DVB-S2 over type..payload>
 *
 * length counts type to CRC (2..62); a frame is at most 64 bytes.  Types 0x28 and up carry the
 * destination and origin.  Multi-byte fields are big endian.  Frames may be longer than the layout
 * a receiver knows (newer senders append fields), so typed decoders accept extra bytes.
 */
#ifndef OMNI_CRSF_H
#define OMNI_CRSF_H

#include "omni.h"

#define OMNI_CRSF_BAUD 416666U
#define OMNI_CRSF_ELRS_BAUD 420000U
#define OMNI_CRSF_MAX 64U

#define OMNI_CRSF_ADDR_BROADCAST 0x00U
#define OMNI_CRSF_ADDR_FC 0xC8U
#define OMNI_CRSF_ADDR_RADIO 0xEAU
#define OMNI_CRSF_ADDR_RECEIVER 0xECU
#define OMNI_CRSF_ADDR_TX_MODULE 0xEEU

#define OMNI_CRSF_GPS 0x02U
#define OMNI_CRSF_VARIO 0x07U
#define OMNI_CRSF_BATTERY 0x08U
#define OMNI_CRSF_HEARTBEAT 0x0BU
#define OMNI_CRSF_LINK_STATS 0x14U
#define OMNI_CRSF_RC_CHANNELS 0x16U
#define OMNI_CRSF_ATTITUDE 0x1EU
#define OMNI_CRSF_FLIGHT_MODE 0x21U
#define OMNI_CRSF_EXTENDED 0x28U       /* first type with destination and origin */

extern const omni_uart_config_t omni_crsf_uart;        /* 416666 8N1 */
extern const omni_uart_config_t omni_crsf_elrs_uart;   /* 420000 8N1 */

/* A CRC-valid frame.  payload excludes the extended header's addresses. */
typedef struct {
    uint8_t sync, type;
    uint8_t extended, destination, origin;
    uint8_t length;            /* payload bytes */
    const uint8_t* payload;
} omni_crsf_frame_t;

typedef struct {
    uint8_t up_rssi1, up_rssi2;            /* -dBm */
    uint8_t up_lq;                         /* % */
    int8_t up_snr;                         /* dB */
    uint8_t antenna, rf_mode, up_power;    /* power: the specification's enumeration */
    uint8_t down_rssi, down_lq;
    int8_t down_snr;
} omni_crsf_link_t;

typedef struct {
    int16_t voltage;           /* 0.1 V */
    int16_t current;           /* 0.1 A */
    uint32_t used;             /* mAh, 24 bits */
    uint8_t remaining;         /* % */
} omni_crsf_battery_t;

typedef struct {
    int32_t lat, lon;          /* degrees * 1e7 */
    uint16_t speed;            /* km/h * 10 */
    uint16_t heading;          /* degrees * 100 */
    uint16_t altitude;         /* metres + 1000 */
    uint8_t satellites;
} omni_crsf_gps_t;

typedef struct {
    int16_t pitch, roll, yaw;  /* 100 urad */
} omni_crsf_attitude_t;

/* A complete frame in buf[0..n). */
int omni_crsf_check(const uint8_t* buf, size_t n, omni_crsf_frame_t* out);

int omni_crsf_channels(const omni_crsf_frame_t* f, omni_channels_t* out);
int omni_crsf_link(const omni_crsf_frame_t* f, omni_crsf_link_t* out);
int omni_crsf_battery(const omni_crsf_frame_t* f, omni_crsf_battery_t* out);
int omni_crsf_gps(const omni_crsf_frame_t* f, omni_crsf_gps_t* out);
int omni_crsf_attitude(const omni_crsf_frame_t* f, omni_crsf_attitude_t* out);

/* Any frame; destination and origin are written for extended types.  *n is the frame length. */
int omni_crsf_encode(uint8_t sync, uint8_t type, uint8_t destination, uint8_t origin, const uint8_t* payload,
                     size_t length, uint8_t* out, size_t size, size_t* n);
int omni_crsf_encode_channels(uint8_t sync, const uint16_t channels[16], uint8_t* out, size_t size, size_t* n);
int omni_crsf_encode_link(uint8_t sync, const omni_crsf_link_t* l, uint8_t* out, size_t size, size_t* n);
int omni_crsf_encode_battery(uint8_t sync, const omni_crsf_battery_t* b, uint8_t* out, size_t size, size_t* n);
int omni_crsf_encode_gps(uint8_t sync, const omni_crsf_gps_t* g, uint8_t* out, size_t size, size_t* n);
int omni_crsf_encode_attitude(uint8_t sync, const omni_crsf_attitude_t* a, uint8_t* out, size_t size, size_t* n);
/* A null-terminated flight mode name, cut to fit one frame. */
int omni_crsf_encode_mode(uint8_t sync, const char* mode, uint8_t* out, size_t size, size_t* n);

typedef struct {
    uint8_t buf[OMNI_CRSF_MAX];
    uint8_t n;
    uint8_t consumed;          /* length of the frame returned last, dropped on the next byte */
    uint32_t sync[8];          /* accepted sync bytes, a 256-bit set */
#if OMNI_DIAGNOSTICS
    omni_diag_t diag;
#endif
} omni_crsf_parser_t;

/* Accepts 0xC8 (the serial sync byte), 0x00 and the receiver, radio and transmitter addresses. */
void omni_crsf_reset(omni_crsf_parser_t* p);
void omni_crsf_accept(omni_crsf_parser_t* p, uint8_t sync, bool accept);
/* true when *out holds a new frame; its payload stays valid until the next call. */
bool omni_crsf_parse(omni_crsf_parser_t* p, uint8_t byte, uint8_t flags, omni_crsf_frame_t* out);

#endif /* OMNI_CRSF_H */
