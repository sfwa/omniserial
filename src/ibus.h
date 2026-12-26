/*
 * FlySky iBUS: non-inverted 115200 8N1.  Both packet families share one framing:
 *
 *   <length> <command> <data...> <checksum: 0xFFFF minus the byte sum, little endian>
 *
 * RC (servo wire, simplex): length 0x20, command 0x40, fourteen 16-bit little-endian slots.  The
 * 18-channel variant (OMNI_IBUS_18CH, newer receivers) keeps 12-bit values in the slots and packs
 * channels 15-18 into the slots' top nibbles; it must be chosen explicitly, since a 14-channel frame
 * with values below 4096 reads as a valid 18-channel one.
 *
 * Sensor bus (half-duplex): the receiver polls with 4-byte packets <0x04> <command | address>
 * <checksum>; command 0x80 discovers, 0x90 asks the sensor type, 0xA0 the measurement.  A sensor
 * answers discovery with the same packet, the type with <0x06> <0x90|a> <type> <size>, a measurement
 * with <0x06 or 0x08> <0xA0|a> <value, little endian>.  Addresses 1-15.
 */
#ifndef OMNI_IBUS_H
#define OMNI_IBUS_H

#include "omni.h"

#define OMNI_IBUS_BAUD 115200U
#define OMNI_IBUS_RC_SIZE 32U
#define OMNI_IBUS_MAX 32U
#define OMNI_IBUS_DISCOVER 0x80U
#define OMNI_IBUS_TYPE 0x90U
#define OMNI_IBUS_MEASURE 0xA0U

enum { OMNI_IBUS_14CH = 0, OMNI_IBUS_18CH = 1 };

extern const omni_uart_config_t omni_ibus_uart;        /* RC, 115200 8N1, receive */
extern const omni_uart_config_t omni_ibus_sensor_uart; /* sensor bus, 115200 8N1, half duplex */

/* RC: channels in microseconds (OMNI_ENC_IBUS).  No failsafe flag (the receiver sends configured
 * failsafe values or stops). */
int omni_ibus_rc_decode(const uint8_t frame[OMNI_IBUS_RC_SIZE], uint8_t variant, omni_channels_t* out);
/* 14 values (16 bits), or 18 values (12 bits) for OMNI_IBUS_18CH. */
int omni_ibus_rc_encode(const uint16_t* channels, uint8_t variant, uint8_t out[OMNI_IBUS_RC_SIZE]);

/* A sensor-bus packet. */
typedef struct {
    uint8_t length;            /* whole packet */
    uint8_t command;           /* OMNI_IBUS_DISCOVER / TYPE / MEASURE */
    uint8_t address;
    uint8_t data_length;
    const uint8_t* data;
} omni_ibus_packet_t;

/* A master's poll (4 bytes). */
int omni_ibus_encode_poll(uint8_t command, uint8_t address, uint8_t out[4]);

/* A sensor's view of the bus: its sensors at consecutive addresses from base.  Values are set by
 * the application ahead of time so a reply never waits on it. */
#define OMNI_IBUS_MAX_SENSORS 15
typedef struct {
    uint8_t base;              /* address of sensors[0]; 0 adopts the first address polled */
    uint8_t count;
    struct {
        uint8_t type;          /* FlySky sensor type */
        uint8_t size;          /* 2 or 4 bytes */
        uint32_t value;
    } sensors[OMNI_IBUS_MAX_SENSORS];
} omni_ibus_sensors_t;

/* The reply to a poll, if it addresses one of these sensors: *n is 0 when there is none. */
int omni_ibus_sensor_reply(omni_ibus_sensors_t* s, const omni_ibus_packet_t* poll, uint8_t* out, size_t size,
                           size_t* n);

/* One framer for both families. */
typedef struct {
    uint8_t buf[OMNI_IBUS_MAX];
    uint8_t n;
    uint8_t consumed;
    uint8_t damaged;
#if OMNI_DIAGNOSTICS
    omni_diag_t diag;
#endif
} omni_ibus_parser_t;

enum { OMNI_IBUS_NONE = 0, OMNI_IBUS_RC = 1, OMNI_IBUS_POLL = 2, OMNI_IBUS_REPLY = 3, OMNI_IBUS_OTHER = 4 };

void omni_ibus_reset(omni_ibus_parser_t* p);
/* OMNI_IBUS_NONE until a checksum-valid packet completes; then its kind.  The packet stays in
 * p->buf[0..length) until the next call; *out describes it. */
int omni_ibus_parse(omni_ibus_parser_t* p, uint8_t byte, uint8_t flags, omni_ibus_packet_t* out);

#endif /* OMNI_IBUS_H */
