/*
 * KISS / BLHeli_32 UART ESC telemetry: non-inverted 115200 8N1, one 10-byte packet per request.
 *
 *   <temperature C> <voltage 0.01 V> <current 0.01 A> <consumption mAh> <eRPM / 100> <CRC-8 0x07>
 *
 * Fields after the temperature are 16-bit big endian.  There is no header and no source identifier:
 * a packet is found by the gap before it and its CRC, and it belongs to the ESC that was asked (the
 * telemetry bit of a DShot frame, usually) only if the request scheduler says so: omni_esc_requested()
 * names the ESC, and a packet arriving within the reply window is attributed to it.  Otherwise its
 * source stays unknown.
 */
#ifndef OMNI_ESC_TELEM_H
#define OMNI_ESC_TELEM_H

#include "omni.h"

#define OMNI_ESC_TELEM_SIZE 10U
#define OMNI_ESC_TELEM_BAUD 115200U
#define OMNI_ESC_UNKNOWN 0xFFU

extern const omni_uart_config_t omni_esc_telem_uart;

typedef struct {
    uint8_t temperature;       /* degrees C */
    uint16_t voltage;          /* 0.01 V */
    uint16_t current;          /* 0.01 A */
    uint16_t consumption;      /* mAh */
    uint16_t erpm;             /* electrical RPM / 100 */
    uint8_t source;            /* ESC index, or OMNI_ESC_UNKNOWN */
} omni_esc_telem_t;

int omni_esc_telem_decode(const uint8_t pkt[OMNI_ESC_TELEM_SIZE], omni_esc_telem_t* out);
int omni_esc_telem_encode(const omni_esc_telem_t* t, uint8_t out[OMNI_ESC_TELEM_SIZE]);

typedef struct {
    uint8_t buf[OMNI_ESC_TELEM_SIZE];
    uint8_t n;
    uint8_t locked;            /* packets are arriving back to back at this alignment */
    uint8_t idle_seen;         /* the backend reports idle: frame on gaps */
    uint8_t damaged;
    uint8_t pending;           /* ESC asked, or OMNI_ESC_UNKNOWN */
    uint32_t asked_ms;
    uint16_t window_ms;        /* a reply after this long is not attributed (default 10 ms) */
#if OMNI_DIAGNOSTICS
    omni_diag_t diag;
#endif
} omni_esc_parser_t;

void omni_esc_reset(omni_esc_parser_t* p);
/* The scheduler asked ESC index esc for telemetry at now_ms. */
void omni_esc_requested(omni_esc_parser_t* p, uint8_t esc, uint32_t now_ms);
bool omni_esc_parse(omni_esc_parser_t* p, uint8_t byte, uint8_t flags, uint32_t now_ms, omni_esc_telem_t* out);

#endif /* OMNI_ESC_TELEM_H */
