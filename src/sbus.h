/*
 * SBUS and Fast SBUS: inverted UART, 100000 / 200000 baud, 8E2.
 *
 *   0x0F, 22 bytes of sixteen 11-bit channels (LSB first), flags, footer
 *
 * Flags: bit 0 channel 17, bit 1 channel 18, bit 2 frame lost, bit 3 failsafe.  Footer 0x00, or
 * 0x04/0x14/0x24/0x34 where SBUS2 marks its telemetry slots.  No CRC: integrity is parity,
 * framing, the header and the footer.
 */
#ifndef OMNI_SBUS_H
#define OMNI_SBUS_H

#include "omni.h"

#define OMNI_SBUS_SIZE 25U
#define OMNI_SBUS_BAUD 100000U
#define OMNI_SBUS_FAST_BAUD 200000U
#define OMNI_SBUS_CH17 1U
#define OMNI_SBUS_CH18 2U
#define OMNI_SBUS_FRAME_LOST 4U
#define OMNI_SBUS_FAILSAFE 8U

extern const omni_uart_config_t omni_sbus_uart;        /* 100000 8E2 inverted */
extern const omni_uart_config_t omni_sbus_fast_uart;   /* 200000 8E2 inverted */

typedef struct {
    omni_channels_t ch;        /* slots 0-15 OMNI_ENC_SBUS; 16, 17 digital */
    uint8_t footer;
    uint8_t sbus2;             /* the footer is an SBUS2 slot marker */
} omni_sbus_frame_t;

/* A complete frame: OMNI_E_RANGE for a wrong header or footer. */
int omni_sbus_decode(const uint8_t* frame, omni_sbus_frame_t* out);
/* Sixteen 11-bit channels, the flags byte and the footer (0x00 or an SBUS2 marker). */
int omni_sbus_encode(const uint16_t channels[16], uint8_t flags, uint8_t footer, uint8_t out[OMNI_SBUS_SIZE]);

typedef struct {
    uint8_t buf[OMNI_SBUS_SIZE];
    uint8_t n;
    uint8_t damaged;           /* a byte of this frame had a UART error */
#if OMNI_DIAGNOSTICS
    omni_diag_t diag;
#endif
} omni_sbus_parser_t;

void omni_sbus_reset(omni_sbus_parser_t* p);
/* One received byte with its OMNI_RX_* flags; true when *out holds a new valid frame. */
bool omni_sbus_parse(omni_sbus_parser_t* p, uint8_t byte, uint8_t flags, omni_sbus_frame_t* out);

#endif /* OMNI_SBUS_H */
