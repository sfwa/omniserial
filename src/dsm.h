/*
 * Spektrum DSM satellite serial: non-inverted 8N1 at 115200 (125000 per Spektrum, which permits
 * 115200 reception).
 *
 *   <fades> <system> 7 x <big-endian word>
 *
 * Each word carries a channel ID and a value: 10-bit format id = bits 13-10, value = bits 9-0;
 * 11-bit format id = bits 14-11, value = bits 10-0 (bit 15 is a phase flag).  0xFFFF is an unused
 * word.  Channels may be spread across frames.  No checksum and no header: frames are found by the
 * gap between them (11 or 22 ms apart, 1.4 ms long), so the backend must report idle (OMNI_RX_IDLE).
 *
 * The resolution is not in the frame reliably.  omni_dsm_resolve() looks at which channel IDs the
 * two readings give over several frames and stays ambiguous until they differ.
 */
#ifndef OMNI_DSM_H
#define OMNI_DSM_H

#include "omni.h"

#define OMNI_DSM_SIZE 16U
#define OMNI_DSM_BAUD 115200U
#define OMNI_DSM_SPEKTRUM_BAUD 125000U

/* System byte values seen from DSM2/DSMX receivers. */
#define OMNI_DSM2_22MS_1024 0x01U
#define OMNI_DSM2_11MS_2048 0x12U
#define OMNI_DSMX_22MS_2048 0xA2U
#define OMNI_DSMX_11MS_2048 0xB2U

enum { OMNI_DSM_UNKNOWN = 0, OMNI_DSM_10BIT = 10, OMNI_DSM_11BIT = 11 };

extern const omni_uart_config_t omni_dsm_uart;           /* 115200 8N1 */
extern const omni_uart_config_t omni_dsm_spektrum_uart;  /* 125000 8N1 */

typedef struct {
    uint8_t fades;
    uint8_t system;
    uint16_t word[7];
} omni_dsm_frame_t;

void omni_dsm_split(const uint8_t frame[OMNI_DSM_SIZE], omni_dsm_frame_t* out);
/* The channels one frame carries, read at the given resolution (OMNI_ENC_DSM10/11). */
int omni_dsm_channels(const omni_dsm_frame_t* f, uint8_t resolution, omni_channels_t* out);
/* Up to seven (id, value) pairs; the remaining words are 0xFFFF. */
int omni_dsm_encode(uint8_t fades, uint8_t system, uint8_t resolution, const uint8_t* ids, const uint16_t* values,
                    unsigned n, uint8_t out[OMNI_DSM_SIZE]);

/* Resolution detection over frames. */
typedef struct {
    uint32_t ids10, ids11;     /* channel IDs seen under each reading */
    uint8_t frames;
    uint8_t not10;             /* a word had bits 15-14 set: not the 10-bit format */
    uint8_t resolution;        /* OMNI_DSM_* once decided */
} omni_dsm_resolver_t;

/* Feed a frame; returns the resolution once decided (it then stays), else OMNI_DSM_UNKNOWN. */
uint8_t omni_dsm_resolve(omni_dsm_resolver_t* r, const omni_dsm_frame_t* f);

typedef struct {
    uint8_t buf[OMNI_DSM_SIZE];
    uint8_t n;
    uint8_t synced;            /* an idle line has been seen: the next byte starts a frame */
    uint8_t damaged;
#if OMNI_DIAGNOSTICS
    omni_diag_t diag;
#endif
} omni_dsm_parser_t;

void omni_dsm_reset(omni_dsm_parser_t* p);
bool omni_dsm_parse(omni_dsm_parser_t* p, uint8_t byte, uint8_t flags, omni_dsm_frame_t* out);

#endif /* OMNI_DSM_H */
