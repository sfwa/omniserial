/*
 * omniserial: types shared by the codecs, the detector and the port layer.  No hardware here.
 *
 * Freestanding C11: only <stdbool.h>, <stddef.h> and <stdint.h>.  The compiler may still emit calls
 * to memcpy, memmove and memset (structure copies); a project without a C library provides them.
 */
#ifndef OMNI_H
#define OMNI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "omni_config.h"
#include "omni_version.h"

/* ---- Results ------------------------------------------------------------------------------ */

enum {
    OMNI_OK = 0,
    OMNI_E_ARGUMENT = 1,
    OMNI_E_RANGE = 2,          /* a value outside what the wire format can carry */
    OMNI_E_SPACE = 3,          /* the output buffer is too small */
    OMNI_E_CONFLICT = 4,       /* a pin, timer, timebase or DMA route is already claimed */
    OMNI_E_UNSUPPORTED = 5,    /* the protocol, role or direction is not possible on this port */
    OMNI_E_STATE = 6,          /* not permitted in the session's current state */
    OMNI_E_HAL = 7,            /* the HAL refused */
    OMNI_E_BUSY = 8,           /* a transmission is still in progress */
    OMNI_E_TIMEOUT = 9,        /* nothing answered in the time allowed */
    OMNI_E_VERIFY = 10,        /* what was read back is not what was written */
};

const char* omni_protocol_name(uint8_t protocol);

/* ---- Time and capture records ------------------------------------------------------------- */

/* Nanoseconds on the common monotonic timeline (omni_hal_now_ns()). */
typedef uint64_t omni_time_t;

/* The counter a capture is timestamped with.  A change of timer clock or prescaler starts a new
 * epoch; codecs never compare ticks across one. */
typedef struct {
    uint32_t hz;
    uint16_t epoch;
    uint8_t bits;              /* counter width: differences are taken modulo 2^bits */
    uint32_t ns_q20;           /* nanoseconds per tick * 2^20, filled in by the port layer (0: divide) */
} omni_clock_t;

#define OMNI_EDGE_GAP 1U               /* longer than the counter's span since the previous edge */
#define OMNI_EDGE_DISCONTINUITY 2U     /* edges were lost (overcapture, DMA overrun) before this one */

/* One transition: the counter and the line level after it. */
typedef struct {
    uint32_t ticks;
    uint8_t level;
    uint8_t flags;             /* OMNI_EDGE_* */
} omni_edge_t;

static inline uint32_t omni_ticks(const omni_clock_t* c, uint32_t from, uint32_t to)
{
    const uint32_t d = to - from;
    return c->bits >= 32U ? d : d & ((1U << c->bits) - 1U);
}

/* Nanoseconds, rounded, saturating at 2^32 - 1: by ns_q20 when the clock has it, else a 64-bit division. */
uint32_t omni_ticks_ns(const omni_clock_t* c, uint32_t ticks);

/* ---- UART --------------------------------------------------------------------------------- */

enum { OMNI_PARITY_NONE = 0, OMNI_PARITY_EVEN = 1, OMNI_PARITY_ODD = 2 };
enum { OMNI_RX = 0, OMNI_TX = 1, OMNI_HALF_DUPLEX = 2, OMNI_FULL_DUPLEX = 3 };

/* Eight data bits always (every protocol in scope).  invert is pin-level inversion, which is what
 * SBUS needs; it is never data inversion. */
typedef struct {
    uint32_t baud;
    uint8_t parity;            /* OMNI_PARITY_* */
    uint8_t stop_bits;         /* 1 or 2 */
    uint8_t invert;
    uint8_t duplex;            /* OMNI_RX, OMNI_TX, OMNI_HALF_DUPLEX, OMNI_FULL_DUPLEX */
} omni_uart_config_t;

/* What a wire can do (the port layer derives these from the board's omni_port_hw_t and the HAL). */
#define OMNI_CAN_UART 1U           /* a USART receives the pin */
#define OMNI_CAN_CAPTURE 2U        /* a timer captures the pin */
#define OMNI_CAN_INVERT 4U         /* the USART can invert its pins (not STM32F4) */
#define OMNI_HW_INVERTED 8U        /* a fixed inverter sits between the connector and the USART */

/* Flags passed with each received byte.  A backend that cannot place an error on the exact byte
 * flags the next byte it delivers, which invalidates the frame being assembled. */
#define OMNI_RX_FRAMING 1U         /* stop bit missing */
#define OMNI_RX_PARITY 2U
#define OMNI_RX_NOISE 4U
#define OMNI_RX_OVERRUN 8U         /* bytes were lost before this one */
#define OMNI_RX_IDLE 16U           /* the line was idle for at least one character before this byte */
#define OMNI_RX_RESTART 32U        /* the UART was reconfigured before this byte */
#define OMNI_RX_ERRORS (OMNI_RX_FRAMING | OMNI_RX_PARITY | OMNI_RX_NOISE)

/* ---- Decoded results ---------------------------------------------------------------------- */

/* A flag a protocol may not carry.  UNAVAILABLE is not FALSE: a format with no failsafe bit
 * reports UNAVAILABLE. */
enum { OMNI_UNAVAILABLE = 0, OMNI_NO = 1, OMNI_YES = 2 };

/* Integrity checks the wire format offers (available) and that the frame passed.  No checksum is
 * different from a passed checksum. */
#define OMNI_CHECK_FRAMING 1U      /* UART stop bits */
#define OMNI_CHECK_PARITY 2U
#define OMNI_CHECK_SUM 4U          /* additive or XOR checksum */
#define OMNI_CHECK_CRC 8U
#define OMNI_CHECK_TIMING 16U      /* pulse widths, periods, gaps */
#define OMNI_CHECK_MARKERS 32U     /* fixed header or footer bytes */
#define OMNI_CHECK_LENGTH 64U      /* a length field agreeing with the frame */

/* Channel value encodings: values stay in wire units.  omni_channel_us() is the optional
 * conventional mapping to microseconds above the codec. */
enum {
    OMNI_ENC_NONE = 0,
    OMNI_ENC_SBUS = 1,         /* 11 bits, 172..1811 nominal, 992 centre */
    OMNI_ENC_CRSF = 2,         /* 11 bits, 172..1811 nominal, 992 centre */
    OMNI_ENC_IBUS = 3,         /* microseconds, 1000..2000 nominal */
    OMNI_ENC_DSM10 = 4,        /* 10 bits */
    OMNI_ENC_DSM11 = 5,        /* 11 bits */
    OMNI_ENC_SRXL2 = 6,        /* 16 bits, 32768 centre, low two bits reserved */
    OMNI_ENC_PULSE = 7,        /* measured width in 0.1 us */
};

/* Channel slots one frame carried.  present marks the slots this frame updated: a partial frame
 * never refreshes slots it did not carry.  SBUS digital channels 17 and 18 are slots 16 and 17
 * with values 0 or 1 (digital marks them). */
typedef struct {
    uint16_t value[OMNI_MAX_CHANNELS];
    uint32_t present;
    uint32_t digital;
    uint8_t encoding;          /* OMNI_ENC_* */
    uint8_t count;             /* highest present slot + 1 */
    uint8_t failsafe;          /* OMNI_UNAVAILABLE / OMNI_NO / OMNI_YES */
    uint8_t frame_lost;
} omni_channels_t;

/* Microseconds by the protocol's usual convention, or 0 for an encoding without one. */
uint16_t omni_channel_us(uint8_t encoding, uint16_t value);

/* Diagnostics, saturating. */
typedef struct {
    uint32_t frames;
    uint32_t framing_errors;   /* UART errors, bad markers, impossible lengths */
    uint32_t checksum_errors;
    uint32_t overruns;
    uint32_t discontinuities;
    uint32_t resyncs;          /* bytes skipped while looking for a frame start */
    uint32_t opaque;           /* valid frames of a type not interpreted */
} omni_diag_t;

#define OMNI_COUNT(field) ((field) += (field) != 0xFFFFFFFFU)
#if OMNI_DIAGNOSTICS
#define OMNI_DIAG(r, field) OMNI_COUNT((r)->diag.field)
#else
#define OMNI_DIAG(r, field) ((void)(r))
#endif

#endif /* OMNI_H */
