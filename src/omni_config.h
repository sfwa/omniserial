/*
 * omniserial configuration: defaults for everything a project may set.  Preprocessor definitions
 * only.  A project sets them on the command line or in a header named by OMNI_CONFIG_HEADER
 * (-DOMNI_CONFIG_HEADER='"my_omni_config.h"'), which is included first.
 *
 * Every protocol can be left out of a build (OMNI_SBUS 0 and so on); its code and state go with it.
 */
#ifndef OMNI_CONFIG_H
#define OMNI_CONFIG_H

#ifdef OMNI_CONFIG_HEADER
#include OMNI_CONFIG_HEADER
#endif

#include "omni_defs.h"

/* ---- Protocols ---------------------------------------------------------------------------- */

#ifndef OMNI_DIAGNOSTICS
#define OMNI_DIAGNOSTICS 1           /* each parser counts its frames and errors (28 bytes each) */
#endif
#ifndef OMNI_PULSE
#define OMNI_PULSE 1                 /* RC PWM, OneShot125, PPM-sum */
#endif
#ifndef OMNI_DSHOT
#define OMNI_DSHOT 1                 /* DShot, bidirectional DShot, EDT */
#endif
#ifndef OMNI_SBUS
#define OMNI_SBUS 1
#endif
#ifndef OMNI_CRSF
#define OMNI_CRSF 1
#endif
#ifndef OMNI_IBUS
#define OMNI_IBUS 1                  /* iBUS RC and the iBUS sensor bus */
#endif
#ifndef OMNI_DSM
#define OMNI_DSM 1
#endif
#ifndef OMNI_SRXL2
#define OMNI_SRXL2 1
#endif
#ifndef OMNI_ESC_TELEM
#define OMNI_ESC_TELEM 1
#endif
#ifndef OMNI_FOURPM
#define OMNI_FOURPM 1                  /* 4PM */
#endif

/* The BLHeli bootloader link to ESCs (src/esc_boot.c): its codec, and with OMNI_PORTS its sessions,
 * which need the HAL's one-wire operations (src/omni_hal.h). */
#ifndef OMNI_ESC_BOOT
#define OMNI_ESC_BOOT 1
#endif

/* The ArduPilot (PX4) bootloader protocol (src/ap_boot.c): its codec, and with OMNI_PORTS its
 * sessions, which need the HAL's serial link operations (src/omni_hal.h). */
#ifndef OMNI_AP_BOOT
#define OMNI_AP_BOOT 1
#endif

/* ---- Layers ------------------------------------------------------------------------------- */

#ifndef OMNI_DETECT
#define OMNI_DETECT 1                /* the passive detector (src/detect.c) */
#endif
/* The port layer (src/port.c) drives hardware through the user's HAL (src/omni_hal.h).  0 builds
 * the codecs alone, which need no HAL. */
#ifndef OMNI_PORTS
#define OMNI_PORTS 1
#endif

/* ---- Sizes -------------------------------------------------------------------------------- */

/* Channel slots per frame: 32 covers SRXL2; 18 covers everything else. */
#ifndef OMNI_MAX_CHANNELS
#define OMNI_MAX_CHANNELS 32
#endif
#ifndef OMNI_PPM_MAX_CHANNELS
#define OMNI_PPM_MAX_CHANNELS 16
#endif
/* Bytes buffered between the receive interrupt and omni_port_poll(), per port (power of two). */
#ifndef OMNI_RX_RING
#define OMNI_RX_RING 128
#endif
/* Edges buffered between the capture interrupt or DMA and omni_port_poll(), per port. */
#ifndef OMNI_EDGE_RING
#define OMNI_EDGE_RING 64
#endif
/* Events queued for the application, per port (power of two). */
#ifndef OMNI_EVENT_QUEUE
#define OMNI_EVENT_QUEUE 8
#endif
/* Bytes the ESC bootloader link reads per exchange (1 to 256); the HAL may block for the whole
 * exchange, about half a millisecond a byte at 19200 baud. */
#ifndef OMNI_ESC_BOOT_CHUNK
#define OMNI_ESC_BOOT_CHUNK 64
#endif
/* Largest frame any transmitter queues (SRXL2: 80 bytes). */
#ifndef OMNI_TX_BUFFER
#define OMNI_TX_BUFFER 80
#endif

/* ---- Detection ---------------------------------------------------------------------------- */

/* How long the detector listens with one UART configuration before trying the next, unless edge
 * timing has already named one. */
#ifndef OMNI_DETECT_DWELL_MS
#define OMNI_DETECT_DWELL_MS 60
#endif
/* A session with no valid frame for this long reports its link lost.  Identity is kept. */
#ifndef OMNI_LINK_TIMEOUT_MS
#define OMNI_LINK_TIMEOUT_MS 200
#endif

#if OMNI_MAX_CHANNELS > 32 || OMNI_MAX_CHANNELS < 18
#error "OMNI_MAX_CHANNELS must be 18 to 32"
#endif
#if OMNI_PPM_MAX_CHANNELS > OMNI_MAX_CHANNELS || OMNI_PPM_MAX_CHANNELS < 1
#error "OMNI_PPM_MAX_CHANNELS must be 1 to OMNI_MAX_CHANNELS"
#endif
#if OMNI_ESC_BOOT_CHUNK < 1 || OMNI_ESC_BOOT_CHUNK > 256
#error "OMNI_ESC_BOOT_CHUNK must be 1 to 256"
#endif
#if (OMNI_RX_RING & (OMNI_RX_RING - 1)) || (OMNI_EDGE_RING & (OMNI_EDGE_RING - 1)) || \
    (OMNI_EVENT_QUEUE & (OMNI_EVENT_QUEUE - 1))
#error "OMNI_RX_RING, OMNI_EDGE_RING and OMNI_EVENT_QUEUE must be powers of two"
#endif
#if OMNI_EDGE_RING < 2
#error "OMNI_EDGE_RING must hold at least two edges (overflow recovery queues two)"
#endif

#endif /* OMNI_CONFIG_H */
