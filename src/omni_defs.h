/*
 * omniserial constants shared by board files, configuration and the C sources.  Preprocessor
 * definitions only.
 */
#ifndef OMNI_DEFS_H
#define OMNI_DEFS_H

/* Wire protocols (docs/design.md, Scope and priorities).  OMNI_PROTO_BIT(p) makes a mask. */
#define OMNI_PROTO_NONE 0
#define OMNI_PROTO_PWM 1            /* RC PWM pulse width */
#define OMNI_PROTO_ONESHOT125 2     /* 125-250 us pulse width */
#define OMNI_PROTO_PPM 3            /* PPM-sum / CPPM */
#define OMNI_PROTO_DSHOT 4          /* DShot150/300/600 */
#define OMNI_PROTO_DSHOT_BIDIR 5    /* bidirectional DShot (eRPM replies, EDT) */
#define OMNI_PROTO_SBUS 6           /* SBUS and Fast SBUS */
#define OMNI_PROTO_CRSF 7           /* airborne CRSF */
#define OMNI_PROTO_IBUS_RC 8        /* FlySky iBUS channels */
#define OMNI_PROTO_IBUS_TELEM 9     /* FlySky iBUS sensor bus */
#define OMNI_PROTO_DSM 10           /* Spektrum DSM satellite serial */
#define OMNI_PROTO_SRXL2 11         /* Spektrum SRXL2 */
#define OMNI_PROTO_ESC_TELEM 12     /* KISS / BLHeli_32 UART ESC telemetry */
#define OMNI_PROTO_FOURPM 13          /* 4PM symmetric bidirectional ESC link */
#define OMNI_PROTO_COUNT 14

#define OMNI_PROTO_BIT(p) (1U << (p))
#define OMNI_PROTOS_PULSE (OMNI_PROTO_BIT(OMNI_PROTO_PWM) | OMNI_PROTO_BIT(OMNI_PROTO_ONESHOT125) | \
                           OMNI_PROTO_BIT(OMNI_PROTO_PPM))
#define OMNI_PROTOS_DSHOT (OMNI_PROTO_BIT(OMNI_PROTO_DSHOT) | OMNI_PROTO_BIT(OMNI_PROTO_DSHOT_BIDIR))
#define OMNI_PROTOS_TIMER (OMNI_PROTOS_PULSE | OMNI_PROTOS_DSHOT | OMNI_PROTO_BIT(OMNI_PROTO_FOURPM))
#define OMNI_PROTOS_UART (OMNI_PROTO_BIT(OMNI_PROTO_SBUS) | OMNI_PROTO_BIT(OMNI_PROTO_CRSF) |            \
                          OMNI_PROTO_BIT(OMNI_PROTO_IBUS_RC) | OMNI_PROTO_BIT(OMNI_PROTO_IBUS_TELEM) |    \
                          OMNI_PROTO_BIT(OMNI_PROTO_DSM) | OMNI_PROTO_BIT(OMNI_PROTO_SRXL2) |            \
                          OMNI_PROTO_BIT(OMNI_PROTO_ESC_TELEM))
/* Inputs the passive detector may recognise on an FC receiver input. */
#define OMNI_PROTOS_RC_INPUT (OMNI_PROTOS_PULSE | OMNI_PROTO_BIT(OMNI_PROTO_SBUS) |                       \
                              OMNI_PROTO_BIT(OMNI_PROTO_CRSF) | OMNI_PROTO_BIT(OMNI_PROTO_IBUS_RC) |        \
                              OMNI_PROTO_BIT(OMNI_PROTO_DSM) | OMNI_PROTO_BIT(OMNI_PROTO_SRXL2))

/* Endpoint roles (docs/design.md, Endpoint roles). */
#define OMNI_ROLE_RC_INPUT 1        /* FC receiver input */
#define OMNI_ROLE_ACTUATOR 2        /* FC actuator output (protocol configured, never detected) */
#define OMNI_ROLE_CONSUMER 3        /* peripheral receiving commands from an FC or receiver */
#define OMNI_ROLE_SENSOR 4          /* telemetry sensor answering a master's polls */
#define OMNI_ROLE_OBSERVER 5        /* passive observer: never transmits */
#define OMNI_ROLE_SOURCE 6          /* configured source: receiver emulator, telemetry generator */

/* Pins: OMNI_PIN('C', 7, 7) is PC7 with alternate function 7.  As µBL's MUBL_PIN, except that port
 * A is 1 so that OMNI_NO_PIN (0) marks an absent pin. */
#define OMNI_PIN(port, pin, af) ((((port) - 'A' + 1) << 8) | ((pin) << 4) | (af))
#define OMNI_PIN_PORT(p) ((((p) >> 8) & 0xFu) - 1u)
#define OMNI_PIN_NUM(p) (((p) >> 4) & 0xFu)
#define OMNI_PIN_AF(p) ((p) & 0xFu)
#define OMNI_NO_PIN 0

/* STM32 families of the reference HAL (OMNI_FAMILY), as µBL's. */
#define OMNI_FAMILY_HOST 0          /* host simulation, tests only */
#define OMNI_FAMILY_F0 1            /* USART v2, 16-bit timers but TIM2, fixed DMA channel map */
#define OMNI_FAMILY_F3 3            /* USART v2, fixed DMA channel map */
#define OMNI_FAMILY_F4 4            /* USART v1 (no pin inversion, no swap), DMA streams with channel select */
#define OMNI_FAMILY_H7 7            /* USART v2 with FIFO and prescaler, DMAMUX */

#endif /* OMNI_DEFS_H */
