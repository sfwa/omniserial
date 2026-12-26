/*
 * The bare-metal STM32 HAL: omniserial's hardware contract (src/omni_hal.h) as register writes, for
 * the families µBL supports.  Use it with -DOMNI_HAL_HEADER='"omni_hal_stm32.h"' and
 * -Iports/stm32, and build ports/stm32/omni_hal_stm32.c with the library.
 *
 *              USART (RX, TX, half duplex, IDLE)   inversion   capture, PWM   DShot / 4PM (DMA)       one-wire
 *     F0       yes                                 yes         yes            not yet                   no
 *     F3       yes                                 yes         yes            not yet                   yes
 *     F4       yes                                 no          yes            not yet                   yes
 *     H7       yes                                 yes         yes            yes (bidir DShot, 4PM)  yes
 *
 * One-wire (the ESC bootloader link) is bit-banged on the timer pin with the DWT cycle counter,
 * interrupts masked for each whole exchange.
 *
 * The project provides, before this header (its OMNI_CONFIG_HEADER, or the command line):
 *
 *     OMNI_FAMILY                 OMNI_FAMILY_F0, _F3, _F4 or _H7
 *     OMNI_STM32_USART_HZ(bus)    the USART kernel clock on APB1 (bus 1) or APB2 (bus 2)
 *     OMNI_STM32_TIMER_HZ(bus)    the timer kernel clock on APB1 or APB2 (twice the APB clock
 *                                 when its prescaler is not 1)
 *     OMNI_STM32_CPU_HZ           the CPU clock, which times the one-wire and serial links (F3, F4,
 *                                 H7; without it, and on F0, their operations are unsupported)
 *
 * and, for each interrupt vector it uses, calls the matching handler below; it enables those
 * vectors in the NVIC itself, at the priorities it chooses (the HAL never touches the NVIC).  Each
 * omni_port_hw_t's user field points to its omni_port_t.
 *
 * The ESC bootloader link (OMNI_ESC_BOOT) and the serial link (OMNI_AP_BOOT) also need
 * OMNI_STM32_CPU_HZ, the core clock their waits are timed by; the project may define
 * OMNI_STM32_ONEWIRE_WAIT() (a yield, say), run while an exchange on a USART waits.
 *
 * Interrupt work: a received byte, a captured edge, a sent byte, each is one interrupt.  At 420000
 * baud that is 42000 a second per port; edge capture (RC input) is an interrupt per edge.  DShot
 * and 4PM frames and their bidirectional replies go by DMA: for DShot, a DMA interrupt at its
 * end, a timer update when it has ended, and one when the reply window closes; for 4PM, channels
 * share a free-running timer independently with a DMA interrupt on edge n-1, one CC interrupt on the
 * final edge for turnaround, and one deterministic DMA TC interrupt once all reply edges arrive.
 *
 * H7: DShot and 4PM DMA buffers must be in memory DMA1/DMA2 can reach (AXI SRAM or SRAM1-3, not
 * DTCM): OMNI_STM32_DMA_SECTION names a linker section for them (default: ordinary .bss, which must
 * then be placed there).  The data cache is cleaned before each transfer when it is on.  There is one
 * 128-byte buffer for each DMA route timer outputs may use: OMNI_STM32_ROUTE_FIRST and _LAST
 * (default 1 and 16, as OMNI_STM32_DMA() numbers them) narrow the range to the board's own.  A port
 * whose route is outside it is refused.
 *
 * H7: bidirectional DShot motors on one timer must be sent within one frame of each other (27 us at
 * DShot600), so without a task switch between them.  They share the reply window: a later send ends
 * it for all of them, loses the replies still arriving, and drives those pins while an ESC may be
 * driving them too.
 */
#ifndef OMNI_HAL_STM32_H
#define OMNI_HAL_STM32_H

#include <stdint.h>

#include "omni_config.h"

#ifndef OMNI_FAMILY
#error "ports/stm32: define OMNI_FAMILY"
#endif

#if OMNI_FAMILY == OMNI_FAMILY_F4
#define OMNI_HAL_CAN_INVERT 0          /* USART v1 has no RXINV/TXINV */
#else
#define OMNI_HAL_CAN_INVERT 1
#endif

#ifndef OMNI_STM32_ROUTE_FIRST
#define OMNI_STM32_ROUTE_FIRST 1       /* the DMA routes timer outputs may use (H7) */
#endif
#ifndef OMNI_STM32_ROUTE_LAST
#define OMNI_STM32_ROUTE_LAST 16
#endif

/* DMA routes for omni_port_hw_t.dma: DMA controller 1 or 2, stream 0 to 7 (H7). */
#define OMNI_STM32_DMA(controller, stream) (1U + 8U * ((controller) - 1U) + (stream))

struct omni_port;

/* From the vectors: USARTn / UARTn; TIMn (for TIM1 and TIM8 from both the capture/compare and the
 * update vectors); the DMA stream of a route. */
void omni_stm32_uart_irq(uint8_t usart);
void omni_stm32_timer_irq(uint8_t timer);
void omni_stm32_dma_irq(uint8_t route);

#endif /* OMNI_HAL_STM32_H */
