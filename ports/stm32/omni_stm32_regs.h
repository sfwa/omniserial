/*
 * STM32 registers used by the reference HAL, by family (OMNI_FAMILY: OMNI_FAMILY_F0, _F3, _F4 or
 * _H7), in the style of µBL's: only what the HAL touches, as addresses and bits, checked against
 * ST's CMSIS device headers by tests/regcheck/run.py.
 *
 * Peripheral instances are X-macro lists, X(number, base, enable register, enable bit, bus):
 * USARTs and UARTs share one numbering (USART4 on F0 is UART4 elsewhere), timers are TIMn.  Bus 1
 * is APB1, 2 is APB2 (F0: its single APB).
 */
#ifndef OMNI_STM32_REGS_H
#define OMNI_STM32_REGS_H

#include <stdint.h>

#include "omni_config.h"

#ifndef REG32
#define REG32(addr) (*(volatile uint32_t*)(uintptr_t)(addr))
#endif

/* ---- GPIO (F0, F3, F4, H7 share the layout) ---------------------------------------------- */

#define GPIO_MODER 0x00U
#define GPIO_OTYPER 0x04U
#define GPIO_OSPEEDR 0x08U
#define GPIO_PUPDR 0x0CU
#define GPIO_IDR 0x10U
#define GPIO_BSRR 0x18U
#define GPIO_AFRL 0x20U

/* ---- USART -------------------------------------------------------------------------------- */

/* v2 (F0, F3, H7): CR1 CR2 CR3 BRR GTPR RTOR RQR ISR ICR RDR TDR */
#define USART_CR1 0x00U
#define USART_CR2 0x04U
#define USART_CR3 0x08U
#define USART_BRR 0x0CU
#define USART_ISR 0x1CU
#define USART_ICR 0x20U
#define USART_RDR 0x24U
#define USART_TDR 0x28U
#define USART_CR1_UE (1U << 0)
#define USART_CR1_M0 (1U << 12)
#define USART_CR2_RXINV (1U << 16)
#define USART_CR2_TXINV (1U << 17)
#define USART_ICR_PECF (1U << 0)
#define USART_ICR_FECF (1U << 1)
#define USART_ICR_NECF (1U << 2)
#define USART_ICR_ORECF (1U << 3)
#define USART_ICR_IDLECF (1U << 4)
#define USART_ICR_TCCF (1U << 6)
/* v1 (F4): SR DR BRR CR1 CR2 CR3 */
#define USART1_SR 0x00U
#define USART1_DR 0x04U
#define USART1_BRR 0x08U
#define USART1_CR1 0x0CU
#define USART1_CR2 0x10U
#define USART1_CR3 0x14U
#define USART1_CR1_UE (1U << 13)
#define USART1_CR1_M (1U << 12)
/* common bits */
#define USART_CR1_RE (1U << 2)
#define USART_CR1_TE (1U << 3)
#define USART_CR1_IDLEIE (1U << 4)
#define USART_CR1_RXNEIE (1U << 5)
#define USART_CR1_TCIE (1U << 6)
#define USART_CR1_TXEIE (1U << 7)
#define USART_CR1_PS (1U << 9)
#define USART_CR1_PCE (1U << 10)
#define USART_CR2_STOP_1 (1U << 13)        /* STOP = 10: two stop bits */
#define USART_CR3_HDSEL (1U << 3)
#define USART_CR3_DMAR (1U << 6)
#define USART_CR3_DMAT (1U << 7)
#define USART_CR3_DDRE (1U << 13)          /* USART v2: DMA requests masked after a reception error */
#define USART_ISR_PE (1U << 0)
#define USART_ISR_FE (1U << 1)
#define USART_ISR_NE (1U << 2)
#define USART_ISR_ORE (1U << 3)
#define USART_ISR_IDLE (1U << 4)
#define USART_ISR_RXNE (1U << 5)
#define USART_ISR_TC (1U << 6)
#define USART_ISR_TXE (1U << 7)

/* ---- Timers (general-purpose and advanced: one layout on every family) ------------------- */

#define TIM_CR1 0x00U
#define TIM_DIER 0x0CU
#define TIM_SR 0x10U
#define TIM_EGR 0x14U
#define TIM_CCMR1 0x18U
#define TIM_CCMR2 0x1CU
#define TIM_CCER 0x20U
#define TIM_CNT 0x24U
#define TIM_PSC 0x28U
#define TIM_ARR 0x2CU
#define TIM_CCR1 0x34U
#define TIM_BDTR 0x44U
#define TIM_CR1_CEN (1U << 0)
#define TIM_CR1_ARPE (1U << 7)
#define TIM_DIER_UIE (1U << 0)
#define TIM_DIER_CC1IE (1U << 1)           /* CCnIE: << (n - 1) */
#define TIM_DIER_CC1DE (1U << 9)           /* CCnDE: << (n - 1) */
#define TIM_SR_UIF (1U << 0)
#define TIM_SR_CC1IF (1U << 1)
#define TIM_SR_CC1OF (1U << 9)
#define TIM_EGR_UG (1U << 0)
#define TIM_CCMR1_CC1S_0 (1U << 0)         /* 01: input, TI1 */
#define TIM_CCMR1_OC1PE (1U << 3)
#define TIM_CCMR1_OC1M_TOGGLE (3U << 4)            /* 011 */
#define TIM_CCMR1_OC1M_FORCE_INACTIVE (4U << 4)    /* 100 */
#define TIM_CCMR1_OC1M_FORCE_ACTIVE (5U << 4)      /* 101 */
#define TIM_CCMR1_OC1M_PWM1 (6U << 4)              /* 110 */
#define TIM_CCMR1_IC1F_POS 4U
#define TIM_CCER_CC1E (1U << 0)            /* channel n: << 4 * (n - 1) */
#define TIM_CCER_CC1P (1U << 1)
#define TIM_CCER_CC1NP (1U << 3)
#define TIM_BDTR_MOE (1U << 15)

/* ---- Families ----------------------------------------------------------------------------- */

#if OMNI_FAMILY == OMNI_FAMILY_F0
/* RM0091 (F0x1, F0x2, F0x8).  One APB: bus 1 and bus 2 are both PCLK. */
#define STM32_RCC 0x40021000U
#define RCC_AHBENR REG32(STM32_RCC + 0x14U)
#define RCC_APB2ENR REG32(STM32_RCC + 0x18U)
#define RCC_APB1ENR REG32(STM32_RCC + 0x1CU)
#define GPIO_BASE(port) (0x48000000U + 0x400U * (port))
#define GPIO_ENABLE(port) (RCC_AHBENR |= 1U << (17U + (port)))
#define STM32_USART_V1 0
#define OMNI_STM32_USARTS(X)                                                                      \
    X(1, 0x40013800U, RCC_APB2ENR, 14, 2)                                                         \
    X(2, 0x40004400U, RCC_APB1ENR, 17, 1)                                                         \
    X(3, 0x40004800U, RCC_APB1ENR, 18, 1)                                                         \
    X(4, 0x40004C00U, RCC_APB1ENR, 19, 1)
/* X(number, base, enable register, bit, bus, 32-bit counter) */
#define OMNI_STM32_TIMERS(X)                                                                      \
    X(1, 0x40012C00U, RCC_APB2ENR, 11, 2, 0)                                                      \
    X(2, 0x40000000U, RCC_APB1ENR, 0, 1, 1)                                                       \
    X(3, 0x40000400U, RCC_APB1ENR, 1, 1, 0)                                                       \
    X(14, 0x40002000U, RCC_APB1ENR, 8, 1, 0)                                                      \
    X(15, 0x40014000U, RCC_APB2ENR, 16, 2, 0)                                                     \
    X(16, 0x40014400U, RCC_APB2ENR, 17, 2, 0)                                                     \
    X(17, 0x40014800U, RCC_APB2ENR, 18, 2, 0)

#elif OMNI_FAMILY == OMNI_FAMILY_F3
/* RM0316 (F303 and relatives). */
#define STM32_RCC 0x40021000U
#define RCC_AHBENR REG32(STM32_RCC + 0x14U)
#define RCC_APB2ENR REG32(STM32_RCC + 0x18U)
#define RCC_APB1ENR REG32(STM32_RCC + 0x1CU)
#define GPIO_BASE(port) (0x48000000U + 0x400U * (port))
#define GPIO_ENABLE(port) (RCC_AHBENR |= 1U << (17U + (port)))
#define STM32_USART_V1 0
#define OMNI_STM32_USARTS(X)                                                                      \
    X(1, 0x40013800U, RCC_APB2ENR, 14, 2)                                                         \
    X(2, 0x40004400U, RCC_APB1ENR, 17, 1)                                                         \
    X(3, 0x40004800U, RCC_APB1ENR, 18, 1)                                                         \
    X(4, 0x40004C00U, RCC_APB1ENR, 19, 1)                                                         \
    X(5, 0x40005000U, RCC_APB1ENR, 20, 1)
#define OMNI_STM32_TIMERS(X)                                                                      \
    X(1, 0x40012C00U, RCC_APB2ENR, 11, 2, 0)                                                      \
    X(2, 0x40000000U, RCC_APB1ENR, 0, 1, 1)                                                       \
    X(3, 0x40000400U, RCC_APB1ENR, 1, 1, 0)                                                       \
    X(4, 0x40000800U, RCC_APB1ENR, 2, 1, 0)                                                       \
    X(8, 0x40013400U, RCC_APB2ENR, 13, 2, 0)                                                      \
    X(15, 0x40014000U, RCC_APB2ENR, 16, 2, 0)                                                     \
    X(16, 0x40014400U, RCC_APB2ENR, 17, 2, 0)                                                     \
    X(17, 0x40014800U, RCC_APB2ENR, 18, 2, 0)

#elif OMNI_FAMILY == OMNI_FAMILY_F4
/* RM0090 (F405/F407/F415/F417/F427/F429).  USART v1: no pin inversion. */
#define STM32_RCC 0x40023800U
#define RCC_AHB1ENR REG32(STM32_RCC + 0x30U)
#define RCC_APB1ENR REG32(STM32_RCC + 0x40U)
#define RCC_APB2ENR REG32(STM32_RCC + 0x44U)
#define GPIO_BASE(port) (0x40020000U + 0x400U * (port))
#define GPIO_ENABLE(port) (RCC_AHB1ENR |= 1U << (port))
#define STM32_USART_V1 1
#define OMNI_STM32_USARTS(X)                                                                      \
    X(1, 0x40011000U, RCC_APB2ENR, 4, 2)                                                          \
    X(2, 0x40004400U, RCC_APB1ENR, 17, 1)                                                         \
    X(3, 0x40004800U, RCC_APB1ENR, 18, 1)                                                         \
    X(4, 0x40004C00U, RCC_APB1ENR, 19, 1)                                                         \
    X(5, 0x40005000U, RCC_APB1ENR, 20, 1)                                                         \
    X(6, 0x40011400U, RCC_APB2ENR, 5, 2)
#define OMNI_STM32_TIMERS(X)                                                                      \
    X(1, 0x40010000U, RCC_APB2ENR, 0, 2, 0)                                                       \
    X(2, 0x40000000U, RCC_APB1ENR, 0, 1, 1)                                                       \
    X(3, 0x40000400U, RCC_APB1ENR, 1, 1, 0)                                                       \
    X(4, 0x40000800U, RCC_APB1ENR, 2, 1, 0)                                                       \
    X(5, 0x40000C00U, RCC_APB1ENR, 3, 1, 1)                                                       \
    X(8, 0x40010400U, RCC_APB2ENR, 1, 2, 0)                                                       \
    X(9, 0x40014000U, RCC_APB2ENR, 16, 2, 0)                                                      \
    X(10, 0x40014400U, RCC_APB2ENR, 17, 2, 0)                                                     \
    X(11, 0x40014800U, RCC_APB2ENR, 18, 2, 0)                                                     \
    X(12, 0x40001800U, RCC_APB1ENR, 6, 1, 0)                                                      \
    X(13, 0x40001C00U, RCC_APB1ENR, 7, 1, 0)                                                      \
    X(14, 0x40002000U, RCC_APB1ENR, 8, 1, 0)

#elif OMNI_FAMILY == OMNI_FAMILY_H7
/* RM0433 (H742/H743/H750/H753), RM0468 (H723/H725/H730/H733/H735). */
#define STM32_RCC 0x58024400U
#define RCC_AHB1ENR REG32(STM32_RCC + 0x0D8U)
#define RCC_AHB4ENR REG32(STM32_RCC + 0x0E0U)
#define RCC_APB1LENR REG32(STM32_RCC + 0x0E8U)
#define RCC_APB2ENR REG32(STM32_RCC + 0x0F0U)
#define RCC_AHB1ENR_DMA1EN (1U << 0)
#define RCC_AHB1ENR_DMA2EN (1U << 1)
#define GPIO_BASE(port) (0x58020000U + 0x400U * (port))
#define GPIO_ENABLE(port) (RCC_AHB4ENR |= 1U << (port))
#define STM32_USART_V1 0
#define OMNI_STM32_USARTS(X)                                                                      \
    X(1, 0x40011000U, RCC_APB2ENR, 4, 2)                                                          \
    X(2, 0x40004400U, RCC_APB1LENR, 17, 1)                                                        \
    X(3, 0x40004800U, RCC_APB1LENR, 18, 1)                                                        \
    X(4, 0x40004C00U, RCC_APB1LENR, 19, 1)                                                        \
    X(5, 0x40005000U, RCC_APB1LENR, 20, 1)                                                        \
    X(6, 0x40011400U, RCC_APB2ENR, 5, 2)                                                          \
    X(7, 0x40007800U, RCC_APB1LENR, 30, 1)                                                        \
    X(8, 0x40007C00U, RCC_APB1LENR, 31, 1)
#define OMNI_STM32_TIMERS(X)                                                                      \
    X(1, 0x40010000U, RCC_APB2ENR, 0, 2, 0)                                                       \
    X(2, 0x40000000U, RCC_APB1LENR, 0, 1, 1)                                                      \
    X(3, 0x40000400U, RCC_APB1LENR, 1, 1, 0)                                                      \
    X(4, 0x40000800U, RCC_APB1LENR, 2, 1, 0)                                                      \
    X(5, 0x40000C00U, RCC_APB1LENR, 3, 1, 1)                                                      \
    X(8, 0x40010400U, RCC_APB2ENR, 1, 2, 0)                                                       \
    X(12, 0x40001800U, RCC_APB1LENR, 6, 1, 0)                                                     \
    X(13, 0x40001C00U, RCC_APB1LENR, 7, 1, 0)                                                     \
    X(14, 0x40002000U, RCC_APB1LENR, 8, 1, 0)                                                     \
    X(15, 0x40014000U, RCC_APB2ENR, 16, 2, 0)                                                     \
    X(16, 0x40014400U, RCC_APB2ENR, 17, 2, 0)                                                     \
    X(17, 0x40014800U, RCC_APB2ENR, 18, 2, 0)

/* DMA1 and DMA2 (streams 0-7 each) behind DMAMUX1 (channels 0-15, one per stream). */
#define STM32_DMA1 0x40020000U
#define STM32_DMA2 0x40020400U
#define STM32_DMAMUX1 0x40020800U
#define DMA_LISR 0x00U
#define DMA_HISR 0x04U
#define DMA_LIFCR 0x08U
#define DMA_HIFCR 0x0CU
#define DMA_SCR(s) (0x10U + 0x18U * (s))
#define DMA_SNDTR(s) (0x14U + 0x18U * (s))
#define DMA_SPAR(s) (0x18U + 0x18U * (s))
#define DMA_SM0AR(s) (0x1CU + 0x18U * (s))
#define DMA_SCR_EN (1U << 0)
#define DMA_SCR_TEIE (1U << 2)
#define DMA_SCR_TCIE (1U << 4)
#define DMA_SCR_DIR_M2P (1U << 6)
#define DMA_SCR_MINC (1U << 10)
#define DMA_SCR_PSIZE_32 (2U << 11)
#define DMA_SCR_MSIZE_32 (2U << 13)
#define DMA_SCR_PL_HIGH (2U << 16)
#define DMAMUX_CCR(ch) (0x00U + 4U * (ch))
/* The flags of stream s in LISR/HISR (and LIFCR/HIFCR): 6-bit groups at 0, 6, 16, 22. */
#define DMA_FLAGS_SHIFT(s) ((((s) & 3U) >> 1) * 16U + ((s) & 1U) * 6U)
#define DMA_ALL_FLAGS 0x3DU                /* FEIF, DMEIF, TEIF, HTIF, TCIF */
#define DMA_TCIF 0x20U
#define DMA_TEIF 0x08U
/* DMAMUX1 requests: TIMn channel c (RM0433 table 121, RM0468 table 123); 0 where there is none. */
#define DMAMUX_TIM_CH(t, c)                                                                       \
    ((t) == 1 ? 10U + (c) : (t) == 2 ? 17U + (c) : (t) == 3 ? 22U + (c) : (t) == 4 ? ((c) < 4 ? 28U + (c) : 0U) : \
     (t) == 5 ? 54U + (c) : (t) == 8 ? 46U + (c) : (t) == 15 ? ((c) == 1 ? 105U : 0U) :           \
     (t) == 16 ? ((c) == 1 ? 109U : 0U) : (t) == 17 ? ((c) == 1 ? 111U : 0U) : 0U)

/* DMAMUX1 requests: USARTn / UARTn receive and transmit (RM0433 table 121); 0 where there is none. */
#define DMAMUX_USART_RX(n)                                                                        \
    ((n) == 1 ? 41U : (n) == 2 ? 43U : (n) == 3 ? 45U : (n) == 4 ? 63U : (n) == 5 ? 65U :          \
     (n) == 6 ? 71U : (n) == 7 ? 79U : (n) == 8 ? 81U : 0U)
#define DMAMUX_USART_TX(n) (DMAMUX_USART_RX(n) != 0U ? DMAMUX_USART_RX(n) + 1U : 0U)
#define DMA_SCR_PL_VERY_HIGH (3U << 16)
#define DMA_SCR_TRBUFF (1U << 20)        /* bufferable transfers: a must for USART requests (errata) */

/* Cortex-M7 data cache: clean before a DMA reads memory the core wrote, invalidate before the
 * core reads memory a DMA wrote. */
#define SCB_CCR REG32(0xE000ED14U)
#define SCB_CCR_DC (1U << 16)
#define SCB_DCIMVAC REG32(0xE000EF5CU)
#define SCB_DCCMVAC REG32(0xE000EF68U)

#else
#error "ports/stm32: OMNI_FAMILY must be OMNI_FAMILY_F0, _F3, _F4 or _H7"
#endif

#endif /* OMNI_STM32_REGS_H */
