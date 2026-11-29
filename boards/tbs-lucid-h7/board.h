/*
 * TBS Lucid H7 (STM32H743VIH6): its connectors as omniserial ports (pins from ArduPilot's hwdef for
 * the board).  Included first by the library (OMNI_CONFIG_HEADER), so preprocessor only.
 *
 * Clocks: the example runs from HSI at 64 MHz with every bus prescaler at 1, so the USART and timer
 * kernel clocks are 64 MHz (HSI is factory trimmed to about 1 %; a project with its own clock tree
 * sets these from it).
 */
#ifndef BOARD_H
#define BOARD_H

#include "omni_defs.h"

#define OMNI_FAMILY OMNI_FAMILY_H7
#define BOARD_SYSCLK_HZ 64000000U
#define OMNI_STM32_USART_HZ(bus) BOARD_SYSCLK_HZ
#define OMNI_STM32_TIMER_HZ(bus) BOARD_SYSCLK_HZ
#define OMNI_STM32_CPU_HZ BOARD_SYSCLK_HZ
/* DShot buffers in AXI SRAM (the example's .bss is there; DTCM is out of DMA1/DMA2's reach). */
#define OMNI_STM32_DMA_SECTION ".bss.dma"

/* Supply: the LDO (PWR_CR3 LDOEN), as µBL's board file for it. */
#define BOARD_PWR_CR3 0x2U
#define BOARD_LED_ACT OMNI_PIN('E', 3, 0)  /* blue, on when low */
#define BOARD_LED_BE OMNI_PIN('E', 4, 0)   /* green */

/* RC input (SERIAL6 / RCIN): USART6 RX PC7, TX PC6; PC7 is also TIM8_CH2 (AF3) for edge capture
 * (TIM3_CH2 would share TIM3 with motors 1 and 2). */
#define BOARD_RCIN_HW(port)                                                                       \
    {.usart = 6, .timer = 8, .channel = 2, .rx_pin = OMNI_PIN('C', 7, 7), .tx_pin = OMNI_PIN('C', 6, 7), \
     .timer_pin = OMNI_PIN('C', 7, 3), .user = (port)}
/* USART1 (DJI SBUS connector): RX PA10, TX PA9; PA10 is TIM1_CH3 (AF1). */
#define BOARD_SERIAL1_HW(port)                                                                    \
    {.usart = 1, .timer = 1, .channel = 3, .rx_pin = OMNI_PIN('A', 10, 7), .tx_pin = OMNI_PIN('A', 9, 7), \
     .timer_pin = OMNI_PIN('A', 10, 1), .user = (port)}
/* UART4 (TELEM1): RX PB8, TX PB9 (AF8). */
#define BOARD_SERIAL4_HW(port)                                                                    \
    {.usart = 4, .rx_pin = OMNI_PIN('B', 8, 8), .tx_pin = OMNI_PIN('B', 9, 8), .user = (port)}
/* UART7 (TELEM2): RX PE7, TX PE8 (AF7). */
#define BOARD_SERIAL7_HW(port)                                                                    \
    {.usart = 7, .rx_pin = OMNI_PIN('E', 7, 7), .tx_pin = OMNI_PIN('E', 8, 7), .user = (port)}
/* UART8 (ESC telemetry): RX PE0, TX PE1 (AF8). */
#define BOARD_ESC_TELEM_HW(port)                                                                  \
    {.usart = 8, .rx_pin = OMNI_PIN('E', 0, 8), .tx_pin = OMNI_PIN('E', 1, 8), .user = (port)}

/* Motor outputs with a capture/compare DMA request, each on its own DMA1 stream.  M7 to M10 on TIM4
 * (TIM4_CH4 has no request; motors on one timer share its rate).  M11, M12 (TIM15) and the LED
 * output are left out. */
#define BOARD_MOTOR1_HW(port) {.timer = 3, .channel = 3, .dma = OMNI_STM32_DMA(1, 0), .timer_pin = OMNI_PIN('B', 0, 2), .user = (port)}
#define BOARD_MOTOR2_HW(port) {.timer = 3, .channel = 4, .dma = OMNI_STM32_DMA(1, 1), .timer_pin = OMNI_PIN('B', 1, 2), .user = (port)}
#define BOARD_MOTOR3_HW(port) {.timer = 2, .channel = 1, .dma = OMNI_STM32_DMA(1, 2), .timer_pin = OMNI_PIN('A', 0, 1), .user = (port)}
#define BOARD_MOTOR4_HW(port) {.timer = 2, .channel = 2, .dma = OMNI_STM32_DMA(1, 3), .timer_pin = OMNI_PIN('A', 1, 1), .user = (port)}
/* M5's pin is also USART2_TX (AF7): its ESC bootloader link runs on the USART, by DMA.  M3's is
 * UART4_TX, but UART4 is TELEM1 here; the others reach no USART TX and are bit-banged. */
#define BOARD_MOTOR5_HW(port) {.usart = 2, .timer = 5, .channel = 3, .dma = OMNI_STM32_DMA(1, 4), .tx_pin = OMNI_PIN('A', 2, 7), .timer_pin = OMNI_PIN('A', 2, 2), .user = (port)}
#define BOARD_MOTOR6_HW(port) {.timer = 5, .channel = 4, .dma = OMNI_STM32_DMA(1, 5), .timer_pin = OMNI_PIN('A', 3, 2), .user = (port)}
#define BOARD_MOTOR7_HW(port) {.timer = 4, .channel = 1, .dma = OMNI_STM32_DMA(1, 6), .timer_pin = OMNI_PIN('D', 12, 2), .user = (port)}
#define BOARD_MOTOR8_HW(port) {.timer = 4, .channel = 2, .dma = OMNI_STM32_DMA(1, 7), .timer_pin = OMNI_PIN('D', 13, 2), .user = (port)}
#define BOARD_MOTOR9_HW(port) {.timer = 4, .channel = 3, .dma = OMNI_STM32_DMA(2, 0), .timer_pin = OMNI_PIN('D', 14, 2), .user = (port)}

#endif /* BOARD_H */
