/*
 * A template for an STM32F3 project: the family and its kernel clocks.  Builds the library and
 * the HAL (make BOARD=generic-f3), no example.  Ports are omni_port_hw_t the project fills in.
 */
#ifndef BOARD_H
#define BOARD_H

#include "omni_defs.h"

#define OMNI_FAMILY OMNI_FAMILY_F3
#define OMNI_STM32_USART_HZ(bus) ((bus) == 2 ? 72000000U : 36000000U)
#define OMNI_STM32_TIMER_HZ(bus) 72000000U
#define OMNI_STM32_CPU_HZ 72000000U     /* the one-wire link's bit timing */

#endif /* BOARD_H */
