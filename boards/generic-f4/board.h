/*
 * A template for an STM32F4 project: the family and its kernel clocks.  Builds the library and
 * the HAL (make BOARD=generic-f4), no example.  Ports are omni_port_hw_t the project fills in.
 */
#ifndef BOARD_H
#define BOARD_H

#include "omni_defs.h"

#define OMNI_FAMILY OMNI_FAMILY_F4
#define OMNI_STM32_USART_HZ(bus) ((bus) == 2 ? 84000000U : 42000000U)
#define OMNI_STM32_TIMER_HZ(bus) ((bus) == 2 ? 168000000U : 84000000U)
#define OMNI_STM32_CPU_HZ 168000000U    /* the one-wire link's bit timing */

#endif /* BOARD_H */
