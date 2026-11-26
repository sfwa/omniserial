/*
 * A template for an STM32H7 project: the family and its kernel clocks.  Builds the library and
 * the HAL (make BOARD=generic-h7), no example.  Ports are omni_port_hw_t the project fills in.
 */
#ifndef BOARD_H
#define BOARD_H

#include "omni_defs.h"

#define OMNI_FAMILY OMNI_FAMILY_H7
#define OMNI_STM32_USART_HZ(bus) 100000000U
#define OMNI_STM32_TIMER_HZ(bus) 200000000U
#define OMNI_STM32_CPU_HZ 400000000U    /* the one-wire link's bit timing */

#endif /* BOARD_H */
