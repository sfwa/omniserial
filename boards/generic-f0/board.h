/*
 * A template for an STM32F0 project: the family and its kernel clocks.  Builds the library and
 * the HAL (make BOARD=generic-f0), no example.  Ports are omni_port_hw_t the project fills in.
 */
#ifndef BOARD_H
#define BOARD_H

#include "omni_defs.h"

#define OMNI_FAMILY OMNI_FAMILY_F0
#define OMNI_STM32_USART_HZ(bus) 48000000U
#define OMNI_STM32_TIMER_HZ(bus) 48000000U

#endif /* BOARD_H */
