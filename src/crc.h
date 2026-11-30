/*
 * Checksums of the serial protocols.  Bitwise: a few hundred kilobits per second of traffic is far
 * below what even a Cortex-M0 can check this way.
 */
#ifndef OMNI_CRC_H
#define OMNI_CRC_H

#include "omni.h"

/* CRC-8 DVB-S2 (0xD5, MSB first, start 0): CRSF. */
uint8_t omni_crc8_d5(uint8_t crc, const uint8_t* p, size_t n);
/* CRC-8 (0x07, MSB first, start 0): KISS / BLHeli_32 telemetry. */
uint8_t omni_crc8_07(uint8_t crc, const uint8_t* p, size_t n);
/* CRC-8/AUTOSAR (0x2F, MSB first, start 0): 4PM. */
uint8_t omni_crc8_2f(uint8_t crc, const uint8_t* p, size_t n);
/* CRC-16 XMODEM (0x1021, MSB first, start 0): SRXL2. */
uint16_t omni_crc16_xmodem(uint16_t crc, const uint8_t* p, size_t n);
/* CRC-16 (0xA001, LSB first, start 0; CRC-16/ARC): the BLHeli bootloader. */
uint16_t omni_crc16_a001(uint16_t crc, const uint8_t* p, size_t n);
/* iBUS: 0xFFFF minus the byte sum. */
uint16_t omni_ibus_sum(const uint8_t* p, size_t n);

#endif /* OMNI_CRC_H */
