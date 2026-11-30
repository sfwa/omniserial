#include "crc.h"

static uint8_t crc8(uint8_t crc, uint8_t poly, const uint8_t* p, size_t n)
{
    while (n--) {
        crc ^= *p++;
        for (unsigned i = 0; i < 8U; i++) crc = (uint8_t)(crc & 0x80U ? (unsigned)(crc << 1) ^ poly : (unsigned)(crc << 1));
    }
    return crc;
}

uint8_t omni_crc8_d5(uint8_t crc, const uint8_t* p, size_t n) { return crc8(crc, 0xD5U, p, n); }

uint8_t omni_crc8_07(uint8_t crc, const uint8_t* p, size_t n) { return crc8(crc, 0x07U, p, n); }

uint8_t omni_crc8_2f(uint8_t crc, const uint8_t* p, size_t n) { return crc8(crc, 0x2FU, p, n); }

uint16_t omni_crc16_xmodem(uint16_t crc, const uint8_t* p, size_t n)
{
    while (n--) {
        crc ^= (uint16_t)(*p++ << 8);
        for (unsigned i = 0; i < 8U; i++) crc = (uint16_t)(crc & 0x8000U ? (unsigned)(crc << 1) ^ 0x1021U : (unsigned)(crc << 1));
    }
    return crc;
}

uint16_t omni_crc16_a001(uint16_t crc, const uint8_t* p, size_t n)
{
    while (n--) {
        crc ^= *p++;
        for (unsigned i = 0; i < 8U; i++) crc = (uint16_t)(crc & 1U ? (unsigned)(crc >> 1) ^ 0xA001U : (unsigned)(crc >> 1));
    }
    return crc;
}

uint16_t omni_ibus_sum(const uint8_t* p, size_t n)
{
    uint16_t sum = 0xFFFFU;
    while (n--) sum = (uint16_t)(sum - *p++);
    return sum;
}
