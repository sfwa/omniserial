/*
 * Internal helpers: byte order, 11-bit channel packing, and copies that need no C library.
 */
#ifndef OMNI_UTIL_H
#define OMNI_UTIL_H

#include "omni.h"

static inline void omni_zero(void* dst, size_t n)
{
    uint8_t* d = dst;
    while (n--) *d++ = 0;
}

static inline void omni_copy(void* dst, const void* src, size_t n)
{
    uint8_t* d = dst;
    const uint8_t* s = src;
    while (n--) *d++ = *s++;
}

/* Overlap-safe when dst precedes src (shifting a buffer down). */
static inline void omni_shift(uint8_t* buf, size_t from, size_t n)
{
    for (size_t i = 0; i < n; i++) buf[i] = buf[from + i];
}

static inline uint16_t omni_be16(const uint8_t* p) { return (uint16_t)(p[0] << 8 | p[1]); }
static inline uint32_t omni_be24(const uint8_t* p) { return (uint32_t)p[0] << 16 | (uint32_t)p[1] << 8 | p[2]; }
static inline uint32_t omni_be32(const uint8_t* p) { return (uint32_t)p[0] << 24 | omni_be24(p + 1); }
static inline uint16_t omni_le16(const uint8_t* p) { return (uint16_t)(p[1] << 8 | p[0]); }
static inline uint32_t omni_le32(const uint8_t* p)
{
    return (uint32_t)p[3] << 24 | (uint32_t)p[2] << 16 | (uint32_t)p[1] << 8 | p[0];
}

static inline void omni_put_be16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static inline void omni_put_be24(uint8_t* p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 16);
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)v;
}
static inline void omni_put_be32(uint8_t* p, uint32_t v) { p[0] = (uint8_t)(v >> 24); omni_put_be24(p + 1, v); }
static inline void omni_put_le16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void omni_put_le32(uint8_t* p, uint32_t v)
{
    omni_put_le16(p, (uint16_t)v);
    omni_put_le16(p + 2, (uint16_t)(v >> 16));
}

/* Field n of an LSB-first array of 11-bit values (SBUS, CRSF). */
static inline uint16_t omni_get11(const uint8_t* p, unsigned n)
{
    const unsigned bit = n * 11U, byte = bit >> 3, shift = bit & 7U;
    uint32_t w = (uint32_t)p[byte] | (uint32_t)p[byte + 1U] << 8;
    if (shift > 5U) w |= (uint32_t)p[byte + 2U] << 16;
    return (uint16_t)((w >> shift) & 0x7FFU);
}

/* Store field n into a zeroed array. */
static inline void omni_put11(uint8_t* p, unsigned n, uint16_t v)
{
    const unsigned bit = n * 11U, byte = bit >> 3, shift = bit & 7U;
    const uint32_t w = ((uint32_t)v & 0x7FFU) << shift;
    p[byte] |= (uint8_t)w;
    p[byte + 1U] |= (uint8_t)(w >> 8);
    if (shift > 5U) p[byte + 2U] |= (uint8_t)(w >> 16);
}

#endif /* OMNI_UTIL_H */
