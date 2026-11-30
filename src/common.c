/*
 * Protocol names and the conventional microsecond mappings.
 */
#include "omni.h"

const char* omni_protocol_name(uint8_t protocol)
{
    static const char* const names[OMNI_PROTO_COUNT] = {
        "none", "PWM", "OneShot125", "PPM", "DShot", "bidirectional DShot", "SBUS", "CRSF", "iBUS",
        "iBUS sensor", "DSM", "SRXL2", "ESC telemetry", "4PM",
    };
    return protocol < OMNI_PROTO_COUNT ? names[protocol] : "?";
}

uint16_t omni_channel_us(uint8_t encoding, uint16_t v)
{
    switch (encoding) {
    case OMNI_ENC_SBUS:
    case OMNI_ENC_CRSF:
        /* 172..1811 -> 988..2012 us: the TBS and FrSky convention (5/8 us per count, 992 = 1500). */
        return (uint16_t)(((int32_t)v - 992) * 5 / 8 + 1500);
    case OMNI_ENC_IBUS:
        return v;
    case OMNI_ENC_DSM10:
        v = (uint16_t)(v * 2U);
        /* fall through */
    case OMNI_ENC_DSM11:
        /* Spektrum: 0.583 us per 11-bit count around 1024 = 1500 us (ArduPilot's scaling). */
        return (uint16_t)(((int32_t)v - 1024) * 1000 / 1700 + 1500);
    case OMNI_ENC_SRXL2:
        /* The top 11 bits are the Spektrum 11-bit value (32768 = 1024 = 1500 us). */
        return (uint16_t)(((int32_t)(v >> 5) - 1024) * 1000 / 1700 + 1500);
    case OMNI_ENC_PULSE:
        return (uint16_t)((v + 5U) / 10U);
    default:
        return 0;
    }
}
