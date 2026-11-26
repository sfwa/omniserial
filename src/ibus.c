#include "ibus.h"

#if OMNI_IBUS

#include "crc.h"
#include "util.h"

const omni_uart_config_t omni_ibus_uart = {OMNI_IBUS_BAUD, OMNI_PARITY_NONE, 1, 0, OMNI_RX};
const omni_uart_config_t omni_ibus_sensor_uart = {OMNI_IBUS_BAUD, OMNI_PARITY_NONE, 1, 0, OMNI_HALF_DUPLEX};

static bool sum_ok(const uint8_t* p, uint8_t n) { return omni_ibus_sum(p, n - 2U) == omni_le16(&p[n - 2U]); }

static void put_sum(uint8_t* p, uint8_t n) { omni_put_le16(&p[n - 2U], omni_ibus_sum(p, n - 2U)); }

int omni_ibus_rc_decode(const uint8_t frame[OMNI_IBUS_RC_SIZE], uint8_t variant, omni_channels_t* out)
{
    if (!frame || !out || variant > OMNI_IBUS_18CH) return OMNI_E_ARGUMENT;
    if (frame[0] != 0x20U || frame[1] != 0x40U || !sum_ok(frame, 32)) return OMNI_E_RANGE;
    omni_zero(out, sizeof(*out));
    const uint8_t* s = &frame[2];
    for (unsigned i = 0; i < 14U; i++) {
        const uint16_t v = omni_le16(&s[2U * i]);
        out->value[i] = variant == OMNI_IBUS_18CH ? (uint16_t)(v & 0x0FFFU) : v;
    }
    out->count = 14;
    if (variant == OMNI_IBUS_18CH) {
        /* Channel 15 + k: the top nibbles of slots 3k, 3k+1, 3k+2, low to high. */
        for (unsigned k = 0; k < 4U; k++) {
            const unsigned a = 2U * 3U * k + 1U;
            out->value[14U + k] = (uint16_t)((s[a] >> 4) | (s[a + 2U] & 0xF0U) | ((s[a + 4U] & 0xF0U) << 4));
        }
        out->count = 18;
    }
    out->present = (1U << out->count) - 1U;
    out->encoding = OMNI_ENC_IBUS;
    out->failsafe = OMNI_UNAVAILABLE;
    out->frame_lost = OMNI_UNAVAILABLE;
    return OMNI_OK;
}

int omni_ibus_rc_encode(const uint16_t* channels, uint8_t variant, uint8_t out[OMNI_IBUS_RC_SIZE])
{
    if (!channels || !out || variant > OMNI_IBUS_18CH) return OMNI_E_ARGUMENT;
    const unsigned count = variant == OMNI_IBUS_18CH ? 18U : 14U;
    for (unsigned i = 0; i < count; i++) {
        if (variant == OMNI_IBUS_18CH && channels[i] > 0x0FFFU) return OMNI_E_RANGE;
    }
    out[0] = 0x20U;
    out[1] = 0x40U;
    uint8_t* s = &out[2];
    for (unsigned i = 0; i < 14U; i++) omni_put_le16(&s[2U * i], channels[i]);
    if (variant == OMNI_IBUS_18CH) {
        for (unsigned k = 0; k < 4U; k++) {
            const unsigned a = 2U * 3U * k + 1U;
            const uint16_t v = channels[14U + k];
            s[a] = (uint8_t)((s[a] & 0x0FU) | (v & 0x0FU) << 4);
            s[a + 2U] = (uint8_t)((s[a + 2U] & 0x0FU) | (v & 0xF0U));
            s[a + 4U] = (uint8_t)((s[a + 4U] & 0x0FU) | ((v >> 4) & 0xF0U));
        }
    }
    put_sum(out, 32);
    return OMNI_OK;
}

int omni_ibus_encode_poll(uint8_t command, uint8_t address, uint8_t out[4])
{
    if (!out) return OMNI_E_ARGUMENT;
    if ((command != OMNI_IBUS_DISCOVER && command != OMNI_IBUS_TYPE && command != OMNI_IBUS_MEASURE) ||
        address == 0U || address > 15U)
        return OMNI_E_RANGE;
    out[0] = 4;
    out[1] = (uint8_t)(command | address);
    put_sum(out, 4);
    return OMNI_OK;
}

int omni_ibus_sensor_reply(omni_ibus_sensors_t* s, const omni_ibus_packet_t* poll, uint8_t* out, size_t size,
                           size_t* n)
{
    if (!s || !poll || !out || !n) return OMNI_E_ARGUMENT;
    *n = 0;
    if (poll->length != 4U || poll->address == 0U) return OMNI_OK;
    /* Like Betaflight, a sensor without a configured base takes the first address it is asked
     * about: the receiver enumerates upwards from its own sensors. */
    if (s->base == 0U && poll->command == OMNI_IBUS_DISCOVER) s->base = poll->address;
    if (s->base == 0U || poll->address < s->base || poll->address - s->base >= s->count) return OMNI_OK;
    const unsigned i = poll->address - s->base;
    uint8_t len = 4;
    if (poll->command == OMNI_IBUS_TYPE) len = 6;
    else if (poll->command == OMNI_IBUS_MEASURE) len = s->sensors[i].size == 4U ? 8U : 6U;
    if (size < len) return OMNI_E_SPACE;
    out[0] = len;
    out[1] = (uint8_t)(poll->command | poll->address);
    if (poll->command == OMNI_IBUS_TYPE) {
        out[2] = s->sensors[i].type;
        out[3] = s->sensors[i].size;
    } else if (poll->command == OMNI_IBUS_MEASURE) {
        omni_put_le16(&out[2], (uint16_t)s->sensors[i].value);
        if (len == 8U) omni_put_le16(&out[4], (uint16_t)(s->sensors[i].value >> 16));
    }
    put_sum(out, len);
    *n = len;
    return OMNI_OK;
}

void omni_ibus_reset(omni_ibus_parser_t* p) { omni_zero(p, sizeof(*p)); }

static bool length_ok(uint8_t b) { return b >= 4U && b <= OMNI_IBUS_MAX; }

static void drop(omni_ibus_parser_t* p, uint8_t k)
{
    omni_shift(p->buf, k, (size_t)(p->n - k));
    p->n = (uint8_t)(p->n - k);
}

int omni_ibus_parse(omni_ibus_parser_t* p, uint8_t byte, uint8_t flags, omni_ibus_packet_t* out)
{
    if (p->consumed) {
        drop(p, p->consumed);
        p->consumed = 0;
    }
    if (flags & (OMNI_RX_IDLE | OMNI_RX_OVERRUN | OMNI_RX_RESTART)) {
        /* Packets are sent whole; a gap ends whatever was being assembled. */
        if (p->n && (flags & OMNI_RX_IDLE)) OMNI_COUNT(p->diag.framing_errors);
        else if (p->n) OMNI_COUNT(p->diag.discontinuities);
        if (flags & OMNI_RX_OVERRUN) OMNI_COUNT(p->diag.overruns);
        p->n = 0;
        p->damaged = 0;
    }
    if (p->n == 0U && !length_ok(byte)) {
        OMNI_COUNT(p->diag.resyncs);
        return OMNI_IBUS_NONE;
    }
    if (flags & OMNI_RX_ERRORS) p->damaged = 1;
    p->buf[p->n++] = byte;
    while (p->n >= 2U && p->n >= p->buf[0]) {
        const uint8_t len = p->buf[0];
        if (!p->damaged && sum_ok(p->buf, len)) {
            OMNI_COUNT(p->diag.frames);
            p->consumed = len;
            out->length = len;
            out->command = (uint8_t)(p->buf[1] & 0xF0U);
            out->address = (uint8_t)(p->buf[1] & 0x0FU);
            out->data = &p->buf[2];
            out->data_length = (uint8_t)(len - 4U);
            if (len == OMNI_IBUS_RC_SIZE && p->buf[1] == 0x40U) return OMNI_IBUS_RC;
            if (out->command >= OMNI_IBUS_DISCOVER && out->command <= OMNI_IBUS_MEASURE && out->address)
                return len == 4U ? OMNI_IBUS_POLL : OMNI_IBUS_REPLY;
            OMNI_COUNT(p->diag.opaque);
            return OMNI_IBUS_OTHER;
        }
        if (p->damaged) OMNI_COUNT(p->diag.framing_errors);
        else OMNI_COUNT(p->diag.checksum_errors);
        p->damaged = 0;
        /* Look for the next plausible length byte. */
        uint8_t i = 1;
        while (i < p->n && !length_ok(p->buf[i])) i++;
        OMNI_COUNT(p->diag.resyncs);
        drop(p, i);
    }
    return OMNI_IBUS_NONE;
}

#endif
