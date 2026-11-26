#include "crsf.h"

#if OMNI_CRSF

#include "crc.h"
#include "util.h"

const omni_uart_config_t omni_crsf_uart = {OMNI_CRSF_BAUD, OMNI_PARITY_NONE, 1, 0, OMNI_FULL_DUPLEX};
const omni_uart_config_t omni_crsf_elrs_uart = {OMNI_CRSF_ELRS_BAUD, OMNI_PARITY_NONE, 1, 0, OMNI_FULL_DUPLEX};

int omni_crsf_check(const uint8_t* buf, size_t n, omni_crsf_frame_t* out)
{
    if (!buf || !out || n < 4U) return OMNI_E_ARGUMENT;
    const uint8_t len = buf[1];
    if (len < 2U || len > OMNI_CRSF_MAX - 2U || (size_t)len + 2U != n) return OMNI_E_RANGE;
    if (omni_crc8_d5(0, &buf[2], (size_t)len - 1U) != buf[n - 1U]) return OMNI_E_RANGE;
    out->sync = buf[0];
    out->type = buf[2];
    out->extended = buf[2] >= OMNI_CRSF_EXTENDED;
    if (out->extended) {
        if (len < 4U) return OMNI_E_RANGE;
        out->destination = buf[3];
        out->origin = buf[4];
        out->payload = &buf[5];
        out->length = (uint8_t)(len - 4U);
    } else {
        out->destination = out->origin = 0;
        out->payload = &buf[3];
        out->length = (uint8_t)(len - 2U);
    }
    return OMNI_OK;
}

static int want(const omni_crsf_frame_t* f, const void* out, uint8_t type, uint8_t length)
{
    if (!f || !out) return OMNI_E_ARGUMENT;
    return f->type == type && f->length >= length ? OMNI_OK : OMNI_E_RANGE;
}

int omni_crsf_channels(const omni_crsf_frame_t* f, omni_channels_t* out)
{
    const int r = want(f, out, OMNI_CRSF_RC_CHANNELS, 22);
    if (r) return r;
    omni_zero(out, sizeof(*out));
    for (unsigned i = 0; i < 16U; i++) out->value[i] = omni_get11(f->payload, i);
    out->present = 0xFFFFU;
    out->count = 16;
    out->encoding = OMNI_ENC_CRSF;
    /* CRSF has no failsafe flag: the receiver stops sending channels, and link quality is in the
     * link statistics frame. */
    out->failsafe = OMNI_UNAVAILABLE;
    out->frame_lost = OMNI_UNAVAILABLE;
    return OMNI_OK;
}

int omni_crsf_link(const omni_crsf_frame_t* f, omni_crsf_link_t* out)
{
    const int r = want(f, out, OMNI_CRSF_LINK_STATS, 10);
    if (r) return r;
    const uint8_t* p = f->payload;
    out->up_rssi1 = p[0];
    out->up_rssi2 = p[1];
    out->up_lq = p[2];
    out->up_snr = (int8_t)p[3];
    out->antenna = p[4];
    out->rf_mode = p[5];
    out->up_power = p[6];
    out->down_rssi = p[7];
    out->down_lq = p[8];
    out->down_snr = (int8_t)p[9];
    return OMNI_OK;
}

int omni_crsf_battery(const omni_crsf_frame_t* f, omni_crsf_battery_t* out)
{
    const int r = want(f, out, OMNI_CRSF_BATTERY, 8);
    if (r) return r;
    out->voltage = (int16_t)omni_be16(&f->payload[0]);
    out->current = (int16_t)omni_be16(&f->payload[2]);
    out->used = omni_be24(&f->payload[4]);
    out->remaining = f->payload[7];
    return OMNI_OK;
}

int omni_crsf_gps(const omni_crsf_frame_t* f, omni_crsf_gps_t* out)
{
    const int r = want(f, out, OMNI_CRSF_GPS, 15);
    if (r) return r;
    out->lat = (int32_t)omni_be32(&f->payload[0]);
    out->lon = (int32_t)omni_be32(&f->payload[4]);
    out->speed = omni_be16(&f->payload[8]);
    out->heading = omni_be16(&f->payload[10]);
    out->altitude = omni_be16(&f->payload[12]);
    out->satellites = f->payload[14];
    return OMNI_OK;
}

int omni_crsf_attitude(const omni_crsf_frame_t* f, omni_crsf_attitude_t* out)
{
    const int r = want(f, out, OMNI_CRSF_ATTITUDE, 6);
    if (r) return r;
    out->pitch = (int16_t)omni_be16(&f->payload[0]);
    out->roll = (int16_t)omni_be16(&f->payload[2]);
    out->yaw = (int16_t)omni_be16(&f->payload[4]);
    return OMNI_OK;
}

int omni_crsf_encode(uint8_t sync, uint8_t type, uint8_t destination, uint8_t origin, const uint8_t* payload,
                     size_t length, uint8_t* out, size_t size, size_t* n)
{
    if (!out || !n || (!payload && length)) return OMNI_E_ARGUMENT;
    const size_t head = type >= OMNI_CRSF_EXTENDED ? 5U : 3U, total = head + length + 1U;
    if (total > OMNI_CRSF_MAX) return OMNI_E_RANGE;
    if (total > size) return OMNI_E_SPACE;
    out[0] = sync;
    out[1] = (uint8_t)(total - 2U);
    out[2] = type;
    if (head == 5U) {
        out[3] = destination;
        out[4] = origin;
    }
    omni_copy(&out[head], payload, length);
    out[total - 1U] = omni_crc8_d5(0, &out[2], total - 3U);
    *n = total;
    return OMNI_OK;
}

int omni_crsf_encode_channels(uint8_t sync, const uint16_t channels[16], uint8_t* out, size_t size, size_t* n)
{
    uint8_t p[22] = {0};
    if (!channels) return OMNI_E_ARGUMENT;
    for (unsigned i = 0; i < 16U; i++) {
        if (channels[i] > 0x7FFU) return OMNI_E_RANGE;
        omni_put11(p, i, channels[i]);
    }
    return omni_crsf_encode(sync, OMNI_CRSF_RC_CHANNELS, 0, 0, p, sizeof(p), out, size, n);
}

int omni_crsf_encode_link(uint8_t sync, const omni_crsf_link_t* l, uint8_t* out, size_t size, size_t* n)
{
    if (!l) return OMNI_E_ARGUMENT;
    const uint8_t p[10] = {l->up_rssi1, l->up_rssi2, l->up_lq, (uint8_t)l->up_snr, l->antenna, l->rf_mode,
                           l->up_power, l->down_rssi, l->down_lq, (uint8_t)l->down_snr};
    return omni_crsf_encode(sync, OMNI_CRSF_LINK_STATS, 0, 0, p, sizeof(p), out, size, n);
}

int omni_crsf_encode_battery(uint8_t sync, const omni_crsf_battery_t* b, uint8_t* out, size_t size, size_t* n)
{
    uint8_t p[8];
    if (!b) return OMNI_E_ARGUMENT;
    if (b->used > 0xFFFFFFU) return OMNI_E_RANGE;
    omni_put_be16(&p[0], (uint16_t)b->voltage);
    omni_put_be16(&p[2], (uint16_t)b->current);
    omni_put_be24(&p[4], b->used);
    p[7] = b->remaining;
    return omni_crsf_encode(sync, OMNI_CRSF_BATTERY, 0, 0, p, sizeof(p), out, size, n);
}

int omni_crsf_encode_gps(uint8_t sync, const omni_crsf_gps_t* g, uint8_t* out, size_t size, size_t* n)
{
    uint8_t p[15];
    if (!g) return OMNI_E_ARGUMENT;
    omni_put_be32(&p[0], (uint32_t)g->lat);
    omni_put_be32(&p[4], (uint32_t)g->lon);
    omni_put_be16(&p[8], g->speed);
    omni_put_be16(&p[10], g->heading);
    omni_put_be16(&p[12], g->altitude);
    p[14] = g->satellites;
    return omni_crsf_encode(sync, OMNI_CRSF_GPS, 0, 0, p, sizeof(p), out, size, n);
}

int omni_crsf_encode_attitude(uint8_t sync, const omni_crsf_attitude_t* a, uint8_t* out, size_t size, size_t* n)
{
    uint8_t p[6];
    if (!a) return OMNI_E_ARGUMENT;
    omni_put_be16(&p[0], (uint16_t)a->pitch);
    omni_put_be16(&p[2], (uint16_t)a->roll);
    omni_put_be16(&p[4], (uint16_t)a->yaw);
    return omni_crsf_encode(sync, OMNI_CRSF_ATTITUDE, 0, 0, p, sizeof(p), out, size, n);
}

int omni_crsf_encode_mode(uint8_t sync, const char* mode, uint8_t* out, size_t size, size_t* n)
{
    uint8_t p[OMNI_CRSF_MAX - 4U];
    size_t len = 0;
    if (!mode) return OMNI_E_ARGUMENT;
    while (mode[len] && len < sizeof(p) - 1U) {
        p[len] = (uint8_t)mode[len];
        len++;
    }
    p[len++] = 0;
    return omni_crsf_encode(sync, OMNI_CRSF_FLIGHT_MODE, 0, 0, p, len, out, size, n);
}

void omni_crsf_accept(omni_crsf_parser_t* p, uint8_t sync, bool accept)
{
    if (accept) p->sync[sync >> 5] |= 1U << (sync & 31U);
    else p->sync[sync >> 5] &= ~(1U << (sync & 31U));
}

void omni_crsf_reset(omni_crsf_parser_t* p)
{
    omni_zero(p, sizeof(*p));
    omni_crsf_accept(p, OMNI_CRSF_ADDR_FC, true);
    omni_crsf_accept(p, OMNI_CRSF_ADDR_BROADCAST, true);
    omni_crsf_accept(p, OMNI_CRSF_ADDR_RADIO, true);
    omni_crsf_accept(p, OMNI_CRSF_ADDR_RECEIVER, true);
    omni_crsf_accept(p, OMNI_CRSF_ADDR_TX_MODULE, true);
}

static bool sync_ok(const omni_crsf_parser_t* p, uint8_t b) { return (p->sync[b >> 5] >> (b & 31U)) & 1U; }

static void drop(omni_crsf_parser_t* p, uint8_t k)
{
    omni_shift(p->buf, k, (size_t)(p->n - k));
    p->n = (uint8_t)(p->n - k);
}

/* Drop the first byte, then everything up to the next acceptable sync byte. */
static void resync(omni_crsf_parser_t* p)
{
    uint8_t i = 1;
    while (i < p->n && !sync_ok(p, p->buf[i])) i++;
    OMNI_COUNT(p->diag.resyncs);
    drop(p, i);
}

bool omni_crsf_parse(omni_crsf_parser_t* p, uint8_t byte, uint8_t flags, omni_crsf_frame_t* out)
{
    if (p->consumed) {
        drop(p, p->consumed);
        p->consumed = 0;
    }
    if (flags & (OMNI_RX_ERRORS | OMNI_RX_OVERRUN | OMNI_RX_RESTART)) {
        if (flags & OMNI_RX_OVERRUN) OMNI_COUNT(p->diag.overruns);
        if (flags & OMNI_RX_ERRORS) OMNI_COUNT(p->diag.framing_errors);
        else if (p->n) OMNI_COUNT(p->diag.discontinuities);
        p->n = 0;
        if (flags & OMNI_RX_ERRORS) return false;     /* the byte itself is damaged */
    }
    if (p->n == 0U && !sync_ok(p, byte)) {
        OMNI_COUNT(p->diag.resyncs);
        return false;
    }
    p->buf[p->n++] = byte;
    for (;;) {
        if (p->n < 2U) return false;
        if (p->buf[1] < 2U || p->buf[1] > OMNI_CRSF_MAX - 2U) {
            OMNI_COUNT(p->diag.framing_errors);
            resync(p);
            continue;
        }
        const uint8_t need = (uint8_t)(p->buf[1] + 2U);
        if (p->n < need) return false;
        if (omni_crsf_check(p->buf, need, out) == OMNI_OK) {
            OMNI_COUNT(p->diag.frames);
            p->consumed = need;
            return true;
        }
        OMNI_COUNT(p->diag.checksum_errors);
        resync(p);
    }
}

#endif
