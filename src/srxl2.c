#include "srxl2.h"

#if OMNI_SRXL2

#include "crc.h"
#include "util.h"

#define LISTEN_MS 50U
#define ANNOUNCE_MS 200U
#define SILENCE_MS 50U

const omni_uart_config_t omni_srxl2_uart = {OMNI_SRXL2_BAUD, OMNI_PARITY_NONE, 1, 0, OMNI_HALF_DUPLEX};
const omni_uart_config_t omni_srxl2_fast_uart = {OMNI_SRXL2_FAST_BAUD, OMNI_PARITY_NONE, 1, 0, OMNI_HALF_DUPLEX};

int omni_srxl2_check(const uint8_t* buf, size_t n)
{
    if (!buf) return OMNI_E_ARGUMENT;
    if (n < 5U || n > OMNI_SRXL2_MAX || buf[0] != OMNI_SRXL2_ID || buf[2] != n) return OMNI_E_RANGE;
    return omni_crc16_xmodem(0, buf, n - 2U) == omni_be16(&buf[n - 2U]) ? OMNI_OK : OMNI_E_RANGE;
}

int omni_srxl2_handshake(const uint8_t* p, size_t n, omni_srxl2_handshake_t* out)
{
    if (!p || !out) return OMNI_E_ARGUMENT;
    if (n < 14U || p[1] != OMNI_SRXL2_HANDSHAKE) return OMNI_E_RANGE;
    out->src = p[3];
    out->dest = p[4];
    out->priority = p[5];
    out->baud = p[6];
    out->info = p[7];
    out->uid = omni_le32(&p[8]);
    return OMNI_OK;
}

int omni_srxl2_control(const uint8_t* p, size_t n, uint8_t* command, uint8_t* reply_id, omni_channels_t* ch,
                       int8_t* rssi, uint16_t* losses)
{
    if (!p || !command || !reply_id) return OMNI_E_ARGUMENT;
    if (n < 7U || p[1] != OMNI_SRXL2_CONTROL) return OMNI_E_RANGE;
    *command = p[3];
    *reply_id = p[4];
    if (p[3] != OMNI_SRXL2_CMD_CHANNEL && p[3] != OMNI_SRXL2_CMD_FAILSAFE) return OMNI_OK;
    if (n < 14U) return OMNI_E_RANGE;
    const uint32_t mask = omni_le32(&p[8]);
    unsigned count = 0;
    for (uint32_t m = mask; m; m &= m - 1U) count++;
    if (n < 14U + 2U * count) return OMNI_E_RANGE;
    if (ch) {
        omni_zero(ch, sizeof(*ch));
        const uint8_t* v = &p[12];
        for (unsigned i = 0; i < 32U; i++) {
            if (!(mask >> i & 1U)) continue;
            if (i < OMNI_MAX_CHANNELS) {
                ch->value[i] = omni_le16(v);
                ch->present |= 1U << i;
                ch->count = (uint8_t)(i + 1U);
            }
            v += 2;
        }
        ch->encoding = OMNI_ENC_SRXL2;
        ch->failsafe = p[3] == OMNI_SRXL2_CMD_FAILSAFE ? OMNI_YES : OMNI_NO;
        /* The mask is 0 during a fade: no channel is refreshed, which is the loss indication. */
        ch->frame_lost = mask == 0U ? OMNI_YES : OMNI_NO;
    }
    if (rssi) *rssi = (int8_t)p[5];
    if (losses) *losses = omni_le16(&p[6]);
    return OMNI_OK;
}

static void finish(uint8_t* out, uint8_t type, uint8_t len)
{
    out[0] = OMNI_SRXL2_ID;
    out[1] = type;
    out[2] = len;
    omni_put_be16(&out[len - 2U], omni_crc16_xmodem(0, out, len - 2U));
}

int omni_srxl2_encode_handshake(const omni_srxl2_handshake_t* h, uint8_t* out, size_t size, size_t* n)
{
    if (!h || !out || !n) return OMNI_E_ARGUMENT;
    if (size < 14U) return OMNI_E_SPACE;
    out[3] = h->src;
    out[4] = h->dest;
    out[5] = h->priority;
    out[6] = h->baud;
    out[7] = h->info;
    omni_put_le32(&out[8], h->uid);
    finish(out, OMNI_SRXL2_HANDSHAKE, 14);
    *n = 14;
    return OMNI_OK;
}

int omni_srxl2_encode_channels(uint8_t command, uint8_t reply_id, int8_t rssi, uint16_t losses,
                               const omni_channels_t* ch, uint8_t* out, size_t size, size_t* n)
{
    if (!ch || !out || !n) return OMNI_E_ARGUMENT;
    if (command != OMNI_SRXL2_CMD_CHANNEL && command != OMNI_SRXL2_CMD_FAILSAFE) return OMNI_E_RANGE;
    unsigned count = 0;
    for (uint32_t m = ch->present; m; m &= m - 1U) count++;
    const size_t len = 14U + 2U * count;
    if (len > OMNI_SRXL2_MAX) return OMNI_E_RANGE;
    if (size < len) return OMNI_E_SPACE;
    out[3] = command;
    out[4] = reply_id;
    out[5] = (uint8_t)rssi;
    omni_put_le16(&out[6], losses);
    omni_put_le32(&out[8], ch->present);
    uint8_t* v = &out[12];
    for (unsigned i = 0; i < OMNI_MAX_CHANNELS; i++) {
        if (!(ch->present >> i & 1U)) continue;
        omni_put_le16(v, ch->value[i]);
        v += 2;
    }
    finish(out, OMNI_SRXL2_CONTROL, (uint8_t)len);
    *n = len;
    return OMNI_OK;
}

int omni_srxl2_encode_telemetry(uint8_t dest, const uint8_t data[16], uint8_t* out, size_t size, size_t* n)
{
    if (!data || !out || !n) return OMNI_E_ARGUMENT;
    if (size < 22U) return OMNI_E_SPACE;
    out[3] = dest;
    omni_copy(&out[4], data, 16);
    finish(out, OMNI_SRXL2_TELEMETRY, 22);
    *n = 22;
    return OMNI_OK;
}

void omni_srxl2_reset(omni_srxl2_parser_t* p) { omni_zero(p, sizeof(*p)); }

static void drop(omni_srxl2_parser_t* p, uint8_t k)
{
    omni_shift(p->buf, k, (size_t)(p->n - k));
    p->n = (uint8_t)(p->n - k);
}

static void resync(omni_srxl2_parser_t* p)
{
    uint8_t i = 1;
    while (i < p->n && p->buf[i] != OMNI_SRXL2_ID) i++;
    OMNI_COUNT(p->diag.resyncs);
    drop(p, i);
}

uint8_t omni_srxl2_parse(omni_srxl2_parser_t* p, uint8_t byte, uint8_t flags)
{
    if (p->consumed) {
        drop(p, p->consumed);
        p->consumed = 0;
    }
    if (flags & (OMNI_RX_IDLE | OMNI_RX_OVERRUN | OMNI_RX_RESTART)) {
        if (p->n && (flags & OMNI_RX_IDLE)) OMNI_COUNT(p->diag.framing_errors);
        else if (p->n) OMNI_COUNT(p->diag.discontinuities);
        if (flags & OMNI_RX_OVERRUN) OMNI_COUNT(p->diag.overruns);
        p->n = 0;
        p->damaged = 0;
    }
    if (p->n == 0U && byte != OMNI_SRXL2_ID) {
        OMNI_COUNT(p->diag.resyncs);
        return 0;
    }
    if (flags & OMNI_RX_ERRORS) p->damaged = 1;
    p->buf[p->n++] = byte;
    for (;;) {
        if (p->n < 3U) return 0;
        const uint8_t len = p->buf[2];
        if (len < 5U || len > OMNI_SRXL2_MAX) {
            OMNI_COUNT(p->diag.framing_errors);
            p->damaged = 0;
            resync(p);
            continue;
        }
        if (p->n < len) return 0;
        if (!p->damaged && omni_srxl2_check(p->buf, len) == OMNI_OK) {
            OMNI_COUNT(p->diag.frames);
            p->consumed = len;
            return len;
        }
        if (p->damaged) OMNI_COUNT(p->diag.framing_errors);
        else OMNI_COUNT(p->diag.checksum_errors);
        p->damaged = 0;
        resync(p);
    }
}

/* ---- Device session ------------------------------------------------------------------------ */

enum { LISTEN = 0, ANNOUNCE = 1, RUN = 2 };

static int32_t since(uint32_t now, uint32_t then) { return (int32_t)(now - then); }

static void say_handshake(omni_srxl2_session_t* s, uint8_t dest, omni_srxl2_action_t* act)
{
    const omni_srxl2_handshake_t h = {s->id, dest, s->priority, s->fast, s->info, s->uid};
    size_t n;
    omni_srxl2_encode_handshake(&h, s->out, sizeof(s->out), &n);
    act->send = s->out;
    act->length = (uint8_t)n;
}

void omni_srxl2_session_start(omni_srxl2_session_t* s, uint8_t policy, uint8_t id, uint32_t uid, uint32_t now_ms)
{
    omni_zero(s, sizeof(*s));
    s->policy = policy;
    s->id = id;
    s->uid = uid;
    s->priority = 10;
    s->fast = 1;
    s->announce = 1;
    s->baud = OMNI_SRXL2_BAUD;
    s->started = now_ms;
}

void omni_srxl2_session_attach(omni_srxl2_session_t* s, uint32_t baud, uint32_t now_ms)
{
    s->state = RUN;
    s->heard = 1;
    s->last_rx = now_ms;
    s->baud = baud;
}

void omni_srxl2_session_telemetry(omni_srxl2_session_t* s, const uint8_t data[16])
{
    omni_copy(s->telemetry, data, 16);
    s->telemetry_ready = 1;
}

void omni_srxl2_session_packet(omni_srxl2_session_t* s, const uint8_t* p, uint8_t n, uint32_t now_ms,
                               omni_srxl2_action_t* act)
{
    act->send = 0;
    act->length = 0;
    act->baud = 0;
    s->heard = 1;
    s->last_rx = now_ms;
    s->state = RUN;                       /* the bus is running: no need to announce */
    if (s->policy != OMNI_SRXL2_DEVICE) return;
    omni_srxl2_handshake_t h;
    if (omni_srxl2_handshake(p, n, &h) == OMNI_OK && n == 14U) {
        if (h.dest == s->id) {
            s->master = h.src;
            say_handshake(s, h.src, act);
        }
        if (h.dest == 0xFFU) {
            /* The master's closing broadcast names the bus rate. */
            s->master = h.src;
            const uint32_t baud = (h.baud & 1U) && s->fast ? OMNI_SRXL2_FAST_BAUD : OMNI_SRXL2_BAUD;
            if (baud != s->baud) act->baud = s->baud = baud;
        }
        return;
    }
    uint8_t command, reply;
    if (omni_srxl2_control(p, n, &command, &reply, 0, 0, 0) == OMNI_OK && reply == s->id && s->id != 0U) {
        /* Our turn on the bus: the prepared telemetry, or a zero payload (sensor ID 0, no data)
         * if none is ready, so the slot is still answered. */
        static const uint8_t none[16] = {0};
        size_t len;
        omni_srxl2_encode_telemetry(0xFFU, s->telemetry_ready ? s->telemetry : none, s->out, sizeof(s->out), &len);
        s->telemetry_ready = 0;
        act->send = s->out;
        act->length = (uint8_t)len;
    }
}

void omni_srxl2_session_poll(omni_srxl2_session_t* s, uint32_t now_ms, omni_srxl2_action_t* act)
{
    act->send = 0;
    act->length = 0;
    act->baud = 0;
    if (s->policy != OMNI_SRXL2_DEVICE) return;
    switch (s->state) {
    case LISTEN:
        if (since(now_ms, s->started) < (int32_t)LISTEN_MS) break;
        s->state = (s->id & 0x0FU) == 0U && s->announce ? ANNOUNCE : RUN;
        s->next_announce = now_ms;
        /* fall through */
    case ANNOUNCE:
        if (s->state != ANNOUNCE) break;
        if (since(now_ms, s->started) >= (int32_t)(LISTEN_MS + ANNOUNCE_MS)) {
            s->state = RUN;
        } else if (since(now_ms, s->next_announce) >= 0) {
            s->next_announce = now_ms + 50U;
            say_handshake(s, 0, act);
        }
        break;
    default:
        /* Master silent: it may have browned out; back to 115200 and listen again (7.2.1 step 6). */
        if (s->heard && since(now_ms, s->last_rx) > (int32_t)SILENCE_MS) {
            s->heard = 0;
            s->state = LISTEN;
            s->started = now_ms;
            if (s->baud != OMNI_SRXL2_BAUD) act->baud = s->baud = OMNI_SRXL2_BAUD;
        }
        break;
    }
}

#endif
