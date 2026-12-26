/*
 * Flat entry points for tests/omni.py (ctypes): ports by index, events and status as integers.
 */
#include "port.h"

#include <string.h>

#define PORTS 4

/* Either type of port: both begin with the omni_port_t that everything but the set-up takes. */
static union {
    omni_port_t port;
    omni_full_port_t full;
    omni_output_port_t output;
} ports[PORTS];
static omni_port_hw_t hws[PORTS];

size_t t_sizeof_port(void) { return sizeof(omni_full_port_t); }

/* cfg[15]: use the storage of an output port */
int t_init(int i, const uint32_t hw[8], const uint32_t cfg[16], uint32_t now)
{
    omni_port_hw_t* h = &hws[i];
    memset(h, 0, sizeof *h);
    h->usart = (uint8_t)hw[0];
    h->timer = (uint8_t)hw[1];
    h->channel = (uint8_t)hw[2];
    h->dma = (uint8_t)hw[3];
    h->rx_pin = (uint16_t)hw[4];
    h->tx_pin = (uint16_t)hw[5];
    h->timer_pin = (uint16_t)hw[6];
    h->flags = (uint8_t)hw[7];
    omni_port_config_t c = omni_port_defaults((uint8_t)cfg[0]);
    c.protocol = (uint8_t)cfg[1];
    if (cfg[2] != 0xFFFFFFFFU) c.allowed = cfg[2];
    c.variant = (uint8_t)cfg[3];
    c.ibus_variant = (uint8_t)cfg[4];
    c.rate = (uint16_t)cfg[5];
    c.period_us = cfg[6];
    c.srxl2_policy = (uint8_t)cfg[7];
    c.srxl2_id = (uint8_t)cfg[8];
    c.srxl2_uid = cfg[9];
    if (cfg[10]) c.link_timeout_ms = (uint16_t)cfg[10];
    c.redetect = (uint8_t)cfg[11];
    if (cfg[12] || cfg[13]) {
        c.dshot_zero = (uint16_t)cfg[12];
        c.dshot_one = (uint16_t)cfg[13];
    }
    c.fourpm_scale = (uint8_t)cfg[14];
    memset(&ports[i], 0xA5, sizeof ports[i]);
    return cfg[15] ? omni_output_port_init(&ports[i].output, h, &c, now) : omni_port_init(&ports[i].full, h, &c, now);
}

int t_check(int n, uint32_t* culprit)
{
    omni_port_t* list[PORTS];
    for (int i = 0; i < n; i++) list[i] = &ports[i].port;
    unsigned c = 0;
    const int r = omni_ports_check(list, (unsigned)n, &c);
    *culprit = c;
    return r;
}

void t_rx(int i, const uint8_t* data, int n, uint8_t first_flags)
{
    for (int k = 0; k < n; k++) omni_port_rx_byte(&ports[i].port, data[k], k == 0 ? first_flags : 0U);
}

void t_edge(int i, uint32_t ticks, uint8_t level, uint8_t flags) { omni_port_rx_edge(&ports[i].port, ticks, level, flags); }
void t_tx_done(int i) { omni_port_tx_done(&ports[i].port); }
void t_poll(int i, uint32_t now) { omni_port_poll(&ports[i].port, now); }
void t_stop(int i) { omni_port_stop(&ports[i].port); }
void t_redetect(int i, uint32_t now) { omni_port_redetect(&ports[i].port, now); }

/* type, protocol, time, then up to 6 values by type */
int t_event(int i, int32_t out[9])
{
    omni_event_t e;
    if (!omni_port_event(&ports[i].port, &e)) return 0;
    memset(out, 0, 9 * sizeof(int32_t));
    out[0] = e.type;
    out[1] = e.protocol;
    out[2] = (int32_t)e.time_ms;
    int32_t* v = &out[3];
    switch (e.type) {
    case OMNI_EV_DETECTION:
        v[0] = e.u.detection.state;
        v[1] = e.u.detection.protocol;
        break;
    case OMNI_EV_LINK:
        v[0] = e.u.link;
        break;
    case OMNI_EV_CRSF_LINK:
        v[0] = e.u.crsf_link.up_rssi1;
        v[1] = e.u.crsf_link.up_lq;
        v[2] = e.u.crsf_link.up_snr;
        v[3] = e.u.crsf_link.rf_mode;
        v[4] = e.u.crsf_link.down_lq;
        break;
    case OMNI_EV_CRSF_BATTERY:
        v[0] = e.u.crsf_battery.voltage;
        v[1] = e.u.crsf_battery.current;
        v[2] = (int32_t)e.u.crsf_battery.used;
        v[3] = e.u.crsf_battery.remaining;
        break;
    case OMNI_EV_CRSF_OTHER:
        v[0] = e.u.crsf_type;
        break;
    case OMNI_EV_ESC_TELEM:
        v[0] = e.u.esc.temperature;
        v[1] = e.u.esc.voltage;
        v[2] = e.u.esc.current;
        v[3] = e.u.esc.consumption;
        v[4] = e.u.esc.erpm;
        v[5] = e.u.esc.source;
        break;
    case OMNI_EV_DSHOT:
        v[0] = e.u.dshot.cmd.value;
        v[1] = e.u.dshot.cmd.telemetry;
        v[2] = e.u.dshot.rate;
        v[3] = e.u.dshot.inverted;
        v[4] = e.u.dshot.cmd.kind;
        break;
    case OMNI_EV_DSHOT_TELEM:
        v[0] = e.u.dshot_telem.type;
        v[1] = e.u.dshot_telem.value;
        break;
    case OMNI_EV_EDT:
        v[0] = e.u.edt.state;
        v[1] = e.u.edt.version;
        break;
    case OMNI_EV_PULSE:
        v[0] = (int32_t)e.u.pulse.width_ns;
        v[1] = (int32_t)e.u.pulse.period_ns;
        break;
    case OMNI_EV_SRXL2:
        v[0] = e.u.srxl2.master;
        v[1] = (int32_t)e.u.srxl2.baud;
        break;
    case OMNI_EV_HAL_ERROR:
        v[0] = e.u.result;
        break;
    case OMNI_EV_OVERRUN:
        v[0] = (int32_t)e.u.lost;
        break;
    case OMNI_EV_FOURPM_CMD:
        v[0] = e.u.fourpm_cmd.mode;
        v[1] = e.u.fourpm_cmd.dir;
        v[2] = e.u.fourpm_cmd.seq;
        v[3] = e.u.fourpm_cmd.value;
        break;
    case OMNI_EV_FOURPM_TELEM:
        v[0] = e.u.fourpm_telem.fault;
        v[1] = e.u.fourpm_telem.aux_id;
        v[2] = e.u.fourpm_telem.aux_val;
        v[3] = e.u.fourpm_telem.period_code;
        v[4] = e.u.fourpm_telem.period_us;
        break;
    default:
        break;
    }
    return 1;
}

/* detection, protocol, link, failsafe, frame_lost, baud, dshot_rate, frames, rx_overruns, edge_overruns */
void t_status(int i, uint32_t out[10])
{
    const omni_port_status_t* s = omni_port_status(&ports[i].port);
    out[0] = s->detection;
    out[1] = s->protocol;
    out[2] = s->link;
    out[3] = s->failsafe;
    out[4] = s->frame_lost;
    out[5] = s->baud;
    out[6] = s->dshot_rate;
    out[7] = s->frames;
    out[8] = s->rx_overruns;
    out[9] = s->edge_overruns;
}

/* values[32]; meta: encoding, count, failsafe, frame_lost, digital mask, seq; returns present */
uint32_t t_channels(int i, uint16_t values[32], uint32_t meta[6])
{
    omni_channels_t ch;
    uint32_t seq;
    omni_port_channels(&ports[i].port, &ch, &seq);
    memset(values, 0, 32 * sizeof(uint16_t));
    memcpy(values, ch.value, sizeof ch.value);
    meta[0] = ch.encoding;
    meta[1] = ch.count;
    meta[2] = ch.failsafe;
    meta[3] = ch.frame_lost;
    meta[4] = ch.digital;
    meta[5] = seq;
    return ch.present;
}

uint32_t t_age(int i, uint8_t slot, uint32_t now) { return omni_port_channel_age(&ports[i].port, slot, now); }
int t_pulse(int i, uint32_t ns) { return omni_port_pulse(&ports[i].port, ns); }
int t_dshot(int i, uint16_t value, int telemetry, uint32_t now) { return omni_port_dshot(&ports[i].port, value, telemetry != 0, now); }
int t_fourpm(int i, uint8_t mode, uint8_t dir, uint8_t seq, uint16_t value, uint32_t now)
{
    const omni_fourpm_cmd_t cmd = {mode, dir, seq, value};
    return omni_port_fourpm(&ports[i].port, &cmd, now);
}
int t_fourpm_telem(int i, uint8_t fault, uint8_t aux_id, uint8_t aux_val, uint16_t period_code)
{
    const omni_fourpm_telem_t telem = {fault, aux_id, aux_val, period_code, 0};
    return omni_port_fourpm_telem(&ports[i].port, &telem);
}
int t_send_channels(int i, const uint16_t* v, uint8_t n, uint8_t flags) { return omni_port_send_channels(&ports[i].port, v, n, flags); }
int t_send(int i, const uint8_t* d, uint16_t n) { return omni_port_send(&ports[i].port, d, n); }
void t_srxl2_telemetry(int i, const uint8_t d[16]) { omni_port_srxl2_telemetry(&ports[i].port, d); }
void t_esc_requested(int i, uint8_t esc, uint32_t now) { omni_port_esc_requested(&ports[i].port, esc, now); }

void t_ibus_sensor(int i, uint8_t index, uint8_t type, uint8_t size, uint32_t value)
{
    omni_ibus_sensors_t* s = omni_port_ibus_sensors(&ports[i].port);
    if (!s) return;
    s->sensors[index].type = type;
    s->sensors[index].size = size;
    s->sensors[index].value = value;
    if (index + 1U > s->count) s->count = (uint8_t)(index + 1U);
}

int t_has_ibus_sensors(int i) { return omni_port_ibus_sensors(&ports[i].port) != 0; }

/* ---- Codecs -------------------------------------------------------------------------------- */

int t_sbus_decode(const uint8_t* frame, uint16_t values[18], uint32_t meta[4])
{
    omni_sbus_frame_t f;
    const int r = omni_sbus_decode(frame, &f);
    memcpy(values, f.ch.value, 18 * sizeof(uint16_t));
    meta[0] = f.ch.failsafe;
    meta[1] = f.ch.frame_lost;
    meta[2] = f.footer;
    meta[3] = f.sbus2;
    return r;
}

int t_dsm_channels(const uint8_t frame[16], uint8_t resolution, uint16_t values[32], uint32_t* present)
{
    omni_dsm_frame_t f;
    omni_channels_t ch;
    omni_dsm_split(frame, &f);
    const int r = omni_dsm_channels(&f, resolution, &ch);
    memcpy(values, ch.value, 32 * sizeof(uint16_t));
    *present = ch.present;
    return r;
}

int t_ibus_rc_decode(const uint8_t frame[32], uint8_t variant, uint16_t values[32], uint32_t* present)
{
    omni_channels_t ch;
    const int r = omni_ibus_rc_decode(frame, variant, &ch);
    memcpy(values, ch.value, 32 * sizeof(uint16_t));
    *present = ch.present;
    return r;
}

int t_dshot_unpack(uint16_t frame, int bidir, uint32_t out[3])
{
    omni_dshot_cmd_t c;
    const int r = omni_dshot_unpack(frame, bidir != 0, &c);
    out[0] = c.value;
    out[1] = c.telemetry;
    out[2] = c.kind;
    return r;
}

int t_dshot_reply_edges(const uint32_t* ticks, const uint8_t* levels, int n, uint32_t hz, uint32_t bit_ticks,
                        uint16_t* value)
{
    omni_edge_t e[32];
    const omni_clock_t c = {hz, 1, 32, 0};
    for (int k = 0; k < n && k < 32; k++) {
        e[k].ticks = ticks[k];
        e[k].level = levels[k];
        e[k].flags = 0;
    }
    return omni_dshot_reply_decode(e, (unsigned)n, &c, bit_ticks, value);
}

/* Edges into a bare DShot receiver: returns frames decoded; out: frame, rate, inverted, checksum_ok. */
int t_dshot_rx(const uint32_t* ticks, const uint8_t* levels, int n, uint32_t hz, uint32_t* out, int max)
{
    omni_dshot_rx_t r;
    const omni_clock_t c = {hz, 1, 32, 0};
    omni_dshot_rx_reset(&r);
    int frames = 0;
    for (int k = 0; k <= n && frames < max; k++) {
        omni_dshot_rx_frame_t f;
        bool got;
        if (k < n) {
            const omni_edge_t e = {ticks[k], levels[k], 0};
            got = omni_dshot_rx_edge(&r, &c, &e, &f);
        } else {
            got = omni_dshot_rx_idle(&r, &c, &f);
        }
        if (got) {
            out[4 * frames + 0] = f.frame;
            out[4 * frames + 1] = f.rate;
            out[4 * frames + 2] = f.inverted;
            out[4 * frames + 3] = f.checksum_ok;
            frames++;
        }
    }
    return frames;
}

void t_fourpm_pack_cmd(uint8_t mode, uint8_t dir, uint8_t seq, uint16_t value, uint8_t out[3])
{
    const omni_fourpm_cmd_t cmd = {mode, dir, seq, value};
    omni_fourpm_pack_cmd(&cmd, out);
}

int t_fourpm_unpack_cmd(const uint8_t frame[3], uint32_t out[4])
{
    omni_fourpm_cmd_t cmd;
    const int r = omni_fourpm_unpack_cmd(frame, &cmd);
    out[0] = cmd.mode;
    out[1] = cmd.dir;
    out[2] = cmd.seq;
    out[3] = cmd.value;
    return r;
}

void t_fourpm_pack_telem(uint8_t fault, uint8_t aux_id, uint8_t aux_val, uint16_t period_code, uint8_t out[4])
{
    const omni_fourpm_telem_t telem = {fault, aux_id, aux_val, period_code, 0};
    omni_fourpm_pack_telem(&telem, out);
}

int t_fourpm_unpack_telem(const uint8_t frame[4], uint32_t out[5])
{
    omni_fourpm_telem_t telem;
    const int r = omni_fourpm_unpack_telem(frame, &telem);
    out[0] = telem.fault;
    out[1] = telem.aux_id;
    out[2] = telem.aux_val;
    out[3] = telem.period_code;
    out[4] = telem.period_us;
    return r;
}

int t_fourpm_timing(uint32_t hz, uint8_t scale, uint32_t out[7])
{
    omni_fourpm_timing_t t;
    const int r = omni_fourpm_timing(hz, scale, &t);
    if (r == OMNI_OK) {
        out[0] = t.sync;
        out[1] = t.bin[0];
        out[2] = t.bin[1];
        out[3] = t.bin[2];
        out[4] = t.bin[3];
        out[5] = t.sync_min;
        out[6] = t.sync_max;
    }
    return r;
}

int t_fourpm_encode_intervals(uint32_t hz, uint8_t scale, const uint8_t* frame, uint8_t n_bytes, uint32_t* out)
{
    omni_fourpm_timing_t t;
    const int r = omni_fourpm_timing(hz, scale, &t);
    if (r != OMNI_OK) return r;
    return omni_fourpm_encode_intervals(&t, frame, n_bytes, out);
}

int t_fourpm_decode_edges(const uint32_t* ticks, const uint8_t* levels, const uint8_t* flags, int n, uint32_t hz,
                        uint8_t bits, uint8_t scale, uint8_t* frame_out, uint8_t expected_bytes)
{
    omni_edge_t e[32];
    const omni_clock_t c = {hz, 1, bits, 0};
    for (int k = 0; k < n && k < 32; k++) {
        e[k].ticks = ticks[k];
        e[k].level = levels[k];
        e[k].flags = flags ? flags[k] : 0U;
    }
    omni_fourpm_timing_t t;
    const omni_fourpm_timing_t* tp = 0;
    if (scale != 0U) {
        const int r = omni_fourpm_timing(hz, scale, &t);
        if (r != OMNI_OK) return r;
        tp = &t;
    }
    return omni_fourpm_decode_edges(e, (unsigned)n, &c, tp, frame_out, expected_bytes);
}

/* Edges into a bare 4PM streaming receiver: out is 7 words per frame
 * (kind, scale, crc_ok, raw[0..3]); diag is frames, framing_errors, checksum_errors, discontinuities. */
int t_fourpm_rx(const uint32_t* ticks, const uint8_t* levels, const uint8_t* flags, int n, uint32_t hz, uint8_t bits,
              uint8_t scale, uint32_t* out, int max, uint32_t diag[4])
{
    omni_fourpm_rx_t r;
    const omni_clock_t c = {hz, 1, bits, 0};
    omni_fourpm_rx_reset(&r, scale);
    int frames = 0;
    for (int k = 0; k <= n && frames < max; k++) {
        omni_fourpm_rx_frame_t f;
        bool got;
        if (k < n) {
            const omni_edge_t e = {ticks[k], levels[k], flags ? flags[k] : 0U};
            got = omni_fourpm_rx_edge(&r, &c, &e, &f);
        } else {
            got = omni_fourpm_rx_idle(&r, &c, &f);
        }
        if (got) {
            out[7 * frames + 0] = f.kind;
            out[7 * frames + 1] = f.scale;
            out[7 * frames + 2] = f.crc_ok;
            out[7 * frames + 3] = f.raw[0];
            out[7 * frames + 4] = f.raw[1];
            out[7 * frames + 5] = f.raw[2];
            out[7 * frames + 6] = f.raw[3];
            frames++;
        }
    }
    if (diag) {
        diag[0] = r.diag.frames;
        diag[1] = r.diag.framing_errors;
        diag[2] = r.diag.checksum_errors;
        diag[3] = r.diag.discontinuities;
    }
    return frames;
}

/* ---- ESC bootloader -------------------------------------------------------------------------- */

#include "crc.h"
#include "esc_boot.h"

static omni_port_hw_t esc_hw_restart;

uint16_t t_crc16_a001(const uint8_t* p, int n) { return omni_crc16_a001(0, p, (size_t)n); }
int t_esc_connect_message(uint8_t* out) { return omni_esc_boot_connect_message(out); }
int t_esc_address_message(uint16_t address, uint8_t* out) { return omni_esc_boot_address_message(address, out); }
int t_esc_read_message(uint16_t n, uint8_t* out) { return omni_esc_boot_read_message(n, out); }
int t_esc_restart_message(uint8_t* out) { return omni_esc_boot_restart_message(out); }
int t_esc_restart(void) { return omni_esc_boot_restart(&esc_hw_restart); }
int t_esc_acknowledged(const uint8_t* reply, int n) { return omni_esc_boot_acknowledged(reply, (uint16_t)n); }
int t_esc_read_reply(const uint8_t* reply, int reply_n, int n, uint8_t* data)
{
    return omni_esc_boot_read_reply(reply, (uint16_t)reply_n, (uint16_t)n, data);
}

/* info: revision (4 bytes), signature, version, pages */
static void info_out(const omni_esc_boot_info_t* info, uint32_t out[7])
{
    for (int i = 0; i < 4; i++) out[i] = (uint8_t)info->revision[i];
    out[4] = info->signature;
    out[5] = info->version;
    out[6] = info->pages;
}

int t_esc_info(const uint8_t* reply, int n, uint32_t out[7])
{
    omni_esc_boot_info_t info;
    const int r = omni_esc_boot_info(reply, (uint16_t)n, &info);
    if (r == OMNI_OK) info_out(&info, out);
    return r;
}

static omni_port_hw_t esc_hw;

/* The info of the last connect, which the sessions below are given; t_esc_forget() clears it. */
static omni_esc_boot_info_t esc_info;
void t_esc_forget(void) { memset(&esc_info, 0, sizeof esc_info); }

int t_esc_connect(uint32_t out[7])
{
    const int r = omni_esc_boot_connect(&esc_hw, &esc_info);
    if (r == OMNI_OK) info_out(&esc_info, out);
    return r;
}

int t_esc_read(uint32_t address, uint8_t* out, uint32_t n) { return omni_esc_boot_read(&esc_hw, &esc_info, address, out, n); }
int t_esc_buffer_message(uint16_t n, uint8_t* out) { return omni_esc_boot_buffer_message(n, out); }
int t_esc_program_message(uint8_t* out) { return omni_esc_boot_program_message(out); }
int t_esc_erase_message(uint8_t* out) { return omni_esc_boot_erase_message(out); }
int t_esc_erase(uint32_t address) { return omni_esc_boot_erase(&esc_hw, &esc_info, address); }
int t_esc_write(uint32_t address, const uint8_t* data, uint32_t n)
{
    return omni_esc_boot_write(&esc_hw, &esc_info, address, data, n);
}
int t_esc_verify(uint32_t address, const uint8_t* data, uint32_t n)
{
    return omni_esc_boot_verify(&esc_hw, &esc_info, address, data, n);
}
int t_esc_flash(uint16_t page, uint32_t address, const uint8_t* data, uint32_t n)
{
    return omni_esc_boot_flash(&esc_hw, &esc_info, page, address, data, n);
}
int t_esc_page(uint16_t signature)
{
    omni_esc_boot_info_t info = {.signature = signature};
    return omni_esc_boot_page(&info);
}
int t_esc_shift(uint16_t signature)
{
    omni_esc_boot_info_t info = {.signature = signature};
    return (int)omni_esc_boot_shift(&info);
}
uint32_t t_esc_am32_settings(uint16_t signature)
{
    omni_esc_boot_info_t info = {.signature = signature};
    return omni_esc_boot_am32_settings(&info);
}

/* ---- ArduPilot bootloader ------------------------------------------------------------------- */

#include "ap_boot.h"

static const omni_port_hw_t ap_hw = {.usart = 3, .tx_pin = OMNI_PIN('B', 10, 7), .rx_pin = OMNI_PIN('B', 11, 7)};

int t_ap_command(uint8_t opcode, uint8_t* out) { return omni_ap_boot_command(opcode, out); }
int t_ap_get_device(uint8_t param, uint8_t* out) { return omni_ap_boot_get_device(param, out); }
int t_ap_prog_multi(const uint8_t* data, uint16_t n, uint8_t* out) { return omni_ap_boot_prog_multi(data, n, out); }
int t_ap_set_baud(uint32_t baud, uint8_t* out) { return omni_ap_boot_set_baud(baud, out); }
int t_ap_reply(const uint8_t* reply, int reply_n, int n, uint8_t* data, uint8_t* status)
{
    return omni_ap_boot_reply(reply, (uint16_t)reply_n, (uint16_t)n, data, status);
}
uint32_t t_ap_image_crc(const uint8_t* image, uint32_t n, uint32_t fw_size)
{
    return omni_ap_boot_image_crc(image, n, fw_size);
}
int t_ap_attach(void) { return omni_hal_link_attach(&ap_hw); }
int t_ap_sync(uint32_t timeout_ms) { return omni_ap_boot_sync(&ap_hw, 0, timeout_ms); }
int t_ap_identify(uint32_t out[4])
{
    omni_ap_boot_info_t info;
    const int r = omni_ap_boot_identify(&ap_hw, 0, &info);
    if (r == OMNI_OK) {
        out[0] = info.bl_rev;
        out[1] = info.board_id;
        out[2] = info.board_rev;
        out[3] = info.fw_size;
    }
    return r;
}
int t_ap_erase(void) { return omni_ap_boot_erase(&ap_hw, 0, false); }
int t_ap_program(const uint8_t* data, uint32_t n) { return omni_ap_boot_program(&ap_hw, 0, data, n); }
int t_ap_get_crc(uint32_t* crc) { return omni_ap_boot_get_crc(&ap_hw, 0, crc); }
int t_ap_boot(void) { return omni_ap_boot_boot(&ap_hw, 0); }

static int read_memory(void* ctx, uint32_t offset, uint8_t* out, uint16_t n)
{
    memcpy(out, (const uint8_t*)ctx + offset, n);
    return OMNI_OK;
}

int t_ap_flash(const uint8_t* image, uint32_t n, uint32_t fw_size)
{
    omni_ap_boot_info_t info = {.bl_rev = 5, .fw_size = fw_size};
    return omni_ap_boot_flash(&ap_hw, 0, &info, read_memory, (void*)(uintptr_t)image, n);
}
