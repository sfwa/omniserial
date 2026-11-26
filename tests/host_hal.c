/*
 * A HAL for host tests: records what the port layer asks of the hardware, for tests/omni.py to
 * read back, and completes nothing on its own (the test calls omni_port_tx_done()).
 */
#include "omni_hal.h"

#include <string.h>

#define UNITS 8

typedef struct {
    int uart_on, uart_starts;
    omni_uart_config_t uart;
    int capture_on, capture_starts;
    uint32_t capture_min_hz;
    int pulse_on;
    uint32_t pulse_period_ns, pulse_width;
    int waveform_on, waveform_inverted, waveform_sends, waveform_capture;
    uint32_t waveform_bit_ns;
    uint16_t compare[32];
    uint8_t compare_n;
    uint8_t tx[1024];
    int tx_n;
    int refuse;                 /* the next start fails with this */
} unit_t;

static unit_t units[UNITS];
static uint16_t epoch;

static unit_t* unit_of(const omni_port_hw_t* hw)
{
    return &units[(hw->usart ? hw->usart : hw->timer) % UNITS];
}

static int refused(unit_t* u)
{
    const int r = u->refuse;
    u->refuse = 0;
    return r;
}

int omni_hal_uart_start(const omni_port_hw_t* hw, const omni_uart_config_t* cfg)
{
    unit_t* u = unit_of(hw);
    const int r = refused(u);
    if (r) return r;
    u->uart_on = 1;
    u->uart_starts++;
    u->uart = *cfg;
    return OMNI_OK;
}

void omni_hal_uart_stop(const omni_port_hw_t* hw)
{
    unit_of(hw)->uart_on = 0;
}

int omni_hal_uart_send(const omni_port_hw_t* hw, const uint8_t* data, uint16_t n)
{
    unit_t* u = unit_of(hw);
    if (!u->uart_on) return OMNI_E_STATE;
    if (u->tx_n + n <= (int)sizeof u->tx) {
        memcpy(&u->tx[u->tx_n], data, n);
        u->tx_n += n;
    }
    return OMNI_OK;
}

int omni_hal_capture_start(const omni_port_hw_t* hw, uint32_t min_hz, omni_clock_t* clock)
{
    unit_t* u = &units[hw->timer % UNITS];
    const int r = refused(u);
    if (r) return r;
    u->capture_on = 1;
    u->capture_starts++;
    u->capture_min_hz = min_hz;
    clock->hz = min_hz < 1000000U ? 1000000U : min_hz;
    clock->bits = 32;
    clock->epoch = ++epoch;
    return OMNI_OK;
}

void omni_hal_capture_stop(const omni_port_hw_t* hw)
{
    units[hw->timer % UNITS].capture_on = 0;
}

int omni_hal_pulse_start(const omni_port_hw_t* hw, uint32_t period_ns, bool active_low, omni_clock_t* clock)
{
    unit_t* u = &units[hw->timer % UNITS];
    (void)active_low;
    u->pulse_on = 1;
    u->pulse_period_ns = period_ns;
    clock->hz = 1000000U;
    clock->bits = 32;
    clock->epoch = ++epoch;
    return OMNI_OK;
}

void omni_hal_pulse_set(const omni_port_hw_t* hw, uint32_t width_ticks)
{
    units[hw->timer % UNITS].pulse_width = width_ticks;
}

void omni_hal_pulse_stop(const omni_port_hw_t* hw)
{
    units[hw->timer % UNITS].pulse_on = 0;
    units[hw->timer % UNITS].pulse_width = 0;
}

int omni_hal_waveform_start(const omni_port_hw_t* hw, uint32_t bit_ns, bool inverted, omni_clock_t* clock)
{
    unit_t* u = &units[hw->timer % UNITS];
    u->waveform_on = 1;
    u->waveform_inverted = inverted;
    u->waveform_bit_ns = bit_ns;
    clock->hz = 48000000U;
    clock->bits = 32;
    clock->epoch = ++epoch;
    return OMNI_OK;
}

int omni_hal_waveform_send(const omni_port_hw_t* hw, const uint16_t* compare, uint8_t n, bool then_capture)
{
    unit_t* u = &units[hw->timer % UNITS];
    memcpy(u->compare, compare, (size_t)n * 2U);
    u->compare_n = n;
    u->waveform_sends++;
    u->waveform_capture = then_capture;
    return OMNI_OK;
}

void omni_hal_waveform_stop(const omni_port_hw_t* hw)
{
    units[hw->timer % UNITS].waveform_on = 0;
}

/* ---- For the tests ------------------------------------------------------------------------- */

void host_reset(void)
{
    memset(units, 0, sizeof units);
}

void host_refuse(int unit, int result)
{
    units[unit % UNITS].refuse = result;
}

/* uart_on, starts, baud, parity, stop bits, invert, duplex */
void host_uart(int unit, uint32_t out[7])
{
    const unit_t* u = &units[unit % UNITS];
    out[0] = (uint32_t)u->uart_on;
    out[1] = (uint32_t)u->uart_starts;
    out[2] = u->uart.baud;
    out[3] = u->uart.parity;
    out[4] = u->uart.stop_bits;
    out[5] = u->uart.invert;
    out[6] = u->uart.duplex;
}

/* capture_on, starts, min_hz, pulse_on, period_ns, width, waveform_on, inverted, sends, then_capture, bit_ns */
void host_timer(int unit, uint32_t out[11])
{
    const unit_t* u = &units[unit % UNITS];
    out[0] = (uint32_t)u->capture_on;
    out[1] = (uint32_t)u->capture_starts;
    out[2] = u->capture_min_hz;
    out[3] = (uint32_t)u->pulse_on;
    out[4] = u->pulse_period_ns;
    out[5] = u->pulse_width;
    out[6] = (uint32_t)u->waveform_on;
    out[7] = (uint32_t)u->waveform_inverted;
    out[8] = (uint32_t)u->waveform_sends;
    out[9] = (uint32_t)u->waveform_capture;
    out[10] = u->waveform_bit_ns;
}

int host_compare(int unit, uint16_t* out)
{
    const unit_t* u = &units[unit % UNITS];
    memcpy(out, u->compare, (size_t)u->compare_n * 2U);
    return u->compare_n;
}

/* Bytes sent since the last call. */
int host_take_tx(int unit, uint8_t* out, int max)
{
    unit_t* u = &units[unit % UNITS];
    const int n = u->tx_n < max ? u->tx_n : max;
    memcpy(out, u->tx, (size_t)n);
    memmove(u->tx, u->tx + n, (size_t)(u->tx_n - n));
    u->tx_n -= n;
    return n;
}

/* ---- One-wire link: replies scripted by the test, messages recorded --------------------------- */

#define OW_MAX 8
static struct {
    int attached;
    uint32_t baud;
    uint8_t sent[OW_MAX][300];
    uint16_t sent_n[OW_MAX];
    int sends;
    uint16_t max_ntx;                  /* the longest message sent in one exchange */
    uint8_t reply[OW_MAX][300];
    uint16_t reply_n[OW_MAX];
    int reply_framing[OW_MAX];
    int replies, next;
} ow;

int omni_hal_onewire_attach(const omni_port_hw_t* hw)
{
    (void)hw;
    ow.attached = 1;
    return OMNI_OK;
}

void omni_hal_onewire_release(const omni_port_hw_t* hw)
{
    (void)hw;
    ow.attached = 0;
}

/* ---- A model of the BLHeli bootloader (BLHeliBootLoad.inc), for host_onewire_emulate() ----- */

static struct {
    int on;
    enum { BL_SIGN, BL_SIGN_CRC, BL_COMMAND, BL_DATA, BL_DATA_CRC, BL_RUNNING } state;
    uint16_t boot_start, signature;
    uint32_t page;                         /* what an erase clears */
    int arm;                               /* AM32's: bootloader below 0x1000, erase on a page start */
    uint8_t flash[0x10000];
    uint8_t stuck[0x10000];                /* bits that read 1 whatever is programmed */
    uint8_t msg[6];
    int msg_n, sign_n, data_n;
    uint8_t xram[256];
    uint16_t dptr, count;
    uint16_t crc;                          /* over the bytes of the message being received */
    uint8_t out[300];
    int out_n;
    int erases, programs;
} bl;

static uint16_t crc_a001(uint16_t c, uint8_t b)
{
    c ^= b;
    for (int i = 0; i < 8; i++) c = (c & 1U) ? (uint16_t)((c >> 1) ^ 0xA001U) : (uint16_t)(c >> 1);
    return c;
}

static void bl_put(uint8_t b)
{
    if (bl.out_n < (int)sizeof bl.out) bl.out[bl.out_n++] = b;
}

static void bl_main(uint8_t reply)
{
    bl_put(reply);
    bl.state = BL_COMMAND;
    bl.msg_n = 0;
    bl.crc = 0;
}

static void bl_command(void)
{
    const uint8_t cmd = bl.msg[0], param = bl.msg[1];
    const uint16_t word = (uint16_t)(bl.msg[2] << 8 | bl.msg[3]);
    if (cmd == 0xFF) {                     /* set address (and, as the original does, the count) */
        bl.dptr = bl.count = word;
        bl_main(0x30);
    } else if (cmd == 0xFE) {              /* set buffer: the bytes follow, then their CRC */
        bl.count = word;
        bl.data_n = 0;
        bl.crc = 0;
        bl.state = bl.count ? BL_DATA : BL_DATA_CRC;
    } else if (cmd == 0x00) {
        if (param == 0) {                  /* restart: identification again */
            bl.state = BL_SIGN;
            bl.sign_n = 0;
            bl.crc = 0;
        } else {
            bl.state = BL_RUNNING;
        }
    } else if (cmd == 0x01 || cmd == 0x02) {
        if (bl.arm ? bl.dptr < 0x1000U : bl.dptr >= bl.boot_start) {
            bl_main(0xC5);
            return;
        }
        if (cmd == 0x02) {
            memset(bl.flash + (bl.dptr & ~(bl.page - 1U)), 0xFF, bl.page);
            bl.erases++;
        } else if (bl.arm) {               /* AM32's save_flash_nolib(): erase on a page's first byte */
            if (bl.dptr % bl.page == 0U) memset(bl.flash + bl.dptr, 0xFF, bl.page);
            for (unsigned i = 0; i < bl.count && bl.dptr + i < 0x10000U; i++) bl.flash[bl.dptr + i] &= bl.xram[i & 0xFFU];
            bl.dptr = (uint16_t)(bl.dptr + bl.count);
            bl.programs++;
        } else {
            for (unsigned i = 0; i < bl.count; i++, bl.dptr++) {
                if ((bl.dptr >> 8) >= (bl.boot_start >> 8)) continue;   /* skipped, not written */
                bl.flash[bl.dptr] &= bl.xram[i & 0xFFU];
            }
            bl.programs++;
        }
        bl_main(0x30);
    } else if (cmd == 0x03) {
        uint16_t c = 0;
        for (unsigned i = 0; i < (param ? param : 256U); i++) {
            const uint8_t b = (uint8_t)(bl.flash[bl.dptr] | bl.stuck[bl.dptr]);
            bl.dptr++;
            bl_put(b);
            c = crc_a001(c, b);
        }
        bl_put((uint8_t)(c & 0xFFU));
        bl_put((uint8_t)(c >> 8));
        bl_main(0x30);
    } else {
        bl_main(0xC1);
    }
}

static void bl_byte(uint8_t b)
{
    static const char sign[] = "BLHeli";
    switch (bl.state) {
    case BL_SIGN:
        if (b == (uint8_t)sign[bl.sign_n]) {
            bl.crc = crc_a001(bl.crc, b);
            if (++bl.sign_n == 6) {
                bl.state = BL_SIGN_CRC;
                bl.msg_n = 0;
            }
        } else {
            bl.sign_n = 0;
            bl.crc = 0;
            if (b == 'B') {
                bl.sign_n = 1;
                bl.crc = crc_a001(0, b);
            }
        }
        return;
    case BL_SIGN_CRC:
        bl.msg[bl.msg_n++] = b;
        if (bl.msg_n < 2) return;
        if ((uint16_t)(bl.msg[0] | bl.msg[1] << 8) != bl.crc) {
            bl.state = BL_SIGN;
            bl.sign_n = 0;
            bl.crc = 0;
            return;
        }
        bl_put('4'), bl_put('7'), bl_put('1'), bl_put('d');
        bl_put((uint8_t)(bl.signature >> 8)), bl_put((uint8_t)(bl.signature & 0xFFU));
        bl_put(6), bl_put(1);
        bl_main(0x30);
        return;
    case BL_COMMAND: {
        bl.msg[bl.msg_n++] = b;
        const int need = bl.msg[0] >= 0xFE ? 6 : 4;
        if (bl.msg_n < need) {
            if (bl.msg_n <= need - 2) bl.crc = crc_a001(bl.crc, b);
            return;
        }
        if ((uint16_t)(bl.msg[need - 2] | bl.msg[need - 1] << 8) != bl.crc) bl_main(0xC2);
        else bl_command();
        return;
    }
    case BL_DATA:
        bl.xram[bl.data_n & 0xFF] = b;
        bl.crc = crc_a001(bl.crc, b);
        if (++bl.data_n == bl.count) {
            bl.state = BL_DATA_CRC;
            bl.msg_n = 0;
        }
        return;
    case BL_DATA_CRC:
        bl.msg[bl.msg_n++] = b;
        if (bl.msg_n < 2) return;
        bl_main((uint16_t)(bl.msg[0] | bl.msg[1] << 8) == bl.crc ? 0x30 : 0xC2);
        return;
    case BL_RUNNING:
        return;
    }
}

/* From now on the link is a BLHeli bootloader with this signature and boot segment, flash erased. */
void host_onewire_emulate(uint16_t signature, uint16_t boot_start)
{
    memset(&bl, 0, sizeof bl);
    memset(bl.flash, 0xFF, sizeof bl.flash);
    bl.on = 1;
    bl.signature = signature;
    bl.boot_start = boot_start;
    bl.page = 0x200;
}

/* The same as an ARM (AM32) bootloader: its own pages the first 4 KB, flash pages of page bytes. */
void host_onewire_emulate_arm(uint16_t signature, uint16_t page)
{
    host_onewire_emulate(signature, 0);
    bl.arm = 1;
    bl.page = page;
}

void host_onewire_flash_set(uint16_t address, const uint8_t* data, int n) { memcpy(bl.flash + address, data, (size_t)n); }
void host_onewire_flash_get(uint16_t address, uint8_t* out, int n) { memcpy(out, bl.flash + address, (size_t)n); }
void host_onewire_stuck(uint16_t address, uint8_t bits) { bl.stuck[address] = bits; }
/* 0 identifying, 1 command loop, 2 running the firmware; erases and programs so far */
int host_onewire_state(void) { return bl.state == BL_RUNNING ? 2 : bl.state == BL_SIGN || bl.state == BL_SIGN_CRC ? 0 : 1; }
int host_onewire_erases(void) { return bl.erases; }
int host_onewire_programs(void) { return bl.programs; }

int omni_hal_onewire_exchange(const omni_port_hw_t* hw, uint32_t baud, const uint8_t* tx, uint16_t ntx, uint8_t* rx,
                              uint16_t max_rx, uint32_t first_us, uint32_t gap_us, uint16_t* received)
{
    (void)hw;
    (void)first_us;
    (void)gap_us;
    ow.baud = baud;
    if (ntx > ow.max_ntx) ow.max_ntx = ntx;
    if (ow.sends < OW_MAX) {
        memcpy(ow.sent[ow.sends], tx, ntx);
        ow.sent_n[ow.sends++] = ntx;
    }
    *received = 0;
    if (bl.on) {
        bl.out_n = 0;
        for (uint16_t i = 0; i < ntx; i++) bl_byte(tx[i]);
        const uint16_t n = bl.out_n < max_rx ? (uint16_t)bl.out_n : max_rx;
        memcpy(rx, bl.out, n);
        *received = n;
        return OMNI_OK;
    }
    if (ow.next >= ow.replies) return OMNI_OK;   /* nothing answers */
    const int k = ow.next++;
    const uint16_t n = ow.reply_n[k] < max_rx ? ow.reply_n[k] : max_rx;
    memcpy(rx, ow.reply[k], n);
    *received = n;
    return ow.reply_framing[k] ? OMNI_E_RANGE : OMNI_OK;
}

int omni_hal_onewire_settling(const omni_port_hw_t* hw, uint32_t limit_us, omni_line_settling_t* out)
{
    (void)hw;
    (void)limit_us;
    out->rise_pull_up = out->fall_pull_down = out->rise_undriven = out->fall_undriven = -1;
    return OMNI_OK;
}

void host_onewire_reset(void)
{
    memset(&ow, 0, sizeof ow);
    bl.on = 0;
}

/* The next exchange's reply (framing: end it with a framing error). */
void host_onewire_reply(const uint8_t* data, int n, int framing)
{
    if (ow.replies >= OW_MAX || n > 300) return;
    memcpy(ow.reply[ow.replies], data, (size_t)n);
    ow.reply_n[ow.replies] = (uint16_t)n;
    ow.reply_framing[ow.replies++] = framing;
}

/* Message k sent (its length), the number sent, the baud of the last. */
int host_onewire_sent(int k, uint8_t* out)
{
    if (k < 0 || k >= ow.sends) return -1;
    memcpy(out, ow.sent[k], ow.sent_n[k]);
    return ow.sent_n[k];
}

int host_onewire_sends(void) { return ow.sends; }
int host_onewire_max_sent(void) { return ow.max_ntx; }
uint32_t host_onewire_baud(void) { return ow.baud; }
