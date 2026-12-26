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
    uint32_t waveform_hz;       /* 0: 48 MHz */
    void (*waveform_on_send)(void);
    uint16_t compare[32];
    uint8_t compare_n;
    int edges_on, edges_idle_high, edges_sends, edges_reply_edges;
    uint32_t intervals[24];
    uint8_t intervals_n;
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
    clock->hz = u->waveform_hz ? u->waveform_hz : 48000000U;
    clock->bits = 32;
    clock->epoch = ++epoch;
    return OMNI_OK;
}

int omni_hal_waveform_send(const omni_port_hw_t* hw, const uint16_t* compare, uint8_t n, bool then_capture)
{
    unit_t* u = &units[hw->timer % UNITS];
    if (u->waveform_on_send) u->waveform_on_send();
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

int omni_hal_edges_start(const omni_port_hw_t* hw, bool idle_high, omni_clock_t* clock)
{
    unit_t* u = &units[hw->timer % UNITS];
    const int r = refused(u);
    if (r) return r;
    u->edges_on = 1;
    u->edges_idle_high = idle_high;
    clock->hz = 240000000U;
    clock->bits = 32;
    clock->epoch = ++epoch;
    return OMNI_OK;
}

int omni_hal_edges_send(const omni_port_hw_t* hw, const uint32_t* intervals, uint8_t n, uint8_t reply_edges)
{
    unit_t* u = &units[hw->timer % UNITS];
    if (!u->edges_on) return OMNI_E_STATE;
    if (n == 0U || n > 24U) return OMNI_E_ARGUMENT;
    memcpy(u->intervals, intervals, (size_t)n * sizeof(uint32_t));
    u->intervals_n = n;
    u->edges_sends++;
    u->edges_reply_edges = reply_edges;
    return OMNI_OK;
}

void omni_hal_edges_stop(const omni_port_hw_t* hw)
{
    units[hw->timer % UNITS].edges_on = 0;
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

/* The clock the unit's next waveform gets. */
void host_waveform_hz(int unit, uint32_t hz)
{
    units[unit % UNITS].waveform_hz = hz;
}

/* Called inside each send, before it: a HAL that hands over the previous reply only then. */
void host_waveform_on_send(int unit, void (*f)(void))
{
    units[unit % UNITS].waveform_on_send = f;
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

/* edges_on, idle_high, sends, reply_edges */
void host_edges(int unit, uint32_t out[4])
{
    const unit_t* u = &units[unit % UNITS];
    out[0] = (uint32_t)u->edges_on;
    out[1] = (uint32_t)u->edges_idle_high;
    out[2] = (uint32_t)u->edges_sends;
    out[3] = (uint32_t)u->edges_reply_edges;
}

int host_intervals(int unit, uint32_t* out)
{
    const unit_t* u = &units[unit % UNITS];
    memcpy(out, u->intervals, (size_t)u->intervals_n * sizeof(uint32_t));
    return u->intervals_n;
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
    uint32_t page;                         /* the MCU's flash page */
    int arm;                               /* AM32's behaviour: see bl_arm_command() */
    unsigned shift, align;
    uint32_t settings;
    int addressed;                         /* AM32: an address set since the last read */
    uint8_t flash[0x20000];
    uint8_t stuck[0x20000];                /* bits that read 1 whatever is programmed */
    uint8_t msg[6];
    int msg_n, sign_n, data_n;
    uint8_t xram[256];
    uint32_t dptr;
    uint16_t count;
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

/* The same commands as AM32's bootloader takes them (written from how it behaves, not its code):
 * addresses shifted by bl.shift, those below 0x400 refused but for 0x20 (the settings); an erase
 * acknowledged that erases nothing, a program erasing the page it starts on; nothing written below
 * 0x1000; programs whole bl.align-byte units; byte 2 of the settings its own version; and an
 * address forgotten after each read. */
static void bl_arm_command(void)
{
    const uint8_t cmd = bl.msg[0], param = bl.msg[1];
    const uint16_t word = (uint16_t)(bl.msg[2] << 8 | bl.msg[3]);
    if (cmd == 0xFF) {
        if (word == 0x20U) {
            bl.dptr = bl.settings;
        } else if (word < 0x400U) {
            bl_main(0xC1);
            return;
        } else {
            bl.dptr = (uint32_t)word << bl.shift;
        }
        bl.addressed = 1;
        bl_main(0x30);
    } else if (cmd == 0xFE) {
        bl.count = word;
        bl.data_n = 0;
        bl.crc = 0;
        bl.state = bl.count ? BL_DATA : BL_DATA_CRC;
    } else if (cmd == 0x00) {
        bl.state = param == 0 ? BL_SIGN : BL_RUNNING;
        bl.sign_n = 0;
        bl.crc = 0;
    } else if (cmd == 0x02) {
        bl.erases++;
        bl_main(bl.dptr < 0x1000U ? 0xC1 : 0x30);
    } else if (cmd == 0x01) {
        if (bl.dptr < 0x1000U || bl.dptr % bl.align != 0U || bl.count % bl.align != 0U ||
            bl.dptr + bl.count > sizeof bl.flash) {
            bl_main(0xC1);
            return;
        }
        if (bl.dptr % bl.page == 0U) memset(bl.flash + bl.dptr, 0xFF, bl.page);
        if (bl.dptr == bl.settings && bl.count > 2U) bl.xram[2] = 0x0B;
        for (unsigned i = 0; i < bl.count; i++) bl.flash[bl.dptr + i] &= bl.xram[i & 0xFFU];
        bl.programs++;
        bl_main(0x30);
    } else if (cmd == 0x03 && bl.addressed && bl.dptr + (param ? param : 256U) <= sizeof bl.flash) {
        uint16_t c = 0;
        for (unsigned i = 0; i < (param ? param : 256U); i++) {
            const uint8_t b = (uint8_t)(bl.flash[bl.dptr + i] | bl.stuck[bl.dptr + i]);
            bl_put(b);
            c = crc_a001(c, b);
        }
        bl_put((uint8_t)(c & 0xFFU));
        bl_put((uint8_t)(c >> 8));
        bl.addressed = 0;
        bl_main(0x30);
    } else {
        bl_main(0xC1);
    }
}

static void bl_command(void)
{
    if (bl.arm) {
        bl_arm_command();
        return;
    }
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
        if (bl.dptr >= bl.boot_start) {
            bl_main(0xC5);
            return;
        }
        if (cmd == 0x02) {
            memset(bl.flash + (bl.dptr & ~0x1FFU), 0xFF, 0x200);
            bl.erases++;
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
        bl_put('4'), bl_put('7'), bl_put('1'), bl_put(bl.arm ? 0x00 : 'd');   /* AM32: its pin code */
        bl_put((uint8_t)(bl.signature >> 8)), bl_put((uint8_t)(bl.signature & 0xFFU));
        bl_put(6), bl_put(bl.arm ? 3 : 1);                                    /* AM32: protocol version */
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

/* The same as an AM32 bootloader on an ARM ESC with flash size code size (0x1F 32 KB, 0x35 64 KB,
 * 0x2B 128 KB) and MCU flash pages of page bytes, programmed align bytes at a time. */
void host_onewire_emulate_arm(uint8_t size, uint16_t page, uint8_t align)
{
    host_onewire_emulate((uint16_t)(((unsigned)size << 8) | 0x06U), 0);
    bl.arm = 1;
    bl.page = page;
    bl.align = align;
    bl.shift = size == 0x2BU ? 2U : 0U;
    bl.settings = size == 0x1FU ? 0x7C00U : size == 0x35U ? 0xF800U : 0x1F800U;
}

void host_onewire_flash_set(uint32_t address, const uint8_t* data, int n) { memcpy(bl.flash + address, data, (size_t)n); }
void host_onewire_flash_get(uint32_t address, uint8_t* out, int n) { memcpy(out, bl.flash + address, (size_t)n); }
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

/* ---- A model of the ArduPilot (PX4) bootloader, for host_link_emulate() ------------------------ *
 * Written from the protocol as src/ap_boot.h describes it: commands parsed as they arrive, each
 * answered with its data, INSYNC and a status.  Flash programs only clear bits, and PROG_MULTI
 * reads back what it wrote (FAILED when it does not match).  The image's first 32 bytes are held
 * back until BOOT, as ArduPilot's bootloader does; GET_CRC counts them as written. */

#define AP_FLASH (1U << 20)

static struct {
    int on, booted, deaf;              /* deaf: GET_SYNCs to ignore, as before a reset finishes */
    int chatter;                       /* exchanges the application still talks through */
    uint32_t chatter_us;               /* how long after the request it starts, */
    int chatter_n;                     /* and how many bytes, 0: until the reply is full */
    uint64_t spent_us;                 /* by all exchanges */
    uint32_t bl_rev, board_id, board_rev, fw_size;
    uint8_t flash[AP_FLASH];
    uint8_t stuck[AP_FLASH];
    uint8_t first[32];
    int first_held;
    uint32_t address;
    uint8_t cmd[260];
    int cmd_n;
    uint8_t out[300];
    int out_n;
    int erases, programs, max_ntx, exchanges;
    uint32_t last_baud;
} ap;

static void ap_put(uint8_t b)
{
    if (ap.out_n < (int)sizeof ap.out) ap.out[ap.out_n++] = b;
}

static void ap_status(uint8_t status)
{
    ap_put(0x12);
    ap_put(status);
    ap.cmd_n = 0;
}

static void ap_word(uint32_t v)
{
    for (int i = 0; i < 4; i++) ap_put((uint8_t)(v >> (8 * i)));
}

static uint32_t ap_crc(void)
{
    uint8_t first[32];
    memcpy(first, ap.flash, 32);
    if (ap.first_held) memcpy(ap.flash, ap.first, 32);
    uint32_t crc = 0;
    for (uint32_t i = 0; i < ap.fw_size; i++) {
        crc ^= (uint8_t)(ap.flash[i] | ap.stuck[i]);
        for (int b = 0; b < 8; b++) crc = (crc & 1U) ? (crc >> 1) ^ 0xEDB88320U : crc >> 1;
    }
    memcpy(ap.flash, first, 32);
    return crc;
}

/* The command so far is complete: how many bytes it needs, given its opcode and count. */
static int ap_need(void)
{
    switch (ap.cmd[0]) {
    case 0x22: case 0x2D: return 3;
    case 0x27: return ap.cmd_n < 2 ? 2 : ap.cmd[1] + 3;
    case 0x2B: case 0x33: return 6;
    default: return 2;
    }
}

static void ap_command(void)
{
    const int n = ap.cmd_n;
    if (ap.cmd[n - 1] != 0x20) {
        ap_status(0x13);
        return;
    }
    switch (ap.cmd[0]) {
    case 0x21:
        if (ap.deaf > 0) {
            ap.deaf--;
            ap.cmd_n = 0;
            return;
        }
        ap_status(0x10);
        return;
    case 0x22: {
        const uint8_t p = ap.cmd[1];
        if (p < 1 || p > 4) {
            ap_status(0x13);
            return;
        }
        ap_word(p == 1 ? ap.bl_rev : p == 2 ? ap.board_id : p == 3 ? ap.board_rev : ap.fw_size);
        ap_status(0x10);
        return;
    }
    case 0x23: case 0x40:
        memset(ap.flash, 0xFF, ap.fw_size);
        memset(ap.first, 0xFF, sizeof ap.first);
        ap.first_held = 0;
        ap.address = 0;
        ap.erases++;
        ap_status(0x10);
        return;
    case 0x27: {
        const uint32_t k = ap.cmd[1];
        const uint8_t* d = ap.cmd + 2;
        if (k % 4U != 0U || ap.address + k > ap.fw_size) {
            ap_status(0x13);
            return;
        }
        int ok = 1;
        for (uint32_t i = 0; i < k; i++) {
            const uint32_t a = ap.address + i;
            if (a < 32U) {                 /* held back: written at BOOT */
                ap.first[a] = d[i];
                ap.first_held = 1;
                continue;
            }
            ap.flash[a] &= d[i];
            if ((uint8_t)(ap.flash[a] | ap.stuck[a]) != d[i] && !ap.stuck[a]) ok = 0;
        }
        ap.address += k;
        ap.programs++;
        ap_status(ok ? 0x10 : 0x11);
        return;
    }
    case 0x29:
        ap_word(ap_crc());
        ap_status(0x10);
        return;
    case 0x30:
        if (ap.first_held) memcpy(ap.flash, ap.first, 32);
        ap.first_held = 0;
        ap.booted = 1;
        ap_status(0x10);
        return;
    default:
        ap_status(0x13);
    }
}

static void ap_byte(uint8_t b)
{
    if (ap.booted) return;
    if (ap.cmd_n < (int)sizeof ap.cmd) ap.cmd[ap.cmd_n++] = b;
    if (ap.cmd_n >= ap_need()) ap_command();
}

int omni_hal_link_attach(const omni_port_hw_t* hw)
{
    return hw->tx_pin == OMNI_NO_PIN || hw->rx_pin == OMNI_NO_PIN ? OMNI_E_UNSUPPORTED : OMNI_OK;
}

void omni_hal_link_release(const omni_port_hw_t* hw) { (void)hw; }

int omni_hal_link_exchange(const omni_port_hw_t* hw, uint32_t baud, const uint8_t* tx, uint16_t ntx, uint8_t* rx,
                           uint16_t max_rx, uint32_t first_us, uint32_t gap_us, uint16_t* received,
                           uint32_t* took_us)
{
    (void)hw;
    ap.last_baud = baud;
    ap.exchanges++;
    if (ntx > ap.max_ntx) ap.max_ntx = ntx;
    ap.out_n = 0;
    uint32_t begins = 0;
    if (ap.on && ap.chatter > 0) {
        ap.chatter--;
        begins = ap.chatter_us;
        ap.out_n = ap.chatter_n != 0 ? ap.chatter_n : max_rx;
        memset(ap.out, 0xFD, sizeof ap.out);
    } else if (ap.on) {
        for (uint16_t i = 0; i < ntx; i++) ap_byte(tx[i]);
    }
    const uint16_t n = ap.out_n < max_rx ? (uint16_t)ap.out_n : max_rx;
    memcpy(rx, ap.out, n);
    *received = n;
    /* Sent, then silence, or the wait for the first byte, the bytes, and the gap after too few. */
    *took_us = (uint32_t)((ntx + n) * 10000000ULL / baud) + (n == 0U ? first_us : begins + (n < max_rx ? gap_us : 0U));
    ap.spent_us += *took_us;
    return OMNI_OK;
}

/* From now on the link is an ArduPilot bootloader, flash erased, deaf to the first deaf syncs. */
void host_link_emulate(uint32_t board_id, uint32_t fw_size, int deaf)
{
    memset(&ap, 0, sizeof ap);
    memset(ap.flash, 0xFF, sizeof ap.flash);
    ap.on = 1;
    ap.bl_rev = 5;
    ap.board_id = board_id;
    ap.board_rev = 0;
    ap.fw_size = fw_size < AP_FLASH ? fw_size : AP_FLASH;
    ap.deaf = deaf;
}

/* The device talks through the next n exchanges, whatever it is asked. */
void host_link_chatter(int n) { ap.chatter = n; }
/* It starts to talk after_us into each of them, and says only n bytes (0: enough to fill any reply). */
void host_link_chatter_late(uint32_t after_us, int n)
{
    ap.chatter_us = after_us;
    ap.chatter_n = n;
}
uint64_t host_link_spent_us(void) { return ap.spent_us; }
void host_link_off(void) { memset(&ap, 0, sizeof ap); }
void host_link_flash_get(uint32_t at, uint8_t* out, int n) { memcpy(out, ap.flash + at, (size_t)n); }
void host_link_flash_set(uint32_t at, const uint8_t* data, int n) { memcpy(ap.flash + at, data, (size_t)n); }
void host_link_stuck(uint32_t at, uint8_t bits) { ap.stuck[at] = bits; }
int host_link_booted(void) { return ap.booted; }
int host_link_erases(void) { return ap.erases; }
int host_link_programs(void) { return ap.programs; }
int host_link_max_sent(void) { return ap.max_ntx; }
int host_link_exchanges(void) { return ap.exchanges; }
uint32_t host_link_baud(void) { return ap.last_baud; }
