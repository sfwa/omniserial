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
