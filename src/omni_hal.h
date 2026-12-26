/*
 * The hardware contract: what the port layer (src/port.c) asks of USARTs, GPIOs and timers.
 *
 * The project supplies the implementation in a header named by OMNI_HAL_HEADER
 * (-DOMNI_HAL_HEADER='"my_omni_hal.h"').  Each operation below may be defined there as a macro, a
 * static inline function, or declared there and defined in a C file of the project's own, so an
 * RTOS project can call its drivers and a bare-metal one can write registers.  ports/stm32 is a
 * bare-metal implementation for the STM32 families µBL supports.
 *
 * Every operation names the port's hardware by its omni_port_hw_t (below), the board's
 * description of one connector: which USART, timer channel and pins serve it.  The HAL may keep
 * its own per-port state and find it from hw (hw->user is for that).
 *
 * The other direction, from the HAL's interrupt handlers into the library, is three ISR-safe
 * calls (src/port.h): omni_port_rx_byte(), omni_port_rx_edge() and omni_port_tx_done().  Each port
 * is fed by one interrupt context at a time and drained by omni_port_poll() in another: the rings
 * between them are single-producer, single-consumer, and need no lock on a part with ordered
 * 8, 16 and 32-bit accesses.
 *
 * Results are OMNI_OK or OMNI_E_*: a HAL refuses what its hardware cannot do with
 * OMNI_E_UNSUPPORTED, and the port reports it rather than pretending.
 *
 * ---- UART ----------------------------------------------------------------------------------
 *
 * int omni_hal_uart_start(const omni_port_hw_t* hw, const omni_uart_config_t* cfg);
 *     Route the pins to the USART and start it as cfg says: baud, eight data bits, parity (the
 *     USART's nine-bit word when there is one), stop bits, pin-level inversion of RX and TX.
 *     cfg->duplex: OMNI_RX receives on hw->rx_pin (or hw->tx_pin when there is no RX pin);
 *     OMNI_TX transmits on hw->tx_pin, push-pull, with the receiver off;
 *     OMNI_HALF_DUPLEX is single-wire on hw->tx_pin, open drain with pull-up, receiver off while
 *     transmitting so that the port does not hear itself; OMNI_FULL_DUPLEX uses both pins.  May be
 *     called again on a started UART to change its configuration.  Every byte received from now
 *     on goes to omni_port_rx_byte() with its OMNI_RX_* flags; the first carries OMNI_RX_RESTART.
 *     OMNI_RX_IDLE marks a byte that follows at least one character time of idle line (the USART's
 *     IDLE or receiver time-out flag); a backend without one never sets it, and header-less
 *     protocols (DSM, ESC telemetry) then frame by alignment alone.
 *
 * void omni_hal_uart_stop(const omni_port_hw_t* hw);
 *     Stop the USART and release its pins (input, no drive).
 *
 * int omni_hal_uart_send(const omni_port_hw_t* hw, const uint8_t* data, uint16_t n);
 *     Start sending; data stays valid until omni_port_tx_done().  OMNI_E_BUSY while a previous
 *     send is in progress.  Half duplex: the line is released (receiver back on) only after the
 *     USART's transmission-complete flag, not when the last byte leaves the data register; then
 *     call omni_port_tx_done().
 *
 * ---- Timer capture -------------------------------------------------------------------------
 *
 * int omni_hal_capture_start(const omni_port_hw_t* hw, uint32_t min_hz, omni_clock_t* clock);
 *     Route hw->timer_pin to its timer channel and capture both edges, at a counter clock of at
 *     least min_hz.  Fill *clock with the counter's frequency and width (bits: 32 when the HAL
 *     extends a 16-bit counter with its overflows) and a new epoch.  Each edge goes to
 *     omni_port_rx_edge() with the counter value and the level after it; OMNI_EDGE_DISCONTINUITY
 *     when edges were lost (overcapture), OMNI_EDGE_GAP when more than the counter's span passed.
 *
 * void omni_hal_capture_stop(const omni_port_hw_t* hw);
 *
 * ---- Timer output --------------------------------------------------------------------------
 *
 * int omni_hal_pulse_start(const omni_port_hw_t* hw, uint32_t period_ns, bool active_low, omni_clock_t* clock);
 *     PWM output on hw->timer_pin with the given period, output low (high if active_low) until
 *     the first omni_hal_pulse_set().  *clock is the counter clock pulse widths are counted in.
 *
 * void omni_hal_pulse_set(const omni_port_hw_t* hw, uint32_t width_ticks);
 *     The width of the next period's pulse (taking effect at the next period, never mid-pulse).
 *
 * void omni_hal_pulse_stop(const omni_port_hw_t* hw);
 *     Stop the output and release the timer channel and pin.
 *
 * int omni_hal_waveform_start(const omni_port_hw_t* hw, uint32_t bit_ns, bool inverted, omni_clock_t* clock);
 *     Prepare hw->timer_pin for DShot-style frames: one timer period per bit of bit_ns, each
 *     period's high time taken from a list of compare values (DMA, normally).  inverted: idle high,
 *     pulses low (bidirectional DShot).  *clock is the counter clock compare values are in.
 *
 * int omni_hal_waveform_send(const omni_port_hw_t* hw, const uint16_t* compare, uint8_t n, bool then_capture);
 *     Send one frame: n compare values, the last 0 (line idle).  then_capture: once the last bit
 *     has ended (not when the DMA finishes), release the line and capture edges as
 *     omni_hal_capture_start() would, at the waveform's counter clock, until the next send;
 *     omni_port_rx_edge() receives them, as they come or together once the reply can be over
 *     (ports/stm32 captures them by DMA and hands them over when its reply window closes, or at
 *     the next send if that comes first).  The line is released until the next send.
 *     OMNI_E_BUSY while a frame is still being sent.  omni_port_tx_done() when the frame has
 *     ended.
 *
 * void omni_hal_waveform_stop(const omni_port_hw_t* hw);
 *
 * int omni_hal_edges_start(const omni_port_hw_t* hw, bool idle_high, omni_clock_t* clock);
 *     Claim hw->timer as a free-running full-width counter (PSC = 0) and configure hw->timer_pin
 *     as high-Z with a pull holding idle_high.  Channels on the same timer run independently
 *     without changing ARR or pausing each other.  *clock holds the counter's frequency, raw width
 *     (16 or 32 bits) and a new epoch.
 *
 * int omni_hal_edges_send(const omni_port_hw_t* hw, const uint32_t* intervals, uint8_t n, uint8_t reply_edges);
 *     Drive n + 1 alternating transitions separated by intervals[0..n-1] counter ticks (push-pull
 *     during TX, first transition leaving idle_high; odd n returns to idle_high and holds active
 *     idle drive for >= 200 ns before releasing).  Calls omni_port_tx_done() once the final edge
 *     has ended.  If reply_edges > 0, immediately captures reply_edges alternating edges by DMA
 *     and hands them over via omni_port_rx_edge() once all reply_edges arrive (or cancels capture
 *     if the next send arrives first).  OMNI_E_BUSY while a transmission is still in progress.
 *
 * void omni_hal_edges_stop(const omni_port_hw_t* hw);
 *     Stop DMA and release the timer channel and pin.
 *
 * Output timers: ports that share a timer share its period.  The port layer refuses
 * configurations that would need two periods on one timer (omni_ports_check()); the HAL may assume
 * the requests it receives for one timer agree.
 *
 * ---- One-wire serial (OMNI_ESC_BOOT; a HAL without it sets OMNI_ESC_BOOT 0) ------------------
 *
 * Half-duplex asynchronous serial on one pin, 8N1, LSB first, idle high: what ESC bootloaders
 * speak on a motor signal line (src/esc_boot.h).  The pin is hw->tx_pin when the port has a USART
 * and a TX pin (a board can give a motor connector both: its timer channel for DShot and the USART
 * that reaches the same pin), else hw->timer_pin; the port on it must be stopped first.  Each
 * exchange blocks until it is done.  ports/stm32 runs it on the USART in single-wire mode, by DMA
 * on H7, interrupts on; on a pin no USART reaches it bit-bangs, interrupts masked for the
 * exchange: for the bench, not in flight.
 *
 * int omni_hal_onewire_attach(const omni_port_hw_t* hw);
 *     Take the pin as an input with its pull-up: the line idles high.
 *
 * void omni_hal_onewire_release(const omni_port_hw_t* hw);
 *     Back to an input with no pull, undriven, as a stopped port leaves it.
 *
 * int omni_hal_onewire_exchange(const omni_port_hw_t* hw, uint32_t baud, const uint8_t* tx, uint16_t ntx,
 *                               uint8_t* rx, uint16_t max_rx, uint32_t first_us, uint32_t gap_us,
 *                               uint16_t* received);
 *     Send tx (the pin driven), then listen with the pull-up until max_rx bytes have arrived, or no
 *     start bit came within first_us of the end of sending (before the first byte) or within gap_us
 *     of the previous stop bit.  *received counts the bytes stored.  OMNI_E_RANGE when a stop bit
 *     read low, which ends reception there.
 *
 * int omni_hal_onewire_settling(const omni_port_hw_t* hw, uint32_t limit_us, omni_line_settling_t* out);
 *     How the line settles when let go, a look at what loads it (capacitance, pull resistors on the
 *     far side): driven to one level for 200 us, then released as an input with the pull-up,
 *     pull-down or neither, and timed until it reads the other level.  Leaves the pin as
 *     omni_hal_onewire_attach() does.
 *
 * ---- Serial link (OMNI_AP_BOOT; a HAL without it sets OMNI_AP_BOOT 0) -----------------------
 *
 * Full-duplex asynchronous serial, 8N1, on the port's USART, hw->tx_pin and hw->rx_pin, outside
 * the port layer: what a bootloader on the far side speaks (src/ap_boot.h).  The port must be
 * stopped first.  Each exchange blocks until it is done, and may wait tens of seconds (a chip
 * erase).  ports/stm32 polls the USART (receiving by DMA on H7 when the port has a DMA route),
 * interrupts on, calling OMNI_STM32_ONEWIRE_WAIT() while it waits.
 *
 * int omni_hal_link_attach(const omni_port_hw_t* hw);
 *     Take the USART and its pins: TX driven high (idle), RX an input with its pull-up.
 *     OMNI_E_CONFLICT when the port's UART is running.
 *
 * void omni_hal_link_release(const omni_port_hw_t* hw);
 *     Stop the USART; its pins undriven, as a stopped port leaves them.
 *
 * int omni_hal_link_exchange(const omni_port_hw_t* hw, uint32_t baud, const uint8_t* tx, uint16_t ntx,
 *                            uint8_t* rx, uint16_t max_rx, uint32_t first_us, uint32_t gap_us,
 *                            uint16_t* received, uint32_t* took_us);
 *     Discard anything received before, send tx, and store what arrives from the first byte sent
 *     on, until max_rx bytes have arrived, or none came within first_us of the end of sending
 *     (before the first) or within gap_us of the previous one.  *received counts the bytes
 *     stored, *took_us how long it all took, sending included.  OMNI_E_RANGE on a framing error or
 *     a byte lost, which ends reception there.
 */
#ifndef OMNI_HAL_H
#define OMNI_HAL_H

#include "omni.h"

/* The board's description of one connector.  Numbers are the HAL's: for ports/stm32, usart n is
 * USARTn or UARTn, timer n is TIMn, and dma is OMNI_STM32_DMA(controller, stream). */
typedef struct omni_port_hw {
    uint8_t usart;             /* 0: none */
    uint8_t timer;             /* 0: none */
    uint8_t channel;           /* timer channel, 1 to 4 */
    uint8_t dma;               /* DMA route for waveform output, 0: none */
    uint16_t rx_pin;           /* OMNI_PIN with the USART's RX function; OMNI_NO_PIN: single wire */
    uint16_t tx_pin;           /* OMNI_PIN with the USART's TX function */
    uint16_t timer_pin;        /* OMNI_PIN with the timer channel's function (often the same pin) */
    uint8_t flags;             /* OMNI_HW_INVERTED */
    void* user;                /* for the HAL (ports/stm32: the omni_port_t this connector feeds) */
} omni_port_hw_t;

/* omni_hal_onewire_settling(): nanoseconds until the line read the other level, -1 if it had not
 * within the limit. */
typedef struct {
    int32_t rise_pull_up;      /* driven low, released with the pull-up */
    int32_t fall_pull_down;    /* driven high, released with the pull-down */
    int32_t rise_undriven;     /* driven low, released with no pull */
    int32_t fall_undriven;     /* driven high, released with no pull */
} omni_line_settling_t;

#ifdef OMNI_HAL_HEADER
#include OMNI_HAL_HEADER
#endif

/* Whether the USARTs can invert their pins (SBUS without an external inverter). */
#ifndef OMNI_HAL_CAN_INVERT
#define OMNI_HAL_CAN_INVERT 1
#endif

/* Prototypes for whatever the HAL header did not define as a macro.  A function it defined as
 * static inline keeps its internal linkage through these declarations (C11 6.2.2). */
#ifndef omni_hal_uart_start
int omni_hal_uart_start(const omni_port_hw_t* hw, const omni_uart_config_t* cfg);
#endif
#ifndef omni_hal_uart_stop
void omni_hal_uart_stop(const omni_port_hw_t* hw);
#endif
#ifndef omni_hal_uart_send
int omni_hal_uart_send(const omni_port_hw_t* hw, const uint8_t* data, uint16_t n);
#endif
#ifndef omni_hal_capture_start
int omni_hal_capture_start(const omni_port_hw_t* hw, uint32_t min_hz, omni_clock_t* clock);
#endif
#ifndef omni_hal_capture_stop
void omni_hal_capture_stop(const omni_port_hw_t* hw);
#endif
#ifndef omni_hal_pulse_start
int omni_hal_pulse_start(const omni_port_hw_t* hw, uint32_t period_ns, bool active_low, omni_clock_t* clock);
#endif
#ifndef omni_hal_pulse_set
void omni_hal_pulse_set(const omni_port_hw_t* hw, uint32_t width_ticks);
#endif
#ifndef omni_hal_pulse_stop
void omni_hal_pulse_stop(const omni_port_hw_t* hw);
#endif
#ifndef omni_hal_waveform_start
int omni_hal_waveform_start(const omni_port_hw_t* hw, uint32_t bit_ns, bool inverted, omni_clock_t* clock);
#endif
#ifndef omni_hal_waveform_send
int omni_hal_waveform_send(const omni_port_hw_t* hw, const uint16_t* compare, uint8_t n, bool then_capture);
#endif
#ifndef omni_hal_waveform_stop
void omni_hal_waveform_stop(const omni_port_hw_t* hw);
#endif
#ifndef omni_hal_edges_start
int omni_hal_edges_start(const omni_port_hw_t* hw, bool idle_high, omni_clock_t* clock);
#endif
#ifndef omni_hal_edges_send
int omni_hal_edges_send(const omni_port_hw_t* hw, const uint32_t* intervals, uint8_t n, uint8_t reply_edges);
#endif
#ifndef omni_hal_edges_stop
void omni_hal_edges_stop(const omni_port_hw_t* hw);
#endif
#ifndef omni_hal_onewire_attach
int omni_hal_onewire_attach(const omni_port_hw_t* hw);
#endif
#ifndef omni_hal_onewire_release
void omni_hal_onewire_release(const omni_port_hw_t* hw);
#endif
#ifndef omni_hal_onewire_exchange
int omni_hal_onewire_exchange(const omni_port_hw_t* hw, uint32_t baud, const uint8_t* tx, uint16_t ntx, uint8_t* rx,
                              uint16_t max_rx, uint32_t first_us, uint32_t gap_us, uint16_t* received);
#endif
#ifndef omni_hal_onewire_settling
int omni_hal_onewire_settling(const omni_port_hw_t* hw, uint32_t limit_us, omni_line_settling_t* out);
#endif
#ifndef omni_hal_link_attach
int omni_hal_link_attach(const omni_port_hw_t* hw);
#endif
#ifndef omni_hal_link_release
void omni_hal_link_release(const omni_port_hw_t* hw);
#endif
#ifndef omni_hal_link_exchange
int omni_hal_link_exchange(const omni_port_hw_t* hw, uint32_t baud, const uint8_t* tx, uint16_t ntx, uint8_t* rx,
                           uint16_t max_rx, uint32_t first_us, uint32_t gap_us, uint16_t* received,
                           uint32_t* took_us);
#endif

#endif /* OMNI_HAL_H */
