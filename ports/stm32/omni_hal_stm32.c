/*
 * The bare-metal STM32 HAL (omni_hal_stm32.h): USARTs, timers and, on H7, DMA by register.
 */
#include "port.h"

#include "omni_stm32_regs.h"

#define MAX_USART 9
#define MAX_TIMER 18
#define MAX_ROUTE 17

#ifndef OMNI_STM32_DMA_SECTION
#define OMNI_STM32_DMA_SECTION ".bss"
#endif

/* ---- Instances ----------------------------------------------------------------------------- */

typedef struct {
    uint32_t base;
    volatile uint32_t* enr;
    uint32_t bit;
    uint8_t bus;
    uint8_t wide;              /* timers: 32-bit counter */
} unit_t;

static bool usart_unit(uint8_t n, unit_t* u)
{
    switch (n) {
#define X(num, b, e, bitn, busn)                                                                  \
    case num:                                                                                     \
        u->base = b;                                                                              \
        u->enr = &(e);                                                                            \
        u->bit = 1U << (bitn);                                                                    \
        u->bus = busn;                                                                            \
        u->wide = 0;                                                                              \
        return true;
        OMNI_STM32_USARTS(X)
#undef X
    default:
        return false;
    }
}

static bool timer_unit(uint8_t n, unit_t* u)
{
    switch (n) {
#define X(num, b, e, bitn, busn, w)                                                               \
    case num:                                                                                     \
        u->base = b;                                                                              \
        u->enr = &(e);                                                                            \
        u->bit = 1U << (bitn);                                                                    \
        u->bus = busn;                                                                            \
        u->wide = w;                                                                              \
        return true;
        OMNI_STM32_TIMERS(X)
#undef X
    default:
        return false;
    }
}

static bool advanced(uint8_t timer)
{
    return timer == 1U || timer == 8U || timer == 15U || timer == 16U || timer == 17U;
}

#define R(base, off) REG32((base) + (off))

/* ---- Pins ---------------------------------------------------------------------------------- */

enum { PULL_NONE = 0, PULL_UP = 1, PULL_DOWN = 2 };

static void field(uint32_t base, uint32_t reg, uint32_t n, uint32_t width, uint32_t value)
{
    const uint32_t shift = n * width, mask = ((1U << width) - 1U) << shift;
    R(base, reg) = (R(base, reg) & ~mask) | (value << shift);
}

static uint32_t port_of(uint16_t pin)
{
    const uint32_t port = OMNI_PIN_PORT(pin);
    GPIO_ENABLE(port);
    (void)R(GPIO_BASE(port), GPIO_MODER);          /* let the clock settle before configuring */
    return GPIO_BASE(port);
}

static void pin_af(uint16_t pin, bool open_drain, uint32_t pull)
{
    const uint32_t g = port_of(pin);
    const uint32_t n = OMNI_PIN_NUM(pin);
    field(g, GPIO_AFRL + (n >= 8U ? 4U : 0U), n & 7U, 4, OMNI_PIN_AF(pin));
    field(g, GPIO_OTYPER, n, 1, open_drain ? 1U : 0U);
    field(g, GPIO_OSPEEDR, n, 2, 2U);
    field(g, GPIO_PUPDR, n, 2, pull);
    field(g, GPIO_MODER, n, 2, 2U);
}

static void pin_release(uint16_t pin)
{
    if (pin == OMNI_NO_PIN) return;
    const uint32_t g = port_of(pin);
    const uint32_t n = OMNI_PIN_NUM(pin);
    field(g, GPIO_PUPDR, n, 2, PULL_NONE);
    field(g, GPIO_MODER, n, 2, 0U);
}

static uint8_t pin_read(uint16_t pin)
{
    return (uint8_t)((R(GPIO_BASE(OMNI_PIN_PORT(pin)), GPIO_IDR) >> OMNI_PIN_NUM(pin)) & 1U);
}

/* ---- USART --------------------------------------------------------------------------------- */

#if STM32_USART_V1
#define CR1 USART1_CR1
#define CR2 USART1_CR2
#define CR3 USART1_CR3
#define BRR USART1_BRR
#define ISR USART1_SR
#define RDR USART1_DR
#define TDR USART1_DR
#define UE USART1_CR1_UE
#define M9 USART1_CR1_M
#else
#define CR1 USART_CR1
#define CR2 USART_CR2
#define CR3 USART_CR3
#define BRR USART_BRR
#define ISR USART_ISR
#define RDR USART_RDR
#define TDR USART_TDR
#define UE USART_CR1_UE
#define M9 USART_CR1_M0
#endif

typedef struct {
    omni_port_t* port;
    uint32_t base;
    const uint8_t* tx;
    uint16_t tx_n, tx_i;
    uint8_t half;
    volatile uint8_t next;     /* flags for the next byte received */
} uart_t;

static uart_t uarts[MAX_USART];

int omni_hal_uart_start(const omni_port_hw_t* hw, const omni_uart_config_t* cfg)
{
    unit_t u;
    if (hw->usart >= MAX_USART || !usart_unit(hw->usart, &u)) return OMNI_E_UNSUPPORTED;
    if (cfg->invert && !OMNI_HAL_CAN_INVERT) return OMNI_E_UNSUPPORTED;
    if (cfg->baud == 0U) return OMNI_E_ARGUMENT;
    uart_t* s = &uarts[hw->usart];
    const uint32_t clk = OMNI_STM32_USART_HZ(u.bus);
    const uint32_t div = (clk + cfg->baud / 2U) / cfg->baud;
    if (div < 16U || div > 0xFFFFU) return OMNI_E_UNSUPPORTED;
    *u.enr |= u.bit;
    (void)*u.enr;
    R(u.base, CR1) = 0;                         /* UE off: configurable */
    s->port = (omni_port_t*)hw->user;
    s->base = u.base;
    s->tx_n = s->tx_i = 0;
    const bool tx_only = cfg->duplex == OMNI_TX;
    if (tx_only && hw->tx_pin == OMNI_NO_PIN) return OMNI_E_ARGUMENT;
    /* Single wire: half duplex, or receiving on the TX pin when there is no RX pin. */
    s->half = cfg->duplex == OMNI_HALF_DUPLEX || (cfg->duplex == OMNI_RX && hw->rx_pin == OMNI_NO_PIN);
    /* Idle level: high, or low when the line is inverted; the pull holds it there. */
    const uint32_t pull = cfg->invert ? PULL_DOWN : PULL_UP;
    if (s->half) {
        pin_af(hw->tx_pin, true, pull);
    } else {
        if (!tx_only) pin_af(hw->rx_pin, false, pull);
        if (hw->tx_pin != OMNI_NO_PIN && cfg->duplex != OMNI_RX) pin_af(hw->tx_pin, false, PULL_NONE);
    }
    R(u.base, BRR) = div;
    uint32_t cr2 = cfg->stop_bits == 2U ? USART_CR2_STOP_1 : 0U;
#if !STM32_USART_V1
    if (cfg->invert) cr2 |= USART_CR2_RXINV | USART_CR2_TXINV;
#endif
    R(u.base, CR2) = cr2;
    R(u.base, CR3) = s->half ? USART_CR3_HDSEL : 0U;
    uint32_t cr1 = UE | (tx_only ? 0U : (USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_IDLEIE));
    if (cfg->duplex != OMNI_RX || s->half) cr1 |= USART_CR1_TE;
    if (cfg->parity != OMNI_PARITY_NONE) cr1 |= M9 | USART_CR1_PCE | (cfg->parity == OMNI_PARITY_ODD ? USART_CR1_PS : 0U);
    s->next = OMNI_RX_RESTART;
    R(u.base, CR1) = cr1;
    return OMNI_OK;
}

void omni_hal_uart_stop(const omni_port_hw_t* hw)
{
    unit_t u;
    if (hw->usart >= MAX_USART || !usart_unit(hw->usart, &u)) return;
    R(u.base, CR1) = 0;
    uarts[hw->usart].port = 0;
    pin_release(hw->rx_pin);
    pin_release(hw->tx_pin);
}

int omni_hal_uart_send(const omni_port_hw_t* hw, const uint8_t* data, uint16_t n)
{
    if (hw->usart >= MAX_USART) return OMNI_E_UNSUPPORTED;
    uart_t* s = &uarts[hw->usart];
    if (s->port == 0) return OMNI_E_STATE;
    if (s->tx_i < s->tx_n || (R(s->base, CR1) & USART_CR1_TCIE)) return OMNI_E_BUSY;
    if (n == 0U) return OMNI_OK;
    s->tx = data;
    s->tx_n = n;
    s->tx_i = 0;
    if (s->half) R(s->base, CR1) &= ~USART_CR1_RE;   /* not hearing ourselves */
    R(s->base, CR1) |= USART_CR1_TXEIE;
    return OMNI_OK;
}

void omni_stm32_uart_irq(uint8_t usart)
{
    if (usart >= MAX_USART) return;
    uart_t* s = &uarts[usart];
    if (s->port == 0) return;
    const uint32_t b = s->base;
    const uint32_t sr = R(b, ISR);
    const uint32_t cr1 = R(b, CR1);
    if (sr & (USART_ISR_RXNE | USART_ISR_ORE)) {
        uint8_t flags = s->next;
        s->next = 0;
        if (sr & USART_ISR_FE) flags |= OMNI_RX_FRAMING;
        if (sr & USART_ISR_NE) flags |= OMNI_RX_NOISE;
        if (sr & USART_ISR_PE) flags |= OMNI_RX_PARITY;
        if (sr & USART_ISR_ORE) s->next |= OMNI_RX_OVERRUN;    /* bytes after this one were lost */
#if !STM32_USART_V1
        R(b, USART_ICR) = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
#endif
        const uint8_t byte = (uint8_t)R(b, RDR);                /* (v1: SR then DR clears the flags) */
        if (sr & USART_ISR_RXNE) omni_port_rx_byte(s->port, byte, flags);
    }
    if (sr & USART_ISR_IDLE) {
#if STM32_USART_V1
        /* Reading SR then DR clears it.  Done above if a byte came too: a second read could take
         * the next byte. */
        if (!(sr & (USART_ISR_RXNE | USART_ISR_ORE))) (void)R(b, RDR);
#else
        R(b, USART_ICR) = USART_ICR_IDLECF;
#endif
        s->next |= OMNI_RX_IDLE;
    }
    if ((cr1 & USART_CR1_TXEIE) && (sr & USART_ISR_TXE)) {
        if (s->tx_i < s->tx_n) {
            R(b, TDR) = s->tx[s->tx_i++];
        } else {
            R(b, CR1) = (R(b, CR1) & ~USART_CR1_TXEIE) | USART_CR1_TCIE;
        }
    }
    if ((cr1 & USART_CR1_TCIE) && (sr & USART_ISR_TC)) {
#if STM32_USART_V1
        R(b, ISR) = ~USART_ISR_TC;
#else
        R(b, USART_ICR) = USART_ICR_TCCF;
#endif
        /* The last stop bit has left: now the line may be released and listened to. */
        R(b, CR1) = (R(b, CR1) & ~USART_CR1_TCIE) | (s->half ? USART_CR1_RE : 0U);
        s->tx_n = s->tx_i = 0;
        omni_port_tx_done(s->port);
    }
}

/* ---- Interrupt masking --------------------------------------------------------------------- */

#if OMNI_FAMILY == OMNI_FAMILY_H7 || (OMNI_ESC_BOOT && OMNI_FAMILY != OMNI_FAMILY_F0 && defined(OMNI_STM32_CPU_HZ))
static uint32_t irq_off(void)
{
    uint32_t primask;
    __asm__ volatile("mrs %0, primask\n\tcpsid i" : "=r"(primask)::"memory");
    return primask;
}

static void irq_restore(uint32_t primask)
{
    if (!(primask & 1U)) __asm__ volatile("cpsie i" ::: "memory");
}
#endif

/* ---- Timers -------------------------------------------------------------------------------- */

enum { T_OFF = 0, T_CAPTURE = 1, T_PWM = 2, T_WAVEFORM = 3, T_EDGES = 4 };
enum {
    C_OFF = 0,
    C_CAPTURE = 1,
    C_PWM = 2,
    C_IDLE = 3,
    C_SENDING = 4,
    C_ENDING = 5,
    C_REPLY = 6,
    C_EDGE_SEND = 7,
    C_EDGE_END = 8,
    C_EDGE_REPLY = 9,
};

typedef struct {
    omni_port_t* port;
    uint16_t pin;
    uint8_t state;             /* C_* */
    uint8_t level;             /* line level after the last captured edge */
    uint8_t then_capture;
    uint8_t route;             /* DMA route, waveforms and 4PM edges */
    uint8_t inverted;          /* idle high (bidir DShot, 4PM) */
    uint8_t reply_edges;       /* expected DMA reply edges (4PM) */
    uint32_t last_ts;          /* compare timestamp of the final TX edge (4PM) */
} channel_t;

typedef struct {
    uint8_t mode;              /* T_* */
    uint8_t wide;
    uint8_t users;
    uint8_t replying;          /* in bidirectional-reply capture (H7) */
    uint8_t window_open;       /* replies still being captured, until the window's update */
    uint32_t window;           /* the reply window, in counts from the frame's end */
    uint32_t hold_ticks;       /* 200 ns active idle hold after final TX edge (4PM) */
    uint32_t lead_ticks;       /* lead-in from CNT to first TX edge (4PM) */
    uint32_t base;
    uint32_t psc, arr;         /* the mode's timebase */
    uint32_t span;             /* counts per counter wrap, for the overflow extension */
    uint32_t hi;               /* overflow extension (16-bit counters) */
    uint16_t epoch;
    channel_t ch[4];
} tim_state_t;

/* The timers with capture and compare channels: 1-5 and 8, then 9-14 (F4) or 12-17.  Slot 0 is for a
 * number that is none of them, and is never claimed. */
#if OMNI_FAMILY == OMNI_FAMILY_F4
static const uint8_t slot_of[MAX_TIMER] = {0, 1, 2, 3, 4, 5, 0, 0, 6, 7, 8, 9, 10, 11, 12};
#else
static const uint8_t slot_of[MAX_TIMER] = {0, 1, 2, 3, 4, 5, 0, 0, 6, 0, 0, 0, 7, 8, 9, 10, 11, 12};
#endif
static tim_state_t timers[13];

static inline tim_state_t* timer_state(uint8_t timer) { return &timers[slot_of[timer]]; }

static volatile uint32_t* ccmr(uint32_t base, uint8_t c)
{
    return &R(base, c <= 2U ? TIM_CCMR1 : TIM_CCMR2);
}

static uint32_t ccmr_shift(uint8_t c)
{
    return (c & 1U) ? 0U : 8U;
}

static uint32_t ccer_shift(uint8_t c)
{
    return 4U * (uint32_t)(c - 1U);
}

/* Set the timer up for a mode, or join it if it is already in that mode with that timebase. */
static int timer_claim(const omni_port_hw_t* hw, uint8_t mode, uint32_t psc, uint32_t arr, tim_state_t** out)
{
    unit_t u;
    if (hw->timer >= MAX_TIMER || hw->channel < 1U || hw->channel > 4U || !timer_unit(hw->timer, &u))
        return OMNI_E_UNSUPPORTED;
    tim_state_t* t = timer_state(hw->timer);
    channel_t* c = &t->ch[hw->channel - 1U];
    if (c->state != C_OFF) return OMNI_E_CONFLICT;
    if (t->users != 0U && (t->mode != mode || t->psc != psc || t->arr != arr)) return OMNI_E_CONFLICT;
    if (t->users == 0U) {
        *u.enr |= u.bit;
        (void)*u.enr;
        t->mode = mode;
        t->wide = u.wide;
        t->base = u.base;
        t->psc = psc;
        t->arr = arr;
        t->span = arr + 1U;
        t->hi = 0;
        t->replying = 0;
        t->window_open = 0;
        R(u.base, TIM_CR1) = 0;
        R(u.base, TIM_DIER) = 0;
        R(u.base, TIM_CCER) = 0;
        R(u.base, TIM_CCMR1) = 0;
        R(u.base, TIM_CCMR2) = 0;
        R(u.base, TIM_PSC) = psc;
        R(u.base, TIM_ARR) = arr;
        R(u.base, TIM_EGR) = TIM_EGR_UG;
        R(u.base, TIM_SR) = 0;
        if (advanced(hw->timer)) R(u.base, TIM_BDTR) = TIM_BDTR_MOE;
        R(u.base, TIM_CR1) = TIM_CR1_ARPE | TIM_CR1_CEN;
    }
    t->users++;
    c->port = (omni_port_t*)hw->user;
    c->pin = hw->timer_pin;
    *out = t;
    return OMNI_OK;
}

static void timer_release(const omni_port_hw_t* hw)
{
    if (hw->timer >= MAX_TIMER || hw->channel < 1U || hw->channel > 4U) return;
    tim_state_t* t = timer_state(hw->timer);
    channel_t* c = &t->ch[hw->channel - 1U];
    if (c->state == C_OFF) return;
    const uint8_t n = hw->channel;
    R(t->base, TIM_DIER) &= ~((TIM_DIER_CC1IE | TIM_DIER_CC1DE) << (n - 1U));
    R(t->base, TIM_CCER) &= ~(0xFU << ccer_shift(n));
    *ccmr(t->base, n) &= ~(0xFFU << ccmr_shift(n));
    pin_release(c->pin);
    c->state = C_OFF;
    c->port = 0;
    if (--t->users == 0U) {
        R(t->base, TIM_CR1) = 0;
        R(t->base, TIM_DIER) = 0;
        t->mode = T_OFF;
    }
}

static void channel_capture(tim_state_t* t, uint8_t n)
{
    channel_t* c = &t->ch[n - 1U];
    R(t->base, TIM_CCER) &= ~(0xFU << ccer_shift(n));
    /* Input from its own pin, a two-sample filter at the timer clock, both edges. */
    *ccmr(t->base, n) = (*ccmr(t->base, n) & ~(0xFFU << ccmr_shift(n))) |
                        ((TIM_CCMR1_CC1S_0 | (1U << TIM_CCMR1_IC1F_POS)) << ccmr_shift(n));
    R(t->base, TIM_SR) = ~((TIM_SR_CC1IF | TIM_SR_CC1OF) << (n - 1U));
    c->level = pin_read(c->pin);
    R(t->base, TIM_CCER) |= (TIM_CCER_CC1E | TIM_CCER_CC1P | TIM_CCER_CC1NP) << ccer_shift(n);
    R(t->base, TIM_DIER) |= TIM_DIER_CC1IE << (n - 1U);
    c->state = C_CAPTURE;
}

static void fill_clock(tim_state_t* t, uint8_t timer, omni_clock_t* clock)
{
    unit_t u;
    (void)timer_unit(timer, &u);
    clock->hz = OMNI_STM32_TIMER_HZ(u.bus) / (t->psc + 1U);
    clock->bits = 32;
    clock->epoch = ++t->epoch;
}

int omni_hal_capture_start(const omni_port_hw_t* hw, uint32_t min_hz, omni_clock_t* clock)
{
    unit_t u;
    if (hw->timer >= MAX_TIMER || !timer_unit(hw->timer, &u) || min_hz == 0U) return OMNI_E_UNSUPPORTED;
    const uint32_t clk = OMNI_STM32_TIMER_HZ(u.bus);
    if (clk < min_hz) return OMNI_E_UNSUPPORTED;        /* the contract: min_hz or faster */
    const uint32_t psc = clk / min_hz - 1U;
    tim_state_t* t;
    int r = timer_claim(hw, T_CAPTURE, psc > 0xFFFFU ? 0xFFFFU : psc, u.wide ? 0xFFFFFFFFU : 0xFFFFU, &t);
    if (r != OMNI_OK) return r;
    /* 16-bit counters are extended by their overflows. */
    if (!t->wide) R(t->base, TIM_DIER) |= TIM_DIER_UIE;
    pin_af(hw->timer_pin, false, PULL_DOWN);
    channel_capture(t, hw->channel);
    fill_clock(t, hw->timer, clock);
    return OMNI_OK;
}

void omni_hal_capture_stop(const omni_port_hw_t* hw)
{
    timer_release(hw);
}

int omni_hal_pulse_start(const omni_port_hw_t* hw, uint32_t period_ns, bool active_low, omni_clock_t* clock)
{
    unit_t u;
    if (hw->timer >= MAX_TIMER || !timer_unit(hw->timer, &u)) return OMNI_E_UNSUPPORTED;
    /* The fastest count whose period fits 16 bits, so that a OneShot125 pulse has thousands of
     * steps.  Channels with one period get one count, and can share a timer. */
    if (period_ns < 2000U || period_ns > 65536000U) return OMNI_E_UNSUPPORTED;
    const uint32_t ticks = omni_ns_ticks(period_ns, OMNI_STM32_TIMER_HZ(u.bus));
    const uint32_t psc = (ticks - 1U) >> 16;
    tim_state_t* t;
    const int r = timer_claim(hw, T_PWM, psc, ticks / (psc + 1U) - 1U, &t);
    if (r != OMNI_OK) return r;
    const uint8_t n = hw->channel;
    R(t->base, TIM_CCR1 + 4U * (n - 1U)) = 0;
    *ccmr(t->base, n) = (*ccmr(t->base, n) & ~(0xFFU << ccmr_shift(n))) |
                        ((TIM_CCMR1_OC1M_PWM1 | TIM_CCMR1_OC1PE) << ccmr_shift(n));
    R(t->base, TIM_CCER) |= (TIM_CCER_CC1E | (active_low ? TIM_CCER_CC1P : 0U)) << ccer_shift(n);
    pin_af(hw->timer_pin, false, PULL_NONE);
    t->ch[n - 1U].state = C_PWM;
    fill_clock(t, hw->timer, clock);
    return OMNI_OK;
}

void omni_hal_pulse_set(const omni_port_hw_t* hw, uint32_t width_ticks)
{
    if (hw->timer >= MAX_TIMER || hw->channel < 1U || hw->channel > 4U) return;
    const tim_state_t* t = timer_state(hw->timer);
    if (t->ch[hw->channel - 1U].state != C_PWM) return;
    R(t->base, TIM_CCR1 + 4U * (hw->channel - 1U)) = width_ticks;   /* preloaded: the next period */
}

void omni_hal_pulse_stop(const omni_port_hw_t* hw)
{
    timer_release(hw);
}

/* ---- Waveforms (DShot) by DMA: H7 ---------------------------------------------------------- */

#if OMNI_FAMILY == OMNI_FAMILY_H7

#if OMNI_STM32_ROUTE_FIRST < 1 || OMNI_STM32_ROUTE_LAST > 16 || OMNI_STM32_ROUTE_FIRST > OMNI_STM32_ROUTE_LAST
#error "ports/stm32: OMNI_STM32_ROUTE_FIRST to _LAST must be a range within 1 to 16"
#endif
#define ROUTES (OMNI_STM32_ROUTE_LAST - OMNI_STM32_ROUTE_FIRST + 1U)
/* Reply edges, captured by DMA: a DShot reply is up to 22, a 4PM reply 18. */
#define REPLY_EDGES 32U
#define ROUTE_OK(r) ((uint8_t)((r) - OMNI_STM32_ROUTE_FIRST) < ROUTES)
#define ROUTE(r) ((r) - OMNI_STM32_ROUTE_FIRST)
/* One buffer a route, for the frame and then its reply: never both, as a reply is handed over before
 * the next frame is written.  Whole cache lines, and none left dirty: a frame is cleaned before it
 * is sent. */
static uint32_t dma_buf[ROUTES][REPLY_EDGES] __attribute__((aligned(32), section(OMNI_STM32_DMA_SECTION)));
static uint8_t route_timer[ROUTES], route_channel[ROUTES];

static uint32_t dma_base(uint8_t route)
{
    return route <= 8U ? STM32_DMA1 : STM32_DMA2;
}

static uint32_t dma_stream(uint8_t route)
{
    return (uint32_t)(route - 1U) & 7U;
}

static void dma_clear(uint8_t route)
{
    const uint32_t s = dma_stream(route);
    R(dma_base(route), s < 4U ? DMA_LIFCR : DMA_HIFCR) = DMA_ALL_FLAGS << DMA_FLAGS_SHIFT(s);
}

static void channel_output(tim_state_t* t, uint8_t n)
{
    channel_t* c = &t->ch[n - 1U];
    R(t->base, TIM_DIER) &= ~(TIM_DIER_CC1IE << (n - 1U));
    R(t->base, TIM_CCER) &= ~(0xFU << ccer_shift(n));
    /* Force OCxREF inactive before PWM mode.  While the channel captured, its input filter bits
     * (IC1F = 1) read as OC1M = 001, "active on match", so the counter passing CCR left OCxREF
     * active; PWM mode alone keeps it until the next compare, and the enabled (inverted) output
     * would sit low for up to a bit before the frame: an extra pulse the ESC counts.  CCR is
     * written once the channel is an output (it is read-only while capturing). */
    *ccmr(t->base, n) = (*ccmr(t->base, n) & ~(0xFFU << ccmr_shift(n))) | (TIM_CCMR1_OC1M_FORCE_INACTIVE << ccmr_shift(n));
    R(t->base, TIM_CCR1 + 4U * (n - 1U)) = 0;
    *ccmr(t->base, n) = (*ccmr(t->base, n) & ~(0xFFU << ccmr_shift(n))) |
                        ((TIM_CCMR1_OC1M_PWM1 | TIM_CCMR1_OC1PE) << ccmr_shift(n));
    /* Bidirectional DShot idles high with low pulses: the output inverted. */
    R(t->base, TIM_CCER) |= (TIM_CCER_CC1E | (c->inverted ? TIM_CCER_CC1P : 0U)) << ccer_shift(n);
    c->state = C_IDLE;
}

static void dma_stop(uint8_t route)
{
    const uint32_t d = dma_base(route), s = dma_stream(route);
    R(d, DMA_SCR(s)) = 0;
    while (R(d, DMA_SCR(s)) & DMA_SCR_EN) {
    }
    dma_clear(route);
}

/* Words between the route's buffer and channel n's compare register, on its request. */
static void dma_start(const tim_state_t* t, uint8_t n, uint8_t route, uint32_t words, uint32_t cr)
{
    const uint32_t d = dma_base(route), s = dma_stream(route);
    dma_stop(route);
    REG32(STM32_DMAMUX1 + DMAMUX_CCR(route - 1U)) = DMAMUX_TIM_CH(route_timer[ROUTE(route)], n);
    R(d, DMA_SPAR(s)) = t->base + TIM_CCR1 + 4U * (n - 1U);
    R(d, DMA_SM0AR(s)) = (uint32_t)(uintptr_t)dma_buf[ROUTE(route)];
    R(d, DMA_SNDTR(s)) = words;
    R(d, DMA_SCR(s)) = DMA_SCR_MINC | DMA_SCR_PSIZE_32 | DMA_SCR_MSIZE_32 | DMA_SCR_PL_HIGH | DMA_SCR_EN | cr;
}

int omni_hal_waveform_start(const omni_port_hw_t* hw, uint32_t bit_ns, bool inverted, omni_clock_t* clock)
{
    unit_t u;
    if (hw->timer >= MAX_TIMER || !timer_unit(hw->timer, &u) || !ROUTE_OK(hw->dma))
        return OMNI_E_UNSUPPORTED;
    if (DMAMUX_TIM_CH(hw->timer, hw->channel) == 0U) return OMNI_E_UNSUPPORTED;   /* no CC request */
    const uint32_t clk = OMNI_STM32_TIMER_HZ(u.bus);
    const uint64_t ticks = ((uint64_t)clk * bit_ns + 500000000U) / 1000000000U;
    if (ticks < 20U || ticks > 0x10000U) return OMNI_E_UNSUPPORTED;
    tim_state_t* t;
    const int r = timer_claim(hw, T_WAVEFORM, 0, (uint32_t)ticks - 1U, &t);
    if (r != OMNI_OK) return r;
    /* The reply window: 30 us and 30 bits from the frame's end, longer than any reply (it starts
     * within about 30 us and lasts 21 bits at 5/4 of the rate). */
    uint64_t window = ((uint64_t)clk * (30000U + 30U * (uint64_t)bit_ns) + 500000000U) / 1000000000U;
    if (!u.wide && window > 0x10000U) window = 0x10000U;
    t->window = (uint32_t)window;
    RCC_AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMA2EN;
    (void)RCC_AHB1ENR;
    channel_t* c = &t->ch[hw->channel - 1U];
    c->route = hw->dma;
    c->inverted = inverted;
    route_timer[ROUTE(hw->dma)] = hw->timer;
    route_channel[ROUTE(hw->dma)] = hw->channel;
    channel_output(t, hw->channel);
    pin_af(hw->timer_pin, false, inverted ? PULL_UP : PULL_DOWN);
    fill_clock(t, hw->timer, clock);
    return OMNI_OK;
}

static void replies_ended(tim_state_t* t);

/* Back from reply capture to the bit timebase, every channel idle. */
static void leave_reply(tim_state_t* t)
{
    /* Sent again before the window closed: the replies so far go to the ports here.  The update
     * interrupt is off first, so that its handler (which needs it on) cannot hand them over too. */
    R(t->base, TIM_DIER) &= ~TIM_DIER_UIE;
    if (t->window_open) replies_ended(t);
    R(t->base, TIM_CR1) = 0;
    R(t->base, TIM_DIER) = 0;
    R(t->base, TIM_ARR) = t->arr;
    for (uint8_t n = 1; n <= 4U; n++) {
        if (t->ch[n - 1U].state == C_REPLY) channel_output(t, n);
    }
    R(t->base, TIM_EGR) = TIM_EGR_UG;
    R(t->base, TIM_SR) = 0;
    R(t->base, TIM_CR1) = TIM_CR1_ARPE | TIM_CR1_CEN;
    t->replying = 0;
}

int omni_hal_waveform_send(const omni_port_hw_t* hw, const uint16_t* compare, uint8_t n, bool then_capture)
{
    if (hw->timer >= MAX_TIMER || hw->channel < 1U || hw->channel > 4U || n == 0U || n > 20U)
        return OMNI_E_ARGUMENT;
    tim_state_t* t = timer_state(hw->timer);
    channel_t* c = &t->ch[hw->channel - 1U];
    if (t->mode != T_WAVEFORM || c->state == C_OFF) return OMNI_E_STATE;
    if (c->state == C_SENDING || c->state == C_ENDING) return OMNI_E_BUSY;
    /* Sending from here on, so that another channel's frame that ends now opens no reply window. */
    uint32_t primask = irq_off();
    const bool replying = t->replying;
    if (!replying) c->state = C_SENDING;
    irq_restore(primask);
    if (replying) {
        leave_reply(t);
        c->state = C_SENDING;
    }
    const uint8_t route = c->route;
    uint32_t* buf = dma_buf[ROUTE(route)];
    for (uint8_t i = 0; i < n; i++) buf[i] = compare[i];
    if (SCB_CCR & SCB_CCR_DC) {
        for (uintptr_t a = (uintptr_t)buf & ~(uintptr_t)31U; a < (uintptr_t)(buf + n); a += 32U) SCB_DCCMVAC = (uint32_t)a;
        __asm__ volatile("dsb" ::: "memory");
    }
    c->then_capture = then_capture;
    /* Each compare event loads the next period's width: an idle period, the bits, idle again. */
    dma_start(t, hw->channel, route, n, DMA_SCR_DIR_M2P | DMA_SCR_TCIE | DMA_SCR_TEIE);
    primask = irq_off();                   /* the handlers change this register too */
    R(t->base, TIM_DIER) |= TIM_DIER_CC1DE << (hw->channel - 1U);
    irq_restore(primask);
    return OMNI_OK;
}

void omni_hal_waveform_stop(const omni_port_hw_t* hw)
{
    if (hw->timer >= MAX_TIMER || hw->channel < 1U || hw->channel > 4U) return;
    const channel_t* c = &timer_state(hw->timer)->ch[hw->channel - 1U];
    if (c->route != 0U) R(dma_base(c->route), DMA_SCR(dma_stream(c->route))) = 0;
    timer_release(hw);
}

/* ---- Edge trains (4PM) by DMA: H7 -------------------------------------------------------- */

static uint32_t edge_mask(const tim_state_t* t)
{
    return t->wide ? 0xFFFFFFFFU : 0xFFFFU;
}

static uint32_t edge_half(const tim_state_t* t)
{
    return t->wide ? 0x80000000U : 0x8000U;
}

static uint32_t edge_elapsed(const tim_state_t* t, uint32_t ref)
{
    return (R(t->base, TIM_CNT) - ref) & edge_mask(t);
}

/* Stop an active 4PM RX DMA capture on channel n (caller holds IRQs masked).  Returns the
 * number of edges transferred and sets *lost_out if hardware overcapture occurred. */
static uint32_t edge_reply_stop_locked(tim_state_t* t, uint8_t n, uint8_t* lost_out)
{
    channel_t* c = &t->ch[n - 1U];
    const uint8_t route = c->route;
    const uint32_t d = dma_base(route), s = dma_stream(route);
    R(t->base, TIM_DIER) &= ~(TIM_DIER_CC1DE << (n - 1U));
    R(t->base, TIM_CCER) &= ~(0xFU << ccer_shift(n));
    R(d, DMA_SCR(s)) = 0;
    while (R(d, DMA_SCR(s)) & DMA_SCR_EN) {
    }
    const uint32_t rem = R(d, DMA_SNDTR(s));
    dma_clear(route);
    *lost_out = (R(t->base, TIM_SR) & (TIM_SR_CC1OF << (n - 1U))) ? OMNI_EDGE_DISCONTINUITY : 0U;
    R(t->base, TIM_SR) = ~((TIM_SR_CC1IF | TIM_SR_CC1OF) << (n - 1U));
    *ccmr(t->base, n) &= ~(0xFFU << ccmr_shift(n));
    c->state = C_IDLE;
    return rem <= c->reply_edges ? (uint32_t)c->reply_edges - rem : 0U;
}

static void edge_reply_deliver(channel_t* c, uint32_t got, uint8_t lost)
{
    const uint32_t* buf = dma_buf[ROUTE(c->route)];
    if (SCB_CCR & SCB_CCR_DC) {
        for (uintptr_t a = (uintptr_t)buf; a < (uintptr_t)(buf + got); a += 32U) SCB_DCIMVAC = (uint32_t)a;
        __asm__ volatile("dsb" ::: "memory");
    }
    for (uint32_t k = 0; k < got; k++) {
        c->level ^= 1U;
        omni_port_rx_edge(c->port, buf[k], c->level, k + 1U == got ? lost : 0U);
    }
}

/* Final TX edge has occurred (caller holds IRQs masked with primask).  Hold active push-pull idle
 * drive for >= 200 ns, release the pin, arm deterministic DMA RX if requested, unmask IRQs, and
 * notify the port. */
static void edge_tx_finished_locked(tim_state_t* t, uint8_t n, uint32_t primask)
{
    channel_t* c = &t->ch[n - 1U];
    while (edge_elapsed(t, c->last_ts) < t->hold_ticks) {
    }
    R(t->base, TIM_DIER) &= ~(TIM_DIER_CC1IE << (n - 1U));
    R(t->base, TIM_CCER) &= ~(0xFU << ccer_shift(n));
    R(t->base, TIM_SR) = ~((TIM_SR_CC1IF | TIM_SR_CC1OF) << (n - 1U));
    if (c->reply_edges != 0U) {
        /* Input capture on TIx, 2-sample filter at f_tim, both edges, deterministic NDTR. */
        *ccmr(t->base, n) = (*ccmr(t->base, n) & ~(0xFFU << ccmr_shift(n))) |
                            ((TIM_CCMR1_CC1S_0 | (1U << TIM_CCMR1_IC1F_POS)) << ccmr_shift(n));
        R(t->base, TIM_SR) = ~((TIM_SR_CC1IF | TIM_SR_CC1OF) << (n - 1U));
        c->level = pin_read(c->pin);
        dma_start(t, n, c->route, c->reply_edges, DMA_SCR_TCIE | DMA_SCR_TEIE);
        R(t->base, TIM_DIER) |= TIM_DIER_CC1DE << (n - 1U);
        R(t->base, TIM_CCER) |= (TIM_CCER_CC1E | TIM_CCER_CC1P | TIM_CCER_CC1NP) << ccer_shift(n);
        c->state = C_EDGE_REPLY;
    } else {
        *ccmr(t->base, n) &= ~(0xFFU << ccmr_shift(n));
        c->state = C_IDLE;
    }
    omni_port_t* port = c->port;
    irq_restore(primask);
    omni_port_tx_done(port);
}

int omni_hal_edges_start(const omni_port_hw_t* hw, bool idle_high, omni_clock_t* clock)
{
    unit_t u;
    if (hw->timer >= MAX_TIMER || hw->channel < 1U || hw->channel > 4U || !timer_unit(hw->timer, &u) ||
        !ROUTE_OK(hw->dma) || hw->timer_pin == OMNI_NO_PIN)
        return OMNI_E_UNSUPPORTED;
    if (DMAMUX_TIM_CH(hw->timer, hw->channel) == 0U) return OMNI_E_UNSUPPORTED;
    tim_state_t* t;
    const int r = timer_claim(hw, T_EDGES, 0U, u.wide ? 0xFFFFFFFFU : 0xFFFFU, &t);
    if (r != OMNI_OK) return r;
    const uint32_t clk = OMNI_STM32_TIMER_HZ(u.bus);
    uint32_t hold = (uint32_t)(((uint64_t)clk * 250U + 999999999U) / 1000000000U);
    if (hold == 0U) hold = 1U;
    uint32_t lead = (uint32_t)(((uint64_t)clk * 3000U + 999999999U) / 1000000000U);
    if (lead < 128U) lead = 128U;
    t->hold_ticks = hold;
    t->lead_ticks = lead;
    RCC_AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMA2EN;
    (void)RCC_AHB1ENR;
    channel_t* c = &t->ch[hw->channel - 1U];
    c->route = hw->dma;
    c->inverted = idle_high ? 1U : 0U;
    c->reply_edges = 0;
    c->last_ts = 0;
    route_timer[ROUTE(hw->dma)] = hw->timer;
    route_channel[ROUTE(hw->dma)] = hw->channel;
    c->state = C_IDLE;
    /* CCxE stays off while idle so the pin sits high-Z with the internal pull holding idle_high. */
    pin_af(hw->timer_pin, false, idle_high ? PULL_UP : PULL_DOWN);
    fill_clock(t, hw->timer, clock);
    clock->bits = u.wide ? 32U : 16U;
    return OMNI_OK;
}

int omni_hal_edges_send(const omni_port_hw_t* hw, const uint32_t* intervals, uint8_t n, uint8_t reply_edges)
{
    if (hw->timer >= MAX_TIMER || hw->channel < 1U || hw->channel > 4U || !intervals || n == 0U || n > 24U ||
        reply_edges > REPLY_EDGES)
        return OMNI_E_ARGUMENT;
    tim_state_t* t = timer_state(hw->timer);
    const uint8_t ch = hw->channel;
    channel_t* c = &t->ch[ch - 1U];
    if (t->mode != T_EDGES || c->state == C_OFF) return OMNI_E_STATE;
    const uint32_t mask = edge_mask(t), half = edge_half(t);
    for (uint8_t i = 0; i < n; i++) {
        if (intervals[i] == 0U || intervals[i] >= half) return OMNI_E_RANGE;
    }
    uint32_t got = 0;
    uint8_t lost = 0, expect = 0;
    uint32_t primask = irq_off();
    if (c->state == C_EDGE_SEND || c->state == C_EDGE_END) {
        irq_restore(primask);
        return OMNI_E_BUSY;
    }
    if (c->state == C_EDGE_REPLY) {
        expect = c->reply_edges;
        got = edge_reply_stop_locked(t, ch, &lost);
    }
    irq_restore(primask);
    if (got != 0U && got == expect) edge_reply_deliver(c, got, lost);

    const uint8_t route = c->route;
    uint32_t* buf = dma_buf[ROUTE(route)];
    dma_stop(route);

    primask = irq_off();
    uint32_t ts = (R(t->base, TIM_CNT) + t->lead_ticks) & mask;
    const uint32_t ts0 = ts;
    for (uint8_t i = 0; i < n; i++) {
        ts = (ts + intervals[i]) & mask;
        buf[i] = ts;
    }
    c->last_ts = ts;
    if (SCB_CCR & SCB_CCR_DC) {
        for (uintptr_t a = (uintptr_t)buf; a < (uintptr_t)(buf + n); a += 32U) SCB_DCCMVAC = (uint32_t)a;
        __asm__ volatile("dsb" ::: "memory");
    }
    /* Force OCxREF to the idle level before enabling CCxE and Toggle mode: clears any stale
     * OCxREF left by input-capture ICxF aliasing (IC1F = 1 aliases OC1M = 001) and enters active
     * push-pull drive without a glitch.  OCxPE = 0 so DMA CCR writes take effect immediately. */
    const uint32_t force = c->inverted ? TIM_CCMR1_OC1M_FORCE_ACTIVE : TIM_CCMR1_OC1M_FORCE_INACTIVE;
    R(t->base, TIM_DIER) &= ~((TIM_DIER_CC1IE | TIM_DIER_CC1DE) << (ch - 1U));
    R(t->base, TIM_CCER) &= ~(0xFU << ccer_shift(ch));
    *ccmr(t->base, ch) = (*ccmr(t->base, ch) & ~(0xFFU << ccmr_shift(ch))) | (force << ccmr_shift(ch));
    R(t->base, TIM_CCER) |= TIM_CCER_CC1E << ccer_shift(ch);
    R(t->base, TIM_CCR1 + 4U * (ch - 1U)) = ts0;
    R(t->base, TIM_SR) = ~((TIM_SR_CC1IF | TIM_SR_CC1OF) << (ch - 1U));
    *ccmr(t->base, ch) = (*ccmr(t->base, ch) & ~(0xFFU << ccmr_shift(ch))) |
                         (TIM_CCMR1_OC1M_TOGGLE << ccmr_shift(ch));
    c->reply_edges = reply_edges;
    c->state = C_EDGE_SEND;
    dma_start(t, ch, route, n, DMA_SCR_DIR_M2P | DMA_SCR_TCIE | DMA_SCR_TEIE);
    R(t->base, TIM_DIER) |= TIM_DIER_CC1DE << (ch - 1U);
    irq_restore(primask);
    return OMNI_OK;
}

void omni_hal_edges_stop(const omni_port_hw_t* hw)
{
    if (hw->timer >= MAX_TIMER || hw->channel < 1U || hw->channel > 4U) return;
    const uint32_t primask = irq_off();
    const channel_t* c = &timer_state(hw->timer)->ch[hw->channel - 1U];
    if (c->route != 0U) dma_stop(c->route);
    timer_release(hw);
    irq_restore(primask);
}

void omni_stm32_dma_irq(uint8_t route)
{
    if (!ROUTE_OK(route)) return;
    const uint32_t d = dma_base(route), s = dma_stream(route);
    const uint32_t flags = (R(d, s < 4U ? DMA_LISR : DMA_HISR) >> DMA_FLAGS_SHIFT(s)) & DMA_ALL_FLAGS;
    dma_clear(route);
    tim_state_t* t = timer_state(route_timer[ROUTE(route)]);
    const uint8_t n = route_channel[ROUTE(route)];
    if (n < 1U || n > 4U) return;
    channel_t* c = &t->ch[n - 1U];
    if (c->state == C_SENDING) {
        /* The last value (0: idle) is loaded; the last bit ends at the next update.  In one piece:
         * the timer's vector may have the higher priority. */
        const uint32_t primask = irq_off();
        R(t->base, TIM_SR) = ~TIM_SR_UIF;
        c->state = C_ENDING;
        R(t->base, TIM_DIER) = (R(t->base, TIM_DIER) & ~(TIM_DIER_CC1DE << (n - 1U))) | TIM_DIER_UIE;
        irq_restore(primask);
        return;
    }
    if (c->state == C_EDGE_SEND) {
        const uint32_t primask = irq_off();
        if (c->state != C_EDGE_SEND) {
            irq_restore(primask);
            return;
        }
        R(t->base, TIM_DIER) &= ~(TIM_DIER_CC1DE << (n - 1U));
        R(d, DMA_SCR(s)) = 0;
        if (flags & DMA_TEIF) {
            R(t->base, TIM_CCER) &= ~(0xFU << ccer_shift(n));
            *ccmr(t->base, n) &= ~(0xFFU << ccmr_shift(n));
            c->state = C_IDLE;
            omni_port_t* port = c->port;
            irq_restore(primask);
            omni_port_tx_done(port);
            return;
        }
        R(t->base, TIM_SR) = ~(TIM_SR_CC1IF << (n - 1U));
        c->state = C_EDGE_END;
        R(t->base, TIM_DIER) |= TIM_DIER_CC1IE << (n - 1U);
        /* If higher-priority IRQs delayed DMA TC past the final edge, finish directly instead of
         * waiting a full counter wrap for CCnIF. */
        if (edge_elapsed(t, c->last_ts) < edge_half(t)) {
            edge_tx_finished_locked(t, n, primask);
            return;
        }
        irq_restore(primask);
        return;
    }
    if (c->state == C_EDGE_REPLY) {
        const uint32_t primask = irq_off();
        if (c->state != C_EDGE_REPLY) {
            irq_restore(primask);
            return;
        }
        const uint8_t expect = c->reply_edges;
        uint8_t lost = 0;
        const uint32_t got = edge_reply_stop_locked(t, n, &lost);
        irq_restore(primask);
        if (!(flags & DMA_TEIF) && got != 0U && got == expect) edge_reply_deliver(c, got, lost);
    }
}

/* Capture channel n's reply by DMA into its route's buffer: every edge's counter value, no interrupt
 * per edge.  Several ESCs answer at once, about 15 edges each in 30 us, and edges taken one interrupt
 * at a time were lost to overcapture on whichever timer's vector waited behind another's. */
static void reply_capture(tim_state_t* t, uint8_t n)
{
    channel_t* c = &t->ch[n - 1U];
    const uint8_t route = c->route;
    R(t->base, TIM_CCER) &= ~(0xFU << ccer_shift(n));
    /* Input from its own pin, a two-sample filter at the timer clock, both edges. */
    *ccmr(t->base, n) = (*ccmr(t->base, n) & ~(0xFFU << ccmr_shift(n))) |
                        ((TIM_CCMR1_CC1S_0 | (1U << TIM_CCMR1_IC1F_POS)) << ccmr_shift(n));
    R(t->base, TIM_SR) = ~((TIM_SR_CC1IF | TIM_SR_CC1OF) << (n - 1U));
    c->level = pin_read(c->pin);           /* idle, before the reply's first edge */
    dma_start(t, n, route, REPLY_EDGES, 0U);   /* to memory */
    R(t->base, TIM_CCER) |= (TIM_CCER_CC1E | TIM_CCER_CC1P | TIM_CCER_CC1NP) << ccer_shift(n);
    R(t->base, TIM_DIER) |= TIM_DIER_CC1DE << (n - 1U);
    c->state = C_REPLY;
}

/* The reply window has closed (or a frame is about to be sent): hand each channel's captured
 * edges to its port.  The pins stay inputs until the next frame. */
static void replies_ended(tim_state_t* t)
{
    t->window_open = 0;
    R(t->base, TIM_DIER) &= ~TIM_DIER_UIE;
    for (uint8_t n = 1; n <= 4U; n++) {
        channel_t* c = &t->ch[n - 1U];
        if (c->state != C_REPLY) continue;
        R(t->base, TIM_DIER) &= ~(TIM_DIER_CC1DE << (n - 1U));
        const uint8_t route = c->route;
        const uint32_t d = dma_base(route), s = dma_stream(route);
        R(d, DMA_SCR(s)) = 0;
        while (R(d, DMA_SCR(s)) & DMA_SCR_EN) {
        }
        const uint32_t got = REPLY_EDGES - R(d, DMA_SNDTR(s));
        dma_clear(route);
        /* An edge the DMA did not take in time: the reply is incomplete. */
        const uint8_t lost = (R(t->base, TIM_SR) & (TIM_SR_CC1OF << (n - 1U))) ? OMNI_EDGE_DISCONTINUITY : 0U;
        R(t->base, TIM_SR) = ~(TIM_SR_CC1OF << (n - 1U));
        const uint32_t* buf = dma_buf[ROUTE(route)];
        if (SCB_CCR & SCB_CCR_DC) {
            for (uintptr_t a = (uintptr_t)buf; a < (uintptr_t)(buf + REPLY_EDGES); a += 32U) SCB_DCIMVAC = (uint32_t)a;
            __asm__ volatile("dsb" ::: "memory");
        }
        for (uint32_t k = 0; k < got; k++) {
            c->level ^= 1U;
            omni_port_rx_edge(c->port, buf[k], c->level, k + 1U == got ? lost : 0U);
        }
    }
}

/* At an update: frames that have ended are done, and once none on the timer is still sending, the
 * replies. */
static void frames_ended(tim_state_t* t)
{
    bool ended[4], sending = false, reply = false;
    /* In one piece, as the DMA's vector may have the higher priority.  It clears the update flag
     * when a frame has one bit to go: with the flag still set, every ending frame has ended; with
     * it clear, the next update ends them all.  The update interrupt it turned on must stay on. */
    const uint32_t primask = irq_off();
    if (!(R(t->base, TIM_SR) & TIM_SR_UIF)) {
        irq_restore(primask);
        return;
    }
    R(t->base, TIM_SR) = ~TIM_SR_UIF;
    for (uint8_t n = 1; n <= 4U; n++) {
        channel_t* c = &t->ch[n - 1U];
        ended[n - 1U] = c->state == C_ENDING;
        if (c->state == C_ENDING) c->state = C_IDLE;
        if (c->state == C_SENDING) sending = true;
        if (c->state == C_IDLE && c->then_capture) reply = true;
    }
    R(t->base, TIM_DIER) &= ~TIM_DIER_UIE;   /* the last channel to finish turns it on again */
    irq_restore(primask);
    for (uint8_t n = 1; n <= 4U; n++) {
        if (ended[n - 1U]) omni_port_tx_done(t->ch[n - 1U].port);
    }
    if (sending || !reply) return;
    /* Every channel wanting a reply listens for one window, counted from 0 so the edges' counter
     * values are their times since the frame ended; its update hands them over. */
    R(t->base, TIM_CR1) = 0;
    R(t->base, TIM_ARR) = t->window - 1U;
    for (uint8_t n = 1; n <= 4U; n++) {
        channel_t* c = &t->ch[n - 1U];
        if (c->state != C_IDLE || !c->then_capture) continue;
        c->then_capture = 0;
        reply_capture(t, n);
    }
    R(t->base, TIM_EGR) = TIM_EGR_UG;
    R(t->base, TIM_SR) = 0;
    R(t->base, TIM_DIER) |= TIM_DIER_UIE;
    t->replying = 1;
    t->window_open = 1;
    R(t->base, TIM_CR1) = TIM_CR1_CEN;
}

#else

int omni_hal_waveform_start(const omni_port_hw_t* hw, uint32_t bit_ns, bool inverted, omni_clock_t* clock)
{
    (void)hw;
    (void)bit_ns;
    (void)inverted;
    (void)clock;
    return OMNI_E_UNSUPPORTED;     /* DMA request routing of this family: not yet */
}

int omni_hal_waveform_send(const omni_port_hw_t* hw, const uint16_t* compare, uint8_t n, bool then_capture)
{
    (void)hw;
    (void)compare;
    (void)n;
    (void)then_capture;
    return OMNI_E_UNSUPPORTED;
}

void omni_hal_waveform_stop(const omni_port_hw_t* hw)
{
    (void)hw;
}

int omni_hal_edges_start(const omni_port_hw_t* hw, bool idle_high, omni_clock_t* clock)
{
    (void)hw;
    (void)idle_high;
    (void)clock;
    return OMNI_E_UNSUPPORTED;
}

int omni_hal_edges_send(const omni_port_hw_t* hw, const uint32_t* intervals, uint8_t n, uint8_t reply_edges)
{
    (void)hw;
    (void)intervals;
    (void)n;
    (void)reply_edges;
    return OMNI_E_UNSUPPORTED;
}

void omni_hal_edges_stop(const omni_port_hw_t* hw)
{
    (void)hw;
}

void omni_stm32_dma_irq(uint8_t route)
{
    (void)route;
}

static void frames_ended(tim_state_t* t)
{
    (void)t;
}

static void replies_ended(tim_state_t* t)
{
    (void)t;
}

#endif

void omni_stm32_timer_irq(uint8_t timer)
{
    if (timer >= MAX_TIMER) return;
    tim_state_t* t = timer_state(timer);
    if (t->mode == T_OFF) return;
    const uint32_t b = t->base;
    const uint32_t sr = R(b, TIM_SR);
#if OMNI_FAMILY == OMNI_FAMILY_H7
    if (t->mode == T_EDGES) {
        for (uint8_t n = 1; n <= 4U; n++) {
            channel_t* c = &t->ch[n - 1U];
            if (c->state != C_EDGE_END || !(sr & (TIM_SR_CC1IF << (n - 1U)))) continue;
            const uint32_t primask = irq_off();
            if (c->state == C_EDGE_END) {
                edge_tx_finished_locked(t, n, primask);
            } else {
                irq_restore(primask);
            }
        }
        return;
    }
#endif
    const uint32_t dier = R(b, TIM_DIER);
    const bool wrapped = (sr & TIM_SR_UIF) && (dier & TIM_DIER_UIE);
    for (uint8_t n = 1; n <= 4U; n++) {
        channel_t* c = &t->ch[n - 1U];
        if (c->state != C_CAPTURE || !(sr & (TIM_SR_CC1IF << (n - 1U)))) continue;   /* replies: by DMA */
        const uint32_t ccr = R(b, TIM_CCR1 + 4U * (n - 1U));      /* reading clears CCnIF */
        uint8_t flags = 0;
        if (sr & (TIM_SR_CC1OF << (n - 1U))) {
            /* Edges came faster than they were read: the level is the pin's, not alternation's. */
            R(b, TIM_SR) = ~(TIM_SR_CC1OF << (n - 1U));
            flags = OMNI_EDGE_DISCONTINUITY;
            c->level = pin_read(c->pin);
        } else {
            c->level ^= 1U;
        }
        uint32_t ticks = ccr;
        if (!t->wide) {
            /* A capture early in the counter's span while an overflow is pending happened after it. */
            uint32_t hi = t->hi;
            if (wrapped && ccr < t->span / 2U) hi += t->span;
            ticks = hi + ccr;
        }
        omni_port_rx_edge(c->port, ticks, c->level, flags);
    }
    if (wrapped && t->mode == T_WAVEFORM && !t->replying) {
        frames_ended(t);                       /* clears the flag itself */
    } else if (wrapped) {
        R(b, TIM_SR) = ~TIM_SR_UIF;
        if (t->mode == T_WAVEFORM) {
            replies_ended(t);
        } else {
            t->hi += t->span;
        }
    }
}

/* ---- One-wire serial (ESC bootloaders) and the serial link (other bootloaders) -------------- *
 *
 * On the port's USART when it has one and a TX pin: single-wire half duplex (HDSEL), the pin
 * driven push-pull while sending and open drain with the pull-up while listening, by DMA on H7
 * when the port has a DMA route, else polled; interrupts stay on, and OMNI_STM32_ONEWIRE_WAIT()
 * runs while it waits.  Without a USART: bit-banged on the timer pin, interrupts masked for each
 * exchange.  The serial link is the port's USART in full duplex on its TX and RX pins, polled,
 * receiving by DMA on H7 when the port has a DMA route.  All time the exchange with the DWT cycle
 * counter (OMNI_STM32_CPU_HZ; not F0). */

#if OMNI_ESC_BOOT || OMNI_AP_BOOT

#if OMNI_FAMILY == OMNI_FAMILY_F0 || !defined(OMNI_STM32_CPU_HZ)

#if OMNI_ESC_BOOT

/* Cortex-M0 has no cycle counter to time the bits with; elsewhere the project must say the CPU
 * clock (OMNI_STM32_CPU_HZ). */
int omni_hal_onewire_attach(const omni_port_hw_t* hw)
{
    (void)hw;
    return OMNI_E_UNSUPPORTED;
}

void omni_hal_onewire_release(const omni_port_hw_t* hw) { (void)hw; }

int omni_hal_onewire_exchange(const omni_port_hw_t* hw, uint32_t baud, const uint8_t* tx, uint16_t ntx, uint8_t* rx,
                              uint16_t max_rx, uint32_t first_us, uint32_t gap_us, uint16_t* received)
{
    (void)hw;
    (void)baud;
    (void)tx;
    (void)ntx;
    (void)rx;
    (void)max_rx;
    (void)first_us;
    (void)gap_us;
    *received = 0;
    return OMNI_E_UNSUPPORTED;
}

int omni_hal_onewire_settling(const omni_port_hw_t* hw, uint32_t limit_us, omni_line_settling_t* out)
{
    (void)hw;
    (void)limit_us;
    (void)out;
    return OMNI_E_UNSUPPORTED;
}
#endif

#if OMNI_AP_BOOT
int omni_hal_link_attach(const omni_port_hw_t* hw)
{
    (void)hw;
    return OMNI_E_UNSUPPORTED;
}

void omni_hal_link_release(const omni_port_hw_t* hw) { (void)hw; }

int omni_hal_link_exchange(const omni_port_hw_t* hw, uint32_t baud, const uint8_t* tx, uint16_t ntx, uint8_t* rx,
                           uint16_t max_rx, uint32_t first_us, uint32_t gap_us, uint16_t* received,
                           uint32_t* took_us)
{
    *took_us = 0;
    (void)hw;
    (void)baud;
    (void)tx;
    (void)ntx;
    (void)rx;
    (void)max_rx;
    (void)first_us;
    (void)gap_us;
    *received = 0;
    return OMNI_E_UNSUPPORTED;
}
#endif

#else

#define DEMCR REG32(0xE000EDFCU)
#define DWT_CTRL REG32(0xE0001000U)
#define DWT_CYCCNT REG32(0xE0001004U)
#define DWT_LAR REG32(0xE0001FB0U)

#ifndef OMNI_STM32_ONEWIRE_WAIT
#define OMNI_STM32_ONEWIRE_WAIT() \
    do {                          \
    } while (0)
#endif

#if OMNI_ESC_BOOT
static bool onewire_usart(const omni_port_hw_t* hw) { return hw->usart != 0U && hw->tx_pin != OMNI_NO_PIN; }

static uint16_t onewire_pin(const omni_port_hw_t* hw)
{
    if (onewire_usart(hw)) return hw->tx_pin;
    return hw->timer_pin != OMNI_NO_PIN ? hw->timer_pin : hw->tx_pin;
}
#endif

static void cycles_on(void)
{
    if (DWT_CTRL & 1U) return;
    DEMCR |= 1U << 24;                 /* TRCENA */
    DWT_LAR = 0xC5ACCE55U;             /* unlock (Cortex-M7; ignored elsewhere) */
    DWT_CYCCNT = 0;
    DWT_CTRL |= 1U;                    /* CYCCNTENA */
}

#if OMNI_ESC_BOOT
static void pin_input(uint16_t pin, uint32_t pull)
{
    const uint32_t g = port_of(pin);
    const uint32_t n = OMNI_PIN_NUM(pin);
    field(g, GPIO_PUPDR, n, 2, pull);
    field(g, GPIO_MODER, n, 2, 0U);
}

static void pin_write(uint16_t pin, bool level)
{
    const uint32_t n = OMNI_PIN_NUM(pin);
    R(GPIO_BASE(OMNI_PIN_PORT(pin)), GPIO_BSRR) = level ? 1U << n : 1U << (n + 16U);
}

/* Push-pull output at the given level, set before the mode so the pin never glitches. */
static void pin_output(uint16_t pin, bool level)
{
    const uint32_t g = port_of(pin);
    const uint32_t n = OMNI_PIN_NUM(pin);
    pin_write(pin, level);
    field(g, GPIO_OTYPER, n, 1, 0U);
    field(g, GPIO_OSPEEDR, n, 2, 0U);
    field(g, GPIO_PUPDR, n, 2, PULL_NONE);
    field(g, GPIO_MODER, n, 2, 1U);
}

static void wait_until(uint32_t t)
{
    while ((int32_t)(DWT_CYCCNT - t) < 0) {
    }
}

int omni_hal_onewire_attach(const omni_port_hw_t* hw)
{
    const uint16_t pin = onewire_pin(hw);
    if (pin == OMNI_NO_PIN) return OMNI_E_UNSUPPORTED;
    if (onewire_usart(hw)) {
        unit_t u;
        if (hw->usart >= MAX_USART || !usart_unit(hw->usart, &u)) return OMNI_E_UNSUPPORTED;
        if (uarts[hw->usart].port != 0) return OMNI_E_CONFLICT;       /* its port is running */
    }
    cycles_on();
    pin_input(pin, PULL_UP);
    return OMNI_OK;
}

void omni_hal_onewire_release(const omni_port_hw_t* hw)
{
    unit_t u;
    if (onewire_usart(hw) && hw->usart < MAX_USART && usart_unit(hw->usart, &u) && uarts[hw->usart].port == 0) {
        R(u.base, CR1) = 0;
        R(u.base, CR3) = 0;
    }
    pin_release(onewire_pin(hw));
}
#endif /* OMNI_ESC_BOOT */

static uint32_t cycles(void) { return DWT_CYCCNT; }

#if OMNI_ESC_BOOT
/* Cycles for a time in microseconds, kept within what a signed comparison can wait. */
static uint32_t us_cycles(uint32_t us)
{
    const uint64_t c = (uint64_t)us * (OMNI_STM32_CPU_HZ / 1000000U);
    return c > 0x7FFFFFFFU ? 0x7FFFFFFFU : (uint32_t)c;
}

static bool passed(uint32_t deadline) { return (int32_t)(cycles() - deadline) >= 0; }
#endif

static void usart_clear_errors(uint32_t b)
{
#if STM32_USART_V1
    (void)R(b, ISR);                           /* SR then DR clears them */
#else
    R(b, USART_ICR) = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
#endif
    (void)R(b, RDR);
}

#if OMNI_FAMILY == OMNI_FAMILY_H7
/* The exchange's bytes, where DMA1/DMA2 reach (a read reply of 256 bytes is 259). */
#define ONEWIRE_BUF 288U
static uint8_t onewire_buf[ONEWIRE_BUF] __attribute__((aligned(32), section(OMNI_STM32_DMA_SECTION)));

static void onewire_cache(bool invalidate)
{
    if (!(SCB_CCR & SCB_CCR_DC)) return;
    for (uintptr_t a = (uintptr_t)onewire_buf; a < (uintptr_t)(onewire_buf + ONEWIRE_BUF); a += 32U) {
        if (invalidate) SCB_DCIMVAC = (uint32_t)a;
        else SCB_DCCMVAC = (uint32_t)a;
    }
    __asm__ volatile("dsb" ::: "memory");
}

/* n bytes between onewire_buf and the USART's data register, by the request given. */
static void onewire_dma_start(uint8_t route, uint32_t request, uint32_t data_reg, uint16_t n, bool to_usart)
{
    const uint32_t d = dma_base(route), s = dma_stream(route);
    dma_stop(route);
    REG32(STM32_DMAMUX1 + DMAMUX_CCR(route - 1U)) = request;
    R(d, DMA_SPAR(s)) = data_reg;
    R(d, DMA_SM0AR(s)) = (uint32_t)(uintptr_t)onewire_buf;
    R(d, DMA_SNDTR(s)) = n;
    R(d, DMA_SCR(s)) = (to_usart ? DMA_SCR_DIR_M2P : 0U) | DMA_SCR_TRBUFF | DMA_SCR_MINC | DMA_SCR_PL_VERY_HIGH |
                       DMA_SCR_EN;
}
#endif

#if OMNI_ESC_BOOT
static int usart_exchange(const omni_port_hw_t* hw, uint32_t baud, const uint8_t* tx, uint16_t ntx, uint8_t* rx,
                          uint16_t max_rx, uint32_t first_us, uint32_t gap_us, uint16_t* received)
{
    unit_t u;
    if (hw->usart >= MAX_USART || !usart_unit(hw->usart, &u)) return OMNI_E_UNSUPPORTED;
    if (uarts[hw->usart].port != 0) return OMNI_E_CONFLICT;
    const uint32_t div = (OMNI_STM32_USART_HZ(u.bus) + baud / 2U) / baud;
    if (div < 16U || div > 0xFFFFU) return OMNI_E_UNSUPPORTED;
    const uint32_t b = u.base;
#if OMNI_FAMILY == OMNI_FAMILY_H7
    const uint8_t route = (hw->dma != 0U && hw->dma < MAX_ROUTE && DMAMUX_USART_RX(hw->usart) != 0U) ? hw->dma : 0U;
    if (route != 0U && (R(dma_base(route), DMA_SCR(dma_stream(route))) & DMA_SCR_EN)) return OMNI_E_BUSY;
    if (route != 0U) {
        RCC_AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMA2EN;
        (void)RCC_AHB1ENR;
    }
    const bool dma_tx = route != 0U && ntx <= ONEWIRE_BUF, dma_rx = route != 0U && max_rx <= ONEWIRE_BUF;
#endif
    cycles_on();
    /* A byte is ten bits; the time allowed to send is twice that a byte, and a millisecond. */
    const uint32_t byte_cycles = OMNI_STM32_CPU_HZ / baud * 10U;
    int result = OMNI_OK;

    *u.enr |= u.bit;
    (void)*u.enr;
    R(b, CR1) = 0;
    R(b, BRR) = div;
    R(b, CR2) = 0;
    R(b, CR3) = USART_CR3_HDSEL;
    R(b, CR1) = UE | USART_CR1_TE;            /* idle high, before the pin is the USART's */

    if (ntx != 0U) {
        pin_af(hw->tx_pin, false, PULL_UP);   /* driven while sending */
#if STM32_USART_V1
        R(b, ISR) = ~USART_ISR_TC;
#else
        R(b, USART_ICR) = USART_ICR_TCCF;
#endif
        const uint64_t allow = 2ULL * byte_cycles * ntx + us_cycles(1000U);
        const uint32_t deadline = cycles() + (allow > 0x7FFFFFFFU ? 0x7FFFFFFFU : (uint32_t)allow);
#if OMNI_FAMILY == OMNI_FAMILY_H7
        if (dma_tx) {
            for (uint16_t i = 0; i < ntx; i++) onewire_buf[i] = tx[i];
            onewire_cache(false);
            onewire_dma_start(route, DMAMUX_USART_TX(hw->usart), b + TDR, ntx, true);
            R(b, CR3) = USART_CR3_HDSEL | USART_CR3_DMAT;
        } else
#endif
        {
            for (uint16_t i = 0; i < ntx && result == OMNI_OK; i++) {
                while (!(R(b, ISR) & USART_ISR_TXE) && result == OMNI_OK) {
                    if (passed(deadline)) result = OMNI_E_HAL;
                    OMNI_STM32_ONEWIRE_WAIT();
                }
                R(b, TDR) = tx[i];
            }
        }
        /* The last stop bit has left when TC sets (with DMA, once the stream has written it all). */
        for (;;) {
            bool done = (R(b, ISR) & USART_ISR_TC) != 0U;
#if OMNI_FAMILY == OMNI_FAMILY_H7
            if (dma_tx) done = done && R(dma_base(route), DMA_SNDTR(dma_stream(route))) == 0U;
#endif
            if (done || result != OMNI_OK) break;
            if (passed(deadline)) result = OMNI_E_HAL;
            OMNI_STM32_ONEWIRE_WAIT();
        }
#if OMNI_FAMILY == OMNI_FAMILY_H7
        if (dma_tx) dma_stop(route);
#endif
        R(b, CR3) = USART_CR3_HDSEL;
    }
    pin_af(hw->tx_pin, true, PULL_UP);        /* released: open drain, the pull-up holds it high */

    uint16_t got = 0;
    if (result == OMNI_OK && max_rx != 0U) {
        usart_clear_errors(b);
#if OMNI_FAMILY == OMNI_FAMILY_H7
        if (dma_rx) {
            onewire_dma_start(route, DMAMUX_USART_RX(hw->usart), b + RDR, max_rx, false);
            /* A byte with a framing error is not passed on, and stops the requests. */
            R(b, CR3) = USART_CR3_HDSEL | USART_CR3_DMAR | USART_CR3_DDRE;
        }
#endif
        R(b, CR1) = UE | USART_CR1_TE | USART_CR1_RE;
        uint32_t deadline = cycles() + us_cycles(first_us);
        for (;;) {
            const uint32_t sr = R(b, ISR);
            /* A stop bit read low ends reception there, as does a byte lost to a late read. */
            if (sr & (USART_ISR_FE | USART_ISR_ORE)) {
                result = OMNI_E_RANGE;
                break;
            }
            uint16_t now = got;
#if OMNI_FAMILY == OMNI_FAMILY_H7
            if (dma_rx) now = (uint16_t)(max_rx - R(dma_base(route), DMA_SNDTR(dma_stream(route))));
            else
#endif
                if (sr & USART_ISR_RXNE) rx[now++] = (uint8_t)R(b, RDR);
            if (now != got) {
                got = now;
                deadline = cycles() + us_cycles(gap_us);
            }
            if (got >= max_rx || passed(deadline)) break;
            OMNI_STM32_ONEWIRE_WAIT();
        }
        R(b, CR1) = UE | USART_CR1_TE;        /* receiver off */
#if OMNI_FAMILY == OMNI_FAMILY_H7
        if (dma_rx) {
            dma_stop(route);
            onewire_cache(true);
            for (uint16_t i = 0; i < got; i++) rx[i] = onewire_buf[i];
        }
#endif
        R(b, CR3) = USART_CR3_HDSEL;
        usart_clear_errors(b);
    }
    *received = got;
    return result;
}

/* Bit times from the cycle counter, each edge placed against the start of its byte so the error
 * does not accumulate; interrupts masked from the first bit sent to the end of the reply. */
static int bitbang_exchange(const omni_port_hw_t* hw, uint32_t baud, const uint8_t* tx, uint16_t ntx, uint8_t* rx,
                            uint16_t max_rx, uint32_t first_us, uint32_t gap_us, uint16_t* received)
{
    const uint16_t pin = onewire_pin(hw);
    const uint32_t hz = OMNI_STM32_CPU_HZ;
    const uint32_t bit = hz / baud;
    const uint32_t per_us = hz / 1000000U;
    int result = OMNI_OK;
    const uint32_t primask = irq_off();

    if (ntx != 0U) {
        pin_output(pin, true);
        uint32_t t = cycles() + bit;           /* a bit of idle before the first start bit */
        for (uint16_t i = 0; i < ntx; i++) {
            const uint32_t frame = (uint32_t)tx[i] << 1 | 0x200U;   /* start 0, 8 data, stop 1 */
            for (unsigned b = 0; b < 10U; b++) {
                wait_until(t);
                pin_write(pin, ((frame >> b) & 1U) != 0U);
                t += bit;
            }
        }
        wait_until(t);                         /* the last stop bit */
    }
    pin_input(pin, PULL_UP);

    uint32_t deadline = cycles() + first_us * per_us;
    while (*received < max_rx) {
        uint32_t start = 0;
        bool low = false;
        for (;;) {
            const uint32_t now = cycles();
            if (!pin_read(pin)) {
                start = now;
                low = true;
                break;
            }
            if ((int32_t)(now - deadline) >= 0) break;
        }
        if (!low) break;
        /* Each bit sampled at its middle: 1.5 bit times after the start edge for bit 0. */
        uint32_t byte = 0;
        for (unsigned b = 0; b < 8U; b++) {
            wait_until(start + bit + bit / 2U + b * bit);
            if (pin_read(pin)) byte |= 1U << b;
        }
        const uint32_t stop_at = start + 9U * bit + bit / 2U;
        wait_until(stop_at);
        if (!pin_read(pin)) {
            result = OMNI_E_RANGE;
            break;
        }
        rx[(*received)++] = (uint8_t)byte;
        deadline = stop_at + gap_us * per_us;
    }

    irq_restore(primask);
    return result;
}

int omni_hal_onewire_exchange(const omni_port_hw_t* hw, uint32_t baud, const uint8_t* tx, uint16_t ntx, uint8_t* rx,
                              uint16_t max_rx, uint32_t first_us, uint32_t gap_us, uint16_t* received)
{
    *received = 0;
    if (onewire_pin(hw) == OMNI_NO_PIN || baud == 0U || (ntx != 0U && !tx) || (max_rx != 0U && !rx))
        return OMNI_E_ARGUMENT;
    cycles_on();
    if (onewire_usart(hw)) return usart_exchange(hw, baud, tx, ntx, rx, max_rx, first_us, gap_us, received);
    return bitbang_exchange(hw, baud, tx, ntx, rx, max_rx, first_us, gap_us, received);
}

/* Drive the line to from for 200 us, release it with pull, and time its first read of !from. */
static int32_t settle(uint16_t pin, bool from, uint32_t pull, uint32_t limit_us)
{
    const uint32_t per_us = OMNI_STM32_CPU_HZ / 1000000U;
    pin_output(pin, from);
    wait_until(cycles() + 200U * per_us);
    pin_input(pin, pull);
    const uint32_t t0 = cycles();
    for (;;) {
        const uint32_t t = cycles();
        if ((pin_read(pin) != 0U) != from) return (int32_t)((uint64_t)(t - t0) * 1000U / per_us);
        if (t - t0 >= limit_us * per_us) return -1;
    }
}

int omni_hal_onewire_settling(const omni_port_hw_t* hw, uint32_t limit_us, omni_line_settling_t* out)
{
    const uint16_t pin = onewire_pin(hw);
    if (pin == OMNI_NO_PIN || !out) return OMNI_E_ARGUMENT;
    cycles_on();
    const uint32_t primask = irq_off();
    out->rise_pull_up = settle(pin, false, PULL_UP, limit_us);
    out->fall_pull_down = settle(pin, true, PULL_DOWN, limit_us);
    out->rise_undriven = settle(pin, false, PULL_NONE, limit_us);
    out->fall_undriven = settle(pin, true, PULL_NONE, limit_us);
    pin_input(pin, PULL_UP);
    irq_restore(primask);
    return OMNI_OK;
}
#endif /* OMNI_ESC_BOOT */

#if OMNI_AP_BOOT
/* A wait of any length (a chip erase takes tens of seconds, longer than the 32-bit cycle counter
 * spans on a fast core): the cycles left, counted down as they pass. */
typedef struct {
    uint32_t last;
    uint64_t left;
    uint64_t spent;                           /* by every wait since last was first set */
} wait_t;

static bool wait_over(wait_t* w)
{
    const uint32_t now = cycles();
    const uint32_t d = now - w->last;
    w->last = now;
    w->spent += d;
    w->left = w->left > d ? w->left - d : 0U;
    return w->left == 0U;
}

/* From now: what came before counts as spent, not against this wait. */
static void wait_start(wait_t* w, uint32_t us)
{
    (void)wait_over(w);
    w->left = (uint64_t)us * (OMNI_STM32_CPU_HZ / 1000000U);
}

static bool link_usable(const omni_port_hw_t* hw, unit_t* u)
{
    return hw->usart != 0U && hw->usart < MAX_USART && hw->tx_pin != OMNI_NO_PIN && hw->rx_pin != OMNI_NO_PIN &&
           usart_unit(hw->usart, u);
}

int omni_hal_link_attach(const omni_port_hw_t* hw)
{
    unit_t u;
    if (!link_usable(hw, &u)) return OMNI_E_UNSUPPORTED;
    if (uarts[hw->usart].port != 0) return OMNI_E_CONFLICT;       /* its port is running */
    cycles_on();
    *u.enr |= u.bit;
    (void)*u.enr;
    R(u.base, CR1) = 0;
    R(u.base, CR3) = 0;
    R(u.base, CR1) = UE | USART_CR1_TE;       /* idle high before the pin is the USART's */
    pin_af(hw->tx_pin, false, PULL_UP);
    pin_af(hw->rx_pin, false, PULL_UP);
    return OMNI_OK;
}

void omni_hal_link_release(const omni_port_hw_t* hw)
{
    unit_t u;
    if (link_usable(hw, &u) && uarts[hw->usart].port == 0) {
        R(u.base, CR1) = 0;
        R(u.base, CR3) = 0;
    }
    pin_release(hw->tx_pin);
    pin_release(hw->rx_pin);
}

/* A received byte into rx when there is one and room: OMNI_E_RANGE on a framing error or overrun. */
static int link_take(uint32_t b, uint8_t* rx, uint16_t max_rx, uint16_t* got)
{
    const uint32_t sr = R(b, ISR);
    if (sr & (USART_ISR_FE | USART_ISR_ORE)) return OMNI_E_RANGE;
    if (sr & USART_ISR_RXNE) {
        const uint8_t byte = (uint8_t)R(b, RDR);
        if (*got < max_rx) rx[(*got)++] = byte;
    }
    return OMNI_OK;
}

/* What has arrived so far: by DMA (route not 0), the count the stream has written; else polled. */
static int link_rx(uint32_t b, uint8_t route, uint8_t* rx, uint16_t max_rx, uint16_t* got)
{
#if OMNI_FAMILY == OMNI_FAMILY_H7
    if (route != 0U) {
        if (R(b, ISR) & (USART_ISR_FE | USART_ISR_ORE)) return OMNI_E_RANGE;
        *got = (uint16_t)(max_rx - R(dma_base(route), DMA_SNDTR(dma_stream(route))));
        return OMNI_OK;
    }
#else
    (void)route;
#endif
    return link_take(b, rx, max_rx, got);
}

int omni_hal_link_exchange(const omni_port_hw_t* hw, uint32_t baud, const uint8_t* tx, uint16_t ntx, uint8_t* rx,
                           uint16_t max_rx, uint32_t first_us, uint32_t gap_us, uint16_t* received,
                           uint32_t* took_us)
{
    *took_us = 0;
    *received = 0;
    unit_t u;
    if (baud == 0U || (ntx != 0U && !tx) || (max_rx != 0U && !rx)) return OMNI_E_ARGUMENT;
    if (!link_usable(hw, &u)) return OMNI_E_UNSUPPORTED;
    if (uarts[hw->usart].port != 0) return OMNI_E_CONFLICT;
    const uint32_t div = (OMNI_STM32_USART_HZ(u.bus) + baud / 2U) / baud;
    if (div < 16U || div > 0xFFFFU) return OMNI_E_UNSUPPORTED;
    const uint32_t b = u.base;
#if OMNI_FAMILY == OMNI_FAMILY_H7
    const uint8_t route = (hw->dma != 0U && hw->dma < MAX_ROUTE && max_rx != 0U && max_rx <= ONEWIRE_BUF &&
                           DMAMUX_USART_RX(hw->usart) != 0U)
                              ? hw->dma
                              : 0U;
    if (route != 0U && (R(dma_base(route), DMA_SCR(dma_stream(route))) & DMA_SCR_EN)) return OMNI_E_BUSY;
    if (route != 0U) {
        RCC_AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMA2EN;
        (void)RCC_AHB1ENR;
    }
#else
    const uint8_t route = 0U;
#endif
    cycles_on();
    *u.enr |= u.bit;
    (void)*u.enr;
    if (R(b, BRR) != div || !(R(b, CR1) & USART_CR1_RE)) {
        R(b, CR1) = 0;
        R(b, BRR) = div;
        R(b, CR2) = 0;
        R(b, CR3) = 0;
        R(b, CR1) = UE | USART_CR1_TE | USART_CR1_RE;
        pin_af(hw->tx_pin, false, PULL_UP);
        pin_af(hw->rx_pin, false, PULL_UP);
    }
    usart_clear_errors(b);                    /* what came before is not part of the answer */
    (void)R(b, RDR);

    uint16_t got = 0;
    int result = OMNI_OK;
#if OMNI_FAMILY == OMNI_FAMILY_H7
    if (route != 0U) {
        onewire_dma_start(route, DMAMUX_USART_RX(hw->usart), b + RDR, max_rx, false);
        R(b, CR3) = USART_CR3_DMAR | USART_CR3_DDRE;
    }
#endif

    /* Sending: two byte times a byte and a millisecond allowed, what arrives meanwhile kept. */
    wait_t w = {.last = cycles()};
    wait_start(&w, (uint32_t)((20000000ULL * ntx) / baud) + 1000U);
#if STM32_USART_V1
    R(b, ISR) = ~USART_ISR_TC;
#else
    R(b, USART_ICR) = USART_ICR_TCCF;
#endif
    for (uint16_t i = 0; i < ntx && result == OMNI_OK; i++) {
        while (!(R(b, ISR) & USART_ISR_TXE) && result == OMNI_OK) {
            result = link_rx(b, route, rx, max_rx, &got);
            if (result == OMNI_OK && wait_over(&w)) result = OMNI_E_HAL;
            OMNI_STM32_ONEWIRE_WAIT();
        }
        if (result == OMNI_OK) R(b, TDR) = tx[i];
    }
    while (ntx != 0U && result == OMNI_OK && !(R(b, ISR) & USART_ISR_TC)) {
        result = link_rx(b, route, rx, max_rx, &got);
        if (result == OMNI_OK && wait_over(&w)) result = OMNI_E_HAL;
        OMNI_STM32_ONEWIRE_WAIT();
    }

    /* Listening: first_us for the first byte, gap_us after each. */
    uint16_t seen = got;
    wait_start(&w, got != 0U ? gap_us : first_us);
    while (result == OMNI_OK && got < max_rx) {
        result = link_rx(b, route, rx, max_rx, &got);
        if (got != seen) {
            seen = got;
            wait_start(&w, gap_us);
        } else if (wait_over(&w)) {
            break;
        }
        OMNI_STM32_ONEWIRE_WAIT();
    }
#if OMNI_FAMILY == OMNI_FAMILY_H7
    if (route != 0U) {
        dma_stop(route);
        R(b, CR3) = 0;
        onewire_cache(true);
        for (uint16_t i = 0; i < got; i++) rx[i] = onewire_buf[i];
    }
#endif
    usart_clear_errors(b);
    *received = got;
    (void)wait_over(&w);
    *took_us = (uint32_t)(w.spent / (OMNI_STM32_CPU_HZ / 1000000U));
    return result;
}
#endif /* OMNI_AP_BOOT */

#endif

#endif /* OMNI_ESC_BOOT || OMNI_AP_BOOT */
