/*
 * omniserial on a TBS Lucid H7: the RC input is detected among every receiver protocol (and its
 * channels shown by the blue LED: on while the link is up); motors 1 to 6 are sent bidirectional
 * DShot600 stop frames at 1 kHz, their eRPM replies decoded; UART8 receives ESC telemetry, asked of
 * one motor at a time.
 *
 * The motors are only ever sent 0 (stop).  A real application arms through its own logic: no
 * omniserial event starts a motor.  This example has not run on hardware; the DShot output it uses
 * has, in airside.
 */
#include "omni_hal_stm32.h"
#include "port.h"

#define REG(addr) (*(volatile uint32_t*)(uintptr_t)(addr))
#define NVIC_ISER(n) REG(0xE000E100U + 4U * (n))
#define MOTORS 6

extern volatile uint32_t ticks_ms;

static omni_full_port_t rcin, esc;
static omni_output_port_t motor[MOTORS];
static const omni_port_hw_t rcin_hw = BOARD_RCIN_HW(&rcin.port);
static const omni_port_hw_t esc_hw = BOARD_ESC_TELEM_HW(&esc.port);
static const omni_port_hw_t motor_hw[MOTORS] = {
    BOARD_MOTOR1_HW(&motor[0].port), BOARD_MOTOR2_HW(&motor[1].port), BOARD_MOTOR3_HW(&motor[2].port),
    BOARD_MOTOR4_HW(&motor[3].port), BOARD_MOTOR5_HW(&motor[4].port), BOARD_MOTOR6_HW(&motor[5].port),
};

/* What the application keeps from the events. */
static struct {
    uint8_t rc_link;
    uint32_t rc_frames;
    uint16_t erpm_period_us[MOTORS];
    omni_esc_telem_t esc[MOTORS];
    uint32_t hal_errors;
} app;

void usart6_irq(void) { omni_stm32_uart_irq(6); }
void uart8_irq(void) { omni_stm32_uart_irq(8); }
void tim2_irq(void) { omni_stm32_timer_irq(2); }
void tim3_irq(void) { omni_stm32_timer_irq(3); }
void tim4_irq(void) { omni_stm32_timer_irq(4); }
void tim5_irq(void) { omni_stm32_timer_irq(5); }
void tim8_irq(void) { omni_stm32_timer_irq(8); }
void dma1_stream0_irq(void) { omni_stm32_dma_irq(OMNI_STM32_DMA(1, 0)); }
void dma1_stream1_irq(void) { omni_stm32_dma_irq(OMNI_STM32_DMA(1, 1)); }
void dma1_stream2_irq(void) { omni_stm32_dma_irq(OMNI_STM32_DMA(1, 2)); }
void dma1_stream3_irq(void) { omni_stm32_dma_irq(OMNI_STM32_DMA(1, 3)); }
void dma1_stream4_irq(void) { omni_stm32_dma_irq(OMNI_STM32_DMA(1, 4)); }
void dma1_stream5_irq(void) { omni_stm32_dma_irq(OMNI_STM32_DMA(1, 5)); }

static void led(uint16_t pin, bool on)
{
    const uint32_t g = 0x58020000U + 0x400U * OMNI_PIN_PORT(pin);
    REG(0x58024400U + 0x0E0U) |= 1U << OMNI_PIN_PORT(pin);              /* RCC_AHB4ENR */
    const uint32_t n = OMNI_PIN_NUM(pin);
    REG(g + 0x18U) = 1U << (n + (on ? 16U : 0U));                       /* BSRR: low is on */
    REG(g + 0x00U) = (REG(g + 0x00U) & ~(3U << (2U * n))) | (1U << (2U * n));
}

static void fail(void)
{
    for (uint32_t k = 0;; k++) led(BOARD_LED_BE, (k >> 18) & 1U);
}

static void events(omni_port_t* p, int index)
{
    omni_event_t ev;
    while (omni_port_event(p, &ev)) {
        switch (ev.type) {
        case OMNI_EV_LINK:
            if (p == &rcin.port) {
                app.rc_link = ev.u.link;
                led(BOARD_LED_ACT, ev.u.link != 0U);
            }
            break;
        case OMNI_EV_CHANNELS:
            app.rc_frames++;
            break;
        case OMNI_EV_DSHOT_TELEM:
            if (index >= 0 && ev.u.dshot_telem.type == OMNI_DSHOT_ERPM) app.erpm_period_us[index] = ev.u.dshot_telem.value;
            break;
        case OMNI_EV_ESC_TELEM:
            if (ev.u.esc.source < MOTORS) app.esc[ev.u.esc.source] = ev.u.esc;
            break;
        case OMNI_EV_HAL_ERROR:
            app.hal_errors++;
            break;
        default:
            break;
        }
    }
}

int main(void)
{
    omni_port_t* all[2 + MOTORS] = {&rcin.port, &esc.port};
    uint32_t now = ticks_ms;

    omni_port_config_t cfg = omni_port_defaults(OMNI_ROLE_RC_INPUT);
    if (omni_port_init(&rcin, &rcin_hw, &cfg, now) != OMNI_OK) fail();
    cfg = omni_port_defaults(OMNI_ROLE_CONSUMER);
    cfg.protocol = OMNI_PROTO_ESC_TELEM;
    if (omni_port_init(&esc, &esc_hw, &cfg, now) != OMNI_OK) fail();
    for (unsigned i = 0; i < MOTORS; i++) {
        cfg = omni_port_defaults(OMNI_ROLE_ACTUATOR);
        cfg.protocol = OMNI_PROTO_DSHOT_BIDIR;
        cfg.rate = OMNI_DSHOT600;
        if (omni_output_port_init(&motor[i], &motor_hw[i], &cfg, now) != OMNI_OK) fail();
        all[2 + i] = &motor[i].port;
    }
    if (omni_ports_check(all, 2 + MOTORS, 0) != OMNI_OK) fail();

    /* USART6 71, UART8 83, TIM2-5 28-30 and 50, TIM8 44 and 46, DMA1 streams 0-5 11-16. */
    static const uint8_t irqs[] = {71, 83, 28, 29, 30, 50, 44, 46, 11, 12, 13, 14, 15, 16};
    for (unsigned i = 0; i < sizeof(irqs); i++) NVIC_ISER(irqs[i] / 32U) = 1U << (irqs[i] % 32U);

    uint32_t last = now;
    unsigned asked = 0;
    for (;;) {
        now = ticks_ms;
        omni_port_poll(&rcin.port, now);
        omni_port_poll(&esc.port, now);
        events(&rcin.port, -1);
        events(&esc.port, -1);
        if (now == last) continue;
        last = now;
        for (unsigned i = 0; i < MOTORS; i++) {
            omni_port_t* m = &motor[i].port;
            omni_port_poll(m, now);
            events(m, (int)i);
            /* Stop, with a UART telemetry request to one motor in turn every 10 ms. */
            const bool ask = now % 10U == 0U && i == asked;
            if (omni_port_dshot(m, 0, ask, now) == OMNI_OK && ask) omni_port_esc_requested(&esc.port, (uint8_t)i, now);
        }
        if (now % 10U == 0U) asked = (asked + 1U) % MOTORS;
    }
}
