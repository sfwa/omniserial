/*
 * Start-up for the example: vector table, .data and .bss, the supply, SysTick at 1 kHz.  The
 * clock stays on HSI at 64 MHz (all bus prescalers 1, as after reset).
 */
#include <stdint.h>

#include "board.h"

#define REG(addr) (*(volatile uint32_t*)(uintptr_t)(addr))
#define SCB_VTOR REG(0xE000ED08U)
#define SYST_CSR REG(0xE000E010U)
#define SYST_RVR REG(0xE000E014U)
#define SYST_CVR REG(0xE000E018U)
#define PWR_CR3 REG(0x5802480CU)
#define PWR_CSR1 REG(0x58024804U)
#define PWR_CSR1_ACTVOSRDY (1U << 13)

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
extern void* const vectors[];
int main(void);

volatile uint32_t ticks_ms;

void reset_handler(void);
void reset_handler(void)
{
    const uint32_t* src = &_sidata;
    for (uint32_t* p = &_sdata; p < &_edata;) *p++ = *src++;
    for (uint32_t* p = &_sbss; p < &_ebss;) *p++ = 0;
    SCB_VTOR = (uint32_t)(uintptr_t)vectors;
    /* The supply configuration: written once per power-on (a bootloader may have done it). */
    PWR_CR3 = BOARD_PWR_CR3;
    while (!(PWR_CSR1 & PWR_CSR1_ACTVOSRDY)) {
    }
    SYST_RVR = BOARD_SYSCLK_HZ / 1000U - 1U;
    SYST_CVR = 0;
    SYST_CSR = 7;                       /* processor clock, interrupt, on */
    main();
    for (;;) {
    }
}

static void systick(void)
{
    ticks_ms++;
}

static void unexpected(void)
{
    for (;;) {
    }
}

/* main.c */
void usart6_irq(void);
void uart8_irq(void);
void tim8_irq(void);
void tim2_irq(void);
void tim3_irq(void);
void tim4_irq(void);
void tim5_irq(void);
void dma1_stream0_irq(void);
void dma1_stream1_irq(void);
void dma1_stream2_irq(void);
void dma1_stream3_irq(void);
void dma1_stream4_irq(void);
void dma1_stream5_irq(void);

#define IRQ(n) (16 + (n))

__attribute__((section(".vectors"), used)) void* const vectors[16 + 150] = {
    [0] = &_estack,
    [1] = (void*)reset_handler,
    [2] = (void*)unexpected,            /* NMI */
    [3] = (void*)unexpected,            /* HardFault */
    [4] = (void*)unexpected,
    [5] = (void*)unexpected,
    [6] = (void*)unexpected,
    [15] = (void*)systick,
    [IRQ(11)] = (void*)dma1_stream0_irq,
    [IRQ(12)] = (void*)dma1_stream1_irq,
    [IRQ(13)] = (void*)dma1_stream2_irq,
    [IRQ(14)] = (void*)dma1_stream3_irq,
    [IRQ(15)] = (void*)dma1_stream4_irq,
    [IRQ(16)] = (void*)dma1_stream5_irq,
    [IRQ(28)] = (void*)tim2_irq,
    [IRQ(29)] = (void*)tim3_irq,
    [IRQ(30)] = (void*)tim4_irq,
    [IRQ(44)] = (void*)tim8_irq,        /* TIM8 update (and TIM13) */
    [IRQ(46)] = (void*)tim8_irq,        /* TIM8 capture/compare */
    [IRQ(50)] = (void*)tim5_irq,
    [IRQ(71)] = (void*)usart6_irq,
    [IRQ(83)] = (void*)uart8_irq,
};
