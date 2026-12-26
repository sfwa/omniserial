#!/usr/bin/env python3
"""Check ports/stm32's register definitions against ST's CMSIS device headers.

    tests/regcheck/run.py --cmsis DIR [--cc arm-none-eabi-gcc] [--hal-dma FILE]

For each family, our macros are expanded to plain numbers by the preprocessor (REG32 turned into
"the address"), then compiled next to the vendor header as _Static_asserts.  DIR holds the device
headers (stm32f072xb.h, stm32f303xc.h, stm32f405xx.h, stm32h743xx.h and their system_*.h, anywhere
below it) and ARM's CMSIS core headers (core_cm0.h, core_cm4.h, core_cm7.h and what they include).
They are the repositories STMicroelectronics/cmsis_device_f0, _f3, _f4, _h7 and
ARM-software/CMSIS_5 (CMSIS/Core/Include); ChibiOS's os/common/ext has them too.

The H7 DMAMUX request numbers are not in the device headers: with --hal-dma, ST's
stm32h7xx_hal_dma.h (STMicroelectronics/stm32h7xx-hal-driver, Inc/) is read for them.
"""

import argparse
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

FAMILIES = {
    'f0': ('OMNI_FAMILY_F0', 'STM32F072xB', 'stm32f072xb.h', 'cortex-m0'),
    'f3': ('OMNI_FAMILY_F3', 'STM32F303xC', 'stm32f303xc.h', 'cortex-m4'),
    'f4': ('OMNI_FAMILY_F4', 'STM32F405xx', 'stm32f405xx.h', 'cortex-m4'),
    'h7': ('OMNI_FAMILY_H7', 'STM32H743xx', 'stm32h743xx.h', 'cortex-m7'),
}

GPIO = [('GPIO_' + f, 'offsetof(GPIO_TypeDef, %s)' % f) for f in ('MODER', 'OTYPER', 'OSPEEDR', 'PUPDR', 'IDR', 'BSRR')] + \
    [('GPIO_AFRL', 'offsetof(GPIO_TypeDef, AFR)'), ('GPIO_BASE(0)', 'GPIOA_BASE'), ('GPIO_BASE(1)', 'GPIOB_BASE'),
     ('GPIO_BASE(4)', 'GPIOE_BASE')]

TIM = [('TIM_' + f, 'offsetof(TIM_TypeDef, %s)' % f)
       for f in ('CR1', 'DIER', 'SR', 'EGR', 'CCMR1', 'CCMR2', 'CCER', 'CNT', 'PSC', 'ARR', 'CCR1', 'BDTR')] + \
    [(n, n) for n in ('TIM_CR1_CEN', 'TIM_CR1_ARPE', 'TIM_DIER_UIE', 'TIM_DIER_CC1IE', 'TIM_DIER_CC1DE', 'TIM_SR_UIF',
                      'TIM_SR_CC1IF', 'TIM_SR_CC1OF', 'TIM_EGR_UG', 'TIM_CCMR1_CC1S_0', 'TIM_CCMR1_OC1PE',
                      'TIM_CCER_CC1E', 'TIM_CCER_CC1P', 'TIM_CCER_CC1NP', 'TIM_BDTR_MOE')] + \
    [('TIM_CCMR1_OC1M_TOGGLE', '(TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_0)'),
     ('TIM_CCMR1_OC1M_FORCE_INACTIVE', 'TIM_CCMR1_OC1M_2'),
     ('TIM_CCMR1_OC1M_FORCE_ACTIVE', '(TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_0)'),
     ('TIM_CCMR1_OC1M_PWM1', '(TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1)'),
     ('TIM_CCMR1_IC1F_POS', 'TIM_CCMR1_IC1F_Pos'),
     ('(TIM_DIER_CC1IE << 3)', 'TIM_DIER_CC4IE'), ('(TIM_DIER_CC1DE << 3)', 'TIM_DIER_CC4DE'),
     ('(TIM_SR_CC1OF << 3)', 'TIM_SR_CC4OF'), ('(TIM_CCER_CC1NP << 12)', 'TIM_CCER_CC4NP')]


def usart_v2(h7):
    rxneie = 'USART_CR1_RXNEIE_RXFNEIE' if h7 else 'USART_CR1_RXNEIE'
    txeie = 'USART_CR1_TXEIE_TXFNFIE' if h7 else 'USART_CR1_TXEIE'
    rxne = 'USART_ISR_RXNE_RXFNE' if h7 else 'USART_ISR_RXNE'
    txe = 'USART_ISR_TXE_TXFNF' if h7 else 'USART_ISR_TXE'
    return [('USART_' + f, 'offsetof(USART_TypeDef, %s)' % f) for f in ('CR1', 'CR2', 'CR3', 'BRR', 'ISR', 'ICR', 'RDR', 'TDR')] + \
        [(n, n) for n in ('USART_CR1_UE', 'USART_CR1_M0', 'USART_CR1_RE', 'USART_CR1_TE', 'USART_CR1_IDLEIE', 'USART_CR1_TCIE',
                          'USART_CR1_PS', 'USART_CR1_PCE', 'USART_CR2_STOP_1', 'USART_CR2_RXINV', 'USART_CR2_TXINV',
                          'USART_CR3_HDSEL', 'USART_CR3_DMAR', 'USART_CR3_DMAT', 'USART_CR3_DDRE', 'USART_ISR_PE', 'USART_ISR_FE', 'USART_ISR_NE', 'USART_ISR_ORE', 'USART_ISR_IDLE',
                          'USART_ISR_TC', 'USART_ICR_PECF', 'USART_ICR_FECF', 'USART_ICR_ORECF',
                          'USART_ICR_IDLECF', 'USART_ICR_TCCF')] + \
        [('USART_ICR_NECF', 'USART_ICR_NECF' if h7 else 'USART_ICR_NCF'), ('USART_CR1_RXNEIE', rxneie), ('USART_CR1_TXEIE', txeie), ('USART_ISR_RXNE', rxne), ('USART_ISR_TXE', txe)]


USART_V1 = [('USART1_' + f, 'offsetof(USART_TypeDef, %s)' % f) for f in ('SR', 'DR', 'BRR', 'CR1', 'CR2', 'CR3')] + \
    [('USART1_CR1_UE', 'USART_CR1_UE'), ('USART1_CR1_M', 'USART_CR1_M')] + \
    [(n, n) for n in ('USART_CR1_RE', 'USART_CR1_TE', 'USART_CR1_IDLEIE', 'USART_CR1_RXNEIE', 'USART_CR1_TCIE',
                      'USART_CR1_TXEIE', 'USART_CR1_PS', 'USART_CR1_PCE', 'USART_CR2_STOP_1', 'USART_CR3_HDSEL',
                      'USART_CR3_DMAR', 'USART_CR3_DMAT')] + \
    [('USART_ISR_' + f, 'USART_SR_' + g) for f, g in (('PE', 'PE'), ('FE', 'FE'), ('NE', 'NE'), ('ORE', 'ORE'),
                                                      ('IDLE', 'IDLE'), ('RXNE', 'RXNE'), ('TC', 'TC'), ('TXE', 'TXE'))]

H7_DMA = [('STM32_DMA1', 'DMA1_BASE'), ('STM32_DMA2', 'DMA2_BASE'), ('STM32_DMAMUX1', 'DMAMUX1_BASE'),
          ('DMA_LISR', 'offsetof(DMA_TypeDef, LISR)'), ('DMA_HISR', 'offsetof(DMA_TypeDef, HISR)'),
          ('DMA_LIFCR', 'offsetof(DMA_TypeDef, LIFCR)'), ('DMA_HIFCR', 'offsetof(DMA_TypeDef, HIFCR)'),
          ('DMA_SCR(0)', '(DMA1_Stream0_BASE - DMA1_BASE + offsetof(DMA_Stream_TypeDef, CR))'),
          ('DMA_SCR(7)', '(DMA1_Stream7_BASE - DMA1_BASE + offsetof(DMA_Stream_TypeDef, CR))'),
          ('DMA_SNDTR(3)', '(DMA1_Stream3_BASE - DMA1_BASE + offsetof(DMA_Stream_TypeDef, NDTR))'),
          ('DMA_SPAR(5)', '(DMA1_Stream5_BASE - DMA1_BASE + offsetof(DMA_Stream_TypeDef, PAR))'),
          ('DMA_SM0AR(6)', '(DMA1_Stream6_BASE - DMA1_BASE + offsetof(DMA_Stream_TypeDef, M0AR))'),
          ('DMA_SCR(2) + STM32_DMA2', 'DMA2_Stream2_BASE'),
          ('DMA_SCR_EN', 'DMA_SxCR_EN'), ('DMA_SCR_TEIE', 'DMA_SxCR_TEIE'), ('DMA_SCR_TCIE', 'DMA_SxCR_TCIE'),
          ('DMA_SCR_DIR_M2P', 'DMA_SxCR_DIR_0'), ('DMA_SCR_MINC', 'DMA_SxCR_MINC'), ('DMA_SCR_PSIZE_32', 'DMA_SxCR_PSIZE_1'),
          ('DMA_SCR_MSIZE_32', 'DMA_SxCR_MSIZE_1'), ('DMA_SCR_PL_HIGH', 'DMA_SxCR_PL_1'),
          ('DMA_SCR_PL_VERY_HIGH', 'DMA_SxCR_PL'), ('DMA_SCR_TRBUFF', 'DMA_SxCR_TRBUFF'),
          ('DMAMUX_CCR(0) + STM32_DMAMUX1', 'DMAMUX1_Channel0_BASE'),
          ('DMAMUX_CCR(9) + STM32_DMAMUX1', 'DMAMUX1_Channel9_BASE'),
          ('RCC_AHB1ENR_DMA1EN', 'RCC_AHB1ENR_DMA1EN'), ('RCC_AHB1ENR_DMA2EN', 'RCC_AHB1ENR_DMA2EN'),
          ('&RCC_AHB1ENR', '(RCC_BASE + offsetof(RCC_TypeDef, AHB1ENR))'),
          ('&SCB_CCR', '(SCB_BASE + offsetof(SCB_Type, CCR))'), ('SCB_CCR_DC', 'SCB_CCR_DC_Msk'),
          ('&SCB_DCCMVAC', '(SCB_BASE + offsetof(SCB_Type, DCCMVAC))'),
          ('&SCB_DCIMVAC', '(SCB_BASE + offsetof(SCB_Type, DCIMVAC))')]
for s in range(8):
    H7_DMA += [('(DMA_TCIF << DMA_FLAGS_SHIFT(%d))' % s, 'DMA_%sISR_TCIF%d' % ('L' if s < 4 else 'H', s)),
               ('(DMA_ALL_FLAGS << DMA_FLAGS_SHIFT(%d))' % s,
                '(DMA_{0}ISR_FEIF{1} | DMA_{0}ISR_DMEIF{1} | DMA_{0}ISR_TEIF{1} | DMA_{0}ISR_HTIF{1} | DMA_{0}ISR_TCIF{1})'.format(
                    'L' if s < 4 else 'H', s))]
H7_DMA += [('(DMA_TEIF << DMA_FLAGS_SHIFT(5))', 'DMA_HISR_TEIF5')]

RCC = {
    'f0': [('&RCC_AHBENR', '(RCC_BASE + offsetof(RCC_TypeDef, AHBENR))'),
           ('&RCC_APB1ENR', '(RCC_BASE + offsetof(RCC_TypeDef, APB1ENR))'),
           ('&RCC_APB2ENR', '(RCC_BASE + offsetof(RCC_TypeDef, APB2ENR))'), ('17', 'RCC_AHBENR_GPIOAEN_Pos')],
    'f3': [('&RCC_AHBENR', '(RCC_BASE + offsetof(RCC_TypeDef, AHBENR))'),
           ('&RCC_APB1ENR', '(RCC_BASE + offsetof(RCC_TypeDef, APB1ENR))'),
           ('&RCC_APB2ENR', '(RCC_BASE + offsetof(RCC_TypeDef, APB2ENR))'), ('17', 'RCC_AHBENR_GPIOAEN_Pos')],
    'f4': [('&RCC_AHB1ENR', '(RCC_BASE + offsetof(RCC_TypeDef, AHB1ENR))'),
           ('&RCC_APB1ENR', '(RCC_BASE + offsetof(RCC_TypeDef, APB1ENR))'),
           ('&RCC_APB2ENR', '(RCC_BASE + offsetof(RCC_TypeDef, APB2ENR))'), ('0', 'RCC_AHB1ENR_GPIOAEN_Pos')],
    'h7': [('&RCC_AHB4ENR', '(RCC_BASE + offsetof(RCC_TypeDef, AHB4ENR))'),
           ('&RCC_APB1LENR', '(RCC_BASE + offsetof(RCC_TypeDef, APB1LENR))'),
           ('&RCC_APB2ENR', '(RCC_BASE + offsetof(RCC_TypeDef, APB2ENR))'), ('0', 'RCC_AHB4ENR_GPIOAEN_Pos')],
}


def find(root, name):
    for d, _, files in os.walk(root):
        if name in files:
            return d
    return None


def instance_lists(fam, cc, tmp):
    """Expand OMNI_STM32_USARTS / _TIMERS to their entries."""
    src = os.path.join(tmp, 'list_%s.c' % fam)
    with open(src, 'w') as f:
        f.write('#include <stdint.h>\n#define REG32(a) (a)\n#define OMNI_FAMILY %s\n#include "omni_stm32_regs.h"\n' % FAMILIES[fam][0])
        f.write('#define X(...) @U __VA_ARGS__ @\nOMNI_STM32_USARTS(X)\n#undef X\n')
        f.write('#define X(...) @T __VA_ARGS__ @\nOMNI_STM32_TIMERS(X)\n')
    out = subprocess.check_output([cc, '-E', '-P', '-I' + os.path.join(ROOT, 'src'), '-I' + os.path.join(ROOT, 'ports', 'stm32'),
                                   src], universal_newlines=True)
    entries = []
    for kind, body in re.findall(r'@([UT]) (.*?) @', out):
        parts = [p.strip() for p in body.split(',')]
        entries.append((kind, parts))
    return entries


def usart_name(fam, n):
    if fam == 'f0':
        return 'USART%d' % n
    return 'UART%d' % n if n in (4, 5, 7, 8) else 'USART%d' % n


def checks_for(fam, entries, header_text):
    h7 = fam == 'h7'
    c = list(GPIO) + list(TIM) + RCC[fam] + (USART_V1 if fam == 'f4' else usart_v2(h7)) + (H7_DMA if h7 else [])
    apb1 = 'APB1LENR' if h7 else 'APB1ENR'
    m = re.search(r'#define IS_TIM_32B_COUNTER_INSTANCE\(INSTANCE\)(.*?)(?:\n\s*\n|\n#)', header_text, re.S)
    wide = set(int(x) for x in re.findall(r'TIM(\d+)\b', m.group(1))) if m else set()
    extra = []
    for kind, (num, base, enr, bit, bus, *rest) in entries:
        n = int(num)
        name = usart_name(fam, n) if kind == 'U' else 'TIM%d' % n
        reg = 'APB2ENR' if int(bus) == 2 else apb1
        c.append((base, name + '_BASE'))
        c.append((bit, 'RCC_%s_%sEN_Pos' % (reg, name)))
        c.append(('&' + enr, '(RCC_BASE + offsetof(RCC_TypeDef, %s))' % reg))
        if kind == 'T' and int(rest[0]) != (n in wide):
            extra.append('TIM%d: 32-bit counter %s here, %s in the device header' % (n, rest[0], n in wide))
    return c, extra


def dmamux_checks(hal_dma):
    text = open(hal_dma, errors='replace').read()
    req = {(int(t), int(ch)): int(v) for t, ch, v in re.findall(r'#define DMA_REQUEST_TIM(\d+)_CH(\d)\s+(\d+)U', text)}
    pairs = []
    for t in (1, 2, 3, 4, 5, 8, 15, 16, 17):
        for ch in range(1, 5):
            pairs.append(('DMAMUX_TIM_CH(%d, %d)' % (t, ch), str(req.get((t, ch), 0))))
    usart = {(k, int(n), d): int(v) for k, n, d, v in re.findall(r'#define DMA_REQUEST_(USART|UART)(\d+)_(RX|TX)\s+(\d+)U', text)}
    for n in range(1, 9):
        kind = 'UART' if n in (4, 5, 7, 8) else 'USART'
        for d in ('RX', 'TX'):
            pairs.append(('DMAMUX_USART_%s(%d)' % (d, n), str(usart.get((kind, n, d), 0))))
    return pairs


def run(fam, cmsis, cc, hal_dma, tmp):
    fam_macro, part, header, cpu = FAMILIES[fam]
    hdir = find(cmsis, header)
    core = find(cmsis, 'core_cm7.h' if fam == 'h7' else 'core_cm4.h' if fam in ('f3', 'f4') else 'core_cm0.h')
    if not hdir or not core:
        print('%s: no %s or CMSIS core headers under %s' % (fam, header, cmsis))
        return False
    entries = instance_lists(fam, cc, tmp)
    checks, problems = checks_for(fam, entries, open(os.path.join(hdir, header), errors='replace').read())
    if fam == 'h7' and hal_dma:
        checks += dmamux_checks(hal_dma)
    # Our side: the expressions expanded to numbers.
    ours = os.path.join(tmp, 'ours_%s.c' % fam)
    with open(ours, 'w') as f:
        f.write('#include <stdint.h>\n#define REG32(a) (a)\n#define OMNI_FAMILY %s\n#include "omni_stm32_regs.h"\n' % fam_macro)
        for i, (o, _) in enumerate(checks):
            f.write('@%d@ (%s) @\n' % (i, o.replace('&', '')))
    out = subprocess.check_output([cc, '-E', '-P', '-I' + os.path.join(ROOT, 'src'), '-I' + os.path.join(ROOT, 'ports', 'stm32'),
                                   ours], universal_newlines=True)
    expanded = {int(i): e for i, e in re.findall(r'@(\d+)@ (.*?) @', out, re.S)}
    # Theirs, side by side.
    test = os.path.join(tmp, 'check_%s.c' % fam)
    with open(test, 'w') as f:
        f.write('#include <stddef.h>\n#include <stdint.h>\n#include "%s"\n' % header)
        for i, (o, t) in enumerate(checks):
            f.write('_Static_assert((uint32_t)(%s) == (uint32_t)(%s), "%s: %s != %s");\n' %
                    (expanded[i].replace('(uintptr_t)', ''), t, fam, o.replace('"', ''), t.replace('"', '')))
    r = subprocess.run([cc, '-mcpu=' + cpu, '-mthumb', '-std=c11', '-fsyntax-only', '-D' + part, '-I' + hdir, '-I' + core, test],
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
    errors = [l for l in r.stdout.splitlines() if 'static assertion failed' in l or 'error' in l]
    for p in problems + errors:
        print(p)
    ok = r.returncode == 0 and not problems
    print('%s: %d checks %s' % (fam, len(checks), 'pass' if ok else 'FAIL'))
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cc', default='arm-none-eabi-gcc')
    ap.add_argument('--cmsis', default=os.environ.get('CMSIS'), required=os.environ.get('CMSIS') is None)
    ap.add_argument('--hal-dma', default=None)
    ap.add_argument('families', nargs='*', default=sorted(FAMILIES))
    a = ap.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        ok = all([run(f, a.cmsis, a.cc, a.hal_dma, tmp) for f in a.families])
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
