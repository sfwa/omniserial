/* TBS Lucid H7 example: code in flash from APP_BASE, stack in DTCM, data in AXI SRAM (reachable
 * by DMA1/DMA2). */
MEMORY
{
    FLASH (rx) : ORIGIN = APP_BASE, LENGTH = 0x08200000 - APP_BASE
    DTCM (rw) : ORIGIN = 0x20000000, LENGTH = 128K
    AXI (rw) : ORIGIN = 0x24000000, LENGTH = 512K
}

_estack = ORIGIN(DTCM) + LENGTH(DTCM);

SECTIONS
{
    .text : {
        KEEP(*(.vectors))
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > FLASH
    _sidata = LOADADDR(.data);
    .data : {
        _sdata = .;
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > AXI AT > FLASH
    .bss (NOLOAD) : {
        _sbss = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > AXI
}
