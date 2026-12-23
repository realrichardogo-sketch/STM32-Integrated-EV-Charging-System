/* STM32F103ZET6: DS5792, 512 KiB Flash / 64 KiB SRAM.
 * Standalone layout for the official STM32F103xE GCC startup; not the
 * STM3210E-EVAL ZG template (whose 1 MiB / 96 KiB would be incorrect here).
 */
ENTRY(Reset_Handler)
MEMORY {
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 512K
    RAM (xrw) : ORIGIN = 0x20000000, LENGTH = 64K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
_Min_Stack_Size = 0x800;
SECTIONS {
    .isr_vector : { KEEP(*(.isr_vector)) . = ALIGN(4); } > FLASH
    .text : { *(.text*) *(.rodata*) KEEP(*(.init)) KEEP(*(.fini)) . = ALIGN(4); } > FLASH
    .ARM.extab : { *(.ARM.extab*) } > FLASH
    .ARM.exidx : { __exidx_start = .; *(.ARM.exidx*) __exidx_end = .; } > FLASH
    .preinit_array : {
        __preinit_array_start = .; KEEP(*(.preinit_array*)) __preinit_array_end = .;
    } > FLASH
    .init_array : {
        __init_array_start = .; KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array*)) __init_array_end = .;
    } > FLASH
    .fini_array : { KEEP(*(SORT(.fini_array.*))) KEEP(*(.fini_array*)) } > FLASH
    _sidata = LOADADDR(.data);
    .data : { . = ALIGN(4); _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT> FLASH
    .bss (NOLOAD) : { . = ALIGN(4); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
    .stack_reservation (NOLOAD) : { . = ALIGN(8); . += _Min_Stack_Size; } > RAM
    .ARM.attributes 0 : { *(.ARM.attributes) }
}
ASSERT(ADDR(.isr_vector) == ORIGIN(FLASH), "Vector table must start at Flash base")
ASSERT(_ebss + _Min_Stack_Size <= _estack, "Static RAM overlaps minimum stack")
