/* 指令级验证用。无启动代码、中断向量和硬件初始化，绝不可写入实车。 */
ENTRY(qj_step)
MEMORY {
    TEST_ROM (rx) : ORIGIN = 0x08000000, LENGTH = 1024K
    TEST_RAM (rw) : ORIGIN = 0x20000000, LENGTH = 256K
}
SECTIONS {
    .text : { *(.text*) *(.rodata*) } > TEST_ROM
    .ARM.extab : { *(.ARM.extab*) } > TEST_ROM
    .ARM.exidx : { *(.ARM.exidx*) } > TEST_ROM
    .data : { *(.data*) } > TEST_RAM
    .bss (NOLOAD) : { *(.bss*) *(COMMON) } > TEST_RAM
    _end = .;
}

