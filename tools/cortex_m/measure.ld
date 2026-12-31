/* SPDX-FileCopyrightText: 2026 James Baldwin */
/* SPDX-License-Identifier: Apache-2.0 */

/* Common subset of target memory. STM32 flash is mapped at 0x08000000. */
ENTRY(reset)
MEMORY {
  FLASH (rx) : ORIGIN = DEFINED(stm32_flash) ? 0x08000000 : 0, LENGTH = 256K
  RAM (rw) : ORIGIN = 0x20000000, LENGTH = 64K
}
SECTIONS {
  .vectors : { LONG(ORIGIN(RAM) + LENGTH(RAM)) LONG(reset | 1) } > FLASH
  .text : { *(.text*) *(.rodata*) } > FLASH
  .ARM.exidx : { *(.ARM.exidx*) } > FLASH
  .data : { data_start = .; *(.data*) data_end = .; } > RAM AT> FLASH
  .bss (NOLOAD) : { bss_start = .; *(.bss*) *(COMMON) bss_end = .; } > RAM
  .stack (NOLOAD) : { . = ALIGN(8); stack_bottom = .; . += 32K; stack_top = .; } > RAM
  data_load = LOADADDR(.data);
  ASSERT(stack_top <= ORIGIN(RAM)+LENGTH(RAM)-4096, "Insufficient main stack")
}
