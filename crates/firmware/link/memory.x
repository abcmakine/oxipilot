/* SPDX-License-Identifier: BSD-3-Clause
   STM32F405RG: 1 MB flash, 128 KB SRAM + 64 KB CCM.
   build.rs links a copy of this file with the FLASH line replaced: slot A of
   the MCU table's [boot_layout] (layout L1: sectors 4-8, the vector table after
   the 512-byte image header at 0x08010200), or, for a board with
   board.app_offset, this region moved up by the offset. */
MEMORY
{
  FLASH : ORIGIN = 0x08000000, LENGTH = 640K  /* sectors 0-8, before OB3; 9 and 10 = parameters (mcu/stm32f405.toml [param_store]) */
  RAM   : ORIGIN = 0x20000000, LENGTH = 128K
}
