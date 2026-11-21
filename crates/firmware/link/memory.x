/* SPDX-License-Identifier: GPL-3.0-or-later
   STM32F405RG: 1 MB flash, 128 KB SRAM + 64 KB CCM.
   The baseline consumption measurement and the size budget gate are done against this map. */
MEMORY
{
  FLASH : ORIGIN = 0x08000000, LENGTH = 640K  /* sectors 0-8; 9 and 10 = parameters (mcu/stm32f405.toml [param_store]), 11 = board image */
  RAM   : ORIGIN = 0x20000000, LENGTH = 128K
}
