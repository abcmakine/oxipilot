/* SPDX-License-Identifier: GPL-3.0-or-later
   STM32F405RG: 1 MB flash, 128 KB SRAM + 64 KB CCM.
   The baseline consumption measurement and the size budget gate are done against this map. */
MEMORY
{
  FLASH : ORIGIN = 0x08000000, LENGTH = 768K  /* sectors 0-9; 10 = parameters, 11 = board image */
  RAM   : ORIGIN = 0x20000000, LENGTH = 128K
}
