/* SPDX-License-Identifier: GPL-3.0-or-later
   STM32F405RG: 1 MB flash, 128 KB SRAM + 64 KB CCM.
   Taban tüketim ölçümü ve boyut bütçesi kapısı bu haritaya göre yapılır. */
MEMORY
{
  FLASH : ORIGIN = 0x08000000, LENGTH = 1024K
  RAM   : ORIGIN = 0x20000000, LENGTH = 128K
}
