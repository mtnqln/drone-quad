MEMORY {
  /* The board has an STM32F103CB (128 KiB flash, 20 KiB SRAM). Kept at 64 KiB, so it also fits a C8. */
  FLASH : ORIGIN = 0x08000000, LENGTH = 64K
  RAM   : ORIGIN = 0x20000000, LENGTH = 20K
}
