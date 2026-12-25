MEMORY {
 /* Sectors 0 to 9. A larger image does not link. */
 FLASH : ORIGIN = 0x08000000, LENGTH = 768K
 /* Sectors 10 and 11, 128K each. Nothing is linked here, see SETTINGS_SECTORS in board.rs. */
 SETTINGS : ORIGIN = 0x080C0000, LENGTH = 256K
 RAM : ORIGIN = 0x20000000, LENGTH = 128K
 CCM : ORIGIN = 0x10000000, LENGTH = 64K
}
_stack_start = ORIGIN(CCM) + LENGTH(CCM);
_stack_end = ORIGIN(CCM);
