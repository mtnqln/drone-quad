//! Internal flash registers and memory, for `firmware::sectors`.
use super::*;
const FLASH: Block = Block(chip::FLASH::ptr().cast());

pub struct Chip;
impl firmware::sectors::Chip for Chip {
    fn register(&mut self, offset: usize) -> u32 {
        FLASH.read(offset)
    }
    fn set_register(&mut self, offset: usize, value: u32) {
        FLASH.write(offset, value);
        cortex_m::asm::dsb();
    }
    fn word(&mut self, address: u32) -> u32 {
        Block(address as *const u8).read(0)
    }
    fn set_word(&mut self, address: u32, value: u32) {
        Block(address as *const u8).write(0, value);
        cortex_m::asm::dsb();
    }
    fn prepare(&mut self) -> Option<()> {
        // Stop frames were already sent. Let the last ESC answer end (140 us) before driving the pads.
        feed();
        cortex_m::asm::delay(CPU / 1_000_000 * 250);
        inactive();
        lengthen_watchdog()
    }
}
