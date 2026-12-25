//! The two settings slots in the internal flash of the STM32F405.
//! Registers and sequences: RM0090 chapter 3, from memory and from the `stm32f4` crate. Not verified on a board.
//!
//! The code also runs from this flash, so an erase stops the processor, for up to 2 s. Therefore:
//! 1. the caller is disarmed, `Chip::prepare` puts the motor pads low and gives the watchdog more time;
//! 2. nothing feeds the watchdog here: an erase that never ends finishes in a reset;
//! 3. after a try, good or bad, the caller must restart the board (`used`).
use crate::board::SETTINGS_SECTORS;
use settings::{Flash, RECORD};

/// One tag per drone, written right after the settings record so a board moved between
/// drones refuses to arm until settings are checked and saved again.
pub const GRAND_TAG: u32 = u32::from_le_bytes(*b"GRND");
pub const PETIT_TAG: u32 = u32::from_le_bytes(*b"PETT");
#[cfg(feature = "grand-drone")]
pub const DRONE_TAG: u32 = GRAND_TAG;
#[cfg(not(feature = "grand-drone"))]
pub const DRONE_TAG: u32 = PETIT_TAG;

const _: () = assert!(RECORD.is_multiple_of(4));

pub const ACR: usize = 0;
pub const KEYR: usize = 4;
pub const SR: usize = 12;
pub const CR: usize = 16;
pub const KEYS: [u32; 2] = [0x4567_0123, 0xcdef_89ab];
pub const BUSY: u32 = 1 << 16;
/// Sequence, size, alignment, protection and operation errors. Write 1 to clear.
pub const ERRORS: u32 = 0xf2;
/// Programming.
pub const PG: u32 = 1;
/// Sector erase, with the sector number from bit 3.
pub const SER: u32 = 2;
/// 32 bits at once. Needs a supply of 2.7 to 3.6 V.
pub const WORDS: u32 = 2 << 8;
pub const START: u32 = 1 << 16;
pub const LOCK: u32 = 1 << 31;
/// Data cache on, and data cache reset (only while it is off).
pub const DCEN: u32 = 1 << 10;
pub const DCRST: u32 = 1 << 12;

pub trait Chip {
    fn register(&mut self, offset: usize) -> u32;
    fn set_register(&mut self, offset: usize, value: u32);
    fn word(&mut self, address: u32) -> u32;
    /// Returns when the write has left the processor.
    fn set_word(&mut self, address: u32, value: u32);
    /// Motor pads low, then a slow watchdog. `None` forbids the erase.
    fn prepare(&mut self) -> Option<()>;
}

pub struct Sectors<C> {
    chip: C,
    used: bool,
    ready: Option<usize>,
}

impl<C: Chip> Sectors<C> {
    pub fn new(chip: C) -> Self {
        Self {
            chip,
            used: false,
            ready: None,
        }
    }

    /// An erase was tried: the board must restart.
    pub fn used(&self) -> bool {
        self.used
    }

    /// `None` after an error. No time limit here on purpose: the watchdog is the limit.
    fn wait(&mut self) -> Option<()> {
        while self.chip.register(SR) & BUSY != 0 {}
        let errors = self.chip.register(SR) & ERRORS;
        self.chip.set_register(SR, ERRORS | 1);
        (errors == 0).then_some(())
    }

    /// Always locks again.
    fn unlocked(&mut self, work: impl FnOnce(&mut Self) -> Option<()>) -> Option<()> {
        // Clears old errors.
        let _ = self.wait();
        if self.chip.register(CR) & LOCK != 0 {
            for key in KEYS {
                self.chip.set_register(KEYR, key);
            }
        }
        let open = self.chip.register(CR) & LOCK == 0;
        let result = if open { work(self) } else { None };
        self.chip.set_register(CR, LOCK);
        // The cache may still hold the old bytes, and the check after a save must see the real ones.
        let cache = self.chip.register(ACR);
        for value in [cache & !DCEN, cache & !DCEN | DCRST, cache & !DCEN, cache] {
            self.chip.set_register(ACR, value);
        }
        result
    }
}

impl<C: Chip> Flash for Sectors<C> {
    fn read(&mut self, slot: usize, out: &mut [u8]) -> Option<()> {
        let (_, start) = *SETTINGS_SECTORS.get(slot)?;
        if out.len() > RECORD {
            return None;
        }
        for (address, part) in (start..).step_by(4).zip(out.chunks_mut(4)) {
            part.copy_from_slice(&self.chip.word(address).to_le_bytes()[..part.len()]);
        }
        let tag = self.chip.word(start + RECORD as u32);
        let blank = out.iter().all(|&b| b == 0xff);
        if !(blank && tag == u32::MAX || !blank && tag == DRONE_TAG) {
            out.fill(0);
        }
        Some(())
    }

    fn erase(&mut self, slot: usize) -> Option<()> {
        let (number, _) = *SETTINGS_SECTORS.get(slot)?;
        self.used = true;
        self.ready = None;
        self.chip.prepare()?;
        self.unlocked(|s| {
            let command = SER | number << 3 | WORDS;
            s.chip.set_register(CR, command);
            s.chip.set_register(CR, command | START);
            s.wait()
        })?;
        self.ready = Some(slot);
        Some(())
    }

    fn program(&mut self, slot: usize, bytes: &[u8]) -> Option<()> {
        let (_, start) = *SETTINGS_SECTORS.get(slot)?;
        let (words, rest) = bytes.as_chunks::<4>();
        if self.ready != Some(slot) || !rest.is_empty() || bytes.len() > RECORD {
            return None;
        }
        self.ready = None;
        self.unlocked(|s| {
            s.chip.set_register(CR, PG | WORDS);
            for (address, word) in (start..).step_by(4).zip(words) {
                s.chip.set_word(address, u32::from_le_bytes(*word));
                s.wait()?;
            }
            s.chip.set_word(start + RECORD as u32, DRONE_TAG);
            s.wait()
        })
    }
}
