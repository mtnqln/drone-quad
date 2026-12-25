#![allow(dead_code)]
use firmware::{board::SETTINGS_SECTORS, console::Console, sectors::*, setup::Setup};
use settings::Flash;
use std::{cell::RefCell, rc::Rc};

pub const SECTOR: usize = 0x2_0000;
/// Small part of each sector that the fake keeps, larger than one record.
pub const KEPT: usize = 64;
pub type Memory = Rc<RefCell<[[u8; KEPT]; 2]>>;

/// The flash controller of RM0090, as strict as the documentation. The memory survives a power cut.
pub struct Fake {
    pub memory: Memory,
    /// Accesses before the power fails. Then reads give 0 and writes do nothing.
    pub power: usize,
    pub spent: usize,
    /// Slot whose cells do not change any more.
    pub worn: Option<usize>,
    pub protected: bool,
    pub stuck: bool,
    pub dead_watchdog: bool,
    pub prepared: u32,
    erases: u32,
    pub keys: usize,
    pub cr: u32,
    pub sr: u32,
    acr: u32,
    cache: Vec<(u32, u32)>,
    busy: u32,
    erasing: Option<usize>,
}

impl Fake {
    pub fn new(memory: &Memory) -> Self {
        Self {
            memory: memory.clone(),
            power: usize::MAX,
            spent: 0,
            worn: None,
            protected: false,
            stuck: false,
            dead_watchdog: false,
            prepared: 0,
            erases: 0,
            keys: 0,
            cr: LOCK,
            // An old error, from a debugger for example.
            sr: 0x80,
            acr: 0x705,
            cache: Vec::new(),
            busy: 0,
            erasing: None,
        }
    }
    fn alive(&mut self) -> bool {
        self.spent += 1;
        self.spent <= self.power
    }
    fn place(address: u32) -> (usize, usize) {
        let slot = SETTINGS_SECTORS
            .iter()
            .position(|(_, start)| (*start..start + SECTOR as u32).contains(&address))
            .expect("access outside the settings");
        let i = (address - SETTINGS_SECTORS[slot].1) as usize;
        assert!(address.is_multiple_of(4) && i + 4 <= KEPT);
        (slot, i)
    }
}

/// Whatever happened, except a watchdog reset, the flash must be locked at the end.
impl Drop for Fake {
    fn drop(&mut self) {
        if !self.stuck && self.spent <= self.power && !std::thread::panicking() {
            assert_ne!(self.cr & LOCK, 0, "left open");
        }
    }
}

impl Chip for Fake {
    fn register(&mut self, offset: usize) -> u32 {
        if !self.alive() {
            return 0;
        }
        match offset {
            ACR => self.acr,
            CR => self.cr,
            SR => {
                if self.busy == 0 {
                    return self.sr;
                }
                assert!(!self.stuck || self.busy > 1, "watchdog reset");
                self.busy -= 1;
                if let Some(slot) = self.erasing {
                    // Cells go to 1 little by little.
                    let mut memory = self.memory.borrow_mut();
                    let done = KEPT - self.busy as usize * KEPT / 8;
                    if self.worn != Some(slot) {
                        memory[slot][..done].fill(0xff);
                    }
                }
                self.sr | BUSY
            }
            _ => panic!("register {offset}"),
        }
    }
    fn set_register(&mut self, offset: usize, value: u32) {
        if !self.alive() {
            return;
        }
        assert_eq!(self.busy, 0, "write while busy");
        match offset {
            ACR => {
                assert_eq!(value & 0x70f & !DCEN, 0x305, "wait states and code cache");
                if value & DCRST != 0 {
                    assert_eq!((value | self.acr) & DCEN, 0);
                    self.cache.clear();
                }
                self.acr = value;
            }
            KEYR => {
                assert_ne!(self.cr & LOCK, 0, "a key when open is an error");
                assert_eq!(value, KEYS[self.keys % 2]);
                self.keys += 1;
                if self.keys.is_multiple_of(2) {
                    self.cr &= !LOCK;
                }
            }
            SR => self.sr &= !value,
            CR => {
                assert_eq!(self.cr & LOCK, 0, "locked");
                self.cr = value & !START;
                if value & START != 0 {
                    assert_eq!(value & 0x387, SER | WORDS);
                    let number = value >> 3 & 15;
                    let slot = SETTINGS_SECTORS.iter().position(|(n, _)| *n == number);
                    let slot = slot.expect("erase of a program sector");
                    self.erases += 1;
                    assert_eq!(self.prepared, self.erases, "motors and watchdog first");
                    if self.protected {
                        self.sr |= 0x10;
                    } else {
                        self.erasing = Some(slot);
                        self.busy = 8;
                    }
                }
            }
            _ => panic!("register {offset}"),
        }
    }
    fn word(&mut self, address: u32) -> u32 {
        if !self.alive() {
            return 0;
        }
        let (slot, i) = Self::place(address);
        if self.acr & DCEN != 0 {
            if let Some((_, old)) = self.cache.iter().find(|(a, _)| *a == address) {
                return *old;
            }
        }
        let bytes = self.memory.borrow()[slot][i..i + 4].try_into().unwrap();
        let word = u32::from_le_bytes(bytes);
        self.cache.push((address, word));
        word
    }
    fn set_word(&mut self, address: u32, value: u32) {
        if !self.alive() {
            return;
        }
        let (slot, i) = Self::place(address);
        assert_eq!(self.busy, 0);
        if self.cr != PG | WORDS {
            self.sr |= 0x80;
            return;
        }
        // A cut in the middle of a word leaves some bits.
        let value = if self.spent == self.power {
            value | 0xffff_0f0f
        } else {
            value
        };
        self.erasing = None;
        self.busy = 2;
        if self.worn != Some(slot) {
            for (cell, b) in self.memory.borrow_mut()[slot][i..i + 4]
                .iter_mut()
                .zip(value.to_le_bytes())
            {
                *cell &= b;
            }
        }
    }
    fn prepare(&mut self) -> Option<()> {
        self.prepared += 1;
        (!self.dead_watchdog).then_some(())
    }
}

pub fn blank() -> Memory {
    Rc::new(RefCell::new([[0xff; KEPT]; 2]))
}

/// One power up: runs the lines and gives the answers.
pub fn session(memory: &Memory, lines: &[&str]) -> Vec<String> {
    let mut flash = Sectors::new(Fake::new(memory));
    let mut console = Console::load(&mut flash);
    lines
        .iter()
        .map(|l| console.line(l.as_bytes(), false, &mut flash).to_owned())
        .collect()
}

/// The setup after these changes were saved, then a new power up.
pub fn saved(changes: &[&str]) -> Setup {
    let memory = blank();
    let answers = session(&memory, &[changes, &["confirm", "save"]].concat());
    assert_eq!(answers.last().unwrap(), "Saved.\n", "{answers:?}");
    loaded(&memory)
}

pub fn loaded(memory: &Memory) -> Setup {
    let mut flash: Sectors<Fake> = Sectors::new(Fake::new(memory));
    Console::load(&mut flash).setup().unwrap()
}

/// Default settings, confirmed and saved by a user.
pub fn ready() -> Setup {
    let setup = saved(&[]);
    assert_eq!(setup.arming, Ok(()));
    setup
}

pub fn read(flash: &mut impl Flash, slot: usize) -> Option<[u8; settings::RECORD]> {
    let mut bytes = [0; settings::RECORD];
    flash.read(slot, &mut bytes).map(|()| bytes)
}
