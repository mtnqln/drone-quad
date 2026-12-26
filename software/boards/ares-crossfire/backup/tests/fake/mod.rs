//! Fake boards. They fail the test at once if a dangerous command ever arrives.
#![allow(dead_code)]
use backup::{frame::Frame, Error, Link};
use std::{collections::VecDeque, path::PathBuf, time::Duration};

/// AN3155 Rev 22, table 2: everything except Get, Get Version, Get ID and Read Memory.
pub const DANGEROUS: [u8; 11] = [
    0x21, 0x31, 0x43, 0x44, 0x50, 0x51, 0x63, 0x73, 0x82, 0x92, 0xA1,
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    None,
    /// Byte number n from the PC never arrives, or arrives changed.
    LostIn(usize),
    FlipIn(usize, u8),
    /// The same for a byte from the board.
    LostOut(usize),
    FlipOut(usize, u8),
    /// A byte of noise before byte number n.
    Noise(usize, u8),
    /// Cable pulled out after n bytes from the board.
    Unplug(usize),
}

#[derive(Clone, Copy)]
enum State {
    Asleep,
    Command,
    Address,
    Length(u32),
}

pub struct RomBoard {
    pub flash: Vec<u8>,
    pub id: u16,
    pub kbytes: u16,
    /// Wrong size given at the first reading only.
    pub first_kbytes: Option<u16>,
    pub options: [u8; 16],
    pub protected: bool,
    pub normal_mode: bool,
    /// Sent after the first byte from the PC, in normal mode.
    pub talk: Vec<u8>,
    pub fault: Fault,
    pub received: Vec<u8>,
    pub sent: usize,
    state: State,
    pending: Vec<u8>,
    out: VecDeque<u8>,
    unplugged: bool,
}

pub fn random(seed: &mut u32) -> u32 {
    *seed ^= *seed << 13;
    *seed ^= *seed >> 17;
    *seed ^= *seed << 5;
    *seed
}

pub fn firmware(kbytes: u16) -> Vec<u8> {
    let mut seed = 42;
    let mut flash: Vec<u8> = (0..usize::from(kbytes) * 1024)
        .map(|_| random(&mut seed) as u8)
        .collect();
    flash[..8].copy_from_slice(&[0x00, 0x50, 0x00, 0x20, 0x01, 0x02, 0x00, 0x08]);
    flash
}

impl RomBoard {
    pub fn new(id: u16, kbytes: u16) -> Self {
        let mut options = [0xFF; 16];
        options[..4].copy_from_slice(&[0xA5, 0x5A, 0xFF, 0x00]);
        Self {
            flash: firmware(kbytes),
            id,
            kbytes,
            first_kbytes: None,
            options,
            protected: false,
            normal_mode: false,
            talk: Vec::new(),
            fault: Fault::None,
            received: Vec::new(),
            sent: 0,
            state: State::Asleep,
            pending: Vec::new(),
            out: VecDeque::new(),
            unplugged: false,
        }
    }

    fn reply(&mut self, bytes: &[u8]) {
        self.out.extend(bytes);
    }

    fn memory(&self, address: u32, n: usize) -> Option<Vec<u8>> {
        let size = self.kbytes.to_le_bytes();
        let (base, area): (u32, &[u8]) = match address {
            0x0800_0000..=0x0807_FFFF => (0x0800_0000, &self.flash),
            0x1FFF_F7E0..=0x1FFF_F7E1 => (0x1FFF_F7E0, &size),
            0x1FFF_F800..=0x1FFF_F80F => (0x1FFF_F800, &self.options),
            _ => return None,
        };
        let at = (address - base) as usize;
        area.get(at..at + n).map(<[u8]>::to_vec)
    }

    fn receive(&mut self, byte: u8) {
        if let Some(&last) = self.received.last() {
            assert!(
                !(last == !byte && DANGEROUS.contains(&last)),
                "dangerous command {last:02X} sent"
            );
        }
        self.received.push(byte);
        if self.normal_mode {
            self.out.extend(std::mem::take(&mut self.talk));
            return;
        }
        self.pending.push(byte);
        let p = self.pending.clone();
        match self.state {
            State::Asleep => {
                self.pending.clear();
                if byte == 0x7F {
                    self.state = State::Command;
                    self.reply(&[0x79]);
                }
            }
            State::Command if p.len() == 2 => {
                self.pending.clear();
                let [msb, lsb] = self.id.to_be_bytes();
                match (p[0], p[1]) {
                    (0x00, 0xFF) => self.reply(&[
                        0x79, 11, 0x22, 0x00, 0x01, 0x02, 0x11, 0x21, 0x31, 0x43, 0x63, 0x73, 0x82,
                        0x92, 0x79,
                    ]),
                    (0x01, 0xFE) => self.reply(&[0x79, 0x22, 0x00, 0x00, 0x79]),
                    (0x02, 0xFD) => self.reply(&[0x79, 1, msb, lsb, 0x79]),
                    (0x11, 0xEE) if !self.protected => {
                        self.state = State::Address;
                        self.reply(&[0x79]);
                    }
                    _ => self.reply(&[0x1F]),
                }
            }
            State::Address if p.len() == 5 => {
                self.pending.clear();
                let address = u32::from_be_bytes([p[0], p[1], p[2], p[3]]);
                if p.iter().fold(0, |x, b| x ^ b) == 0 && self.memory(address, 1).is_some() {
                    self.state = State::Length(address);
                    self.reply(&[0x79]);
                } else {
                    self.state = State::Command;
                    self.reply(&[0x1F]);
                }
            }
            State::Length(address) if p.len() == 2 => {
                self.pending.clear();
                self.state = State::Command;
                if let Some(size) = self.first_kbytes.take_if(|_| address == 0x1FFF_F7E0) {
                    self.reply(&[0x79]);
                    self.reply(&size.to_le_bytes());
                    return;
                }
                match self.memory(address, usize::from(p[0]) + 1) {
                    Some(data) if p[0] == !p[1] => {
                        self.reply(&[0x79]);
                        self.reply(&data);
                    }
                    _ => self.reply(&[0x1F]),
                }
            }
            _ => {}
        }
    }
}

impl Link for RomBoard {
    fn send(&mut self, frame: &Frame) -> Result<(), Error> {
        for &byte in frame.bytes() {
            if self.unplugged {
                return Err(Error::Unplugged);
            }
            match self.fault {
                Fault::LostIn(n) if n == self.received.len() => {
                    self.fault = Fault::None;
                }
                Fault::FlipIn(n, mask) if n == self.received.len() => {
                    self.fault = Fault::None;
                    self.receive(byte ^ mask);
                }
                _ => self.receive(byte),
            }
        }
        Ok(())
    }

    fn byte(&mut self, _wait: Duration) -> Result<u8, Error> {
        if self.unplugged || self.fault == Fault::Unplug(self.sent) {
            self.unplugged = true;
            return Err(Error::Unplugged);
        }
        match self.fault {
            Fault::Noise(n, byte) if n == self.sent => {
                self.fault = Fault::None;
                return Ok(byte);
            }
            Fault::LostOut(n) if n == self.sent && !self.out.is_empty() => {
                self.fault = Fault::None;
                self.out.pop_front();
            }
            _ => {}
        }
        let byte = self.out.pop_front().ok_or(Error::Silent)?;
        self.sent += 1;
        match self.fault {
            Fault::FlipOut(n, mask) if n + 1 == self.sent => Ok(byte ^ mask),
            _ => Ok(byte),
        }
    }
}

/// An empty folder that no other test uses.
pub fn folder(name: &str) -> PathBuf {
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("backup-{name}"));
    let _ = std::fs::remove_dir_all(&path);
    path
}

pub fn files(folder: &std::path::Path) -> usize {
    std::fs::read_dir(folder).map_or(0, |d| d.count())
}
