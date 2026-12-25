#![allow(dead_code)]
use drivers::arming::State;
use settings::{Error, Flash, Reply, Settings, RECORD};

pub const SECTOR: usize = 64;

/// Programming only turns bits from 1 to 0. Power fails after `power` erased or written bytes.
#[derive(Clone)]
pub struct SimFlash {
    pub slots: [[u8; SECTOR]; 2],
    pub power: usize,
    pub broken_read: Option<usize>,
    pub writes: usize,
}

impl Default for SimFlash {
    fn default() -> Self {
        Self {
            slots: [[0xff; SECTOR]; 2],
            power: usize::MAX,
            broken_read: None,
            writes: 0,
        }
    }
}

impl SimFlash {
    fn spend(&mut self) -> Option<()> {
        self.power = self.power.checked_sub(1)?;
        self.writes += 1;
        Some(())
    }
}

impl Flash for SimFlash {
    fn read(&mut self, slot: usize, out: &mut [u8]) -> Option<()> {
        out.copy_from_slice(&self.slots[slot][..out.len()]);
        (self.broken_read != Some(slot)).then_some(())
    }
    fn erase(&mut self, slot: usize) -> Option<()> {
        // A cut in the middle leaves a sector that is partly erased.
        for i in 0..SECTOR {
            self.spend()?;
            self.slots[slot][i] = 0xff;
        }
        Some(())
    }
    fn program(&mut self, slot: usize, bytes: &[u8]) -> Option<()> {
        for (i, b) in bytes.iter().enumerate() {
            self.spend()?;
            self.slots[slot][i] &= b;
        }
        Some(())
    }
}

pub struct Rng(pub u64);
impl Rng {
    pub fn below(&mut self, n: usize) -> usize {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 % n as u64) as usize
    }
}

pub fn send(s: &mut Settings, flash: &mut SimFlash, line: &str) -> Result<Reply, Error> {
    s.apply(line.as_bytes(), State::Disarmed, flash)
}

/// Changes the tilt, confirms and saves.
pub fn save_tilt(flash: &mut SimFlash, tilt: u16) {
    let mut s = Settings::load(flash);
    send(&mut s, flash, &format!("write max_tilt {tilt}")).unwrap();
    send(&mut s, flash, "confirm").unwrap();
    send(&mut s, flash, "save").unwrap();
}

pub fn tilt(s: &Settings) -> u16 {
    s.values().raw()[9]
}

fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = u32::MAX;
    for bit in bytes.iter().flat_map(|b| (0..8).map(move |i| b >> i & 1)) {
        let odd = (crc & 1) ^ u32::from(bit) == 1;
        crc >>= 1;
        if odd {
            crc ^= 0xedb8_8320;
        }
    }
    !crc
}

/// Independent writer of a record, with a correct CRC.
pub fn record(version: u16, length: u16, counter: u32, values: &[u16]) -> [u8; RECORD] {
    let mut bytes = Vec::new();
    bytes.extend(version.to_le_bytes());
    bytes.extend(length.to_le_bytes());
    bytes.extend(counter.to_le_bytes());
    bytes.extend(values.iter().flat_map(|v| v.to_le_bytes()));
    bytes.resize(RECORD - 4, 0);
    let crc = crc32(&bytes);
    bytes.extend(crc.to_le_bytes());
    bytes.try_into().unwrap()
}

/// Independent writer of an old version 1 record, as the older firmware stored it.
pub fn old_record(counter: u32, values: &[u16; 14]) -> [u8; RECORD] {
    let mut bytes = vec![0xff; RECORD];
    bytes[..2].copy_from_slice(&1u16.to_le_bytes());
    bytes[2..4].copy_from_slice(&28u16.to_le_bytes());
    bytes[4..8].copy_from_slice(&counter.to_le_bytes());
    for (pair, v) in bytes[8..36].as_chunks_mut().0.iter_mut().zip(values) {
        *pair = v.to_le_bytes();
    }
    let crc = crc32(&bytes[..36]);
    bytes[36..40].copy_from_slice(&crc.to_le_bytes());
    bytes.try_into().unwrap()
}

pub fn put(flash: &mut SimFlash, slot: usize, bytes: [u8; RECORD]) {
    flash.slots[slot][..RECORD].copy_from_slice(&bytes);
}
