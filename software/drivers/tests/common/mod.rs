#![allow(dead_code)]
/// xorshift32 (13, 17, 5), never seeded with 0.
pub struct Rng(pub u32);
impl Rng {
    pub fn next(&mut self) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        self.0
    }
    pub fn below(&mut self, n: u32) -> u32 {
        (self.next() >> 8) % n
    }
}

pub fn ibus_frame(channels: [u16; 14]) -> [u8; 32] {
    let mut f = [0; 32];
    f[..2].copy_from_slice(&[0x20, 0x40]);
    for (i, c) in channels.iter().enumerate() {
        f[2 + 2 * i..4 + 2 * i].copy_from_slice(&c.to_le_bytes());
    }
    let sum = 0xffff - f[..30].iter().map(|b| u16::from(*b)).sum::<u16>();
    f[30..].copy_from_slice(&sum.to_le_bytes());
    f
}

use drivers::icm42688::Bus;

/// ICM-42688-P registers in memory, with a few faults.
pub struct FakeImu {
    pub regs: [u8; 128],
    /// Raw accelerometer then gyro, chip axes.
    pub raw: [i16; 6],
    /// Every transfer fails.
    pub dead: bool,
    /// New samples arrive.
    pub alive: bool,
    /// This register ignores writes.
    pub stuck: Option<u8>,
    /// Transfers since the last call of `take_transfers`.
    pub transfers: u32,
    pub resets: u32,
}
impl Default for FakeImu {
    fn default() -> Self {
        let mut s = Self {
            regs: [0; 128],
            raw: [10, 20, 2048, 1, 2, 3],
            dead: false,
            alive: true,
            stuck: None,
            transfers: 0,
            resets: 0,
        };
        s.power_on();
        s
    }
}
impl FakeImu {
    /// Reset values of the datasheet.
    pub fn power_on(&mut self) {
        self.regs = [0; 128];
        for (r, v) in [
            (0x2d, 0x10),
            (0x4c, 0x30),
            (0x4d, 0x91),
            (0x4f, 6),
            (0x50, 6),
            (0x75, 0x47),
        ] {
            self.regs[r] = v;
        }
        for r in (0x1f..0x2b).step_by(2) {
            self.regs[r] = 0x80;
        }
    }
    /// The chip makes one sample.
    pub fn sample(&mut self) {
        if self.alive && self.regs[0x4e] == 0x0f {
            for (i, v) in self.raw.iter().enumerate() {
                self.regs[0x1f + 2 * i..0x21 + 2 * i].copy_from_slice(&v.to_be_bytes());
            }
            self.regs[0x2d] |= 8;
        }
    }
}
impl Bus for FakeImu {
    fn read(&mut self, register: u8, out: &mut [u8]) -> Option<()> {
        self.transfers += 1;
        if self.dead {
            return None;
        }
        let r = usize::from(register);
        out.copy_from_slice(&self.regs[r..r + out.len()]);
        if (r..r + out.len()).contains(&0x2d) {
            self.regs[0x2d] = 0;
        }
        Some(())
    }
    fn write(&mut self, register: u8, value: u8) -> Option<()> {
        self.transfers += 1;
        if self.dead {
            return None;
        }
        if register == 0x11 && value & 1 == 1 {
            let id = self.regs[0x75];
            self.power_on();
            self.regs[0x75] = id;
            self.resets += 1;
        } else if self.stuck != Some(register) {
            self.regs[usize::from(register)] = value;
        }
        Some(())
    }
}

/// Independent sender: nibble table, then one line change for each bit at 1.
pub fn line(word: u16) -> u32 {
    const GCR: [u32; 16] = [
        0x19, 0x1b, 0x12, 0x13, 0x1d, 0x15, 0x16, 0x17, 0x1a, 0x09, 0x0a, 0x0b, 0x1e, 0x0d, 0x0e,
        0x0f,
    ];
    let code = (0..4).fold(0, |a, i| {
        a << 5 | GCR[usize::from(word >> (12 - 4 * i) & 15)]
    });
    let (mut level, mut out) = (0, 0);
    for i in (0..20).rev() {
        level ^= code >> i & 1;
        out = out << 1 | level;
    }
    out
}
pub fn with_checksum(data: u16) -> u16 {
    data << 4 | (!(data ^ data >> 4 ^ data >> 8) & 15)
}

/// Independent sender: one bit after the other, lowest first. Channels in µs, the last ones centred.
pub fn sbus_frame(channels: [u16; 14], flags: u8) -> [u8; 25] {
    let mut f = [0; 25];
    f[0] = 0x0f;
    f[23] = flags;
    for i in 0..16 {
        let us = f64::from(*channels.get(i).unwrap_or(&1500));
        let raw = ((us - 1000.) * 1.6 + 192.).round() as u16;
        for bit in 0..11 {
            let at = 11 * i + bit;
            f[1 + at / 8] |= ((raw >> bit & 1) as u8) << (at % 8);
        }
    }
    f
}
