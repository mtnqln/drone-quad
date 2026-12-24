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
