//! FlySky i-BUS servo frames, byte by byte: 115200 baud, 32 bytes, header 0x20 0x40,
//! 14 channels (low byte first), then 0xffff minus the sum of the first 30 bytes.
//! Source: Betaflight `src/main/rx/ibus.c` (header length 0x20, 12-bit channels, baud rate).
//! The full frame check is the one already tested in `controle::frames`.
use controle::frames::ibus_ia6b;

pub const CHANNELS: usize = 14;
const LENGTH: usize = 32;
/// A partial frame is dropped after this silence. Assumption: longer than one loop at 400 Hz,
/// because the board may read its buffer once per loop.
pub const SILENCE_US: u64 = 5000;

#[derive(Default)]
pub struct Decoder {
    buffer: [u8; LENGTH],
    len: usize,
    last_us: u64,
    rejected: u32,
}

impl Decoder {
    /// One received byte and its time. Gives the channels when a frame is complete and correct.
    pub fn push(&mut self, byte: u8, now_us: u64) -> Option<[u16; CHANNELS]> {
        if now_us.saturating_sub(self.last_us) >= SILENCE_US {
            self.len = 0;
        }
        self.last_us = now_us;
        self.buffer[self.len] = byte;
        self.len += 1;
        if self.len < LENGTH {
            // Only the first two bytes can break a frame early.
            if self.len <= 2 {
                self.resync(0);
            }
            return None;
        }
        let channels = ibus_ia6b(&self.buffer);
        if channels.is_some() {
            self.len = 0;
        } else {
            self.rejected = self.rejected.saturating_add(1);
            self.resync(1);
        }
        channels
    }

    /// Frames with a correct header and a wrong checksum since the start.
    pub fn rejected(&self) -> u32 {
        self.rejected
    }

    /// Keeps the bytes from the first possible header at or after `from`.
    fn resync(&mut self, from: usize) {
        let data = &self.buffer[..self.len];
        let start = (from..self.len)
            .find(|&i| data[i] == 0x20 && data.get(i + 1).is_none_or(|b| *b == 0x40))
            .unwrap_or(self.len);
        self.buffer.copy_within(start..self.len, 0);
        self.len -= start;
    }
}
