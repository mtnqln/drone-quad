//! S-BUS frames: 100000 baud, 8 data bits, even parity, 2 stop bits, inverted line, 25 bytes:
//! header 0x0f, 16 channels of 11 bits (lowest bit first), flags, footer 0x00.
//! Sources: sigrok wiki `Protocol_decoder:Sbus_futaba` (frame, range), Bolder Flight `sbus`
//! README (flag bits). *Not verified* on a real receiver.
//!
//! **There is no checksum.** A frame counts only if exactly 25 bytes, none of them damaged, stand
//! between two silences. The end is therefore known `QUIET_US` after the last byte. Two wrong bits
//! in one byte keep the parity: `radio` also asks for a second frame before a large change.
use crate::ibus::CHANNELS;

const LENGTH: usize = 25;
/// Silence before and after a frame. Assumption: a frame lasts 3 ms and starts every 7 ms or more,
/// so the pause is about 4 ms. Bytes come every 120 µs and the board reads them every 125 µs.
pub const QUIET_US: u64 = 1000;

const FRAME_LOST: u8 = 1 << 2;
const FAILSAFE: u8 = 1 << 3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    /// First 14 channels in µs, on the i-BUS scale. Channels 15 to 18 are not used.
    pub channels: [u16; CHANNELS],
    /// The receiver missed a radio frame: these channels are old.
    pub lost: bool,
    /// The receiver has lost the transmitter.
    pub failsafe: bool,
}

/// 192, 992 and 1792 become 1000, 1500 and 2000 µs.
fn micros(raw: u16) -> u16 {
    (raw * 5 + 4) / 8 + 880
}

fn decode(bytes: &[u8; LENGTH]) -> Option<Frame> {
    let flags = bytes[23];
    if bytes[0] != 0x0f || flags & 0xf0 != 0 || bytes[24] != 0 {
        return None;
    }
    let data = &bytes[1..23];
    let channels = core::array::from_fn(|i| {
        let (first, shift) = (i * 11 / 8, i * 11 % 8);
        let word = (0..3).fold(0, |w, k| {
            w | u32::from(data.get(first + k).copied().unwrap_or(0)) << (8 * k)
        });
        micros((word >> shift & 0x7ff) as u16)
    });
    Some(Frame {
        channels,
        lost: flags & FRAME_LOST != 0,
        failsafe: flags & FAILSAFE != 0,
    })
}

#[derive(Default)]
pub struct Decoder {
    buffer: [u8; LENGTH],
    /// Bytes since the last silence. Stops at `LENGTH + 1`: too long.
    len: usize,
    damaged: bool,
    last_us: u64,
    rejected: u32,
}

impl Decoder {
    /// One received byte and its time. `damaged`: the serial port saw an error on it.
    pub fn push(&mut self, byte: u8, damaged: bool, now_us: u64) {
        if self.len > 0 && now_us.saturating_sub(self.last_us) >= QUIET_US {
            // The board was late: nobody can tell if the silence was real.
            self.reject();
        }
        self.last_us = now_us;
        if let Some(place) = self.buffer.get_mut(self.len) {
            *place = byte;
        }
        self.len = (self.len + 1).min(LENGTH + 1);
        self.damaged |= damaged;
    }

    /// Call at least every `QUIET_US / 2`, when every received byte was pushed.
    /// Gives a frame once, with the time of its last byte.
    pub fn quiet(&mut self, now_us: u64) -> Option<(Frame, u64)> {
        if self.len == 0 || now_us.saturating_sub(self.last_us) < QUIET_US {
            return None;
        }
        let whole = self.len == LENGTH && !self.damaged;
        let Some(frame) = whole.then(|| decode(&self.buffer)).flatten() else {
            self.reject();
            return None;
        };
        self.len = 0;
        Some((frame, self.last_us))
    }

    /// Groups of bytes that were not a correct frame.
    pub fn rejected(&self) -> u32 {
        self.rejected
    }

    fn reject(&mut self) {
        self.len = 0;
        self.damaged = false;
        self.rejected = self.rejected.saturating_add(1);
    }
}
