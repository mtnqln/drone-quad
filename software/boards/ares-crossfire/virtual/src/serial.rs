//! USART1 as a sender and USART2 as a receiver. RM0008 rev 21 §27.
use crate::{Ps, NEVER};
use std::collections::VecDeque;

/// A byte that left the pin, with the length of one bit.
#[derive(Clone, Copy, Debug)]
pub struct Sent {
    pub start: Ps,
    pub end: Ps,
    pub byte: u8,
    /// Cut by the program, or the pin did not belong to the USART.
    pub whole: bool,
}

/// A byte on the radio line, at the end of its stop bits.
#[derive(Clone, Copy)]
pub struct Radio {
    pub at: Ps,
    pub byte: u8,
    pub parity_error: bool,
    pub bit: Ps,
}

#[derive(Default, Clone)]
pub struct Usart {
    pub sr: u32,
    dr: u32,
    brr: u32,
    pub cr1: u32,
    cr2: u32,
    waiting: Option<u8>,
    /// The byte on the wire (none: an idle frame), its start and its end.
    shift: Option<(Option<u8>, u64, u64)>,
    /// SR was read: a read of DR clears the flags.
    seen: u32,
    idle_at: u64,
    pub radio: VecDeque<Radio>,
}

const UE: u32 = 1 << 13;
const TE: u32 = 1 << 3;
const RE: u32 = 1 << 2;
const TC: u32 = 1 << 6;
const TXE: u32 = 1 << 7;
const RXNE: u32 = 1 << 5;

impl Usart {
    pub fn new() -> Self {
        Self {
            sr: TC | TXE,
            idle_at: NEVER,
            ..Self::default()
        }
    }
    /// Bits of a frame: start, 8 or 9 of data, stop.
    fn bits(&self) -> u64 {
        10 + u64::from(self.cr1 >> 12 & 1) + u64::from(self.cr2 >> 13 & 1)
    }
    fn sends(&self) -> bool {
        self.cr1 & (UE | TE) == UE | TE
    }
    pub fn next(&self) -> u64 {
        self.shift.map_or(NEVER, |s| s.2).min(self.idle_at)
    }
    fn load(&mut self, now: u64, clock: u64) {
        if self.shift.is_none() && self.sends() {
            if let Some(byte) = self.waiting.take() {
                let end = now + self.bits() * u64::from(self.brr) * clock;
                self.shift = Some((Some(byte), now, end));
                self.sr = self.sr & !TC | TXE;
            }
        }
    }
    /// The end of a frame: gives the byte with its first and last cycle.
    pub fn event(&mut self, now: u64, clock: u64) -> Option<(u8, u64, u64)> {
        if self.idle_at <= now {
            self.idle_at = NEVER;
            self.sr |= 1 << 4;
        }
        let (byte, start, end) = self.shift.filter(|s| s.2 <= now)?;
        self.shift = None;
        self.load(now, clock);
        if self.shift.is_none() {
            self.sr |= TC;
        }
        byte.map(|b| (b, start, end))
    }
    /// A radio byte. `bit_cycles`: length of its bits in cycles of the bus of the USART.
    pub fn receive(&mut self, r: Radio, bit_cycles: f64, now: u64, clock: u64) {
        if self.cr1 & (UE | RE) != UE | RE {
            return;
        }
        // §27.3.5, table 197: at 9 data bits and 16 samples, about 3 % of error is accepted.
        let error = bit_cycles / f64::from(self.brr.max(1)) - 1.;
        let framed = error.abs() < 0.03;
        let parity = self.cr1 >> 10 & 1 != 0;
        if self.sr & RXNE != 0 {
            // The old byte stays.
            self.sr |= 1 << 3;
        } else {
            self.dr = u32::from(r.byte) | (r.byte.count_ones() & 1) << 8;
            self.sr |= RXNE;
        }
        self.sr |= u32::from(!framed) << 1 | u32::from(parity && r.parity_error);
        self.idle_at = now + self.bits() * u64::from(self.brr) * clock;
    }
    pub fn line(&self) -> bool {
        let received = self.cr1 & RXNE != 0 && self.sr & (RXNE | 1 << 3) != 0;
        received || self.cr1 >> 8 & 1 != 0 && self.sr & 1 != 0
    }

    pub fn read(&mut self, offset: u32) -> Option<u32> {
        Some(match offset {
            0x00 => {
                self.seen = self.sr & 0x1f;
                self.sr
            }
            0x04 => {
                // §27.6.1: SR then DR clears PE, FE, NE, ORE and IDLE.
                self.sr &= !(self.seen | RXNE);
                self.seen = 0;
                self.dr
            }
            0x08 => self.brr,
            0x0c => self.cr1,
            0x10 => self.cr2,
            _ => return None,
        })
    }
    /// Gives false for a value that is not modelled, and a byte that was cut.
    pub fn write(
        &mut self,
        offset: u32,
        x: u32,
        now: u64,
        clock: u64,
    ) -> Option<Option<(u8, u64)>> {
        let known = |mask: u32| (x & !mask == 0).then_some(());
        match offset {
            0x04 => {
                self.waiting = Some(x as u8);
                self.sr &= !TXE;
                self.load(now, clock);
            }
            0x08 => {
                known(0xffff)?;
                self.brr = x;
            }
            0x0c => {
                // UE, M, PCE, PS, RXNEIE, TE, RE.
                known(0x3620 | TE | RE)?;
                let sent = self.sends();
                self.cr1 = x;
                if !self.sends() {
                    // §27.6.4: UE off stops at the end of the byte, TE off corrupts it. Taken as cut.
                    self.waiting = None;
                    self.sr |= TXE | TC;
                    let cut = self.shift.take();
                    return Some(cut.and_then(|s| s.0.map(|b| (b, s.1))));
                }
                if !sent {
                    // §27.3.2: TE first sends an idle frame.
                    let end = now + self.bits() * u64::from(self.brr) * clock;
                    self.shift = Some((None, now, end));
                    self.sr &= !TC;
                }
            }
            0x10 => {
                known(0x3000)?;
                self.cr2 = x;
            }
            _ => return None,
        }
        Some(None)
    }
}
