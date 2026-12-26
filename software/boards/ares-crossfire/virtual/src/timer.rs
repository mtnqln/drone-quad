//! TIM1 to TIM4 counting up, compare flags, and PWM outputs. RM0008 rev 21 §14 and §15.
//! Their clock is HCLK: true for a bus divider of 1 or 2 (§7.2, figure 8).
use crate::{pins::Drive, NEVER};

#[derive(Default, Clone)]
pub struct Timer {
    /// TIM1: has BDTR and RCR.
    pub advanced: bool,
    cr1: u32,
    dier: u32,
    sr: u32,
    ccmr: [u32; 2],
    ccer: u32,
    bdtr: u32,
    /// Written and used values: PSC, ARR, CCR1 to CCR4.
    preload: [u32; 6],
    shadow: [u32; 6],
    count: u32,
    /// Cycle at which `count` began.
    since: u64,
}

const CEN: u32 = 1;

impl Timer {
    pub fn new(advanced: bool) -> Self {
        // ARR of a general timer is 0xffff after a reset (§15.4.12).
        let mut this = Self {
            advanced,
            ..Self::default()
        };
        (this.preload[1], this.shadow[1]) = (0xffff, 0xffff);
        this
    }
    fn tick(&self) -> u64 {
        u64::from(self.shadow[0]) + 1
    }
    fn counter(&self, now: u64) -> u32 {
        if self.cr1 & CEN == 0 {
            return self.count;
        }
        self.count + ((now.max(self.since) - self.since) / self.tick()) as u32
    }
    /// Next count with an event: a compare value or the end.
    fn target(&self) -> u32 {
        let after = |&&c: &&u32| c > self.count && c <= self.shadow[1];
        let compare = self.shadow[2..].iter().filter(after).min();
        compare
            .copied()
            .unwrap_or(self.shadow[1].max(self.count) + 1)
    }
    pub fn next(&self) -> u64 {
        // §15.3.1: no count when ARR is 0.
        if self.cr1 & CEN == 0 || self.shadow[1] == 0 {
            return NEVER;
        }
        self.since + u64::from(self.target() - self.count) * self.tick()
    }
    fn compare(&mut self) {
        for i in 0..4 {
            if self.shadow[2 + i] == self.count {
                self.sr |= 2 << i;
            }
        }
    }
    pub fn event(&mut self) {
        let (at, target) = (self.next(), self.target());
        self.since = at;
        if target > self.shadow[1] {
            self.update(at);
            // §15.3.10: one pulse mode.
            if self.cr1 & 8 != 0 {
                self.cr1 &= !CEN;
            }
        } else {
            self.count = target;
        }
        self.compare();
    }
    /// Update event: the counter starts again with the written values.
    fn update(&mut self, now: u64) {
        (self.shadow, self.count, self.since) = (self.preload, 0, now);
        self.sr |= 1;
    }
    pub fn line(&self) -> bool {
        self.sr & self.dier & 0x1f != 0
    }

    /// Output of a channel, 0 to 3.
    pub fn output(&self, channel: usize) -> Drive {
        let on = self.ccer >> (4 * channel) & 1 != 0;
        if self.advanced && self.bdtr >> 15 & 1 == 0 {
            // Table 83: MOE = 0. With OSSI the idle level, which is low (CR2 stays 0).
            return if on && self.bdtr >> 10 & 1 != 0 {
                Drive::Low
            } else {
                Drive::Unknown
            };
        }
        if !on {
            return Drive::Unknown;
        }
        // PWM mode 2: active from the compare value.
        let mode = self.ccmr[channel / 2] >> (8 * (channel % 2) + 4) & 7;
        match mode {
            7 if self.count >= self.shadow[2 + channel] => Drive::High,
            7 => Drive::Low,
            _ => Drive::Unknown,
        }
    }

    pub fn read(&self, offset: u32, now: u64) -> Option<u32> {
        Some(match offset {
            0x00 => self.cr1,
            0x0c => self.dier,
            0x10 => self.sr,
            0x18 | 0x1c => self.ccmr[(offset / 4 - 6) as usize],
            0x20 => self.ccer,
            0x24 => self.counter(now),
            0x28 => self.preload[0],
            0x2c => self.preload[1],
            0x34..=0x40 => self.preload[(offset / 4 - 11) as usize],
            0x44 if self.advanced => self.bdtr,
            _ => return None,
        })
    }

    pub fn write(&mut self, offset: u32, x: u32, now: u64) -> Option<()> {
        let known = |mask: u32| (x & !mask == 0).then_some(());
        match offset {
            0x00 => {
                // CEN, UDIS (not modelled), URS (same), OPM, ARPE.
                known(0x89)?;
                self.count = self.counter(now);
                let starts = x & !self.cr1 & CEN != 0;
                if starts {
                    // §15.3.3: one cycle after CEN.
                    self.since = now + 1;
                } else if self.cr1 & CEN != 0 && x & CEN != 0 {
                    // Keeps its phase: only the other bits change.
                    self.since += (now.max(self.since) - self.since) / self.tick() * self.tick();
                }
                self.cr1 = x;
            }
            0x04 | 0x08 | 0x30 => known(0)?,
            0x0c => {
                known(0x1f)?;
                self.dier = x;
            }
            // rc_w0.
            0x10 => self.sr &= x,
            0x14 => {
                known(1)?;
                self.update(now);
            }
            0x18 | 0x1c => {
                // Each channel: off, or PWM mode 2 with its preload.
                let good = |c: u32| c == 0 || c == 0x78;
                (good(x & 0xff) && good(x >> 8)).then_some(())?;
                self.ccmr[(offset / 4 - 6) as usize] = x;
            }
            0x20 => {
                known(0x1111)?;
                self.ccer = x;
            }
            0x28 => {
                known(0xffff)?;
                self.preload[0] = x;
            }
            0x2c => {
                known(0xffff)?;
                self.preload[1] = x;
                if self.cr1 & 0x80 == 0 {
                    self.shadow[1] = x;
                }
            }
            0x34..=0x40 => {
                known(0xffff)?;
                let i = (offset / 4 - 13) as usize;
                self.preload[2 + i] = x;
                if self.ccmr[i / 2] >> (8 * (i % 2) + 3) & 1 == 0 {
                    self.shadow[2 + i] = x;
                }
            }
            0x44 if self.advanced => {
                // MOE, OSSR, OSSI. No break, no dead time.
                known(0x8c00)?;
                self.bdtr = x;
            }
            _ => return None,
        }
        Some(())
    }
}
