//! The core of an ARMv7-M around the instructions: exceptions, NVIC, SysTick and the cycle counter.
//! Sources: ST PM0056 rev 7 (2.3 exceptions, 4.3 NVIC, 4.4 SCB, 4.5 SysTick), Arm DDI 0403E.b (B1.5,
//! C1.6, C1.8) and DDI 0337E chapter 5. Everything that is not listed here is an error.
type Step<T> = Result<T, String>;

pub const NMI: u32 = 2;
pub const HARD_FAULT: u32 = 3;
const SYSTICK: u32 = 15;
/// Exception number of the first interrupt.
pub const IRQ: u32 = 16;

fn one(n: u32) -> u128 {
    1 << n
}

/// 24-bit counter (PM0056 4.5).
#[derive(Clone, Copy, Default)]
struct SysTick {
    ctrl: u32,
    load: u32,
    /// Its value at the cycle `since`.
    value: u32,
    since: u64,
    /// Zeros already reported, since `since`.
    seen: u64,
}

impl SysTick {
    fn steps(&self, now: u64) -> u64 {
        if self.ctrl & 1 == 0 {
            return 0;
        }
        (now - self.since) / if self.ctrl & 4 != 0 { 1 } else { 8 }
    }
    fn at(&self, now: u64) -> u32 {
        let (steps, value) = (self.steps(now), u64::from(self.value));
        if steps <= value {
            return (value - steps) as u32;
        }
        self.load - ((steps - value - 1) % (u64::from(self.load) + 1)) as u32
    }
    /// How many times it went from 1 to 0.
    fn zeros(&self, now: u64) -> u64 {
        let (steps, value) = (self.steps(now), u64::from(self.value));
        let first = u64::from(value > 0 && steps >= value);
        first
            + if steps > value {
                (steps - value) / (u64::from(self.load) + 1)
            } else {
                0
            }
    }
    fn restart(&mut self, now: u64) {
        (self.value, self.since, self.seen) = (self.at(now), now, 0);
    }
}

#[derive(Clone)]
pub struct System {
    /// Cycles since the reset, set by the caller before each instruction.
    pub now: u64,
    pub primask: bool,
    /// Number of the running exception, 0 in the main thread.
    pub ipsr: u32,
    pub asleep: bool,
    /// Address of the vector table.
    pub vtor: u32,
    /// Bits that exist in a priority (PM0056 4.3.7: the four high ones).
    implemented: u8,
    interrupts: u32,
    pending: u128,
    enabled: u128,
    active: u128,
    lines: u128,
    priority: [u8; 128],
    group: u32,
    demcr: u32,
    counting: Option<u64>,
    count: u32,
    tick: SysTick,
}

impl System {
    pub fn new(interrupts: u32, implemented: u8) -> Self {
        Self {
            now: 0,
            primask: false,
            ipsr: 0,
            asleep: false,
            vtor: 0,
            implemented,
            interrupts,
            pending: 0,
            enabled: (1 << IRQ) - 1,
            active: 0,
            lines: 0,
            priority: [0; 128],
            group: 0,
            demcr: 0,
            counting: None,
            count: 0,
            tick: SysTick::default(),
        }
    }

    pub fn pend(&mut self, exception: u32) {
        self.pending |= one(exception);
    }
    pub fn is_pending(&self, exception: u32) -> bool {
        self.pending & one(exception) != 0
    }
    /// Levels of the interrupt lines, bit 0 is interrupt 0. A line that rises is latched, and a line
    /// that is high while its interrupt is not active is pending (PM0056 4.3.9).
    pub fn lines(&mut self, levels: u128) {
        let levels = levels << IRQ;
        self.pending |= levels & (!self.lines | !self.active);
        self.lines = levels;
    }

    /// Lower is more urgent: group priority, then the rest of the priority, then the number.
    fn rank(&self, n: u32) -> (i32, u8, u32) {
        let group = match n {
            NMI => -2,
            HARD_FAULT => -1,
            _ => i32::from(self.priority[n as usize]) >> (self.group + 1),
        };
        (group, self.priority[n as usize], n)
    }
    fn best(&self, masked: bool) -> Option<u32> {
        let ready = self.pending & self.enabled;
        let limit = (0..16 + self.interrupts)
            .filter(|&n| self.active & one(n) != 0)
            .map(|n| self.rank(n).0)
            .min()
            .unwrap_or(256);
        let limit = if masked && self.primask {
            limit.min(0)
        } else {
            limit
        };
        (0..16 + self.interrupts)
            .filter(|&n| ready & one(n) != 0)
            .min_by_key(|&n| self.rank(n))
            .filter(|&n| self.rank(n).0 < limit)
    }
    /// The exception that must start now.
    pub fn next(&self) -> Option<u32> {
        (self.pending & self.enabled != 0)
            .then(|| self.best(true))
            .flatten()
    }
    /// A sleeping core also wakes for an interrupt that PRIMASK holds back (PM0056 2.5.2).
    pub fn wakes(&self) -> bool {
        self.pending & self.enabled != 0 && self.best(false).is_some()
    }
    pub(crate) fn enter(&mut self, n: u32) {
        self.pending &= !one(n);
        self.active |= one(n);
        self.ipsr = n;
    }
    pub(crate) fn leave(&mut self) {
        let n = one(self.ipsr);
        self.active &= !n;
        self.pending |= self.lines & n;
    }

    /// The cycle of the next interrupt of SysTick, if it is on.
    pub fn next_tick(&self) -> Option<u64> {
        let t = &self.tick;
        let scale = if t.ctrl & 4 != 0 { 1 } else { 8 };
        let period = u64::from(t.load) + 1;
        let first = if t.value > 0 {
            u64::from(t.value)
        } else {
            period
        };
        let zeros = t.zeros(self.now);
        (t.ctrl & 3 == 3).then(|| t.since + scale * (first + zeros * period))
    }
    /// Pends SysTick if it reached zero.
    pub fn tick(&mut self) {
        let zeros = self.tick.zeros(self.now);
        if self.tick.ctrl & 2 != 0 && zeros > self.tick.seen {
            self.tick.seen = zeros;
            self.pend(SYSTICK);
        }
    }

    pub fn owns(at: u32) -> bool {
        at >> 20 == 0xe00
    }

    /// Time asleep that the cycle counter does not see. DDI 0403E C1.8.3: it counts the cycles of
    /// the processor clock, which may stop in a sleep.
    pub fn slept(&mut self, cycles: u64) {
        if self.counting.is_some() {
            self.count = self.count.wrapping_sub(cycles as u32);
        }
    }
    fn cycles(&self) -> u32 {
        let since = self.counting.map_or(0, |since| self.now - since);
        self.count.wrapping_add(since as u32)
    }

    pub fn read(&mut self, at: u32, size: u32) -> Step<u32> {
        if !at.is_multiple_of(4) || size != 4 {
            return Err(format!("core register read of {size} bytes at {at:#010x}"));
        }
        let n = (at & 0x7f) / 4;
        let word = |bits: u128| (bits >> (IRQ + 32 * n)) as u32;
        Ok(match at {
            0xe000_1000 => 0x4000_0000 | u32::from(self.counting.is_some()),
            0xe000_1004 => self.cycles(),
            0xe000_e010 => {
                let zeros = self.tick.zeros(self.now);
                let flag = u32::from(zeros > self.tick.seen) << 16;
                self.tick.seen = zeros;
                self.tick.ctrl | flag
            }
            0xe000_e014 => self.tick.load,
            0xe000_e018 => self.tick.at(self.now),
            0xe000_e100..=0xe000_e108 => word(self.enabled),
            0xe000_e200..=0xe000_e208 => word(self.pending),
            0xe000_e400..=0xe000_e450 => {
                let i = (at - 0xe000_e400 + IRQ) as usize;
                u32::from_le_bytes([0, 1, 2, 3].map(|j| self.priority[i + j]))
            }
            0xe000_ed08 => self.vtor,
            0xe000_ed0c => 0xfa05_0000 | self.group << 8,
            0xe000_edfc => self.demcr,
            _ => return Err(format!("core register {at:#010x} is not modelled")),
        })
    }

    pub fn write(&mut self, at: u32, size: u32, x: u32) -> Step<()> {
        if !at.is_multiple_of(4) || size != 4 {
            return Err(format!("core register write of {size} bytes at {at:#010x}"));
        }
        let shift = IRQ + 8 * (at & 0x1f);
        let bits = u128::from(x) << shift.min(96);
        let known = |mask: u32| {
            let error = || format!("core register {at:#010x}: {x:#010x} is not modelled");
            (x & !mask == 0).then_some(()).ok_or_else(error)
        };
        match at {
            0xe000_1000 => {
                known(0x4000_0001)?;
                self.count = self.cycles();
                // DDI 0403E C1.6.5: the DWT needs TRCENA.
                let on = x & 1 != 0 && self.demcr >> 24 & 1 != 0;
                self.counting = on.then_some(self.now);
            }
            0xe000_1004 => {
                self.count = x;
                self.counting = self.counting.map(|_| self.now);
            }
            0xe000_e010 => {
                known(7)?;
                self.tick.restart(self.now);
                self.tick.ctrl = x;
            }
            0xe000_e014 => {
                known(0x00ff_ffff)?;
                // A running counter takes the new value at its next zero, not modelled.
                if self.tick.ctrl & 1 != 0 {
                    return Err("SysTick load written while it runs".into());
                }
                self.tick.load = x;
            }
            0xe000_e018 => {
                self.tick.restart(self.now);
                self.tick.value = 0;
            }
            0xe000_e100..=0xe000_e108 => self.enabled |= bits,
            0xe000_e180..=0xe000_e188 => self.enabled &= !bits,
            0xe000_e200..=0xe000_e208 => self.pending |= bits,
            // A line that is still high keeps it pending.
            0xe000_e280..=0xe000_e288 => self.pending &= !bits | (self.lines & !self.active),
            0xe000_e400..=0xe000_e450 => {
                let i = (at - 0xe000_e400 + IRQ) as usize;
                for (j, byte) in x.to_le_bytes().into_iter().enumerate() {
                    self.priority[i + j] = byte & self.implemented;
                }
            }
            0xe000_ed08 => {
                known(0x3fff_ff80)?;
                self.vtor = x;
            }
            // Without the key the write does nothing (PM0056 4.4.5).
            0xe000_ed0c if x >> 16 == 0x05fa => {
                known(0x05fa_0700)?;
                self.group = x >> 8 & 7;
            }
            0xe000_ed0c => return Err("AIRCR written without its key".into()),
            0xe000_edfc => {
                known(1 << 24)?;
                self.demcr = x;
            }
            _ => return Err(format!("core register {at:#010x} is not modelled")),
        }
        Ok(())
    }
}
