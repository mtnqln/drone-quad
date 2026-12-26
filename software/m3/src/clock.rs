//! Cycle bounds. Sources: Arm DDI 0337E (Cortex-M3 r1p1) table 18-1 and section 18.3,
//! ST PM0075 rev 2 sections 2.2 and 3.1 (flash of the STM32F10x).
//! Two clocks run together. The low one takes the fastest reading of the documents and the
//! high one the slowest. No interrupt and no DMA.
use std::ops::{AddAssign, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Bounds {
    pub low: u64,
    pub high: u64,
}
impl AddAssign for Bounds {
    fn add_assign(&mut self, o: Self) {
        self.low += o.low;
        self.high += o.high;
    }
}
impl Sub for Bounds {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        between(self.low - o.low, self.high - o.high)
    }
}
pub const fn between(low: u64, high: u64) -> Bounds {
    Bounds { low, high }
}
pub const fn exactly(n: u64) -> Bounds {
    between(n, n)
}

/// What one instruction did, for its cost.
#[derive(Clone, Copy, Default)]
pub struct Op {
    /// Alone, without pipeline reload and wait states.
    pub cost: Bounds,
    /// Destination of a single load: the next load or store can overlap it.
    pub loads: Option<u8>,
    /// Address registers of a single load or store that can overlap the load before it.
    pub overlaps: Option<u16>,
    /// Address and number of words read from flash as data.
    pub flash: Option<(u32, u64)>,
    /// Target of a taken branch, with its smallest pipeline reload.
    pub jump: Option<(u32, u64)>,
    /// A conditional branch not taken: its target may have been fetched for nothing.
    pub refused: bool,
}

const RELOAD_MAX: u64 = 3;

/// Instruction fetch: blocks of 8 bytes, read one after the other.
#[derive(Clone)]
struct Side {
    high: bool,
    wait: u64,
    now: u64,
    /// Last block read, and when it is ready.
    block: u32,
    ready: u64,
    /// When the program reached each of the last blocks.
    reached: [u64; 4],
    /// Time taken from the fetches by other flash reads.
    stolen: u64,
}

impl Side {
    fn new(high: bool, wait: u64, target: u32) -> Self {
        let mut side = Self {
            high,
            wait,
            now: 0,
            block: 0,
            ready: 0,
            reached: [0; 4],
            stolen: 0,
        };
        side.jump(None, target);
        side
    }
    fn jump(&mut self, from: Option<u32>, target: u32) {
        let block = target / 8;
        // The two blocks of the buffer are not documented precisely. Low bound: a target close to
        // the branch is there with its next block. High bound: never, and a useless read must end.
        let close = from.is_some_and(|f| (f / 8..=f / 8 + 4).contains(&(block + 1)));
        (self.block, self.ready) = match (self.high, close) {
            (true, _) => (block, self.now + 2 * self.wait),
            (false, true) => (block + 1, self.now.saturating_sub(1)),
            (false, false) => (block, self.now + self.wait),
        };
        self.reached = [self.now; 4];
        self.stolen = 0;
    }
    fn fetch(&mut self, at: u32, size: u32) {
        let last = (at + size - 1) / 8;
        while self.block < last {
            // Low: 16 bytes in the flash buffer and 12 in the core, so under 4 blocks ahead.
            // High: only the block after the one in use.
            let free = self.reached[if self.high { 3 } else { 0 }];
            self.block += 1;
            self.ready = self.ready.max(free) + 1 + self.wait + self.stolen;
            self.stolen = 0;
            self.now = self.now.max(self.ready);
            self.reached.rotate_left(1);
            self.reached[3] = self.now;
        }
        if last == self.block {
            self.now = self.now.max(self.ready);
        }
    }
}

#[derive(Clone)]
pub struct Clock {
    low: Side,
    high: Side,
    wait: u64,
    loaded: Option<u8>,
    jumped: bool,
}

impl Clock {
    /// `wait`: wait states of the flash, 2 from 48 to 72 MHz (PM0075 section 3.1).
    pub fn new(wait: u64, start: u32) -> Self {
        Self {
            low: Side::new(false, wait, start),
            high: Side::new(true, wait, start),
            wait,
            loaded: None,
            jumped: true,
        }
    }
    /// New number of wait states, from the next fetch.
    pub fn set_wait(&mut self, wait: u64) {
        (self.wait, self.low.wait, self.high.wait) = (wait, wait, wait);
    }
    /// Time without an instruction: sleep, or the wait of an access to a peripheral.
    pub fn pass(&mut self, cycles: u64) {
        self.low.now += cycles;
        self.high.now += cycles;
    }
    /// Start or end of an exception: the pipeline is loaded again from `target`.
    pub fn exception(&mut self, cost: Bounds, target: u32) {
        self.low.now += cost.low;
        self.high.now += cost.high;
        self.low.jump(None, target);
        self.high.jump(None, target);
        (self.loaded, self.jumped) = (None, true);
    }
    pub fn now(&self) -> Bounds {
        between(self.low.now, self.high.now)
    }
    pub fn step(&mut self, at: u32, size: u32, op: &Op) {
        for side in [&mut self.low, &mut self.high] {
            let arrival = side.now;
            side.fetch(at, size);
            // DDI 0337E 1.2.2: two fetches for a 32-bit instruction at an odd halfword.
            // Across two flash blocks, the low bound already waits for the second one.
            if self.jumped && size == 4 && at % 4 == 2 {
                if side.high || at % 8 == 2 {
                    side.now += 1;
                } else {
                    side.now = side.now.max(arrival + 1);
                }
            }
            side.now += if side.high { op.cost.high } else { op.cost.low };
        }
        // 18.3: a load or store after a load takes one cycle less if its address is independent.
        // "When possible", so only in the low bound.
        if let (Some(register), Some(address)) = (self.loaded, op.overlaps) {
            if address >> register & 1 == 0 && op.cost.low > 1 {
                self.low.now -= 1;
            }
        }
        if let Some((address, words)) = op.flash {
            // Data does not use the prefetch buffer (PM0075 2.2). Low: one read per block of
            // 8 bytes. High: one read per word, after the end of a fetch already started.
            let last = address + 4 * words as u32 - 1;
            self.low.now += self.wait * u64::from(last / 8 - address / 8 + 1);
            self.high.now += self.wait * (words + 1);
            self.high.stolen += (1 + self.wait) * words;
        }
        if op.refused {
            // 1.6: the target of a conditional branch is fetched before the condition is known.
            self.high.stolen += 1 + self.wait;
            self.high.ready = self.high.ready.max(self.high.now);
        }
        if let Some((target, reload)) = op.jump {
            self.low.now += reload;
            self.high.now += RELOAD_MAX;
            self.low.jump(Some(at), target);
            self.high.jump(Some(at), target);
        }
        self.jumped = op.jump.is_some();
        self.loaded = op.loads;
    }
}
