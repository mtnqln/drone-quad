//! Thumb-2 instructions of ARMv7-M, from Arm DDI 0403E.b chapters A5 and A7.
//! Every encoding that is not listed here is an error.
use crate::clock::{between, exactly, Bounds, Op};
use crate::elf::Segment;
use crate::system::{System, HARD_FAULT};

const SP: usize = 13;
const LR: usize = 14;
const PC: usize = 15;
/// First address of the data memory of the board.
pub const RAM: u32 = 0x2000_0000;

/// Name and variant of an instruction, to check that the proof runs all of them.
pub type Kind = (&'static str, u32);
type Step<T> = Result<T, String>;

/// What is outside the memories: the peripherals of a board.
pub trait Bus {
    fn read(&mut self, at: u32, size: u32) -> Step<u32>;
    fn write(&mut self, at: u32, size: u32, x: u32) -> Step<()>;
}
/// Only memory.
pub struct NoBus;
impl Bus for NoBus {
    fn read(&mut self, at: u32, _: u32) -> Step<u32> {
        Err(format!("no memory at {at:#010x}"))
    }
    fn write(&mut self, at: u32, _: u32, _: u32) -> Step<()> {
        Err(format!("no memory at {at:#010x}"))
    }
}

#[derive(Clone)]
pub struct Cpu<B = NoBus> {
    pub r: [u32; 16],
    pub memory: Vec<Segment>,
    pub bus: B,
    /// Without it, exceptions, sleep and masks are refused.
    pub system: Option<System>,
    n: bool,
    z: bool,
    c: bool,
    v: bool,
    it: u32,
}

fn bits(x: u32, low: u32, count: u32) -> u32 {
    x >> low & ((1 << count) - 1)
}
/// To `high` + 1 signed bits.
fn saturate(x: i32, high: u32) -> u32 {
    let top = (1i64 << high) - 1;
    i64::from(x).clamp(-top - 1, top) as u32
}

fn signed(x: u32, size: u32) -> u32 {
    ((x << (32 - size)) as i32 >> (32 - size)) as u32
}
fn add(a: u32, b: u32, carry: bool) -> (u32, bool, bool) {
    let wide = u64::from(a) + u64::from(b) + u64::from(carry);
    let x = wide as u32;
    (x, wide >> 32 != 0, (a ^ x) & (b ^ x) & 1 << 31 != 0)
}
/// Kinds: 0 left, 1 right, 2 arithmetic right, 3 rotate.
fn shift(x: u32, kind: u32, n: u32, carry: bool) -> (u32, bool) {
    let wide = u64::from(x);
    match (kind, n) {
        (_, 0) => (x, carry),
        (0, 1..=32) => ((wide << n) as u32, wide << n >> 32 & 1 != 0),
        (1, 1..=32) => ((wide >> n) as u32, wide >> (n - 1) & 1 != 0),
        (0 | 1, _) => (0, false),
        (2, _) => {
            let wide = i64::from(x as i32);
            let n = n.min(32);
            ((wide >> n) as u32, wide >> (n - 1) & 1 != 0)
        }
        _ => {
            let x = x.rotate_right(n % 32);
            (x, x >> 31 != 0)
        }
    }
}
/// DecodeImmShift of A7.4.2.
fn shift_immediate(x: u32, kind: u32, n: u32, carry: bool) -> (u32, bool) {
    match (kind, n) {
        (1 | 2, 0) => shift(x, kind, 32, carry),
        (3, 0) => (x >> 1 | u32::from(carry) << 31, x & 1 != 0),
        _ => shift(x, kind, n, carry),
    }
}

/// Registers that most 32-bit forms refuse (A5.1.2 and A5.1.3).
fn bad(register: usize) -> bool {
    matches!(register, SP | PC)
}
fn plain(cost: Bounds) -> Op {
    Op {
        cost,
        ..Op::default()
    }
}

impl Cpu {
    pub fn new(memory: Vec<Segment>) -> Self {
        Self::with(memory, NoBus, None)
    }
}

impl<B: Bus> Cpu<B> {
    pub fn with(memory: Vec<Segment>, bus: B, system: Option<System>) -> Self {
        Self {
            r: [0; 16],
            memory,
            bus,
            system,
            n: false,
            z: false,
            c: false,
            v: false,
            it: 0,
        }
    }

    /// Forget a block of conditional instructions cut by an error.
    pub fn leave_block(&mut self) {
        self.it = 0;
    }
    fn inside(&mut self, at: u32, size: u32) -> Option<(bool, &mut [u8])> {
        self.memory.iter_mut().find_map(|s| {
            let start = at.wrapping_sub(s.base) as usize;
            let part = s.data.get_mut(start..start.checked_add(size as usize)?)?;
            Some((s.writable, part))
        })
    }
    pub fn bytes(&mut self, at: u32, size: u32, write: bool) -> Step<&mut [u8]> {
        match self.inside(at, size) {
            Some((false, _)) if write => Err(format!("write to read-only memory at {at:#010x}")),
            Some((_, part)) => Ok(part),
            None => Err(format!("no memory at {at:#010x}")),
        }
    }
    /// What the program cannot write is in flash, the rest is in RAM, at any address.
    fn in_flash(&self, at: u32) -> bool {
        let inside = |s: &&Segment| (at.wrapping_sub(s.base) as usize) < s.data.len();
        self.memory.iter().find(inside).is_some_and(|s| !s.writable)
    }
    fn load(&mut self, at: u32, size: u32) -> Step<u32> {
        if let Some((_, b)) = self.inside(at, size) {
            return Ok(b.iter().rev().fold(0, |x, &b| x << 8 | u32::from(b)));
        }
        match &mut self.system {
            Some(system) if System::owns(at) => system.read(at, size),
            _ => self.bus.read(at, size),
        }
    }
    fn store(&mut self, at: u32, size: u32, x: u32) -> Step<()> {
        match self.inside(at, size) {
            Some((true, b)) => {
                b.copy_from_slice(&x.to_le_bytes()[..size as usize]);
                Ok(())
            }
            Some(_) => Err(format!("write to read-only memory at {at:#010x}")),
            None => match &mut self.system {
                Some(system) if System::owns(at) => system.write(at, size, x),
                _ => self.bus.write(at, size, x),
            },
        }
    }
    fn word(&mut self, at: u32) -> Step<u32> {
        if !at.is_multiple_of(4) {
            return Err(format!("unaligned multiple load at {at:#010x}"));
        }
        self.load(at, 4)
    }
    fn set_word(&mut self, at: u32, x: u32) -> Step<()> {
        if !at.is_multiple_of(4) {
            return Err(format!("unaligned multiple store at {at:#010x}"));
        }
        self.store(at, 4, x)
    }

    fn set_nz(&mut self, x: u32) {
        self.n = x >> 31 != 0;
        self.z = x == 0;
    }
    fn condition(&self, code: u32) -> bool {
        let yes = match code >> 1 {
            0 => self.z,
            1 => self.c,
            2 => self.n,
            3 => self.v,
            4 => self.c && !self.z,
            5 => self.n == self.v,
            6 => self.n == self.v && !self.z,
            _ => return true,
        };
        yes != (code & 1 != 0)
    }
    /// Branch to an address that carries the Thumb bit.
    fn branch(&mut self, to: u32) -> Step<u32> {
        // 0xffffffff would be a call without a return: LR after a reset (PM0056 2.1.3).
        if to & 1 == 0 {
            return Err(format!("branch to Arm code at {to:#010x}"));
        }
        Ok(self.jump(to & !1))
    }
    fn jump(&mut self, to: u32) -> u32 {
        self.r[PC] = to;
        to
    }
    fn conditional(&mut self, yes: bool, to: u32) -> Op {
        Op {
            jump: yes.then(|| (self.jump(to), 1)),
            refused: !yes,
            ..plain(exactly(1))
        }
    }

    fn status(&self) -> u32 {
        let flags = [self.n, self.z, self.c, self.v];
        let flags = flags.iter().fold(0, |x, &f| x << 1 | u32::from(f)) << 28;
        let ipsr = self.system.as_ref().map_or(0, |s| s.ipsr);
        // DDI 0403E B1.4.2: the state of IT is in two parts, and T is always set.
        flags | (self.it & 3) << 25 | 1 << 24 | (self.it >> 2) << 10 | ipsr
    }

    /// Between two instructions: end or start of an exception (PM0056 2.3.7). Gives its cycles and
    /// the address of its handler, or of the program that goes on.
    /// Late arrivals during the entry are not modelled: they come as a preemption just after it.
    pub fn exceptions(&mut self) -> Step<Option<(Bounds, u32)>> {
        let Some(system) = &mut self.system else {
            return Ok(None);
        };
        let returns = self.r[PC] >= 0xffff_fff0;
        if returns {
            if system.ipsr == 0 || !matches!(self.r[PC] | 1, 0xffff_fff1 | 0xffff_fff9) {
                return Err(format!("wrong exception return {:#010x}", self.r[PC]));
            }
            system.leave();
        }
        let Some(n) = system.next() else {
            if !returns {
                return Ok(None);
            }
            let sp = self.r[SP];
            let mut frame = [0; 8];
            for (i, x) in frame.iter_mut().enumerate() {
                *x = self.word(sp + 4 * i as u32)?;
            }
            let [r0, r1, r2, r3, r12, lr, pc, psr] = frame;
            let main = self.r[PC] | 1 == 0xffff_fff9;
            self.r[..4].copy_from_slice(&[r0, r1, r2, r3]);
            (self.r[12], self.r[LR], self.r[PC]) = (r12, lr, pc);
            self.r[SP] = sp + if psr >> 9 & 1 != 0 { 36 } else { 32 };
            [self.n, self.z, self.c, self.v] = [31, 30, 29, 28].map(|i| psr >> i & 1 != 0);
            self.it = psr >> 25 & 3 | (psr >> 10 & 63) << 2;
            let system = self.system.as_mut().ok_or("no system")?;
            system.ipsr = psr & 511;
            if main != (system.ipsr == 0) {
                return Err("exception return to the wrong mode".into());
            }
            // DDI 0337E 5.7: the pop and the fetch overlap. As long as an entry, an estimate.
            return Ok(Some((between(10, 16), pc)));
        };
        let vector = system.vtor + 4 * n;
        let nested = system.ipsr != 0;
        let psr = self.status();
        let cost = if returns {
            // DDI 0337E 5.6. The high bound adds the wait states of the vector.
            self.r[LR] = self.r[PC] | 1;
            between(6, 12)
        } else {
            let r = self.r;
            // CCR.STKALIGN is 0 on this core (PM0056 4.4.7): no padding.
            let sp = r[SP].wrapping_sub(32);
            for (i, x) in [r[0], r[1], r[2], r[3], r[12], r[LR], r[PC], psr]
                .into_iter()
                .enumerate()
            {
                self.set_word(sp + 4 * i as u32, x)?;
            }
            self.r[SP] = sp;
            self.r[LR] = if nested { 0xffff_fff1 } else { 0xffff_fff9 };
            between(12, 18)
        };
        self.it = 0;
        let handler = self.word(vector)?;
        let system = self.system.as_mut().ok_or("no system")?;
        system.enter(n);
        system.asleep = false;
        Ok(Some((cost, self.branch(handler)?)))
    }
    pub fn hard_fault(&mut self) {
        if let Some(system) = &mut self.system {
            system.pend(HARD_FAULT);
        }
    }

    /// MRS, MSR of PRIMASK and the barriers (DDI 0403E B5.2 and A7.7). Cycles: DDI 0337E table 18-1.
    fn special(&mut self, i: u32, j: u32) -> Option<(Kind, Op)> {
        let system = self.system.as_mut()?;
        let sp = self.r[SP];
        match (i, j) {
            (0xf3ef, _) if j >> 12 == 8 && !bad(bits(j, 8, 4) as usize) => {
                self.r[bits(j, 8, 4) as usize] = match j & 255 {
                    5 => system.ipsr,
                    8 => sp,
                    16 => u32::from(system.primask),
                    _ => return None,
                };
                Some((("system", 0), plain(between(1, 2))))
            }
            (0xf380..=0xf38e, 0x8810) if i & 15 != 13 => {
                system.primask = self.r[(i & 15) as usize] & 1 != 0;
                Some((("system", 1), plain(between(1, 2))))
            }
            (0xf3bf, 0x8f4f | 0x8f5f) => Some((("system", 2), plain(between(1, 4)))),
            // Acts as a branch to the next instruction.
            (0xf3bf, 0x8f6f) => Some((
                ("system", 3),
                Op {
                    jump: Some((self.r[PC], 1)),
                    ..plain(exactly(1))
                },
            )),
            _ => None,
        }
    }

    /// The operations shared by all forms (A5.3.1 and A5.3.11).
    fn compute(
        &mut self,
        op: u32,
        flags: bool,
        [n, d]: [usize; 2],
        b: u32,
        carry: bool,
    ) -> Option<()> {
        let test = d == PC;
        if test && !(flags && matches!(op, 0 | 4 | 8 | 13)) {
            return None;
        }
        let a = self.r[n];
        if n == PC && !matches!(op, 2 | 3) {
            return None;
        }
        let a_or_zero = if n == PC { 0 } else { a };
        let logic = |x| (x, carry, None);
        let sum = |(x, c, v)| (x, c, Some(v));
        let (x, c, v) = match op {
            0 => logic(a & b),
            1 => logic(a & !b),
            2 => logic(a_or_zero | b),
            3 => logic(a_or_zero | !b),
            4 => logic(a ^ b),
            8 => sum(add(a, b, false)),
            10 => sum(add(a, b, self.c)),
            11 => sum(add(a, !b, self.c)),
            13 => sum(add(a, !b, true)),
            14 => sum(add(!a, b, true)),
            _ => return None,
        };
        if flags {
            self.set_nz(x);
            self.c = c;
            self.v = v.unwrap_or(self.v);
        }
        if !test {
            self.r[d] = x;
        }
        Some(())
    }

    #[allow(clippy::too_many_arguments)]
    /// One load or store. `form`: 0 immediate, 1 register, 2 base update.
    fn single(
        &mut self,
        at: u32,
        size: u32,
        sign: bool,
        load: bool,
        t: usize,
        form: u32,
        address: u16,
    ) -> Step<Op> {
        let split = if at.is_multiple_of(size) {
            0
        } else if size == 4 && at % 2 == 1 {
            2
        } else {
            1
        };
        if !load {
            if t == PC {
                return Err("store of the program counter".into());
            }
            self.store(at, size, self.r[t])?;
            // 18.3: one cycle with an immediate, the write buffer hides the rest. Table 18-1: two.
            return Ok(Op {
                overlaps: (form != 2).then_some(address),
                ..plain(between(if form == 1 { 2 } else { 1 }, 2 + split))
            });
        }
        let mut x = self.load(at, size)?;
        if sign {
            x = signed(x, 8 * size);
        }
        // 18.3: with a base update, one cycle before some instructions.
        let low = if form == 2 { 1 } else { 2 };
        let mut op = plain(between(low + split, 2 + split));
        if self.in_flash(at) {
            op.flash = Some((at & !3, if (at % 4) + size > 4 { 2 } else { 1 }));
        }
        if t == PC {
            if size != 4 {
                return Err("memory hint".into());
            }
            // 18.3: at least five cycles.
            op.cost = exactly(2 + split);
            op.jump = Some((self.branch(x)?, 3));
        } else {
            self.r[t] = x;
            if form != 2 {
                op.loads = Some(t as u8);
                op.overlaps = Some(address);
            }
        }
        Ok(op)
    }

    /// Load or store of a register list. Returns the address after the list.
    fn multiple(&mut self, start: u32, list: u32, load: bool) -> Step<Op> {
        let count = list.count_ones();
        if count == 0 || list & 1 << SP != 0 || (!load && list & 1 << PC != 0) {
            return Err("bad register list".into());
        }
        let mut at = start;
        // Table 18-1: 1 + N. The example of 18.3 counts one more for a load.
        let words = u64::from(count);
        let mut op = plain(between(1 + words, 1 + words + u64::from(load)));
        for i in (0..16).filter(|i| list >> i & 1 != 0) {
            if !load {
                self.set_word(at, self.r[i])?;
            } else {
                let x = self.word(at)?;
                if i == PC {
                    op.jump = Some((self.branch(x)?, 2));
                } else {
                    self.r[i] = x;
                }
            }
            at += 4;
        }
        if load && self.in_flash(start) {
            op.flash = Some((start, words));
        }
        Ok(op)
    }

    /// Run one instruction. Returns its size, what it is and what it did.
    pub fn step(&mut self) -> Step<(u32, Kind, Op)> {
        let pc = self.r[PC];
        let first = self.load(pc, 2)?;
        let size = if first >> 11 >= 0b11101 { 4 } else { 2 };
        let second = if size == 4 { self.load(pc + 2, 2)? } else { 0 };
        let inside = self.it & 15 != 0;
        if inside {
            let run = self.condition(self.it >> 4);
            self.it = if self.it & 7 == 0 {
                0
            } else {
                self.it & 0xe0 | self.it << 1 & 0x1f
            };
            if !run {
                self.r[PC] = pc + size;
                let branch = first == 0x4770
                    || first >> 11 == 28
                    || (first >> 11 == 30 && second >> 15 == 1);
                let op = Op {
                    refused: branch,
                    ..plain(exactly(1))
                };
                return Ok((size, ("skipped", 0), op));
            }
        }
        self.r[PC] = pc + size;
        let done = if size == 2 {
            self.short(pc, first, inside)
        } else {
            self.long(pc, first, second)
        };
        let unknown = || {
            Err(if size == 2 {
                format!("unknown instruction {first:04x}")
            } else {
                format!("unknown instruction {first:04x} {second:04x}")
            })
        };
        let (kind, op) = done?.map_or_else(unknown, Ok)?;
        Ok((size, kind, op))
    }

    /// 16-bit instructions (A5.2).
    fn short(&mut self, pc: u32, i: u32, inside: bool) -> Step<Option<(Kind, Op)>> {
        let flags = !inside;
        let one = plain(exactly(1));
        let r = |low| bits(i, low, 3) as usize;
        let done = match i >> 11 {
            0..=2 => {
                let (x, c) = shift_immediate(self.r[r(3)], i >> 11, bits(i, 6, 5), self.c);
                self.r[r(0)] = x;
                if flags {
                    self.set_nz(x);
                    self.c = c;
                }
                (("shift", i >> 11), one)
            }
            3 => {
                let b = bits(i, 6, 3);
                let b = if i & 1 << 10 == 0 {
                    self.r[b as usize]
                } else {
                    b
                };
                let op = if i & 1 << 9 == 0 { 8 } else { 13 };
                self.compute(op, flags, [r(3), r(0)], b, self.c);
                (("add3", bits(i, 9, 2)), one)
            }
            4..=7 => {
                let (d, b) = (r(8), i & 255);
                let (op, target) = [(2, d), (13, PC), (8, d), (13, d)][(i >> 11) as usize - 4];
                let from = if op == 2 { PC } else { d };
                self.compute(op, flags || target == PC, [from, target], b, self.c);
                (("imm8", i >> 11), one)
            }
            8 if i & 1 << 10 == 0 => {
                let (m, d) = (r(3), r(0));
                let (a, b, op) = (self.r[d], self.r[m], bits(i, 6, 4));
                match op {
                    2 | 3 | 4 | 7 => {
                        let kind = [0, 0, 0, 1, 2, 0, 0, 3][op as usize];
                        let (x, c) = shift(a, kind, b & 255, self.c);
                        self.r[d] = x;
                        if flags {
                            self.set_nz(x);
                            self.c = c;
                        }
                    }
                    9 => {
                        self.compute(14, flags, [m, d], 0, self.c);
                    }
                    13 => {
                        self.r[d] = a.wrapping_mul(b);
                        if flags {
                            self.set_nz(self.r[d]);
                        }
                    }
                    _ => {
                        let test = matches!(op, 8 | 10 | 11);
                        let same = [0, 4, 0, 0, 0, 10, 11, 0, 0, 0, 13, 8, 2, 0, 1, 3][op as usize];
                        let from = if op == 15 { PC } else { d };
                        let to = if test { PC } else { d };
                        self.compute(same, flags || test, [from, to], b, self.c);
                    }
                }
                (("data16", op), one)
            }
            8 => {
                let m = bits(i, 3, 4) as usize;
                let d = (i & 7 | i >> 4 & 8) as usize;
                let read =
                    |cpu: &Self, x: usize| cpu.r[x].wrapping_add(if x == PC { 2 } else { 0 });
                let b = read(self, m);
                match bits(i, 8, 2) {
                    3 if i & 7 == 0 && m != PC => {
                        let link = i & 1 << 7 != 0;
                        let to = self.branch(b)?;
                        if link {
                            self.r[LR] = pc + 2 | 1;
                        }
                        // Table 18-1 note a, and 1.5: a return with BX LR is faster.
                        let reload = if m == LR && !link { 1 } else { 2 };
                        let op = Op {
                            jump: Some((to, reload)),
                            ..one
                        };
                        return Ok(Some((("bx", i >> 7 & 1), op)));
                    }
                    1 if d != PC && m != PC => {
                        self.compute(13, true, [d, PC], b, self.c);
                    }
                    op @ (0 | 2) => {
                        let x = if op == 2 {
                            b
                        } else {
                            read(self, d).wrapping_add(b)
                        };
                        if d == PC {
                            let op = Op {
                                jump: Some((self.jump(x & !1), 2)),
                                ..one
                            };
                            return Ok(Some((("high to pc", 0), op)));
                        }
                        self.r[d] = x;
                    }
                    _ => return Ok(None),
                }
                (("high", bits(i, 8, 2)), one)
            }
            9 => {
                let at = (pc + 4 & !3) + 4 * (i & 255);
                let op = self.single(at, 4, false, true, r(8), 0, 0)?;
                (("load literal", 0), op)
            }
            10 | 11 => {
                let op = bits(i, 9, 3);
                let at = self.r[r(3)].wrapping_add(self.r[r(6)]);
                let (size, sign) =
                    [(4, false), (2, false), (1, false), (1, true)][(op & 3) as usize];
                let (load, sign) = (op >= 3, sign || op == 7);
                let size = if op == 7 { 2 } else { size };
                let used = 1 << r(3) | 1 << r(6);
                let op_ = self.single(at, size, sign, load, r(0), 1, used)?;
                (("memory register", op), op_)
            }
            12..=17 => {
                let size = [4, 1, 2][(i >> 12) as usize - 6];
                let at = self.r[r(3)].wrapping_add(size * bits(i, 6, 5));
                let load = i & 1 << 11 != 0;
                let op = self.single(at, size, false, load, r(0), 0, 1 << r(3))?;
                (("memory immediate", i >> 11), op)
            }
            18 | 19 => {
                let at = self.r[SP].wrapping_add(4 * (i & 255));
                let load = i & 1 << 11 != 0;
                let op = self.single(at, 4, false, load, r(8), 0, 1 << SP)?;
                (("memory stack", i >> 11), op)
            }
            20 | 21 => {
                let base = if i >> 11 == 20 {
                    pc + 4 & !3
                } else {
                    self.r[SP]
                };
                self.r[r(8)] = base.wrapping_add(4 * (i & 255));
                (("address", i >> 11), one)
            }
            22 | 23 => return self.miscellaneous(pc, i),
            24 | 25 => {
                let (n, load, list) = (r(8), i & 1 << 11 != 0, i & 255);
                let start = self.r[n];
                if !load && list & 1 << n != 0 && list & ((1 << n) - 1) != 0 {
                    return Ok(None);
                }
                let op = self.multiple(start, list, load)?;
                if !load || list & 1 << n == 0 {
                    self.r[n] = start.wrapping_add(4 * list.count_ones());
                }
                (("multiple", i >> 11), op)
            }
            26 | 27 if bits(i, 8, 4) < 14 => {
                let to = (pc + 4).wrapping_add(signed(i & 255, 8) << 1);
                let yes = self.condition(bits(i, 8, 4));
                (("branch if", 0), self.conditional(yes, to))
            }
            28 => {
                let to = (pc + 4).wrapping_add(signed(i & 0x7ff, 11) << 1);
                (("branch", 0), self.conditional(true, to))
            }
            _ => return Ok(None),
        };
        Ok(Some(done))
    }

    /// A5.2.5.
    fn miscellaneous(&mut self, pc: u32, i: u32) -> Step<Option<(Kind, Op)>> {
        let one = plain(exactly(1));
        let (m, d) = (bits(i, 3, 3) as usize, bits(i, 0, 3) as usize);
        let x = self.r[m];
        Ok(Some(match bits(i, 8, 4) {
            0 => {
                let by = 4 * (i & 127);
                let sp = self.r[SP];
                self.r[SP] = if i & 128 == 0 {
                    sp.wrapping_add(by)
                } else {
                    sp.wrapping_sub(by)
                };
                (("move stack", i >> 7 & 1), one)
            }
            1 | 3 | 9 | 11 => {
                let to = pc + 4 + 2 * (bits(i, 3, 5) | i >> 4 & 32);
                let yes = (self.r[d] != 0) == (i & 1 << 11 != 0);
                (("branch zero", i >> 11 & 1), self.conditional(yes, to))
            }
            2 => {
                self.r[d] = extend(x, i >> 6 & 3);
                (("extend", i >> 6 & 3), one)
            }
            4 | 5 => {
                let list = i & 255 | (i >> 8 & 1) << LR;
                let start = self.r[SP].wrapping_sub(4 * list.count_ones());
                let op = self.multiple(start, list, false)?;
                self.r[SP] = start;
                (("push", 0), op)
            }
            10 => {
                self.r[d] = match i >> 6 & 3 {
                    0 => x.swap_bytes(),
                    1 => x.swap_bytes().rotate_right(16),
                    3 => signed(x.swap_bytes() >> 16, 16),
                    _ => return Ok(None),
                };
                (("reverse", i >> 6 & 3), one)
            }
            12 | 13 => {
                let list = i & 255 | (i >> 8 & 1) << PC;
                let start = self.r[SP];
                self.r[SP] = start.wrapping_add(4 * list.count_ones());
                (("pop", i >> 8 & 1), self.multiple(start, list, true)?)
            }
            // Table 18-1 note d: IT and NOP can take no time.
            15 if i & 15 != 0 => {
                if self.it & 15 != 0 {
                    return Ok(None);
                }
                self.it = i & 255;
                (("if then", 0), plain(between(0, 1)))
            }
            6 if self.system.is_some() && matches!(i, 0xb662 | 0xb672) => {
                let system = self.system.as_mut().ok_or("no system")?;
                system.primask = i == 0xb672;
                (("system", 4), plain(between(1, 2)))
            }
            15 if self.system.is_some() && i == 0xbf30 => {
                let system = self.system.as_mut().ok_or("no system")?;
                system.asleep = true;
                (("system", 5), one)
            }
            15 if matches!(i, 0xbf00 | 0xbf10) => (("nop", 0), plain(between(0, 1))),
            _ => return Ok(None),
        }))
    }

    /// 32-bit instructions (A5.3).
    fn long(&mut self, pc: u32, i: u32, j: u32) -> Step<Option<(Kind, Op)>> {
        let one = plain(exactly(1));
        let n = (i & 15) as usize;
        let d = bits(j, 8, 4) as usize;
        let m = (j & 15) as usize;
        Ok(match (bits(i, 11, 2), bits(i, 4, 7)) {
            (1, k) if k >> 5 == 0 && k & 4 == 0 => self.long_multiple(i, j)?,
            (1, k) if k >> 5 == 0 => self.double(pc, i, j)?,
            (1, k) if k >> 5 == 1 => {
                let (op, flags) = (bits(i, 5, 4), i & 16 != 0);
                if j & 1 << 15 != 0 || bad(m) {
                    return Ok(None);
                }
                let amount = bits(j, 12, 3) << 2 | bits(j, 6, 2);
                let kind = bits(j, 4, 2);
                let (b, carry) = shift_immediate(self.r[m], kind, amount, self.c);
                self.compute(op, flags, [n, d], b, carry).map(|()| {
                    (
                        ("data shifted", op << 3 | kind << 1 | u32::from(flags)),
                        one,
                    )
                })
            }
            (2, _) if j & 1 << 15 != 0 => match self.special(i, j) {
                None => self.long_branch(pc, i, j),
                done => done,
            },
            (2, k) if k & 32 == 0 => {
                let (op, flags) = (bits(i, 5, 4), i & 16 != 0);
                let (b, carry) = self.expand(i, j)?;
                self.compute(op, flags, [n, d], b, carry)
                    .map(|()| (("data immediate", op << 1 | u32::from(flags)), one))
            }
            (2, _) => self.plain_immediate(pc, i, j).map(|k| (k, one)),
            (3, k) if k >> 5 == 0 => self.long_single(pc, i, j)?,
            (3, k) if k >> 4 == 2 => {
                if j >> 12 != 15 || bad(d) || bad(m) {
                    return Ok(None);
                }
                let (a, b) = (self.r[n], self.r[m]);
                let kind = match (k & 15, bits(j, 4, 4)) {
                    (k @ 0..=7, 0) if !bad(n) => {
                        let (x, c) = shift(a, k >> 1, b & 255, self.c);
                        self.r[d] = x;
                        if k & 1 != 0 {
                            self.set_nz(x);
                            self.c = c;
                        }
                        ("shift register", k)
                    }
                    (k @ (0 | 1 | 4 | 5), rotate @ 8..=11) if n == PC => {
                        let x = b.rotate_right(8 * (rotate & 3));
                        let kind = [0, 2, 0, 0, 1, 3][k as usize];
                        self.r[d] = extend(x, kind);
                        ("extend long", kind)
                    }
                    (9, 10) if n == m => {
                        self.r[d] = b.reverse_bits();
                        ("reverse bits", 0)
                    }
                    (9, 8) if n == m => {
                        self.r[d] = b.swap_bytes();
                        ("reverse long", 0)
                    }
                    (9, 9) if n == m => {
                        self.r[d] = b.swap_bytes().rotate_right(16);
                        ("reverse long", 1)
                    }
                    (9, 11) if n == m => {
                        self.r[d] = signed(b.swap_bytes() >> 16, 16);
                        ("reverse long", 3)
                    }
                    (11, 8) if n == m => {
                        self.r[d] = b.leading_zeros();
                        ("leading zeros", 0)
                    }
                    _ => return Ok(None),
                };
                Some((kind, one))
            }
            (3, k) if k >> 4 == 3 => self.multiply(k & 15, i, j),
            _ => None,
        })
    }

    /// ThumbExpandImm_C (A5.3.2).
    fn expand(&self, i: u32, j: u32) -> Step<(u32, bool)> {
        let x = bits(i, 10, 1) << 11 | bits(j, 12, 3) << 8 | j & 255;
        let byte = x & 255;
        if x >> 10 != 0 {
            let x = (128 | x & 127).rotate_right(x >> 7);
            return Ok((x, x >> 31 != 0));
        }
        if x >> 8 != 0 && byte == 0 {
            return Err("unpredictable immediate".into());
        }
        let times = [1, 0x0001_0001, 0x0100_0100, 0x0101_0101][(x >> 8) as usize];
        Ok((byte * times, self.c))
    }

    /// A5.3.3.
    fn plain_immediate(&mut self, pc: u32, i: u32, j: u32) -> Option<Kind> {
        let (n, d) = ((i & 15) as usize, bits(j, 8, 4) as usize);
        let op = bits(i, 4, 5);
        let imm12 = bits(i, 10, 1) << 11 | bits(j, 12, 3) << 8 | j & 255;
        let base = if n == PC { pc + 4 & !3 } else { self.r[n] };
        let imm16 = i << 12 & 0xf000 | imm12;
        let low = bits(j, 12, 3) << 2 | bits(j, 6, 2);
        let high = j & 31;
        if d == PC || (op > 10 && d == SP) {
            return None;
        }
        self.r[d] = match op {
            0 => base.wrapping_add(imm12),
            10 => base.wrapping_sub(imm12),
            4 => imm16,
            12 => self.r[d] & 0xffff | imm16 << 16,
            // SSAT. The sticky flag Q is not kept: its only reader, MRS, is refused. Shift 0 with ASR is not a Cortex-M3 form.
            16 if !bad(n) => saturate((base << low) as i32, high),
            18 if !bad(n) && low != 0 => saturate(base as i32 >> low, high),
            20 | 28 if !bad(n) && low + high < 32 => {
                let x = base >> low;
                if op == 20 {
                    signed(x, high + 1)
                } else {
                    x & (u32::MAX >> (31 - high))
                }
            }
            22 if high >= low && n != SP => {
                let mask = u32::MAX >> (31 - (high - low)) << low;
                let source = if n == PC { 0 } else { self.r[n] };
                self.r[d] & !mask | source << low & mask
            }
            _ => return None,
        };
        Some(("plain immediate", op << 1 | u32::from(n == PC)))
    }

    /// A5.3.4.
    fn long_branch(&mut self, pc: u32, i: u32, j: u32) -> Option<(Kind, Op)> {
        let sign = bits(i, 10, 1);
        let (j1, j2) = (bits(j, 13, 1), bits(j, 11, 1));
        let to = |x: u32, size| (pc + 4).wrapping_add(signed(x, size) << 1);
        if j & 1 << 12 == 0 {
            let code = bits(i, 6, 4);
            if j & 1 << 14 != 0 || code >= 14 {
                return None;
            }
            let x = sign << 19 | j2 << 18 | j1 << 17 | (i & 63) << 11 | j & 0x7ff;
            let yes = self.condition(code);
            return Some((("branch if", 1), self.conditional(yes, to(x, 20))));
        }
        let (i1, i2) = (1 ^ j1 ^ sign, 1 ^ j2 ^ sign);
        let x = sign << 23 | i1 << 22 | i2 << 21 | (i & 0x3ff) << 11 | j & 0x7ff;
        let link = j & 1 << 14 != 0;
        if link {
            self.r[LR] = pc + 4 | 1;
        }
        let op = self.conditional(true, to(x, 24));
        Some((("branch", if link { 2 } else { 1 }), op))
    }

    /// A5.3.5.
    fn long_multiple(&mut self, i: u32, j: u32) -> Step<Option<(Kind, Op)>> {
        let n = (i & 15) as usize;
        let (load, update) = (i & 16 != 0, i & 32 != 0);
        let size = 4 * j.count_ones();
        let (start, end) = match bits(i, 7, 2) {
            1 => (self.r[n], self.r[n].wrapping_add(size)),
            2 => (self.r[n].wrapping_sub(size), self.r[n].wrapping_sub(size)),
            _ => return Ok(None),
        };
        if n == PC || size < 8 || (update && j >> n & 1 != 0) || j >> LR == 3 {
            return Ok(None);
        }
        let op = self.multiple(start, j, load)?;
        if update {
            self.r[n] = end;
        }
        Ok(Some((("multiple long", bits(i, 4, 5)), op)))
    }

    /// A5.3.6: pairs of words and table branches.
    fn double(&mut self, pc: u32, i: u32, j: u32) -> Step<Option<(Kind, Op)>> {
        let (n, t, t2) = (
            (i & 15) as usize,
            (j >> 12) as usize,
            bits(j, 8, 4) as usize,
        );
        let (before, up, update, load) = (i & 256 != 0, i & 128 != 0, i & 32 != 0, i & 16 != 0);
        if i & 0xfff0 == 0xe8d0 && j & 0xffe0 == 0xf000 {
            let m = (j & 15) as usize;
            if bad(m) {
                return Ok(None);
            }
            let wide = j >> 4 & 1;
            let base = if n == PC { pc + 4 } else { self.r[n] };
            let at = base.wrapping_add(self.r[m] << wide);
            let by = self.load(at, 1 << wide)?;
            // 18.3: at least six cycles. Table 18-1: 4 + P.
            let op = Op {
                flash: self.in_flash(at).then_some((at & !3, 1)),
                jump: Some((self.jump(pc + 4 + 2 * by), 3)),
                ..plain(between(3, 4))
            };
            return Ok(Some((("table branch", wide), op)));
        }
        if !before && !update {
            return Ok(None);
        }
        if bad(t) || bad(t2) || (load && t == t2) || (update && (n == t || n == t2)) {
            return Ok(None);
        }
        if n == PC && (!load || update) {
            return Ok(None);
        }
        let base = if n == PC { pc + 4 & !3 } else { self.r[n] };
        let by = 4 * (j & 255);
        let moved = if up {
            base.wrapping_add(by)
        } else {
            base.wrapping_sub(by)
        };
        let at = if before { moved } else { base };
        let mut op = plain(exactly(3));
        if load {
            (self.r[t], self.r[t2]) = (self.word(at)?, self.word(at.wrapping_add(4))?);
            op.flash = self.in_flash(at).then_some((at, 2));
        } else {
            self.set_word(at, self.r[t])?;
            self.set_word(at.wrapping_add(4), self.r[t2])?;
        }
        if update {
            self.r[n] = moved;
        }
        let form = u32::from(before) << 2 | u32::from(update) << 1 | u32::from(load);
        Ok(Some((("double", form), op)))
    }

    /// A5.3.7 to A5.3.10.
    fn long_single(&mut self, pc: u32, i: u32, j: u32) -> Step<Option<(Kind, Op)>> {
        let (n, t) = ((i & 15) as usize, (j >> 12) as usize);
        let (sign, load, size) = (i & 256 != 0, i & 16 != 0, 1 << bits(i, 5, 2));
        if size > 4 || (sign && (!load || size == 4)) {
            return Ok(None);
        }
        let base = self.r[n];
        let (at, form, used, updated) = if n == PC {
            if !load {
                return Ok(None);
            }
            let base = pc + 4 & !3;
            let by = j & 0xfff;
            let at = if i & 128 != 0 {
                base.wrapping_add(by)
            } else {
                base.wrapping_sub(by)
            };
            (at, 0, 0, None)
        } else if i & 128 != 0 {
            (base.wrapping_add(j & 0xfff), 0, 1 << n, None)
        } else if j & 1 << 11 != 0 {
            let (before, up, update) = (j & 1 << 10 != 0, j & 512 != 0, j & 256 != 0);
            if (!before && !update) || (before && up && !update) || (update && n == t) {
                return Ok(None);
            }
            let by = j & 255;
            let moved = if up {
                base.wrapping_add(by)
            } else {
                base.wrapping_sub(by)
            };
            let at = if before { moved } else { base };
            let form = if update { 2 } else { 0 };
            (at, form, 1 << n, update.then_some(moved))
        } else {
            let m = (j & 15) as usize;
            if bits(j, 6, 5) != 0 || bad(m) {
                return Ok(None);
            }
            let at = base.wrapping_add(self.r[m] << bits(j, 4, 2));
            (at, 1, 1 << n | 1 << m, None)
        };
        let op = self.single(at, size, sign, load, t, form, used)?;
        if let Some(x) = updated {
            self.r[n] = x;
        }
        let form = if n == PC { 3 } else { form };
        let before = u32::from(form == 2 && j & 1 << 10 != 0);
        Ok(Some((
            ("memory long", bits(i, 4, 5) << 3 | before << 2 | form),
            op,
        )))
    }

    /// A5.3.16 and A5.3.17.
    fn multiply(&mut self, k: u32, i: u32, j: u32) -> Option<(Kind, Op)> {
        let (n, m) = ((i & 15) as usize, (j & 15) as usize);
        let (a, d) = ((j >> 12) as usize, bits(j, 8, 4) as usize);
        if bad(n) || bad(m) || bad(d) || a == SP {
            return None;
        }
        let (x, y) = (self.r[n], self.r[m]);
        let op = bits(j, 4, 4);
        let kind = ("multiply", k << 5 | op << 1 | u32::from(a == PC));
        if k == 0 {
            let product = x.wrapping_mul(y);
            self.r[d] = match (op, a) {
                (0, PC) => product,
                (0, _) => self.r[a].wrapping_add(product),
                (1, a) if a != PC => self.r[a].wrapping_sub(product),
                _ => return None,
            };
            return Some((kind, plain(exactly(if a == PC { 1 } else { 2 }))));
        }
        if let (9 | 11, 15, PC) = (k, op, a) {
            let (small, quotient) = if k == 9 {
                let (x, y) = (x as i32, y as i32);
                let quotient = if y == 0 { 0 } else { x.wrapping_div(y) };
                (y.unsigned_abs() > x.unsigned_abs(), quotient as u32)
            } else {
                (y > x, x.checked_div(y).unwrap_or(0))
            };
            self.r[d] = quotient;
            // Note e: the minimum is only for these cases, the rest is not documented.
            let high = if small || y == 0 { 2 } else { 12 };
            return Some((kind, plain(between(2, high))));
        }
        if op != 0 || a == PC || a == d {
            return None;
        }
        let wide = match k {
            8 | 12 => (i64::from(x as i32) * i64::from(y as i32)) as u64,
            10 | 14 => u64::from(x) * u64::from(y),
            _ => return None,
        };
        let size = |x: u32| {
            if k & 2 == 0 {
                (x as i32).unsigned_abs()
            } else {
                x
            }
        };
        // Note c: 3 to 5 cycles, one more to accumulate and again one more if signed. It ends
        // early under 64K, how early is not documented: one cycle is gained at least.
        let early = u64::from(size(x) < 1 << 16 && size(y) < 1 << 16);
        let (sum, low, high) = match k {
            12 => (wide, 4, 7),
            14 => (wide, 4, 6),
            _ => (0, 3, 5),
        };
        let total = if sum == 0 && k < 12 {
            wide
        } else {
            wide.wrapping_add(u64::from(self.r[d]) << 32 | u64::from(self.r[a]))
        };
        (self.r[a], self.r[d]) = (total as u32, (total >> 32) as u32);
        Some((kind, plain(between(low, high - early))))
    }
}

/// 0 signed halfword, 1 signed byte, 2 unsigned halfword, 3 unsigned byte.
fn extend(x: u32, kind: u32) -> u32 {
    match kind {
        0 => signed(x, 16),
        1 => signed(x, 8),
        2 => x & 0xffff,
        _ => x & 255,
    }
}
