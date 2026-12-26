#![forbid(unsafe_code)]
#![allow(clippy::precedence)]
//! Runs a Cortex-M3 program on the PC and counts its cycles, see README.md.
pub mod clock;
pub mod cpu;
pub mod elf;
pub mod system;

pub use clock::Bounds;
use clock::Clock;
use cpu::{Cpu, Kind, RAM};
use elf::{Function, Segment};
use std::collections::{BTreeSet, HashMap};

/// Wait states of the STM32F103 flash at 72 MHz.
pub const WAIT: u64 = 2;
/// Clock of the board in Hz.
pub const CPU_HZ: u64 = 72_000_000;
const END: u32 = 0xffff_fffe;

#[derive(Clone, Default)]
pub struct Part {
    pub name: String,
    pub calls: u64,
    /// Without the functions it calls.
    pub own: Bounds,
}

#[derive(Default)]
pub struct Run {
    /// r0 to r3 at the end.
    pub registers: [u32; 4],
    pub cycles: Bounds,
    /// Cycles inside the watched function, with the functions it calls.
    pub watched: Bounds,
    pub instructions: u64,
    /// For each label of `Machine::label`, inside the watched function if there is one.
    pub labels: Vec<Bounds>,
    /// Largest stack in bytes.
    pub stack: u32,
}

pub struct Machine {
    cpu: Cpu,
    functions: Vec<Function>,
    /// Same order as `functions`, summed over all calls. The last one has no name.
    parts: Vec<Part>,
    kinds: BTreeSet<Kind>,
    watched: Option<u32>,
    labels: HashMap<u32, usize>,
    names: usize,
    /// Wait states of the flash.
    pub wait: u64,
    /// Largest number of instructions in one call.
    pub limit: u64,
    ram: (u32, u32),
}

impl Machine {
    /// `ram`: bytes for the prepared data and the stack, separate from the data of the program.
    pub fn load(file: &[u8], ram: u32) -> Result<Self, String> {
        let elf = elf::parse(file)?;
        let mut memory = elf.segments;
        // After the data of the program, which may also be at the start of the RAM.
        let after = |s: &Segment| s.base.checked_add(s.data.len() as u32 + 8);
        let ends = memory.iter().map(after).collect::<Option<Vec<_>>>();
        let base = ends
            .ok_or("segment too high")?
            .into_iter()
            .fold(RAM, u32::max);
        let base = base.next_multiple_of(8);
        let ram = ram.next_multiple_of(8);
        let top = base.checked_add(ram).ok_or("no room for the RAM")?;
        memory.push(Segment {
            base,
            data: vec![0; ram as usize],
            writable: true,
        });
        let name = |f: &Function| Part {
            name: f.name.clone(),
            ..Part::default()
        };
        let mut parts: Vec<_> = elf.functions.iter().map(name).collect();
        parts.push(Part {
            name: "(no name)".into(),
            ..Part::default()
        });
        Ok(Self {
            cpu: Cpu::new(memory),
            functions: elf.functions,
            parts,
            kinds: BTreeSet::new(),
            watched: None,
            labels: HashMap::new(),
            names: 0,
            wait: WAIT,
            limit: 100_000_000,
            ram: (base, top),
        })
    }

    fn address(&self, name: &str) -> Result<u32, String> {
        let found = self.functions.iter().find(|f| f.name == name);
        found
            .map(|f| f.start)
            .ok_or_else(|| format!("no function {name} in this program (stripped?)"))
    }
    /// Reserve RAM for prepared data.
    pub fn reserve(&mut self, size: u32) -> Result<u32, String> {
        let at = self.ram.0;
        let end = at
            .checked_add(size)
            .and_then(|x| x.checked_next_multiple_of(8));
        self.ram.0 = end.filter(|&x| x <= self.ram.1).ok_or("not enough RAM")?;
        Ok(at)
    }
    pub fn write(&mut self, at: u32, words: &[u32]) -> Result<(), String> {
        let to = self.cpu.bytes(at, 4 * words.len() as u32, true)?;
        for (to, x) in to.as_chunks_mut::<4>().0.iter_mut().zip(words) {
            *to = x.to_le_bytes();
        }
        Ok(())
    }
    pub fn read(&mut self, at: u32, count: u32) -> Result<Vec<u32>, String> {
        let from = self.cpu.bytes(at, 4 * count, false)?;
        let words = from.as_chunks::<4>().0;
        Ok(words.iter().map(|&b| u32::from_le_bytes(b)).collect())
    }
    /// Also count this function alone, with what it calls.
    pub fn watch(&mut self, name: &str) -> Result<(), String> {
        self.watched = Some(self.address(name)?);
        Ok(())
    }
    /// Sum the cycles of instructions by label, from 0. An address without a label counts for
    /// the label that called it, or else for one more label at the end.
    pub fn label(&mut self, labels: HashMap<u32, usize>) {
        self.names = labels.values().max().map_or(0, |x| x + 1);
        self.labels = labels;
    }
    pub fn parts(&self) -> &[Part] {
        &self.parts
    }
    pub fn clear_parts(&mut self) {
        for part in &mut self.parts {
            (part.calls, part.own) = (0, Bounds::default());
        }
    }
    /// All kinds of instructions that ran.
    pub fn kinds(&self) -> &BTreeSet<Kind> {
        &self.kinds
    }

    fn function(&self, pc: u32) -> usize {
        let next = self.functions.partition_point(|f| f.start <= pc);
        let inside = |&i: &usize| pc - self.functions[i].start < self.functions[i].size;
        next.checked_sub(1)
            .filter(inside)
            .unwrap_or(self.functions.len())
    }

    /// Call a function with up to four registers. Memory stays between calls.
    pub fn call(&mut self, name: &str, arguments: &[u32]) -> Result<Run, String> {
        let start = self.address(name)?;
        if arguments.len() > 4 {
            return Err("more than four registers".into());
        }
        let top = self.ram.1;
        self.cpu.r[..arguments.len()].copy_from_slice(arguments);
        self.cpu.r[13] = top;
        self.cpu.r[14] = END | 1;
        self.cpu.r[15] = start;
        self.cpu.leave_block();
        let mut clock = Clock::new(self.wait, start);
        let mut run = Run::default();
        let mut now = Bounds::default();
        let mut lowest = top;
        let mut entered: Option<(u32, u32, Bounds)> = None;
        let mut part = (0, 0, 0);
        run.labels = vec![Bounds::default(); self.names + 1];
        // Calls in progress: return address, stack, label of the caller.
        let mut callers: Vec<(u32, u32, usize)> = vec![];
        while self.cpu.r[15] != END {
            let pc = self.cpu.r[15];
            if !(part.0..part.1).contains(&pc) {
                let i = self.function(pc);
                let f = self.functions.get(i);
                part = f.map_or((pc, pc + 2, i), |f| {
                    (f.start, f.start.saturating_add(f.size), i)
                });
            }
            if pc == part.0 {
                self.parts[part.2].calls += 1;
            }
            let (sp, lr) = (self.cpu.r[13], self.cpu.r[14]);
            if self.watched == Some(pc) && entered.is_none() {
                entered = Some((lr & !1, sp, now));
            }
            while callers.last().is_some_and(|c| c.0 == pc && sp >= c.1) {
                callers.pop();
            }
            let caller = callers.last().map_or(self.names, |c| c.2);
            let label = self.labels.get(&pc).copied().unwrap_or(caller);
            let inside = self.watched.is_none() || entered.is_some();
            let place =
                |parts: &[Part], e: &str| format!("{e}, at {pc:#010x} in {}", parts[part.2].name);
            let done = self.cpu.step();
            let (size, kind, op) = done.map_err(|e| place(&self.parts, &e))?;
            clock.step(pc, size, &op);
            let after = clock.now();
            self.parts[part.2].own += after - now;
            if inside {
                run.labels[label] += after - now;
            }
            if matches!(kind, ("branch", 2) | ("bx", 1)) {
                callers.push((self.cpu.r[14] & !1, sp, label));
            }
            now = after;
            self.kinds.insert(kind);
            run.instructions += 1;
            let sp = self.cpu.r[13];
            lowest = lowest.min(sp);
            if sp < self.ram.0 || sp > top {
                return Err(place(&self.parts, "stack out of its memory"));
            }
            if let Some((back, stack, since)) = entered {
                if self.cpu.r[15] == back && sp == stack {
                    run.watched += now - since;
                    entered = None;
                }
            }
            if run.instructions >= self.limit {
                return Err(place(&self.parts, "no end"));
            }
        }
        if self.cpu.r[13] != top {
            return Err(format!("{name} does not restore the stack"));
        }
        run.registers.copy_from_slice(&self.cpu.r[..4]);
        run.cycles = now;
        run.stack = top - lowest;
        Ok(run)
    }
}
