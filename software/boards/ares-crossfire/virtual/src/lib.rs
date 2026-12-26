#![forbid(unsafe_code)]
#![allow(clippy::precedence)]
//! Runs the compiled image of the board on the PC, on a model of the STM32F103 made from its
//! manuals. See README.md for what is modelled and what is not.
pub mod chip;
pub mod clocks;
pub mod i2c;
pub mod pins;
pub mod raw;
pub mod sensor;
pub mod serial;
pub mod timer;

use chip::{Chip, PADS};
use m3::{
    clock::Clock,
    cpu::Cpu,
    elf::{self, Function, Segment},
    system::{System, IRQ, NMI},
};
use pins::Drive;
use sensor::SensorConfig;
use serial::Radio;
use std::collections::BTreeMap;

/// Dates in picoseconds since the end of the power-up reset.
pub type Ps = u64;
pub const US: Ps = 1_000_000;
pub const MS: Ps = 1000 * US;
pub const NEVER: u64 = u64::MAX;

const FLASH: u32 = 0x0800_0000;
const FLASH_SIZE: usize = 128 << 10;
const RAM: u32 = 0x2000_0000;
const RAM_SIZE: usize = 20 << 10;
/// A system reset lasts about this long, during which the pads float. RM0008 §7.1.1: 20 µs at least.
const RESET: Ps = 30 * US;

#[derive(Clone, Copy)]
pub struct Crystal {
    /// None: no crystal, or broken.
    pub hz: Option<f64>,
    /// DS5319 table 21: 2 ms typical.
    pub start: Ps,
    pub stop: Ps,
}

#[derive(Clone, Copy, Debug)]
pub enum Accident {
    SensorSilent(bool),
    /// Always the same sample.
    SensorFrozen,
    SdaLow(bool),
    SclLow(bool),
    /// BUSY locked by the analog filter, ES096 §2.8.7.
    Locked,
}

/// A part of the chip that never answers: each wait of the program must end.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Dead {
    Lsi,
    RtcSync,
    RtcWrite,
    RtcCount,
    Hse,
    Pll,
    /// The switch of the system clock to the crystal or to the PLL.
    Switch(u32),
    WatchdogSettings,
    Flash,
}

#[derive(Clone)]
pub struct Config {
    pub crystal: Crystal,
    pub hsi_hz: f64,
    /// DS5319 table 24: 30 to 60 kHz.
    pub lsi_hz: f64,
    pub sensor: SensorConfig,
    /// Cycles of each instruction, exception and access: 0 the smallest count, 1 the largest.
    pub pace: f64,
    pub accidents: Vec<(Ps, Accident)>,
    pub dead: Option<Dead>,
    /// Time from the stop of the crystal to the NMI, and frequency of the PLL in between: not
    /// specified.
    pub monitor: Ps,
    pub coast_hz: f64,
    /// Not in the manual: SCL goes on after the last byte was refused.
    pub clocks_after_nack: bool,
    /// Not verified: the cycle counter goes on in a sleep.
    pub count_sleep: bool,
    /// Instructions between the end of a mask and the first interrupt that waited. An ISB ends the
    /// delay (PM0056 §3.9.5): a larger number shows a place without it.
    pub late_unmask: u32,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            crystal: Crystal {
                hz: Some(8e6),
                start: 2 * MS,
                stop: NEVER,
            },
            hsi_hz: 8e6,
            lsi_hz: 40e3,
            sensor: SensorConfig::default(),
            pace: 1.,
            accidents: vec![],
            dead: None,
            monitor: 10 * US,
            coast_hz: 40e6,
            clocks_after_nack: false,
            count_sleep: true,
            late_unmask: 0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Note {
    pub at: Ps,
    pub text: String,
    pub place: String,
}

/// Cycles of an exception without the ones that interrupt it.
#[derive(Clone, Copy, Default, Debug)]
pub struct Span {
    pub count: u64,
    pub sum: u64,
    pub worst: u64,
}

/// Processor time in windows of 0.5 ms at 72 MHz, once the loop runs.
#[derive(Clone, Copy, Default, Debug)]
pub struct Load {
    pub windows: u64,
    pub sum: u64,
    pub worst: u64,
}
const WINDOW: u64 = 36_000;

/// A right line of the report, with the date of its last byte.
#[derive(Clone, Debug)]
pub struct Line {
    pub at: Ps,
    pub text: String,
    pub message: Option<show::Message>,
}

/// A clone goes on from the same instant.
#[derive(Clone)]
pub struct Board {
    cpu: Cpu<Chip>,
    clock: Clock,
    config: Config,
    functions: Vec<Function>,
    /// Cycles of `clock` at the last reset.
    origin: u64,
    next: u64,
    unmasked: u32,
    pub resets: Vec<Ps>,
    pub notes: Vec<Note>,
    pub spans: BTreeMap<u32, Span>,
    active: Vec<(u32, u64, u64)>,
    pub load: Load,
    window: (u64, u64),
    pub asleep: u64,
    lowest: u32,
    data_end: u32,
    pub instructions: u64,
}

impl Board {
    /// `image`: the ELF file of the board.
    pub fn new(image: &[u8], config: Config) -> Result<Self, String> {
        let elf = elf::parse(image)?;
        let mut flash = vec![0xff; FLASH_SIZE];
        for (at, data) in elf::flash(image).ok_or("damaged ELF file")? {
            let start = at
                .checked_sub(FLASH)
                .ok_or("load address outside the flash")? as usize;
            let place = flash
                .get_mut(start..start + data.len())
                .ok_or("image too large")?;
            place.copy_from_slice(&data);
        }
        let ends = elf.segments.iter().filter(|s| s.base >= RAM);
        let data_end = ends
            .map(|s| s.base + s.data.len() as u32)
            .max()
            .unwrap_or(RAM);
        let memory = vec![
            Segment {
                base: FLASH,
                data: flash,
                writable: false,
            },
            // Any value after the power-up: a program must not count on zeros.
            Segment {
                base: RAM,
                data: vec![0xa5; RAM_SIZE],
                writable: true,
            },
        ];
        let chip = Chip::new(&config);
        let mut board = Self {
            cpu: Cpu::with(memory, chip, None),
            clock: Clock::new(0, FLASH),
            config,
            functions: elf.functions,
            origin: 0,
            next: 0,
            unmasked: 0,
            resets: vec![],
            notes: vec![],
            spans: BTreeMap::new(),
            active: vec![],
            load: Load::default(),
            window: (0, 0),
            asleep: 0,
            lowest: RAM + RAM_SIZE as u32,
            data_end,
            instructions: 0,
        };
        board.boot()?;
        Ok(board)
    }

    pub fn chip(&self) -> &Chip {
        &self.cpu.bus
    }
    pub fn chip_mut(&mut self) -> &mut Chip {
        &mut self.cpu.bus
    }
    pub fn flash(&self) -> &[u8] {
        &self.cpu.memory[0].data
    }
    pub fn now(&self) -> Ps {
        self.cpu.bus.clocks.time.ps()
    }

    /// PM0056 §2.1.4 and §2.3.4: stack and first address from the vector table.
    fn boot(&mut self) -> Result<(), String> {
        let words = self.cpu.bytes(FLASH, 8, false)?.to_vec();
        let word = |i: usize| u32::from_le_bytes([0, 1, 2, 3].map(|j| words[4 * i + j]));
        self.cpu.r = [0x5a5a_5a5a; 16];
        (self.cpu.r[13], self.cpu.r[14]) = (word(0), 0xffff_ffff);
        self.cpu.r[15] = word(1) & !1;
        self.cpu.leave_block();
        let mut system = System::new(43, 0xf0);
        // RM0008 §3.4: at the reset the flash also appears at 0, where VTOR points. Address 0 is
        // refused here, because only a wrong pointer reads it, so VTOR is moved to the flash.
        system.vtor = FLASH;
        self.cpu.system = Some(system);
        self.clock = Clock::new(self.cpu.bus.clocks.wait_states(), self.cpu.r[15]);
        self.origin = self.cpu.bus.clocks.time.cycle;
        self.active.clear();
        self.next = 0;
        Ok(())
    }

    fn function(&self, pc: u32) -> String {
        let i = self.functions.partition_point(|f| f.start <= pc);
        let f = i
            .checked_sub(1)
            .map(|i| &self.functions[i])
            .filter(|f| pc - f.start < f.size);
        f.map_or("?".into(), |f| {
            // Without the hash of the compiler.
            let name = f.name.split("17h").next().unwrap_or(&f.name);
            name.trim_start_matches("_ZN")
                .trim_end_matches('E')
                .to_string()
        })
    }

    fn cycle(&self) -> u64 {
        let now = self.clock.now();
        self.origin + now.low + ((now.high - now.low) as f64 * self.config.pace) as u64
    }

    /// Runs until a date, or until `done`, which is asked after each event of the peripherals.
    pub fn run(&mut self, until: Ps, mut done: impl FnMut(&Self) -> bool) -> Result<bool, String> {
        while self.now() < until {
            let place = self.cpu.r[15];
            let event = self.advance().map_err(|e| {
                let at = self.now() as f64 / 1e12;
                format!(
                    "{e}, at {place:#010x} in {} after {at:.6} s",
                    self.function(place)
                )
            })?;
            if event && done(self) {
                return Ok(true);
            }
        }
        Ok(false)
    }

    fn advance(&mut self) -> Result<bool, String> {
        let cycle = self.cycle();
        self.cpu.bus.clocks.time.cycle = cycle;
        if self.cpu.bus.clocks.time.stopped() {
            // No clock: only the watchdog can act.
            let end = self.cpu.bus.clocks.dog_date();
            if end == NEVER {
                return Err("no clock and no watchdog: the chip is dead".into());
            }
            self.cpu.bus.clocks.time.skip(end);
            self.cpu.bus.reset = true;
        }
        let mut event = false;
        if cycle >= self.next {
            event = true;
            self.cpu.bus.events()?;
        }
        self.take_notes();
        if self.cpu.bus.reset {
            return self.restart().map(|()| true);
        }
        if self.cpu.bus.dirty {
            self.refresh()?;
        }
        let pc = self.cpu.r[15];
        let system = self.cpu.system.as_mut().ok_or("no system")?;
        system.now = cycle;
        if system.asleep && !system.wakes() {
            self.sleep(cycle)?;
            return Ok(event);
        }
        if system.asleep {
            system.asleep = false;
        }
        if self.unmasked > 0 && pc < 0xffff_fff0 {
            self.unmasked -= 1;
        } else {
            if let Some((cost, to)) = self.cpu.exceptions()? {
                self.clock.exception(cost, to);
                self.follow(cycle, pc >= 0xffff_fff0);
                return Ok(event);
            }
        }
        self.step(pc, cycle)?;
        Ok(event)
    }

    fn step(&mut self, pc: u32, cycle: u64) -> Result<(), String> {
        let masked = self.cpu.system.as_ref().is_some_and(|s| s.primask);
        self.instructions += 1;
        match self.cpu.step() {
            Ok((size, kind, op)) => {
                self.clock.step(pc, size, &op);
                if kind == ("system", 3) {
                    self.unmasked = 0;
                }
            }
            Err(e) => {
                self.cpu.r[15] = pc;
                // UDF, the trap of the compiler.
                if self.cpu.bytes(pc, 2, false)?[1] != 0xde {
                    return Err(e);
                }
                self.cpu.hard_fault();
            }
        }
        let stall = std::mem::take(&mut self.cpu.bus.stall);
        self.clock
            .pass((stall as f64 * self.config.pace).round() as u64);
        let system = self.cpu.system.as_ref().ok_or("no system")?;
        if masked && !system.primask {
            self.unmasked = self.config.late_unmask;
        }
        // ES096 §2.2.1.
        if system.asleep && self.cpu.bus.clocks.ahb >> 4 & 1 == 0 {
            return Err("sleep with the clock of the flash off".into());
        }
        let sp = self.cpu.r[13];
        if sp < self.lowest {
            self.lowest = sp;
            if sp < self.data_end + 32 {
                return Err(format!("the stack reaches the data at {sp:#010x}"));
            }
        }
        debug_assert!(self.cycle() >= cycle);
        Ok(())
    }

    /// Dates and lines after a change.
    fn refresh(&mut self) -> Result<(), String> {
        let chip = &mut self.cpu.bus;
        chip.dirty = false;
        self.next = chip.next();
        self.clock.set_wait(chip.clocks.wait_states());
        let (lines, nmi) = (chip.lines(), std::mem::take(&mut chip.clocks.nmi));
        // Bytes of the DMA go to the RAM.
        if let Some((at, byte)) = chip.i2c.written.take() {
            self.cpu.bytes(at, 1, true)?[0] = byte;
        }
        let system = self.cpu.system.as_mut().ok_or("no system")?;
        system.lines(lines);
        if nmi {
            system.pend(NMI);
        }
        if system.next_tick().is_some() {
            return Err("the interrupt of SysTick is not modelled".into());
        }
        Ok(())
    }

    fn sleep(&mut self, cycle: u64) -> Result<(), String> {
        if self.next == NEVER {
            return Err("asleep for ever".into());
        }
        let time = self.next.max(cycle + 1) - cycle;
        self.clock.pass(time);
        self.asleep += time;
        self.window.1 += time;
        if !self.config.count_sleep {
            if let Some(system) = &mut self.cpu.system {
                system.slept(time);
            }
        }
        Ok(())
    }

    fn take_notes(&mut self) {
        if self.cpu.bus.clocks.notes.is_empty() {
            return;
        }
        let place = self.function(self.cpu.r[15]);
        for note in std::mem::take(&mut self.cpu.bus.clocks.notes) {
            if !self.notes.iter().any(|n| n.text == note.text) {
                self.notes.push(Note {
                    place: place.clone(),
                    ..note
                });
            }
        }
    }

    /// Durations of the exceptions. `returned`: the instruction before was the end of one.
    fn follow(&mut self, cycle: u64, returned: bool) {
        let now = self.cycle();
        if returned {
            if let Some((n, start, inside)) = self.active.pop() {
                let all = cycle - start;
                let own = all - inside.min(all);
                let span = self.spans.entry(n).or_default();
                span.count += 1;
                span.sum += own;
                span.worst = span.worst.max(own);
                if let Some(outer) = self.active.last_mut() {
                    outer.2 += now - start;
                }
            }
        }
        let after = self.cpu.system.as_ref().map_or(0, |s| s.ipsr);
        if after != 0 && (!returned || self.active.last().is_none_or(|a| a.0 != after)) {
            self.active.push((after, cycle, 0));
        }
        // TIM3 is the tick of the loop.
        if after == IRQ + 29 && now >= self.window.0 + WINDOW {
            let (start, asleep) = std::mem::replace(&mut self.window, (now, 0));
            let length = now - start;
            if start != 0 && length < 3 * WINDOW / 2 {
                self.load.windows += 1;
                self.load.sum += length - asleep.min(length);
                self.load.worst = self.load.worst.max(length - asleep.min(length));
            }
        }
    }

    fn restart(&mut self) -> Result<(), String> {
        let ps = self.now();
        self.resets.push(ps);
        self.start_again(1 << 29 | 1 << 26, "RESET by the watchdog")
    }
    fn start_again(&mut self, flags: u32, why: &str) -> Result<(), String> {
        let ps = self.now();
        self.cpu.bus.restart(flags);
        self.cpu.bus.clocks.log.push((ps, why.into()));
        self.cpu.bus.clocks.time.skip(ps + RESET);
        self.boot()
    }

    // --- What a person outside can see or do ---

    /// Pulls the reset pin.
    pub fn pull_reset(&mut self) -> Result<(), String> {
        self.resets.push(self.now());
        self.start_again(1 << 26, "RESET by the pin")
    }
    /// Unplugs the board and plugs it in. `lost`: the RAM lost its content, else it kept it. The backup
    /// domain and the state of the sensor are not modelled as lost.
    pub fn unplug(&mut self, lost: bool) -> Result<(), String> {
        if lost {
            self.cpu.memory[1].data.fill(0x5a);
        }
        let off = self.now() + 100 * MS;
        self.cpu.bus.clocks.time.skip(off);
        self.start_again(3 << 26, "UNPLUGGED, then plugged in")
    }

    /// Puts an undefined instruction at the start of a function: a HardFault at its next call.
    pub fn trap(&mut self, name: &str) -> Result<(), String> {
        self.patch(name, [0, 0xde])
    }
    /// The function never ends: a jump to itself.
    pub fn hang(&mut self, name: &str) -> Result<(), String> {
        self.patch(name, [0xfe, 0xe7])
    }
    fn patch(&mut self, name: &str, instruction: [u8; 2]) -> Result<(), String> {
        let found = self.functions.iter().find(|f| f.name.contains(name));
        let at = found.ok_or_else(|| format!("no function {name}"))?.start - FLASH;
        let code = self.cpu.memory[0]
            .data
            .get_mut(at as usize..)
            .ok_or("not in flash")?;
        code[..2].copy_from_slice(&instruction);
        Ok(())
    }

    /// 25 bytes of S-BUS that start at a date: 100,000 baud, 8E2.
    pub fn radio(&mut self, at: Ps, frame: [u8; 25]) {
        for (i, byte) in (1..).zip(frame) {
            let r = Radio {
                at: at + i * 120 * US,
                byte,
                parity_error: false,
                bit: 10 * US,
            };
            self.cpu.bus.radio.radio.push_back(r);
        }
        self.cpu.bus.dirty = true;
    }
    pub fn noise(&mut self, at: Ps, byte: u8) {
        let r = Radio {
            at,
            byte,
            parity_error: true,
            bit: 10 * US,
        };
        self.cpu.bus.radio.radio.push_back(r);
        self.cpu.bus.dirty = true;
    }

    /// Lines as a PC at 115,200 baud reads them. A byte that is cut or too fast or slow is `?`.
    pub fn lines(&self) -> Vec<Line> {
        let mut lines = vec![];
        let mut text = String::new();
        for b in &self.chip().sent {
            let error = (b.end - b.start) as f64 / (10e12 / 115_200.) - 1.;
            let good = b.whole && error.abs() < 0.03;
            let c = if good { char::from(b.byte) } else { '?' };
            if c != '\n' {
                text.push(c);
                continue;
            }
            let text = std::mem::take(&mut text).trim().to_string();
            if !text.is_empty() {
                let message = show::parse(&text);
                lines.push(Line {
                    at: b.end,
                    text,
                    message,
                });
            }
        }
        lines
    }
    /// The last status line.
    pub fn status(&self) -> Option<show::Status> {
        self.lines()
            .into_iter()
            .rev()
            .find_map(|l| match l.message {
                Some(show::Message::Status(s)) => Some(*s),
                _ => None,
            })
    }
    /// Causes of all stops so far.
    pub fn stops(&self) -> Vec<(Ps, String, i64)> {
        let stop = |l: Line| match l.message {
            Some(show::Message::Stop { why, detail }) => Some((l.at, why, detail)),
            _ => None,
        };
        self.lines().into_iter().filter_map(stop).collect()
    }

    /// Pulses of the pads: pad, start and length. A pad that never falls gives none.
    pub fn pulses(&self) -> Vec<(usize, Ps, Ps)> {
        let mut since = [None; PADS.len()];
        let mut pulses = vec![];
        for &(at, pad, drive) in &self.chip().pads {
            if let Some(start) = since[pad].take() {
                pulses.push((pad, start, at - start));
            }
            if drive == Drive::High {
                since[pad] = Some(at);
            }
        }
        pulses
    }
    /// Free bytes under the deepest stack.
    pub fn free_stack(&self) -> u32 {
        self.lowest - self.data_end
    }
}

/// An S-BUS frame: 16 channels of 11 bits, then the flags.
pub fn sbus(channels: [u16; 16], flags: u8) -> [u8; 25] {
    let mut frame = [0; 25];
    frame[0] = 0x0f;
    for (i, c) in channels.iter().enumerate() {
        for bit in 0..11 {
            let n = 11 * i + bit;
            frame[1 + n / 8] |= ((c >> bit & 1) as u8) << (n % 8);
        }
    }
    frame[23] = flags;
    frame
}

/// Channels from their length in µs. 1500 µs is 992, 5/8 µs per step.
pub fn channels(us: [u16; 16]) -> [u16; 16] {
    us.map(|x| (x.saturating_sub(880) * 8).div_ceil(5))
}

/// The image built by `./software/drone firmware`, or None if it was not built.
/// `VIRTUAL_IMAGES` gives another folder.
pub fn image(name: &str) -> Option<Vec<u8>> {
    if let Some(folder) = std::env::var_os("VIRTUAL_IMAGES") {
        return std::fs::read(std::path::Path::new(&folder).join(name)).ok();
    }
    let target = std::env::var_os("CARGO_TARGET_DIR").map(std::path::PathBuf::from);
    let here = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../target");
    let file = target
        .unwrap_or(here)
        .join("thumbv7m-none-eabi/release")
        .join(name);
    std::fs::read(file).ok()
}
