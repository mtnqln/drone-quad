//! I2C2 as a master in fast mode, its bus, and DMA1 channel 5. RM0008 rev 21 §26 and §13.
//! A whole byte is one step. The two lines are followed one by one only when the program moves them.
use crate::{sensor::Sensor, Ps, NEVER};

const PE: u32 = 1;
const START: u32 = 1 << 8;
const STOP: u32 = 1 << 9;
const ACK: u32 = 1 << 10;
const SWRST: u32 = 1 << 15;

const SB: u32 = 1;
const ADDR: u32 = 1 << 1;
const BTF: u32 = 1 << 2;
const RXNE: u32 = 1 << 6;
const TXE: u32 = 1 << 7;
const ARLO: u32 = 1 << 9;
const AF: u32 = 1 << 10;

#[derive(Clone, Copy, PartialEq, Debug)]
enum Act {
    None,
    Start,
    Address(u8),
    Send(u8),
    Receive(u8),
    Stop,
}

/// When something happens: cycle, cycles in one cycle of the bus of the peripheral, date.
#[derive(Clone, Copy)]
pub struct When {
    pub cycle: u64,
    pub clock: u64,
    pub ps: Ps,
}

/// Lines held low by an accident.
#[derive(Default, Clone, Copy)]
pub struct Shorts {
    pub scl: bool,
    pub sda: bool,
}

#[derive(Default, Clone)]
struct Dma {
    ccr: u32,
    count: u32,
    left: u32,
    peripheral: u32,
    memory: u32,
    at: u32,
    isr: u32,
}

#[derive(Clone)]
pub struct I2c {
    cr1: u32,
    cr2: u32,
    ccr: u32,
    trise: u32,
    sr1: u32,
    master: bool,
    transmits: bool,
    busy: bool,
    act: Act,
    begun: u64,
    until: u64,
    /// Bits of SR1 seen by the last read, for the clearing sequences.
    seen: u32,
    dr: u32,
    waiting: Option<u8>,
    /// The sensor sends.
    talking: bool,
    refused: bool,
    dma: Dma,
    /// Byte that the DMA writes to the RAM.
    pub written: Option<(u32, u8)>,
    pub shorts: Shorts,
    /// ES096 §2.8.7: BUSY is locked until both lines move.
    pub locked: bool,
    /// Falls (1) and rises (2) of SCL and SDA made by the program.
    moved: [u8; 2],
    lines: [bool; 2],
    /// The sensor was cut in the middle of a byte: the byte and the bits already sent.
    held: Option<(u8, u8)>,
    clocks_after_nack: bool,
    /// STOP conditions made by the master, and how many left a byte that nobody read.
    pub stops: u64,
    pub extra: u64,
    /// Rise time of SCL in cycles of the bus.
    rise: u64,
    /// The pins are open-drain alternate functions.
    pub connected: bool,
    /// Reads that the sensor acknowledged or not.
    pub reads: u64,
    pub notes: Vec<&'static str>,
}

impl I2c {
    pub fn new(clocks_after_nack: bool, rise: u64) -> Self {
        Self {
            cr1: 0,
            cr2: 0,
            ccr: 0,
            trise: 2, // §26.6.9
            sr1: 0,
            master: false,
            transmits: false,
            busy: false,
            act: Act::None,
            begun: 0,
            until: NEVER,
            seen: 0,
            dr: 0,
            waiting: None,
            talking: false,
            refused: false,
            dma: Dma::default(),
            written: None,
            shorts: Shorts::default(),
            locked: false,
            moved: [0; 2],
            lines: [true; 2],
            held: None,
            clocks_after_nack,
            stops: 0,
            extra: 0,
            rise,
            connected: false,
            reads: 0,
            notes: vec![],
        }
    }
    /// SWRST, or the reset of the chip. What the sensor was doing stays.
    pub fn reset(&mut self, cycle: u64) {
        self.cut(cycle);
        let old = std::mem::replace(self, Self::new(self.clocks_after_nack, self.rise));
        (self.dma, self.notes, self.reads) = (old.dma, old.notes, old.reads);
        (self.stops, self.extra) = (old.stops, old.extra);
        (self.shorts, self.locked, self.moved) = (old.shorts, old.locked, old.moved);
        (self.lines, self.held, self.connected) = (old.lines, old.held, old.connected);
        self.busy = self.lines != [true; 2] || self.shorts.scl || self.shorts.sda || self.holds();
    }
    pub fn reset_dma(&mut self) {
        self.dma = Dma::default();
    }
    /// The master stops in the middle of a transfer.
    fn cut(&mut self, cycle: u64) {
        if let Act::Receive(byte) = self.act {
            if self.talking && self.until != NEVER {
                let done = 9 * cycle.saturating_sub(self.begun) / (self.until - self.begun);
                self.held = Some((byte, done.min(8) as u8));
            }
        }
        (self.act, self.until) = (Act::None, NEVER);
    }
    /// The sensor holds SDA low, for a bit at 0.
    pub fn holds(&self) -> bool {
        self.held
            .is_some_and(|(byte, bit)| bit < 8 && byte << bit & 0x80 == 0)
    }

    /// Levels of SCL and SDA after the program moved the pins, or after an accident.
    pub fn set_lines(&mut self, scl: bool, sda: bool, sensor: &mut Sensor) {
        let old = std::mem::replace(&mut self.lines, [scl, sda]);
        if old[0] && !scl {
            // The master side of the answer is high here, so the sensor stops after its byte.
            self.held = self.held.map(|(b, n)| (b, n + 1)).filter(|h| h.1 < 9);
        }
        for ((moved, old), now) in self.moved.iter_mut().zip(old).zip(self.lines) {
            *moved |= u8::from(old && !now) | u8::from(now && !old) << 1;
        }
        if self.moved == [3, 3] {
            self.locked = false;
        }
        if self.act == Act::None && scl && old[0] && sda != old[1] {
            // A START or a STOP made by hand.
            self.held = None;
            sensor.stop();
            self.busy = !sda;
        }
        self.busy |= !scl || !sda;
    }

    /// §26.6.8: fast mode, low twice as long as high.
    fn bit(&self, clock: u64) -> u64 {
        (3 * u64::from(self.ccr & 0xfff) + self.rise) * clock
    }
    fn plan(&mut self, act: Act, bits: u64, now: When) {
        (self.act, self.begun) = (act, now.cycle);
        self.until = if self.shorts.scl {
            NEVER
        } else {
            now.cycle + bits * self.bit(now.clock)
        };
    }
    pub fn pause(&mut self) {
        self.until = NEVER;
    }
    /// The accident ends. The byte starts again.
    pub fn resume(&mut self, now: When) {
        if self.act != Act::None && self.until == NEVER {
            self.plan(self.act, 9, now);
        }
        self.kick(now);
    }
    /// A START or a STOP that waits, when no byte is on the bus.
    fn kick(&mut self, now: When) {
        if self.act != Act::None || self.cr1 & PE == 0 {
            return;
        }
        if self.cr1 & STOP != 0 && self.master {
            self.plan(Act::Stop, 1, now);
        } else if self.cr1 & START != 0 && (self.master || !self.busy()) && self.connected {
            self.plan(Act::Start, 1, now);
        }
    }
    fn busy(&self) -> bool {
        self.busy || self.locked
    }
    pub fn next(&self) -> u64 {
        self.until
    }

    pub fn event(&mut self, now: When, s: &mut Sensor) -> Result<(), String> {
        let act = std::mem::replace(&mut self.act, Act::None);
        self.until = NEVER;
        match act {
            Act::None => {}
            Act::Start | Act::Stop if self.shorts.sda => self.act = act,
            Act::Start => {
                self.cr1 &= !START;
                self.sent();
                self.sr1 |= SB;
                (self.master, self.busy, self.seen) = (true, true, 0);
                (self.transmits, self.talking, self.refused) = (false, false, false);
            }
            Act::Address(_) | Act::Send(_) if self.shorts.sda => {
                self.sr1 |= ARLO;
                self.master = false;
            }
            Act::Address(byte) => {
                if byte >> 1 == 0x68 && s.answers(now.ps) {
                    self.sr1 |= ADDR;
                    self.transmits = byte & 1 == 0;
                    self.talking = !self.transmits;
                    if self.talking {
                        self.reads += 1;
                        s.begin_read(now.ps);
                    } else {
                        s.stop();
                    }
                } else {
                    self.sr1 |= AF;
                }
            }
            Act::Send(_) if !s.answers(now.ps) => self.sr1 |= AF,
            Act::Send(byte) => {
                s.write(byte, now.ps)?;
                let waits = self.cr1 & (START | STOP) != 0;
                if let (Some(next), false) = (self.waiting, waits) {
                    self.waiting = None;
                    self.sr1 |= TXE;
                    self.plan(Act::Send(next), 9, now);
                } else {
                    self.sr1 |= BTF | TXE;
                }
            }
            Act::Receive(byte) => self.received(byte, now, s),
            Act::Stop => {
                self.cr1 &= !STOP;
                self.sent();
                self.stops += 1;
                self.extra += u64::from(self.sr1 & RXNE != 0);
                (self.master, self.transmits, self.busy) = (false, false, false);
                s.stop();
            }
        }
        self.kick(now);
        Ok(())
    }

    /// §26.6.7: a START or a STOP clears BTF only in transmission. After a reception, a byte that was
    /// not read stays, with its flags.
    fn sent(&mut self) {
        if self.transmits || self.waiting.is_none() {
            self.sr1 &= !(BTF | TXE);
        }
    }

    fn received(&mut self, byte: u8, now: When, s: &mut Sensor) {
        let byte = if self.shorts.sda { 0 } else { byte };
        // §26.3.7: with LAST, the byte after EOT_1 is refused: the last one of the DMA.
        let last = self.cr2 >> 12 & 1 != 0 && self.dma_ready() && self.dma.left == 1;
        if self.cr1 & ACK == 0 || last {
            (self.talking, self.refused) = (false, true);
        }
        if self.sr1 & RXNE != 0 {
            // Both registers are full: SCL stays low until DR is read.
            self.sr1 |= BTF;
            self.waiting = Some(byte);
            return;
        }
        self.dr = u32::from(byte);
        self.sr1 |= RXNE;
        self.serve();
        if self.cr1 & (START | STOP) == 0 {
            self.receive(now, s);
        }
    }
    /// The next byte. After a refused byte, the manual does not say if SCL goes on: both are tested.
    fn receive(&mut self, now: When, s: &mut Sensor) {
        if self.talking && s.answers(now.ps) {
            let byte = s.read(now.ps);
            self.plan(Act::Receive(byte), 9, now);
        } else if !self.refused || self.clocks_after_nack {
            self.plan(Act::Receive(0xff), 9, now);
        }
    }

    // --- DMA1 channel 5 ---
    fn dma_ready(&self) -> bool {
        self.cr2 >> 11 & 1 != 0 && self.dma.ccr & 1 != 0 && self.dma.left > 0
    }
    fn serve(&mut self) {
        if self.sr1 & RXNE == 0 || !self.dma_ready() {
            return;
        }
        let d = &mut self.dma;
        self.written = Some((d.at, self.dr as u8));
        (d.at, d.left) = (d.at + 1, d.left - 1);
        // §13.4.1: global, half and end.
        d.isr |= if d.left == d.count / 2 { 5 } else { 0 };
        d.isr |= if d.left == 0 { 3 } else { 0 };
        self.sr1 &= !(RXNE | BTF);
    }
    pub fn dma_line(&self) -> bool {
        self.dma.isr & self.dma.ccr & 0xe != 0
    }
    pub fn read_dma(&self, offset: u32) -> Option<u32> {
        Some(match offset {
            0x00 => self.dma.isr << 16,
            0x58 => self.dma.ccr,
            0x5c => self.dma.left,
            0x60 => self.dma.peripheral,
            0x64 => self.dma.memory,
            _ => return None,
        })
    }
    pub fn write_dma(&mut self, offset: u32, x: u32) -> Option<()> {
        let on = self.dma.ccr & 1 != 0;
        match offset {
            0x04 if x & !(0xf << 16) == 0 => {
                // §13.4.2: the global bit clears all, and falls with the last flag.
                let bits = if x >> 16 & 1 != 0 { 0xf } else { x >> 16 };
                self.dma.isr &= !bits;
                if self.dma.isr & 0xe == 0 {
                    self.dma.isr = 0;
                }
            }
            // Bytes to increasing addresses. No other mode.
            0x58 if x & !0x308f == 0 => {
                if x & 1 != 0 && !on {
                    if self.dma.peripheral != 0x4000_5810 || x & 0x80 == 0 {
                        return None;
                    }
                    (self.dma.at, self.dma.left) = (self.dma.memory, self.dma.count);
                }
                self.dma.ccr = x;
                self.serve();
            }
            0x5c | 0x60 | 0x64 if on => self
                .notes
                .push("DMA channel written while it is on (§13.4.4)"),
            0x5c => (self.dma.count, self.dma.left) = (x & 0xffff, x & 0xffff),
            0x60 => self.dma.peripheral = x,
            0x64 => self.dma.memory = x,
            _ => return None,
        }
        Some(())
    }

    // --- Registers ---
    /// Event and error interrupts (§26.4).
    pub fn irqs(&self) -> [bool; 2] {
        let buffer = if self.cr2 >> 10 & 1 != 0 {
            TXE | RXNE
        } else {
            0
        };
        [
            self.cr2 >> 9 & 1 != 0 && self.sr1 & (SB | ADDR | BTF | buffer) != 0,
            self.cr2 >> 8 & 1 != 0 && self.sr1 & 0xf00 != 0,
        ]
    }

    pub fn read(&mut self, offset: u32, now: When, s: &mut Sensor) -> Option<u32> {
        Some(match offset {
            0x00 => self.cr1,
            0x04 => self.cr2,
            0x10 => {
                let x = self.dr;
                self.sr1 &= !RXNE;
                // §26.6.7: BTF needs a read of SR1 before.
                self.sr1 &= !(self.seen & BTF);
                if !self.transmits {
                    if let Some(byte) = self.waiting.take() {
                        self.dr = u32::from(byte);
                        self.sr1 |= RXNE;
                        // Only a master that still reads goes on.
                        if self.master && self.act == Act::None && self.cr1 & (START | STOP) == 0 {
                            self.receive(now, s);
                        }
                    }
                }
                x
            }
            0x14 => {
                self.seen = self.sr1;
                self.sr1
            }
            0x18 => {
                let x = u32::from(self.transmits) << 2
                    | u32::from(self.busy()) << 1
                    | u32::from(self.master);
                // §26.6.7: SR1 then SR2 clears ADDR.
                if self.sr1 & self.seen & ADDR != 0 {
                    self.sr1 &= !ADDR;
                    if self.transmits {
                        self.sr1 |= TXE;
                    } else {
                        self.receive(now, s);
                    }
                }
                x
            }
            0x1c => self.ccr,
            0x20 => self.trise,
            _ => return None,
        })
    }

    /// `megahertz`: of the bus of the peripheral.
    pub fn write(&mut self, offset: u32, x: u32, now: When, megahertz: f64) -> Option<()> {
        match offset {
            0x00 => {
                if x & !(PE | START | STOP | ACK | SWRST) != 0 {
                    return None;
                }
                if (x | self.cr1) & SWRST != 0 {
                    self.reset(now.cycle);
                    if x & SWRST != 0 {
                        self.cr1 = SWRST;
                        return Some(());
                    }
                }
                if self.cr1 & (START | STOP) != 0 && x & PE != 0 {
                    self.notes
                        .push("CR1 written before the START or STOP is done (§26.6.1)");
                }
                if x & PE == 0 {
                    // Taken as an immediate cut. §26.6.1 lets the byte end.
                    self.cut(now.cycle);
                    (self.sr1, self.master, self.transmits) = (0, false, false);
                    (self.waiting, self.cr1) = (None, x);
                    return Some(());
                }
                if self.cr1 & PE == 0 {
                    self.check(megahertz);
                }
                self.cr1 = x;
                self.kick(now);
            }
            0x04 => {
                (x & !0x1f3f == 0).then_some(())?;
                self.cr2 = x;
                self.serve();
            }
            0x10 => self.send(x as u8, now),
            // rc_w0 for the errors, the others are read only.
            0x14 => self.sr1 &= x | 0xff,
            0x1c | 0x20 => {
                if self.cr1 & PE != 0 {
                    self.notes
                        .push("CCR or TRISE written while the I2C is on (§26.6.8)");
                }
                if offset == 0x20 {
                    self.trise = x & 0x3f;
                } else {
                    // Only fast mode with a duty of 2.
                    (x >> 14 == 2 && x & 0xfff != 0).then_some(())?;
                    self.ccr = x;
                }
            }
            _ => return None,
        }
        Some(())
    }
    /// §26.6.2, §26.6.8 and §26.6.9.
    fn check(&mut self, megahertz: f64) {
        let set = f64::from(self.cr2 & 0x3f);
        if (set - megahertz).abs() > 0.02 * megahertz || set < 4. {
            self.notes
                .push("I2C: FREQ is not the frequency of the bus (§26.6.2)");
        }
        if self.trise != (self.cr2 & 0x3f) * 3 / 10 + 1 {
            self.notes.push("I2C: TRISE is not 300 ns (§26.6.9)");
        }
        if megahertz * 1e6 / f64::from(3 * (self.ccr & 0xfff)) > 408e3 {
            self.notes.push("I2C over 400 kHz");
        }
    }
    fn send(&mut self, byte: u8, now: When) {
        if self.sr1 & SB != 0 {
            if self.seen & SB == 0 {
                return self.notes.push("I2C address written before SR1 was read");
            }
            self.sr1 &= !SB;
            return self.plan(Act::Address(byte), 9, now);
        }
        if !self.transmits || self.sr1 & (ADDR | AF) != 0 {
            return self.notes.push("I2C data written at a wrong time");
        }
        if self.act == Act::None {
            self.sr1 = self.sr1 & !BTF | TXE;
            self.plan(Act::Send(byte), 9, now);
        } else {
            if self.waiting.is_some() {
                self.notes.push("I2C data written over a byte that waits");
            }
            self.waiting = Some(byte);
            self.sr1 &= !TXE;
        }
    }
}

impl I2c {
    /// The filter of a line locks: BUSY stays (ES096 §2.8.7).
    pub fn lock(&mut self) {
        (self.locked, self.moved) = (true, [0; 2]);
    }
}
