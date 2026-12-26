//! The peripherals together: addresses, clocks, accidents and interrupt lines.
use crate::{
    clocks::Clocks,
    i2c::{I2c, When},
    pins::{Drive, Pins},
    sensor::Sensor,
    serial::{Radio, Sent, Usart},
    timer::Timer,
    Accident, Config, Note, Ps, NEVER,
};
use m3::cpu::Bus;

/// The six pads where a motor can be: port, pin, timer (0 for TIM1, 3 for TIM4) and channel.
/// DS5319 table 5, no remap.
pub const PADS: [(&str, usize, u32, usize, usize); 6] = [
    ("PA8", 0, 8, 0, 0),
    ("PA11", 0, 11, 0, 3),
    ("PB6", 1, 6, 3, 0),
    ("PB7", 1, 7, 3, 1),
    ("PB8", 1, 8, 3, 2),
    ("PB9", 1, 9, 3, 3),
];
const SCL: u32 = 10;
const SDA: u32 = 11;

#[derive(Clone)]
pub struct Chip {
    pub clocks: Clocks,
    pub pins: Pins,
    pub timers: [Timer; 4],
    pub i2c: I2c,
    pub sensor: Sensor,
    pub report: Usart,
    pub radio: Usart,
    pub sent: Vec<Sent>,
    /// The next one is the last.
    accidents: Vec<(Ps, Accident)>,
    /// Every change of a pad.
    pub pads: Vec<(Ps, usize, Drive)>,
    now_pads: [Drive; 6],
    pub reset: bool,
    /// Something changed: dates and lines must be computed again.
    pub dirty: bool,
    /// Wait of the last access, for the slow bound.
    pub stall: u64,
}

/// Bus, enable bit and name of the peripherals of RM0008 table 3 that are modelled.
fn place(at: u32) -> Option<(&'static str, usize, u32)> {
    Some(match at & !0x3ff {
        0x4000_0000 => ("TIM2", 1, 0),
        0x4000_0400 => ("TIM3", 1, 1),
        0x4000_0800 => ("TIM4", 1, 2),
        // PWR and BKP must both run for the RTC (§18.3.1).
        0x4000_2800 => ("RTC", 1, 27),
        0x4000_3000 => ("IWDG", 3, 0),
        0x4000_4400 => ("USART2", 1, 17),
        0x4000_5800 => ("I2C2", 1, 22),
        0x4000_7000 => ("PWR", 1, 28),
        0x4001_0000 => ("AFIO", 2, 0),
        0x4001_0800 => ("GPIOA", 2, 2),
        0x4001_0c00 => ("GPIOB", 2, 3),
        0x4001_1000 => ("GPIOC", 2, 4),
        0x4001_2c00 => ("TIM1", 2, 11),
        0x4001_3800 => ("USART1", 2, 14),
        0x4002_0000 => ("DMA1", 0, 0),
        0x4002_1000 => ("RCC", 3, 0),
        0x4002_2000 => ("FLASH", 3, 0),
        _ => return None,
    })
}

impl Chip {
    pub fn new(config: &Config) -> Self {
        let mut accidents = config.accidents.clone();
        accidents.sort_by_key(|a| std::cmp::Reverse(a.0));
        let mut this = Self {
            clocks: Clocks::new(config),
            pins: Pins::default(),
            timers: [true, false, false, false].map(Timer::new),
            i2c: I2c::new(config.clocks_after_nack, (11. * config.pace) as u64),
            sensor: Sensor::new(config.sensor),
            report: Usart::new(),
            radio: Usart::new(),
            sent: vec![],
            accidents,
            pads: vec![],
            now_pads: [Drive::Unknown; 6],
            reset: false,
            dirty: true,
            stall: 0,
        };
        this.watch_pads(0);
        this
    }

    /// Reset of the chip by its watchdog. The sensor and the lines keep their state.
    pub fn restart(&mut self) {
        let now = self.clocks.time.cycle;
        // §7.3.10: IWDGRSTF, and the pin that every internal reset pulls (§7.1.1).
        self.clocks.reset(Some(1 << 29 | 1 << 26));
        self.pins = Pins::default();
        self.timers = [true, false, false, false].map(Timer::new);
        self.i2c.reset(now);
        self.i2c.reset_dma();
        let radio = std::mem::take(&mut self.radio.radio);
        (self.report, self.radio) = (Usart::new(), Usart::new());
        self.radio.radio = radio;
        (self.reset, self.dirty) = (false, true);
        self.move_lines();
        self.watch_pads(self.clocks.time.ps());
    }

    pub fn plan(&mut self, at: Ps, what: Accident) {
        self.accidents.push((at, what));
        self.accidents.sort_by_key(|a| std::cmp::Reverse(a.0));
        self.dirty = true;
    }

    fn when(&self) -> When {
        When {
            cycle: self.clocks.time.cycle,
            clock: self.clocks.buses()[0],
            ps: self.clocks.time.ps(),
        }
    }

    pub fn next(&self) -> u64 {
        let time = &self.clocks.time;
        let radio = self.radio.radio.front().map_or(NEVER, |r| r.at);
        let accident = self.accidents.last().map_or(NEVER, |a| a.0);
        let timers = self.timers.iter().map(Timer::next).fold(NEVER, u64::min);
        [
            self.clocks.next(),
            time.cycle_at(radio.min(accident)),
            timers,
        ]
        .into_iter()
        .chain([self.i2c.next(), self.report.next(), self.radio.next()])
        .fold(NEVER, u64::min)
    }

    /// Everything whose date has come.
    pub fn events(&mut self) -> Result<(), String> {
        self.dirty = true;
        let (now, ps) = (self.clocks.time.cycle, self.clocks.time.ps());
        self.reset |= self.clocks.event();
        while self.accidents.last().is_some_and(|a| a.0 <= ps) {
            let what = self.accidents.pop().map(|a| a.1);
            self.accident(what);
        }
        self.watch_pads(ps);
        for i in 0..self.timers.len() {
            while self.timers[i].next() <= now {
                let date = self.clocks.time.date(self.timers[i].next());
                self.timers[i].event();
                self.watch_pads(date);
            }
        }
        while self.i2c.next() <= now {
            self.i2c.event(self.when(), &mut self.sensor)?;
        }
        let [slow, fast] = self.clocks.buses();
        if self.report.next() <= now {
            if let Some((byte, start, end)) = self.report.event(now, fast) {
                self.send(byte, start, end, true);
            }
        }
        if self.radio.next() <= now {
            self.radio.event(now, slow);
        }
        while self.radio.radio.front().is_some_and(|r| r.at <= ps) {
            if let Some(r) = self.radio.radio.pop_front() {
                self.hear(r, now, slow);
            }
        }
        Ok(())
    }
    fn hear(&mut self, r: Radio, now: u64, slow: u64) {
        let input = matches!(self.pins.mode(0, 3), 4 | 8);
        if input && self.clocks.apb1 >> 17 & 1 != 0 {
            let bits = r.bit as f64 * self.clocks.hclk() / slow as f64 / 1e12;
            self.radio.receive(r, bits, now, slow);
        }
    }
    /// A byte at the end of its last bit, or cut.
    fn send(&mut self, byte: u8, start: u64, end: u64, whole: bool) {
        let ps = self.clocks.time.ps();
        let length = (end - start) as f64 * 1e12 / self.clocks.hclk().max(1.);
        let whole = whole && self.pins.alternate(0, 9);
        self.sent.push(Sent {
            start: ps.saturating_sub(length as Ps),
            end: ps,
            byte,
            whole,
        });
    }

    fn accident(&mut self, what: Option<Accident>) {
        let now = self.when();
        match what {
            None => {}
            Some(Accident::SensorSilent(x)) => self.sensor.silent = x,
            Some(Accident::SensorFrozen) => self.sensor.freeze(now.ps),
            Some(Accident::Locked) => self.i2c.lock(),
            Some(Accident::SdaLow(x)) => {
                self.i2c.shorts.sda = x;
                if !x {
                    self.i2c.resume(now);
                }
            }
            Some(Accident::SclLow(x)) => {
                self.i2c.shorts.scl = x;
                if x {
                    self.i2c.pause();
                } else {
                    self.i2c.resume(now);
                }
            }
        }
        self.move_lines();
    }

    /// Levels of the two lines of the sensor. The board pulls them up.
    fn line(&self, pin: u32) -> bool {
        let low = self.pins.drive(1, pin, Drive::Float) == Drive::Low;
        let held = match pin {
            SCL => self.i2c.shorts.scl,
            _ => self.i2c.shorts.sda || self.i2c.holds(),
        };
        !low && !held
    }
    fn move_lines(&mut self) {
        // Twice: a fall of SCL can free SDA.
        for _ in 0..2 {
            let (scl, sda) = (self.line(SCL), self.line(SDA));
            self.i2c.set_lines(scl, sda, &mut self.sensor);
        }
        self.i2c.connected = [SCL, SDA].iter().all(|&p| self.pins.mode(1, p) >= 13);
    }

    fn watch_pads(&mut self, date: Ps) {
        for (i, (_, port, pin, timer, channel)) in PADS.into_iter().enumerate() {
            let clock = [self.clocks.apb2 >> 11, self.clocks.apb1 >> 2][usize::from(timer == 3)];
            let function = if clock & 1 != 0 {
                self.timers[timer].output(channel)
            } else {
                Drive::Unknown
            };
            let drive = self.pins.drive(port, pin, function);
            if drive != self.now_pads[i] || self.pads.len() < PADS.len() {
                self.now_pads[i] = drive;
                self.pads.push((date, i, drive));
            }
        }
    }

    /// Level of each interrupt line, RM0008 table 63.
    pub fn lines(&self) -> u128 {
        let [event, error] = self.i2c.irqs();
        let [t1, t2, t3, t4] = [0, 1, 2, 3].map(|i| self.timers[i].line());
        // USART1 has no interrupt here: its enable bits are not modelled.
        [
            (15, self.i2c.dma_line()),
            (25, t1),
            (28, t2),
            (29, t3),
            (30, t4),
        ]
        .into_iter()
        .chain([(33, event), (34, error), (38, self.radio.line())])
        .fold(0, |x, (n, on)| x | u128::from(on) << n)
    }

    fn collect(&mut self) {
        for text in std::mem::take(&mut self.i2c.notes) {
            self.clocks.note(text);
        }
    }

    fn access(&mut self, at: u32, size: u32) -> Result<Option<(&'static str, u32)>, String> {
        if at < 0x4000_0000 {
            return Err(format!("no memory at {at:#010x}"));
        }
        let (name, bus, bit) =
            place(at).ok_or_else(|| format!("peripheral {at:#010x} is not modelled"))?;
        if size != 4 || at & 3 != 0 {
            return Err(format!("{name}: access of {size} bytes at {at:#010x}"));
        }
        // Assumed, as in SPEED.md of the board: 0 to 5 cycles on APB1, 0 to 2 on APB2.
        self.stall = [0, 5, 2, 0][bus];
        let runs = bus == 3 || self.clocks.runs(bus, 1 << bit, name);
        Ok(runs.then_some((name, at & 0x3ff)))
    }
    fn timer(name: &str) -> usize {
        usize::from(name.as_bytes()[3] - b'1')
    }
}

impl Bus for Chip {
    fn read(&mut self, at: u32, size: u32) -> Result<u32, String> {
        let Some((name, offset)) = self.access(at, size)? else {
            return Ok(0);
        };
        let now = self.when();
        let value = match name {
            "RCC" => self.clocks.read_rcc(offset),
            "FLASH" => self.clocks.read_flash(offset),
            "PWR" => self.clocks.read_pwr(offset),
            "RTC" => self.clocks.read_rtc(offset),
            "IWDG" => self.clocks.read_dog(offset),
            "GPIOA" | "GPIOB" | "GPIOC" => {
                let port = usize::from(name.as_bytes()[4] - b'A');
                let level = |pin: u32| match (port, pin) {
                    (1, SCL | SDA) => self.line(pin),
                    // Nothing sends: the lines of the radio and of the PC rest high.
                    (0, 3 | 10) => true,
                    _ => {
                        let drive = self.pins.drive(port, pin, Drive::Unknown);
                        matches!(drive, Drive::High | Drive::PullHigh)
                    }
                };
                self.pins.read(port, offset, level)
            }
            "I2C2" => {
                self.dirty = true;
                let x = self.i2c.read(offset, now, &mut self.sensor);
                self.collect();
                x
            }
            "DMA1" => self.i2c.read_dma(offset),
            "USART1" => self.report.read(offset),
            "USART2" => {
                self.dirty = true;
                self.radio.read(offset)
            }
            "AFIO" => None,
            _ => self.timers[Self::timer(name)].read(offset, now.cycle),
        };
        value.ok_or_else(|| format!("{name}: read of {offset:#04x} is not modelled"))
    }

    fn write(&mut self, at: u32, size: u32, x: u32) -> Result<(), String> {
        let Some((name, offset)) = self.access(at, size)? else {
            return Ok(());
        };
        self.dirty = true;
        let now = self.when();
        let [slow, fast] = self.clocks.buses();
        let done = match name {
            "RCC" => self.clocks.write_rcc(offset, x),
            "FLASH" => self.clocks.write_flash(offset, x),
            "PWR" => self.clocks.write_pwr(offset, x),
            "RTC" => self.clocks.write_rtc(offset, x),
            "IWDG" => self.clocks.write_dog(offset, x),
            "AFIO" => self.pins.write_map(offset, x),
            "GPIOA" | "GPIOB" | "GPIOC" => {
                let port = usize::from(name.as_bytes()[4] - b'A');
                let done = self.pins.write(port, offset, x);
                for pin in 0..16 {
                    if self.pins.debug_owns(port, pin) && self.pins.mode(port, pin) & 3 != 0 {
                        self.clocks
                            .note(format!("{name}{pin} used while the debug port owns it"));
                    }
                }
                self.move_lines();
                self.watch_pads(now.ps);
                done
            }
            "I2C2" => {
                let megahertz = self.clocks.hclk() / slow as f64 / 1e6;
                let done = self.i2c.write(offset, x, now, megahertz);
                self.collect();
                done
            }
            "DMA1" => {
                let done = self.i2c.write_dma(offset, x);
                self.collect();
                done
            }
            "USART1" => {
                let cut = self.report.write(offset, x, now.cycle, fast);
                if let Some(Some((byte, start))) = cut {
                    self.send(byte, start, now.cycle, false);
                }
                cut.map(|_| ())
            }
            "USART2" => self.radio.write(offset, x, now.cycle, slow).map(|_| ()),
            _ => {
                if slow > 2 || fast > 2 {
                    return Err("timers with a bus divider over 2 are not modelled".into());
                }
                let done = self.timers[Self::timer(name)].write(offset, x, now.cycle);
                self.watch_pads(now.ps);
                done
            }
        };
        done.ok_or_else(|| format!("{name}: write of {x:#010x} to {offset:#04x} is not modelled"))
    }
}

/// A rule of the manual that the program broke, without an effect here.
impl Note {
    pub fn text(&self) -> String {
        format!(
            "{:.6} s, {}: {}",
            self.at as f64 / 1e12,
            self.place,
            self.text
        )
    }
}
