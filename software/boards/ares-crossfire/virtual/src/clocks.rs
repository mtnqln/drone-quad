//! Time, clock tree, flash wait states, backup domain, RTC and watchdog.
//! RM0008 rev 21: §7 (RCC), §3.3.3 (flash), §5.4.1 (PWR_CR), §18 (RTC), §19 (IWDG).
use crate::{Config, Dead, Note, Ps, NEVER, US};

/// HCLK cycles to time. The frequency changes, so the line starts again at each change.
#[derive(Clone)]
pub struct Time {
    pub cycle: u64,
    from: u64,
    since: Ps,
    /// ps per cycle, 0 when no clock runs.
    step: f64,
}

impl Time {
    pub fn ps(&self) -> Ps {
        self.date(self.cycle)
    }
    /// Date of a cycle since the last change of the clock.
    pub fn date(&self, cycle: u64) -> Ps {
        self.since + (cycle.saturating_sub(self.from) as f64 * self.step) as Ps
    }
    pub fn stopped(&self) -> bool {
        self.step == 0.
    }
    /// The first cycle at or after a date.
    pub fn cycle_at(&self, at: Ps) -> u64 {
        if at == NEVER || self.stopped() {
            return NEVER;
        }
        let mut cycle = self.from + (at.saturating_sub(self.since) as f64 / self.step) as u64;
        while self.since + ((cycle - self.from) as f64 * self.step) as Ps <= at {
            cycle += 1;
        }
        cycle.max(self.cycle)
    }
    fn set(&mut self, hz: f64) {
        (self.since, self.from) = (self.ps(), self.cycle);
        self.step = if hz == 0. { 0. } else { 1e12 / hz };
    }
    /// Without a clock, time goes on and the cycles do not.
    pub fn skip(&mut self, to: Ps) {
        (self.since, self.from) = (to, self.cycle);
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Source {
    Hsi,
    Hse,
    Pll,
}

#[derive(Clone)]
pub struct Clocks {
    pub time: Time,
    pub hsi_hz: f64,
    lsi_hz: f64,
    pub crystal: crate::Crystal,
    pub monitor: Ps,
    pub coast_hz: f64,
    pub dead: Option<Dead>,
    cr: u32,
    cfgr: u32,
    pub ahb: u32,
    pub apb1: u32,
    pub apb2: u32,
    bdcr: u32,
    csr: u32,
    acr: u32,
    dbp: bool,
    hse_at: Ps,
    pll_at: Ps,
    css_at: Ps,
    hse_dead: bool,
    source: Source,
    switch_at: u64,
    /// First edge of LSI.
    lsi: Option<Ps>,
    rtc: Rtc,
    pub dog: Dog,
    pub notes: Vec<Note>,
    pub nmi: bool,
    pub log: Vec<(Ps, String)>,
}

#[derive(Clone)]
struct Rtc {
    crl: u32,
    prl: u32,
    count: u32,
    /// Edge at which `count` was set.
    base: u64,
    config: Option<[Option<u32>; 4]>,
    /// Edge at which a write is finished, with its values.
    busy: Option<(u64, [Option<u32>; 4])>,
    synced: u64,
}

impl Default for Rtc {
    fn default() -> Self {
        Self {
            crl: 0,
            prl: 0x8000,
            count: 0,
            base: 0,
            config: None,
            busy: None,
            synced: NEVER,
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
pub struct Dog {
    pub on: bool,
    open: bool,
    prescaler: u32,
    reload: u32,
    count: u32,
    /// Edge of LSI at which `count` was right, a whole number of ticks after the start.
    base: u64,
    /// New prescaler and reload value, with the edge at which they are taken.
    next: [Option<(u64, u32)>; 2],
    pub fed: u64,
}

impl Dog {
    /// Reset values of §19.4.
    fn new() -> Self {
        Self {
            on: false,
            open: false,
            prescaler: 0,
            reload: 0xfff,
            count: 0xfff,
            base: 0,
            next: [None; 2],
            fed: 0,
        }
    }
    fn tick(&self) -> u64 {
        4 << self.prescaler.min(6)
    }
    fn advance(&mut self, edge: u64) {
        let ticks = (edge - self.base) / self.tick();
        self.base += ticks * self.tick();
        self.count = self.count.saturating_sub(ticks as u32);
    }
    /// Applies the values that LSI has taken over.
    fn sync(&mut self, edge: u64) {
        for i in 0..2 {
            if let Some((at, value)) = self.next[i].filter(|n| n.0 <= edge) {
                self.next[i] = None;
                if i == 0 {
                    self.advance(at.max(self.base));
                    (self.prescaler, self.base) = (value, at.max(self.base));
                } else {
                    self.reload = value;
                }
            }
        }
    }
    fn end(&self) -> u64 {
        self.base + (u64::from(self.count) + 1) * self.tick()
    }
}

const HSEON: u32 = 1 << 16;
const CSSON: u32 = 1 << 19;
const PLLON: u32 = 1 << 24;

impl Clocks {
    pub fn new(config: &Config) -> Self {
        let mut this = Self {
            time: Time {
                cycle: 0,
                from: 0,
                since: 0,
                step: 0.,
            },
            hsi_hz: config.hsi_hz,
            lsi_hz: config.lsi_hz,
            crystal: config.crystal,
            monitor: config.monitor,
            coast_hz: config.coast_hz,
            dead: config.dead,
            cr: 0,
            cfgr: 0,
            ahb: 0,
            apb1: 0,
            apb2: 0,
            bdcr: 0,
            // §7.3.10: a power-up sets the flags of the power and of the pin.
            csr: 3 << 26,
            acr: 0,
            dbp: false,
            hse_at: NEVER,
            pll_at: NEVER,
            css_at: NEVER,
            hse_dead: false,
            source: Source::Hsi,
            switch_at: NEVER,
            lsi: None,
            rtc: Rtc::default(),
            dog: Dog::new(),
            notes: vec![],
            nmi: false,
            log: vec![],
        };
        this.reset(None);
        this
    }

    /// System reset. The backup domain and the reset flags stay (§6.1, §7.1).
    pub fn reset(&mut self, flag: Option<u32>) {
        // HSION, HSIRDY, HSITRIM 16; the calibration value is any.
        (self.cr, self.cfgr) = (0x5583, 0);
        // FLITF and SRAM.
        (self.ahb, self.apb1, self.apb2) = (0x14, 0, 0);
        (self.acr, self.dbp) = (0x30, false);
        self.csr = self.csr & 0xfc00_0000 | flag.unwrap_or(0);
        (self.hse_at, self.pll_at, self.css_at) = (NEVER, NEVER, NEVER);
        (self.source, self.switch_at) = (Source::Hsi, NEVER);
        self.lsi = None;
        (self.dog, self.nmi) = (Dog::new(), false);
        self.time.set(self.hsi_hz);
    }

    pub fn note(&mut self, text: impl Into<String>) {
        self.notes.push(Note {
            at: self.time.ps(),
            text: text.into(),
            place: String::new(),
        });
    }
    fn say(&mut self, text: String) {
        self.log.push((self.time.ps(), text));
    }

    fn sysclk(&self) -> f64 {
        match self.source {
            Source::Hsi => self.hsi_hz,
            Source::Hse if self.hse_dead => 0.,
            Source::Hse => self.crystal.hz.unwrap_or(0.),
            // The PLL without its reference is not specified: `coast_hz`.
            Source::Pll if self.hse_dead && self.cfgr >> 16 & 1 != 0 => self.coast_hz,
            Source::Pll => self.pll_input() * f64::from((self.cfgr >> 18 & 15).min(14) + 2),
        }
    }
    fn pll_input(&self) -> f64 {
        match self.cfgr >> 16 & 3 {
            0 | 2 => self.hsi_hz / 2.,
            1 => self.crystal.hz.unwrap_or(0.),
            _ => self.crystal.hz.unwrap_or(0.) / 2.,
        }
    }
    pub fn hclk(&self) -> f64 {
        let shift = [1, 2, 3, 4, 6, 7, 8, 9][(self.cfgr >> 4 & 7) as usize];
        self.sysclk()
            / if self.cfgr >> 7 & 1 != 0 {
                f64::from(1 << shift)
            } else {
                1.
            }
    }
    fn divider(field: u32) -> u64 {
        if field & 4 == 0 {
            1
        } else {
            2 << (field & 3)
        }
    }
    /// HCLK cycles in one cycle of the slow and of the fast peripheral bus.
    pub fn buses(&self) -> [u64; 2] {
        [
            Self::divider(self.cfgr >> 8 & 7),
            Self::divider(self.cfgr >> 11 & 7),
        ]
    }
    pub fn wait_states(&self) -> u64 {
        u64::from(self.acr & 7)
    }

    /// The rules that the chip does not enforce, after each change.
    fn check(&mut self) {
        let sysclk = self.sysclk();
        self.time.set(self.hclk());
        let [slow, _] = self.buses();
        // The internal oscillator and a crystal have a tolerance.
        let over = |x: f64, limit: f64| x > limit * 1.002;
        // §3.3.3 "Read access latency".
        let need = [(24e6, 0), (48e6, 1), (f64::MAX, 2)];
        let need = need.iter().find(|n| !over(sysclk, n.0)).map_or(2, |n| n.1);
        if self.wait_states() < need {
            self.note(format!(
                "{} flash wait states at {sysclk} Hz",
                self.wait_states()
            ));
        }
        if over(sysclk, 72e6) {
            self.note(format!("system clock of {sysclk} Hz, over 72 MHz"));
        }
        if over(self.hclk() / slow as f64, 36e6) {
            self.note("APB1 over 36 MHz (§7.3.2)");
        }
    }

    // --- LSI ---
    fn edge(&self) -> u64 {
        self.edge_at(self.time.ps())
    }
    fn edge_at(&self, at: Ps) -> u64 {
        match self.lsi {
            Some(first) if at >= first => ((at - first) as f64 * self.lsi_hz / 1e12) as u64 + 1,
            _ => 0,
        }
    }
    fn date(&self, edge: u64) -> Ps {
        let period = 1e12 / self.lsi_hz;
        let after = |first| first + ((edge.saturating_sub(1)) as f64 * period) as Ps + 1;
        self.lsi.map_or(NEVER, after)
    }
    fn start_lsi(&mut self) {
        if self.lsi.is_none() {
            // DS5319 §5.3.7: 85 µs at most to start.
            self.lsi = Some(self.time.ps() + 85 * US);
        }
    }
    fn rtc_edge(&self) -> Option<u64> {
        // RTCEN, and LSI as its clock. No other clock is modelled.
        (self.bdcr >> 15 & 1 != 0 && self.bdcr >> 8 & 3 == 2).then(|| self.edge())
    }
    fn rtc_sync(&mut self) {
        let Some(edge) = self.rtc_edge() else { return };
        let r = &mut self.rtc;
        if let Some((_, [prlh, prll, cnth, cntl])) = r.busy.filter(|b| b.0 <= edge) {
            let at = r.busy.take().map_or(0, |b| b.0);
            r.count = r.now(at);
            let half = |old: u32, high: Option<u32>, low: Option<u32>| {
                let high = high.map_or(old >> 16, |x| x & 0xffff);
                high << 16 | low.map_or(old & 0xffff, |x| x & 0xffff)
            };
            r.prl = half(r.prl, prlh, prll) & 0xf_ffff;
            r.count = half(r.count, cnth, cntl);
            // §18.4.4: a write of PRL or CNT loads the divider again.
            r.base = at;
        }
        if r.synced <= edge {
            r.crl |= 1 << 3;
        }
    }

    // --- Dates of the next change ---
    pub fn next(&self) -> u64 {
        let dog = if self.dog.on {
            self.date(self.dog_end())
        } else {
            NEVER
        };
        let stop = if self.hse_dead {
            NEVER
        } else {
            self.crystal.stop
        };
        let first = [self.hse_at, self.pll_at, self.css_at, stop, dog];
        let first = first.into_iter().min().unwrap_or(NEVER);
        self.time.cycle_at(first).min(self.switch_at)
    }
    fn dog_end(&self) -> u64 {
        let mut dog = self.dog;
        dog.sync(self.edge());
        dog.next
            .iter()
            .flatten()
            .map(|n| n.0)
            .fold(dog.end(), u64::min)
    }
    /// Time at which a chip without a clock is reset.
    pub fn dog_date(&self) -> Ps {
        if self.dog.on {
            self.date(self.dog.end())
        } else {
            NEVER
        }
    }

    /// True when the watchdog resets the chip.
    pub fn event(&mut self) -> bool {
        let now = self.time.ps();
        let hz = self.crystal.hz.unwrap_or(0.);
        if !self.hse_dead && self.crystal.stop <= now {
            self.hse_dead = true;
            self.hse_at = NEVER;
            self.say("the crystal stops".into());
            if self.cr & CSSON != 0 && self.cr >> 17 & 1 != 0 {
                self.css_at = now + self.monitor;
            }
            self.time.set(self.hclk());
        }
        if self.hse_at <= now {
            self.hse_at = NEVER;
            self.cr |= 1 << 17;
            self.say(format!("crystal ready, {:.3} MHz", hz / 1e6));
            self.plan_switch();
        }
        if self.pll_at <= now {
            self.pll_at = NEVER;
            self.cr |= 1 << 25;
            self.say("PLL locked".into());
            self.plan_switch();
        }
        if self.css_at <= now {
            // §7.2.7.
            self.css_at = NEVER;
            self.nmi = true;
            self.cr &= !(HSEON | 1 << 17);
            if self.source != Source::Hsi {
                self.cr &= !(PLLON | 1 << 25);
                self.cfgr &= !15;
                self.source = Source::Hsi;
            }
            self.time.set(self.hclk());
            self.say("clock security: back to the internal clock, NMI".into());
        }
        if self.switch_at <= self.time.cycle {
            self.switch_at = NEVER;
            let (bits, source) = self.wanted();
            self.source = source;
            self.cfgr = self.cfgr & !12 | bits << 2;
            self.check();
            self.say(format!(
                "system clock {source:?}, {:.3} MHz",
                self.sysclk() / 1e6
            ));
        }
        if self.dog.on {
            let edge = self.edge();
            self.dog.sync(edge);
            return edge >= self.dog.end();
        }
        false
    }

    fn wanted(&self) -> (u32, Source) {
        match self.cfgr & 3 {
            0 => (0, Source::Hsi),
            1 => (1, Source::Hse),
            _ => (2, Source::Pll),
        }
    }
    /// §7.2.6: the switch waits for a ready clock.
    fn plan_switch(&mut self) {
        let (bits, source) = self.wanted();
        let ready = match source {
            Source::Hsi => self.cr >> 1 & 1,
            Source::Hse => self.cr >> 17 & 1,
            Source::Pll => self.cr >> 25 & 1,
        };
        let dead = self.dead == Some(Dead::Switch(bits));
        if bits != self.cfgr >> 2 & 3 && ready != 0 && !dead {
            // A few cycles, not in the manual.
            self.switch_at = self.time.cycle + 8;
        }
    }

    // --- Registers ---
    /// §7.3.7: a peripheral without its clock reads 0. Also gives a note.
    pub fn runs(&mut self, bus: usize, bits: u32, name: &str) -> bool {
        let on = [self.ahb, self.apb1, self.apb2][bus] & bits == bits;
        if !on {
            self.note(format!("access to {name} without its clock"));
        }
        on
    }

    pub fn read_rcc(&mut self, offset: u32) -> Option<u32> {
        Some(match offset {
            0x00 => self.cr,
            0x04 => self.cfgr,
            0x14 => self.ahb,
            0x18 => self.apb2,
            0x1c => self.apb1,
            0x20 => self.bdcr,
            0x24 => {
                // §7.3.10: ready after 3 edges.
                let ready = self.lsi_on() && self.edge() > 3 && self.dead != Some(Dead::Lsi);
                self.csr | u32::from(ready) << 1
            }
            _ => return None,
        })
    }
    fn lsi_on(&self) -> bool {
        self.lsi.is_some()
    }

    pub fn write_rcc(&mut self, offset: u32, x: u32) -> Option<()> {
        let now = self.time.ps();
        match offset {
            0x00 => {
                if x & (1 << 18) != 0 {
                    return None;
                }
                let mut x = x & (0xf9 | HSEON | CSSON | PLLON);
                // §7.3.1: the clock in use cannot be stopped.
                let hse_used = self.source == Source::Hse
                    || self.source == Source::Pll && self.cfgr >> 16 & 1 != 0;
                for (bit, used) in [
                    (1, self.source == Source::Hsi || self.cr & CSSON != 0),
                    (HSEON, hse_used),
                    (PLLON, self.source == Source::Pll),
                ] {
                    if used && x & bit == 0 && self.cr & bit != 0 {
                        self.note("write that stops the clock in use");
                        x |= bit;
                    }
                }
                let old = self.cr;
                self.cr = x | old & 0x0202_ff02;
                let rises = x & !old;
                if rises & HSEON != 0
                    && self.crystal.hz.is_some()
                    && !self.hse_dead
                    && self.dead != Some(Dead::Hse)
                {
                    self.hse_at = now + self.crystal.start;
                }
                if x & HSEON == 0 {
                    (self.hse_at, self.cr) = (NEVER, self.cr & !(1 << 17));
                }
                if rises & PLLON != 0 {
                    let input = self.pll_input();
                    let ready = self.cfgr >> 16 & 1 == 0 || self.cr >> 17 & 1 != 0;
                    // §7.2.3: the source must be ready first. DS5319 §5.3.8: 1 to 25 MHz, 200 µs.
                    if !ready || !(1e6..=25e6).contains(&input) {
                        self.note(format!(
                            "PLL started with an input of {input} Hz, ready: {ready}"
                        ));
                    } else if self.dead != Some(Dead::Pll) {
                        self.pll_at = now + 200 * US;
                    }
                }
                if x & PLLON == 0 {
                    (self.pll_at, self.cr) = (NEVER, self.cr & !(1 << 25));
                }
                if rises & 1 != 0 {
                    self.cr |= 2;
                }
            }
            0x04 => {
                // MCO, USB and ADC prescalers do nothing here. SWS is read only.
                if x & 0xf800_0000 != 0 {
                    return None;
                }
                let mut x = x & !12 | self.cfgr & 12;
                if (x ^ self.cfgr) & 0x003f_0000 != 0 && self.cr & PLLON != 0 {
                    self.note("PLL settings written while it runs (§7.3.2)");
                    x = x & !0x003f_0000 | self.cfgr & 0x003f_0000;
                }
                let old = std::mem::replace(&mut self.cfgr, x);
                self.switch_at = NEVER;
                self.plan_switch();
                if (x ^ old) & 0x3ff0 != 0 {
                    self.check();
                }
            }
            0x14 | 0x18 | 0x1c => {
                let i = [0x14, 0x1c, 0x18].iter().position(|&o| o == offset)?;
                // Bits of a medium-density chip.
                let known = [0x57, 0x1ae6_4807, 0x5e7d][i];
                if x & !known != 0 {
                    return None;
                }
                *[&mut self.ahb, &mut self.apb1, &mut self.apb2][i] = x;
            }
            0x20 => {
                // §5.4.1 and §7.3.9: protected until DBP is set.
                if !self.dbp {
                    self.note("write to the backup domain without DBP");
                    return Some(());
                }
                if x >> 16 & 1 != 0 {
                    (self.bdcr, self.rtc) = (1 << 16, Rtc::default());
                    return Some(());
                }
                if x & !0x8307 != 0 || x & 5 != 0 {
                    return None;
                }
                let selected = self.bdcr >> 8 & 3;
                // Once chosen, it stays until BDRST. Writing 0 changes nothing.
                if selected != 0 && x >> 8 & 3 & !selected != 0 {
                    self.note("RTC clock changed without a reset of the backup domain");
                }
                let x = if selected != 0 {
                    x & !0x300 | selected << 8
                } else {
                    x
                };
                if self.rtc_edge().is_none() && x >> 15 & 1 != 0 {
                    self.rtc.base = self.edge();
                    self.rtc.synced = self.edge() + 1;
                }
                self.bdcr = x;
            }
            0x24 => {
                if x & !0xff00_0003 != 0 {
                    return None;
                }
                let flags = if x >> 24 & 1 != 0 {
                    0
                } else {
                    self.csr & 0xfc00_0000
                };
                self.csr = flags | x & (1 << 24 | 1);
                if x & 1 != 0 {
                    self.start_lsi();
                } else if !self.dog.on {
                    self.lsi = None;
                }
            }
            _ => return None,
        }
        Some(())
    }

    pub fn read_flash(&self, offset: u32) -> Option<u32> {
        // PRFTBS follows PRFTBE.
        let acr = if self.dead == Some(Dead::Flash) {
            0
        } else {
            self.acr
        };
        (offset == 0).then_some(acr & 0x1f | (acr & 0x10) << 1)
    }
    pub fn write_flash(&mut self, offset: u32, x: u32) -> Option<()> {
        if offset != 0 || x & !0x37 != 0 || x & 7 > 2 {
            return None;
        }
        // §3.3.3: the prefetch buffer only changes under 24 MHz.
        if (x ^ self.acr) & 0x10 != 0 && self.sysclk() > 24e6 {
            self.note("prefetch changed over 24 MHz");
        }
        self.acr = x & 0x17;
        self.say(format!("flash: {} wait states", x & 7));
        self.check();
        Some(())
    }

    pub fn read_pwr(&self, offset: u32) -> Option<u32> {
        (offset == 0).then_some(u32::from(self.dbp) << 8)
    }
    pub fn write_pwr(&mut self, offset: u32, x: u32) -> Option<()> {
        self.dbp = x >> 8 & 1 != 0;
        (offset == 0 && x & !0x100 == 0).then_some(())
    }

    pub fn read_rtc(&mut self, offset: u32) -> Option<u32> {
        self.rtc_sync();
        let edge = self.rtc_edge().unwrap_or(self.rtc.base);
        let r = &self.rtc;
        let edge = if self.dead == Some(Dead::RtcCount) {
            r.base
        } else {
            edge
        };
        Some(match offset {
            0x04 => {
                let crl = r.crl | u32::from(r.busy.is_none()) << 5;
                match self.dead {
                    Some(Dead::RtcSync) => crl & !8,
                    Some(Dead::RtcWrite) => crl & !(1 << 5),
                    _ => crl,
                }
            }
            0x18 => r.now(edge) >> 16,
            0x1c => r.now(edge) & 0xffff,
            _ => return None,
        })
    }
    pub fn write_rtc(&mut self, offset: u32, x: u32) -> Option<()> {
        self.rtc_sync();
        if !self.dbp {
            self.note("write to the RTC without DBP");
            return Some(());
        }
        if self.rtc.busy.is_some() {
            self.note("write to the RTC before RTOFF");
            return Some(());
        }
        let edge = self.rtc_edge().unwrap_or(0);
        match offset {
            0x04 => {
                if x & 1 << 3 == 0 && self.rtc.crl & 8 != 0 {
                    // §18.3.3: set again when the registers are copied, one edge later.
                    self.rtc.synced = edge + 1;
                }
                if x & 0x10 != 0 {
                    self.rtc.config.get_or_insert([None; 4]);
                } else if let Some(values) = self.rtc.config.take() {
                    // §18.3.4: at least three edges.
                    self.rtc.busy = Some((edge + 4, values));
                }
                self.rtc.crl = self.rtc.crl & x & 0xf | x & 0x10;
            }
            0x08 | 0x0c | 0x18 | 0x1c => {
                let i = [0x08, 0x0c, 0x18, 0x1c].iter().position(|&o| o == offset)?;
                match &mut self.rtc.config {
                    Some(values) => values[i] = Some(x),
                    None => self.note("write to the RTC without CNF"),
                }
            }
            _ => return None,
        }
        Some(())
    }

    pub fn read_dog(&mut self, offset: u32) -> Option<u32> {
        let edge = self.edge();
        self.dog.sync(edge);
        let dead = self.dead == Some(Dead::WatchdogSettings);
        let [prescaler, reload] = self.dog.next.map(|n| u32::from(n.is_some() || dead));
        (offset == 0x0c).then_some(reload << 1 | prescaler)
    }
    pub fn write_dog(&mut self, offset: u32, x: u32) -> Option<()> {
        let edge = self.edge();
        self.dog.sync(edge);
        match (offset, x) {
            (0x00, 0x5555) => self.dog.open = true,
            (0x00, 0xaaaa | 0xcccc) => {
                self.dog.open = false;
                if x == 0xcccc && !self.dog.on {
                    // §7.2.5: the watchdog starts LSI.
                    self.start_lsi();
                    (self.dog.on, self.dog.base) = (true, edge);
                    self.say("watchdog on".into());
                } else if x == 0xaaaa {
                    self.dog.advance(edge.max(self.dog.base));
                    self.dog.count = self.dog.reload;
                    self.dog.fed += 1;
                }
            }
            (0x04 | 0x08, _) => {
                let i = (offset / 4 - 1) as usize;
                if !self.dog.open || self.dog.next[i].is_some() || x > [7, 0xfff][i] {
                    self.note("watchdog setting refused: no key, or the last one waits");
                    return Some(());
                }
                // §19.4.4: up to 5 cycles of LSI.
                self.dog.next[i] = Some((edge + 5, x));
                self.say(format!("watchdog {} {x}", ["prescaler", "reload"][i]));
            }
            _ => return None,
        }
        Some(())
    }
}

impl Rtc {
    fn now(&self, edge: u64) -> u32 {
        let ticks = edge.saturating_sub(self.base) / (u64::from(self.prl) + 1);
        self.count.wrapping_add(ticks as u32)
    }
}
