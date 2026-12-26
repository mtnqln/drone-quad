#![no_std]
#![forbid(unsafe_code)]
pub mod board;
pub mod console;
pub mod live;
pub mod profile;
pub mod records;
pub mod sectors;
pub mod serial;
pub mod setup;
use drivers::{
    icm42688::Sample,
    radio::{Protocol, Received},
};
pub const PLL_M: u32 = board::HSE / 1_000_000;
pub const PLL_N: u32 = 336;
pub const PLL_Q: u32 = 7;
pub const CPU: u32 = board::HSE / PLL_M * PLL_N / 2;
pub const USB_CLOCK: u32 = board::HSE / PLL_M * PLL_N / PLL_Q;
pub const APB1: u32 = CPU / 4;
pub const PSC: u32 = APB1 * 2 / 1_000_000 - 1;
pub const HZ: u32 = 8000;
pub const PERIOD: u64 = 1_000_000 / HZ as u64;
pub const BRR: u32 = (APB1 + 57600) / 115200;

/// USART2 registers (RM0090, bits checked with `stm32f4` 0.16.0). The STM32F405 cannot invert the line.
#[derive(Debug, PartialEq, Eq)]
pub struct Uart {
    pub brr: u32,
    pub cr1: u32,
    pub cr2: u32,
}

pub const fn uart(protocol: Protocol) -> Uart {
    // UE, RXNEIE, RE.
    let on = 1 << 13 | 1 << 5 | 1 << 2;
    match protocol {
        // 8 data bits, no parity, 1 stop bit.
        Protocol::Ibus => Uart {
            brr: BRR,
            cr1: on,
            cr2: 0,
        },
        // M and PCE: 8 data bits and an even parity bit. STOP = 2 stop bits.
        Protocol::Sbus => Uart {
            brr: APB1 / 100_000,
            cr1: on | 1 << 12 | 1 << 10,
            cr2: 2 << 12,
        },
    }
}
pub const BIT: u16 = (CPU / 300_000) as u16;
#[derive(Default)]
pub struct Time {
    last: u32,
    total: u64,
}
impl Time {
    /// Read at least once per hardware wrap (the watchdog resets sooner).
    pub fn read(&mut self, raw: u32) -> u64 {
        self.total = self
            .total
            .saturating_add(raw.wrapping_sub(self.last) as u64);
        self.last = raw;
        self.total
    }
}
/// Use the timer boundary so IRQ jitter cannot produce a short kernel tick.
pub fn slot(now: u64) -> u64 {
    now - now % PERIOD
}
pub fn healthy(start: u64, end: u64, cycles: u32) -> bool {
    (start..start + PERIOD).contains(&end) && cycles > 0 && cycles < CPU / HZ
}
#[derive(Default)]
pub struct Load {
    pub max: u32,
    pub mean: u32,
    sum: u64,
    n: u32,
}
impl Load {
    pub fn record(&mut self, c: u32) {
        self.max = self.max.max(c);
        if self.n == u32::MAX {
            self.n = 0;
            self.sum = 0;
        }
        self.n += 1;
        self.sum += u64::from(c);
        self.mean = (self.sum / u64::from(self.n)) as u32;
    }
}
pub struct Ring {
    bytes: [u8; 64],
    /// One bit per place: this byte, or the one after it, was damaged or lost.
    damaged: u64,
    head: usize,
    len: usize,
    pub lost: u32,
}
impl Default for Ring {
    fn default() -> Self {
        Self::new()
    }
}
impl Ring {
    pub const fn new() -> Self {
        Self {
            bytes: [0; 64],
            damaged: 0,
            head: 0,
            len: 0,
            lost: 0,
        }
    }
    pub fn push(&mut self, b: u8) {
        self.store(b, false)
    }
    fn store(&mut self, b: u8, damaged: bool) {
        if self.len == 64 {
            self.lost = self.lost.saturating_add(1);
            self.damaged |= 1 << ((self.head + 63) % 64);
            return;
        }
        let place = (self.head + self.len) % 64;
        self.bytes[place] = b;
        self.damaged = self.damaged & !(1 << place) | u64::from(damaged) << place;
        self.len += 1;
    }
    /// One USART status and data pair. A damaged byte is kept and marked: the i-BUS checksum or
    /// the S-BUS mark refuses the frame. The kernel handles a radio that stays silent.
    pub fn receive(&mut self, status: u32, b: u8) {
        if status & 15 != 0 {
            self.lost = self.lost.saturating_add(1);
        }
        if status & 32 != 0 {
            self.store(b, status & 15 != 0)
        }
    }
    pub fn pop(&mut self) -> Option<u8> {
        self.take().map(|r| r.byte)
    }
    /// Same, with the mark.
    pub fn take(&mut self) -> Option<Received> {
        if self.len == 0 {
            return None;
        }
        let b = Received {
            byte: self.bytes[self.head],
            damaged: self.damaged >> self.head & 1 != 0,
        };
        self.head = (self.head + 1) % 64;
        self.len -= 1;
        Some(b)
    }
}
/// Timer DMA burst, CCR1..3 per update. Two idle rows flush the preload.
pub fn burst(words: [u16; 3]) -> [[u16; 3]; 18] {
    let mut rows = [[0; 3]; 18];
    for (i, row) in rows[..16].iter_mut().enumerate() {
        *row = words.map(|w| {
            if w & (0x8000 >> i) != 0 {
                BIT * 3 / 4
            } else {
                BIT * 3 / 8
            }
        });
    }
    rows
}
#[derive(Default)]
pub struct Rest {
    first: [f32; 3],
    sum: [f32; 3],
    last: Option<u64>,
    count: u32,
}
impl Rest {
    /// Assumed limits in rad/s and m/s². Require 800 distinct near-level readings.
    pub fn add(&mut self, s: Sample) -> Option<[f32; 3]> {
        let [x, y, z] = s.accel;
        if self
            .last
            .is_some_and(|t| s.date_us < t || s.date_us - t > 2500)
            || !s.gyro.iter().all(|v| v.abs() <= 0.05)
            || !(91.0..=101.0).contains(&(x * x + y * y + z * z))
            || !(z > 9. && x.abs() <= 2. && y.abs() <= 2.)
            || (self.count > 0 && (0..3).any(|i| (self.first[i] - s.accel[i]).abs() > 0.35))
        {
            *self = Self::default();
            return None;
        }
        if self.last == Some(s.date_us) {
            return None;
        }
        if self.count == 0 {
            self.first = s.accel
        }
        self.last = Some(s.date_us);
        self.count += 1;
        for (total, v) in self.sum.iter_mut().zip(s.accel) {
            *total += v
        }
        if self.count < 800 {
            return None;
        }
        let [x, y, z] = self.sum;
        // atan(y/z), atan(-x/hypot(y,z)). Ratios below 0.223 allow short series.
        let atan = |t: f32| t * (1. - t * t * (1. / 3. - t * t / 5.));
        let r = y / z;
        let angles = [atan(r), atan(-x / z * (1. - 0.5 * r * r)), 0.];
        *self = Self::default();
        Some(angles)
    }
}

/// DMA2 streams 1 and 5, TC set, no FIFO, direct mode or transfer error.
pub fn complete(flags: u32, control: u32, left: u32) -> bool {
    flags & 0xb40 == 0x800 && control & 1 == 0 && left == 0
}

pub const WATCHDOG_RELOAD: u32 = 33;

/// Only while the settings are erased: divider 64 (code 4), 5.5 to 15.4 s with 17 to 47 kHz LSI.
/// Longer than one erase of 128 KiB (at most 2 s, or 4 s byte by byte; datasheet, not verified).
pub const SAVE_DIVIDER: u32 = 4;
pub const SAVE_RELOAD: u32 = 4095;

pub fn tx_ok(flags: u32, control: u32, left: u32, finished: bool, fifo: &mut u32) -> bool {
    if finished && flags & 0x40 != 0 {
        *fifo = fifo.saturating_add(1);
    }
    if finished {
        complete(flags & !0x40, control, left)
    } else {
        flags & 0x300 == 0 && control & 1 == 0 && left == 0
    }
}

use controle::{
    battery::{BatteryFault, BatteryLevel, BatteryStatus},
    guard::Mode,
    Mesures, Profil, Vol,
};
use drivers::{
    arming::{Gate, State},
    radio::Radio,
};
use setup::{Refusal, Setup};

/// Reads at most one full queue.
fn read_radio<B: Into<Received>>(radio: &mut Radio, now: u64, mut next: impl FnMut() -> Option<B>) {
    for _ in 0..64 {
        let Some(b) = next() else {
            // Only an empty queue proves a silence.
            radio.quiet(now);
            return;
        };
        radio.push(b, now)
    }
}

pub struct Controller {
    pub radio: Radio,
    setup: Setup,
    gate: Gate,
    kernel: Vol<HZ>,
    latest: Option<controle::Sortie>,
}
impl Controller {
    pub fn new(angles: [f32; 3], setup: Setup) -> Option<Self> {
        let profil: Profil = profile::profil(angles);
        let mut kernel = Vol::initialiser(profil)?.with_soft_descent();
        kernel.set_gains(profile::GAINS)?;
        kernel.set_battery(profile::BATTERY)?;
        Some(Self {
            kernel,
            latest: None,
            gate: Gate::default(),
            radio: Radio::new(setup.mapping)?,
            setup,
        })
    }
    pub fn state(&self) -> State {
        self.gate.state()
    }
    pub fn tilt_ok(&self, s: Sample) -> bool {
        drivers::arming::accel_level(s.accel)
            && self
                .latest
                .as_ref()
                .is_none_or(|out| drivers::arming::angles_level(out.angles))
    }
    pub fn battery(&self) -> BatteryStatus {
        self.kernel.battery()
    }
    /// Reads at most one full queue. A bad line cannot end the run.
    pub fn read_radio<B: Into<Received>>(&mut self, now: u64, next: impl FnMut() -> Option<B>) {
        read_radio(&mut self.radio, now, next)
    }
    /// Outer None requires recalibration. Inner None sends stop frames.
    pub fn step(&mut self, now: u64, s: Sample) -> Option<Option<[f32; 4]>> {
        self.step_with_sensors(now, s, None, u16::MAX)
    }
    fn step_with_sensors(
        &mut self,
        now: u64,
        s: Sample,
        rpm: Option<(u64, f32)>,
        vbat_raw: u16,
    ) -> Option<Option<[f32; 4]>> {
        self.setup.hold(&mut self.gate);
        let tilt_ok = self.tilt_ok(s);
        let request = self.gate.update(
            now,
            self.radio.request_for_gate(now),
            true,
            tilt_ok,
            self.radio.assist_requested(),
        );
        let out = self.kernel.pas_battery(
            Mesures {
                temps_us: now,
                imu_us: s.date_us,
                gyro: s.gyro,
                accel: s.accel,
                rpm,
                aide_demandee: false,
            },
            request,
            None,
            board::vbat_volts(vbat_raw),
        );
        let out = self.latest.insert(out);
        let motors = self.gate.motors(out.mode, out.moteurs);
        if matches!(out.mode, Mode::Stop | Mode::Cut)
            || matches!(out.mode, Mode::Pilot | Mode::Descent) && motors.is_none()
        {
            return None;
        }
        Some(motors.map(|m| self.setup.pads(m)))
    }
}

/// 18 updates at 300 kbit/s plus 5 us assumed for launch and bookkeeping.
pub fn can_launch(age_us: u32) -> bool {
    age_us <= PERIOD as u32 - 65
}

pub fn battery(raw: Option<[u16; 2]>) -> [u16; 2] {
    raw.unwrap_or([u16::MAX; 2])
}

/// For debugger `STATS[10]`: 0 normal, 1 warning, 2 throttle limited, 3 arming refused (low battery),
/// 4 sensor missing, 5 sensor frozen, 6 sensor absurd.
pub fn battery_code(status: BatteryStatus) -> u32 {
    if status.level == BatteryLevel::Limited {
        2
    } else if status.arm_refused {
        3
    } else if status.level == BatteryLevel::Warning {
        1
    } else {
        match status.fault {
            BatteryFault::None => 0,
            BatteryFault::Missing => 4,
            BatteryFault::Frozen => 5,
            BatteryFault::Absurd => 6,
        }
    }
}

pub struct Supervisor {
    setup: Setup,
    rest: Rest,
    controller: Option<Controller>,
    last: Option<u64>,
    flying: bool,
    cut: bool,
}
#[derive(Default)]
pub struct Output {
    /// In the order of the board outputs, not of the kernel motors.
    pub motors: Option<[f32; 4]>,
    pub feed: bool,
    flight_progress: bool,
}
impl Output {
    pub fn watchdog(&self, timely: bool, missed: bool, work_us: u64) -> bool {
        self.can_feed(timely, missed) || (self.flight_progress && work_us <= MAX_GAP)
    }

    pub fn can_feed(&self, timely: bool, missed: bool) -> bool {
        timely && !missed && self.feed
    }
}
impl Supervisor {
    pub fn new(setup: Setup) -> Self {
        Self {
            setup,
            rest: Rest::default(),
            controller: None,
            last: None,
            flying: false,
            cut: false,
        }
    }

    pub fn arming(&self) -> Result<(), Refusal> {
        self.setup.arming
    }

    /// After a text command. Starts again from the rest check, so the switch must go off then on.
    /// Does nothing while armed: no command can change the settings then.
    pub fn set_arming(&mut self, arming: Result<(), Refusal>) {
        if self.setup.arming != arming && !self.armed() {
            self.setup.arming = arming;
            self.stop();
        }
    }

    pub fn armed(&self) -> bool {
        self.controller
            .as_ref()
            .is_some_and(|fc| fc.state() == State::Armed)
    }

    pub fn battery(&self) -> BatteryStatus {
        self.controller
            .as_ref()
            .map_or_else(BatteryStatus::default, Controller::battery)
    }

    pub fn read_radio<B: Into<Received>>(&mut self, now: u64, next: impl FnMut() -> Option<B>) {
        if let Some(fc) = &mut self.controller {
            fc.read_radio(now, next);
        } else {
            // Discard queued frames during calibration.
            let mut next = next;
            for _ in 0..64 {
                if next().is_none() {
                    break;
                }
            }
        }
    }

    fn stop(&mut self) -> Output {
        let cut = self.controller.as_ref().map_or(self.cut, |fc| {
            fc.latest.as_ref().is_some_and(|out| out.mode == Mode::Cut)
        });
        *self = Self {
            cut,
            ..Self::new(self.setup)
        };
        Output::default()
    }

    pub fn overrun(&mut self) {
        if !self.flying {
            self.stop();
        }
    }

    pub fn tick(&mut self, now: u64, sample: Option<Sample>, failed: bool) -> Output {
        self.tick_with_sensors(now, sample, failed, None, u16::MAX)
    }
    pub fn tick_with_speed(
        &mut self,
        now: u64,
        sample: Option<Sample>,
        failed: bool,
        rpm: Option<(u64, f32)>,
    ) -> Output {
        self.tick_with_sensors(now, sample, failed, rpm, u16::MAX)
    }
    pub fn tick_with_sensors(
        &mut self,
        now: u64,
        sample: Option<Sample>,
        failed: bool,
        rpm: Option<(u64, f32)>,
        vbat_raw: u16,
    ) -> Output {
        let Some(s) = sample else { return self.stop() };
        let gap = self
            .last
            .replace(now)
            .map_or(Some(PERIOD), |t| now.checked_sub(t));
        let age = now.checked_sub(s.date_us);
        if !matches!(gap, Some(PERIOD..=MAX_GAP))
            || !matches!(age, Some(0..=drivers::icm42688::MAX_AGE_US))
        {
            return self.stop();
        }
        let feed = !failed && gap == Some(PERIOD) && age == Some(PERIOD);
        if (failed || gap != Some(PERIOD)) && !self.flying {
            return self.stop();
        }
        let Some(fc) = &mut self.controller else {
            if let Some(angles) = self.rest.add(s) {
                self.controller = Controller::new(angles, self.setup);
            }
            return Output {
                motors: None,
                feed,
                flight_progress: false,
            };
        };
        let Some(motors) = fc.step_with_sensors(now, s, rpm, vbat_raw) else {
            return self.stop();
        };
        // No ground sensor. Keep the flight flag through low throttle and descent.
        self.flying = motors.is_some()
            && (self.flying
                || fc
                    .radio
                    .request(now)
                    .is_none_or(|r| r.throttle > 0.05 || r.age_us > 500_000));
        Output {
            motors,
            feed,
            flight_progress: self.flying && !failed && age == Some(PERIOD),
        }
    }
}

const MAX_GAP: u64 = PERIOD + drivers::icm42688::MAX_AGE_US;
#[derive(Default)]
pub struct Frames(Option<u64>);
impl Frames {
    pub fn sent(&mut self, now: u64) {
        self.0 = Some(now);
    }
    pub fn expired(&self, now: u64) -> bool {
        self.0.is_some_and(|t| now.saturating_sub(t) > MAX_GAP)
    }
}

pub mod flash;
#[cfg(feature = "motors")]
pub mod link;
#[cfg(feature = "motor-test")]
pub mod motor_test;
#[cfg(feature = "motors")]
pub mod telemetry;
