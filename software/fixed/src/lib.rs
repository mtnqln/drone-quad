#![no_std]
#![forbid(unsafe_code)]
//! Integer radio-only kernel. All calibration and board timing are unverified.
mod control;
mod observer;
mod power;
mod safety;
mod split;
use control::{Controller, Filter};
use observer::Observer;
use power::{Battery, Descent};
pub use power::{Fault, Level};
pub use safety::CutReason;
use safety::Safety;
use split::Setpoint;
pub use split::{Decision, Fast, Job, Slow, MAX_AGE};

#[derive(Clone, Copy)]
pub struct Settings {
    /// 400, 500, 1000, 2000, 4000 or 8000 Hz.
    pub hz: u32,
    /// Descent thrust in 1/2000, 1..1999.
    pub descent: u16,
    /// Drag / mass, in 0.001/s, 20..1000.
    pub drag_milli: u16,
    pub soft_descent: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            hz: 1000,
            descent: 440,
            drag_milli: 200,
            soft_descent: true,
        }
    }
}

#[derive(Clone, Copy)]
pub struct Sample {
    pub time_us: u64,
    pub imu_us: u64,
    /// FLU axes. 1024 counts per rad/s, 200 counts per m/s².
    pub gyro: [i16; 3],
    pub accel: [i16; 3],
    pub gyro_valid: bool,
    pub accel_valid: bool,
    pub battery_mv: Option<u16>,
}

impl Sample {
    /// Convert FLU counts once, before either kernel. Round to nearest.
    /// Q30 product < 2^46. For either odd denominator d the closest
    /// half is >= 1/(2d) away, more than the Q30 error (32768/2^31).
    pub fn scale_raw(mut self) -> Self {
        const GYRO: i64 = ((10240 << 30) + 9397 / 2) / 9397;
        const ACCEL: i64 = ((250 << 30) + 261 / 2) / 261;
        let scale = |x: i16, k: i64| ((i64::from(x) * k + (1 << 29)) >> 30) as i32;
        self.gyro = self.gyro.map(|x| {
            let v = scale(x, GYRO);
            self.gyro_valid &= i16::try_from(v).is_ok();
            v.clamp(-32768, 32767) as i16
        });
        self.accel = self.accel.map(|x| scale(x, ACCEL) as i16);
        self
    }
}

#[derive(Clone, Copy)]
pub struct Command {
    pub age_us: i64,
    pub enabled: bool,
    /// Roll, pitch (mrad), yaw (mrad/s).
    pub axes: [i16; 3],
    /// 0..=2000.
    pub throttle: u16,
}

#[derive(Default, Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    #[default]
    Idle,
    Pilot,
    Descent,
    Cut,
    Stop,
}

#[derive(Clone, Copy)]
pub struct Output {
    /// Quad X M1..M4, 0..=2000. Zero is stopped.
    pub motors: [u16; 4],
    pub armed: bool,
    pub mode: Mode,
    pub reason: Option<CutReason>,
    pub level: Level,
    pub fault: Fault,
    /// Diagnostic only. Stopped ZYX angles beyond vertical are unreliable.
    pub angles_urad: Option<[i32; 3]>,
}

#[derive(Default)]
struct Guard {
    mode: Mode,
    flown: bool,
    previous: Option<[i16; 3]>,
    repeated: u32,
    rail: u32,
    lost: u32,
    descent: Descent,
}

impl Guard {
    fn off(&mut self, mode: Mode) {
        *self = Self {
            mode,
            previous: self.previous,
            repeated: self.repeated,
            ..Self::default()
        };
    }

    fn validate(&mut self, s: &Sample, a: &mut [i32; 3], dt: u32) -> bool {
        // All gyro counts are within ±32 rad/s, below the 35 rad/s guard.
        let valid = if a.iter().any(|v| v.abs() >= 31380) {
            self.rail = self.rail.saturating_add(dt);
            if self.flown {
                *a = a.map(|x| x.clamp(-31400, 31400));
            }
            s.gyro_valid && s.accel_valid && self.rail < 50000 && a.iter().all(|v| v.abs() <= 32000)
        } else {
            self.rail = 0;
            s.gyro_valid && s.accel_valid
        };
        if !valid {
            let mode = if self.mode == Mode::Idle {
                Mode::Idle
            } else {
                Mode::Stop
            };
            *self = Self {
                mode,
                ..Self::default()
            };
        }
        valid
    }

    fn request(
        &mut self,
        radio: Option<&Command>,
        start: bool,
        gyro: [i16; 3],
        acc: &[i32; 3],
        cfg: &Settings,
        timing: [u32; 2],
    ) -> Option<([i32; 3], i32)> {
        use Mode::*;
        let [dt, period] = timing;
        self.repeated = if self.previous == Some(gyro) {
            self.repeated.saturating_add(dt)
        } else {
            period
        };
        self.previous = Some(gyro);
        if radio.is_some_and(|r| !r.enabled) {
            self.off(Idle);
        } else if matches!(self.mode, Cut | Stop) {
            self.off(self.mode);
        } else if self.mode == Idle && !(start && radio.is_some_and(|r| r.throttle <= 100)) {
            self.off(Idle);
        } else if self.repeated >= 50000 {
            self.off(if self.mode == Idle { Idle } else { Stop });
        } else if let Some(r) = radio {
            if self.mode == Descent {
                self.descent = Default::default();
            }
            self.descent.full_stick = r.throttle >= 1900;
            self.mode = Pilot;
            self.lost = 0;
            self.flown |= r.throttle > 100;
            let [x, y, z] = r.axes;
            let axes = [x.clamp(-650, 650), y.clamp(-650, 650), z.clamp(-4500, 4500)];
            return Some((
                axes.map(|v| i32::from(v) * 1000),
                i32::from(r.throttle) * 500,
            ));
        } else {
            if self.flown {
                if self.mode == Descent {
                    self.lost = self.lost.saturating_add(dt);
                }
                let base = i32::from(cfg.descent) * 500;
                let throttle = if cfg.soft_descent {
                    self.descent.step(*acc, dt, self.lost, base)
                } else {
                    (self.lost < 3_000_000).then_some(base)
                };
                if let Some(t) = throttle {
                    self.mode = Descent;
                    return Some(([0; 3], t));
                }
            }
            self.off(Cut);
        }
        None
    }
}

enum Restart {
    Off(u64),
    On(u64),
}

pub struct Kernel {
    cfg: Settings,
    period: u32,
    failed: bool,
    previous: Option<Sample>,
    previous_accel: u64,
    corrected: Option<u64>,
    radio: Option<Command>,
    restart: Option<Restart>,
    guard: Guard,
    battery: Battery,
    safety: Safety,
    filter: Filter,
    observer: Observer,
    tilted: bool,
    elapsed: u32,
    raw_sum: [i32; 3],
    samples: u8,
    uniform: bool,
    sum: [i64; 3],
    pid: Controller,
}

impl Kernel {
    /// Invalid settings latch Stop.
    pub fn new(cfg: &Settings) -> Self {
        let filter = Filter::new(cfg.hz);
        let failed = filter.is_none()
            || !(1..2000).contains(&cfg.descent)
            || !(20..=1000).contains(&cfg.drag_milli);
        Self {
            cfg: *cfg,
            period: 1_000_000 / cfg.hz.max(1),
            failed,
            previous: None,
            previous_accel: 0,
            corrected: None,
            radio: None,
            restart: None,
            guard: Guard::default(),
            battery: Battery::default(),
            safety: Safety::default(),
            filter: filter.unwrap_or_default(),
            observer: Observer::new(cfg.drag_milli),
            tilted: false,
            elapsed: 0,
            raw_sum: [0; 3],
            samples: 0,
            uniform: true,
            sum: [0; 3],
            pid: Controller::default(),
        }
    }

    pub fn step(&mut self, s: &Sample, radio: Option<Command>) -> Output {
        self.run(s, s.imu_us, radio, &mut Setpoint::default())
    }

    fn run(
        &mut self,
        s: &Sample,
        accel_us: u64,
        radio: Option<Command>,
        plan: &mut Setpoint,
    ) -> Output {
        if !self.failed {
            if let Some(out) = self.tick(s, accel_us, radio, plan) {
                return out;
            }
            self.failed = true;
        }
        self.output(Mode::Stop, [0; 4])
    }
    fn output(&self, mode: Mode, motors: [u16; 4]) -> Output {
        let armed = matches!(mode, Mode::Pilot | Mode::Descent);
        let angles = self.observer.angles();
        Output {
            mode,
            armed,
            motors,
            reason: self.safety.reason,
            level: self.battery.level,
            fault: self.battery.fault,
            angles_urad: (armed || angles[1].abs() < 1_570_796).then_some(angles),
        }
    }
    fn small(&self) -> bool {
        let [x, y, _] = self.observer.angles();
        x.abs() <= 400000 && y.abs() <= 400000
    }

    fn frame(&mut self, mut radio: Option<Command>, dt: u32) -> Option<Command> {
        if let Some(last) = &mut self.radio {
            last.age_us = last.age_us.saturating_add(i64::from(dt));
            let r = radio.as_mut()?;
            if r.age_us > last.age_us || (r.age_us == last.age_us && r.axes != last.axes) {
                return None;
            }
            if r.age_us == last.age_us {
                r.throttle = last.throttle;
                r.enabled &= last.enabled;
            }
        }
        self.radio = radio;
        radio
    }

    fn reset_window(&mut self) {
        self.elapsed = 0;
        self.raw_sum = [0; 3];
        self.samples = 0;
        self.uniform = true;
        self.sum = [0; 3];
    }

    // Sums <= 127e6 µrad/s × 7500 µs. A missed slot extends the last gyro.
    // Up to 16 uniform-period samples fit i32 (16 * 127e6 < i32::MAX).
    fn integrate(&mut self, g: [i16; 3], us: u32) -> [i32; 3] {
        let rate = self.filter.step(g);
        if self.uniform && us == self.period && self.samples < 16 {
            for (sum, r) in self.raw_sum.iter_mut().zip(rate) {
                *sum += r;
            }
            self.samples += 1;
        } else {
            if self.uniform {
                let p = i64::from(self.period);
                for (sum, r) in self.sum.iter_mut().zip(self.raw_sum) {
                    *sum = i64::from(r) * p;
                }
                self.uniform = false;
            }
            for (sum, r) in self.sum.iter_mut().zip(rate) {
                *sum += i64::from(r) * i64::from(us);
            }
        }
        rate
    }

    fn window_rates(&self, window: u32) -> [i32; 3] {
        if self.uniform {
            match self.samples {
                1 => self.raw_sum,
                2 => self.raw_sum.map(|x| x / 2),
                4 => self.raw_sum.map(|x| x / 4),
                5 => self.raw_sum.map(|x| x / 5),
                n => self.raw_sum.map(|x| x / i32::from(n)),
            }
        } else {
            self.sum.map(|x| observer::average(x, window))
        }
    }

    #[cold]
    #[inline(never)]
    fn handle_restart(
        &mut self,
        state: Restart,
        radio: Option<Command>,
        s: &Sample,
        a: &[i32; 3],
    ) -> bool {
        let frame =
            radio.filter(|_| s.gyro_valid && s.accel_valid && a.iter().all(|x| x.abs() <= 32000));
        let stamp = frame.and_then(|r| s.time_us.checked_sub(r.age_us as u64));
        match (state, frame, stamp) {
            (Restart::Off(t), Some(r), Some(u)) if !r.enabled && u > t => {
                self.restart = Some(Restart::On(u))
            }
            (Restart::On(t), Some(r), Some(u)) if !r.enabled && u >= t => {
                self.restart = Some(Restart::On(u))
            }
            (Restart::On(t), Some(r), Some(u)) if r.enabled && u > t => {
                if r.throttle > 100 {
                    self.restart = Some(Restart::Off(s.time_us));
                }
            }
            _ => {
                self.restart = Some(Restart::Off(s.time_us));
                return true;
            }
        }
        false
    }

    #[cold]
    #[inline(never)]
    fn gravity_recover(&mut self, a: [i32; 3]) {
        if self.observer.gravity(a, self.cfg.drag_milli) {
            self.tilted = !self.small();
        }
    }

    fn tick(
        &mut self,
        s: &Sample,
        accel_us: u64,
        radio: Option<Command>,
        plan: &mut Setpoint,
    ) -> Option<Output> {
        let p = self.period;
        let mut dt = p;
        // A held value may become invalid with age. It never becomes valid again on the same date.
        if s.time_us.checked_sub(s.imu_us)? > 2500 {
            return None;
        }
        if let Some(prev) = &self.previous {
            let gap = s.time_us.checked_sub(prev.time_us)?;
            if gap < u64::from(p)
                || s.imu_us < prev.imu_us
                || (s.imu_us == prev.imu_us
                    && (prev.gyro != s.gyro || prev.gyro_valid != s.gyro_valid))
                || accel_us < self.previous_accel
                || (accel_us == self.previous_accel
                    && (prev.accel != s.accel || (s.accel_valid && !prev.accel_valid)))
            {
                return None;
            }
            if gap > u64::from(p + 2500) {
                if self.guard.mode != Mode::Idle {
                    return None;
                }
                self.restart = Some(Restart::Off(s.time_us));
                self.reset_window();
                self.radio = None;
            } else {
                dt = gap as u32;
            }
        }
        let mut a = s.accel.map(i32::from);
        let radio = radio.filter(|r| (0..=500000).contains(&r.age_us) && r.throttle <= 2000);
        if let Some(state) = self.restart.take() {
            if self.handle_restart(state, radio, s, &a) {
                self.previous = Some(*s);
                self.previous_accel = accel_us;
                return Some(self.output(Mode::Stop, [0; 4]));
            }
        }
        // Valid settings imply p >= 125, p <= dt <= p+2500, at most 20 catch-up slots.
        let mut left = dt;
        if left >= 2 * p {
            let prev = self.previous.as_ref()?;
            let prev_gyro = if prev.gyro_valid { prev.gyro } else { [0; 3] };
            while left >= 2 * p {
                self.integrate(prev_gyro, p);
                left -= p;
            }
        }
        self.previous = Some(*s);
        self.previous_accel = accel_us;
        let radio = self.frame(radio, dt);
        let valid = self.guard.validate(s, &mut a, dt);
        let idle = self.guard.mode == Mode::Idle;
        let start = idle
            && !self.tilted
            && self.small()
            && self.safety.can_arm(a[2])
            && self.battery.can_arm(s.battery_mv);
        let request = if valid {
            self.guard
                .request(radio.as_ref(), start, s.gyro, &a, &self.cfg, [dt, p])
        } else {
            None
        };
        if idle && request.is_some() {
            self.safety.arm(a[2]);
        }

        let mut gyro = [0; 3];
        let mut window = 0;
        if valid {
            gyro = self.integrate(s.gyro, left);
            self.elapsed += dt;
            let period = if matches!(self.cfg.hz, 500 | 1000) {
                2000
            } else {
                2500
            };
            if self.elapsed >= period {
                window = self.elapsed;
                let rates = self.window_rates(window);
                let fresh = self.corrected.replace(accel_us) != Some(accel_us);
                let update = self.observer.update(
                    rates,
                    fresh.then_some(a),
                    window,
                    self.guard.mode == Mode::Idle,
                );
                if request.is_some() {
                    update?;
                } else {
                    self.tilted |= update.is_none() || !self.small();
                    if self.tilted && rates.iter().all(|v| v.abs() <= 50000) {
                        self.gravity_recover(a);
                    }
                }
            }
        }
        if !valid || window != 0 {
            self.reset_window();
        }

        let motors = if let Some((target, t)) = request {
            let t = self.battery.step(s.battery_mv, dt, false, t);
            let gyro = self.observer.unbias(gyro);
            let angles = self.observer.angles();
            plan.rates = control::rates(target, angles);
            plan.throttle = t;
            let drive = self.pid.step(plan.rates, gyro, t, dt);
            if window != 0 {
                if let Some(reason) =
                    self.safety
                        .check(target, angles, gyro, a[2], &drive, [window, t as u32])
                {
                    self.safety.reason = Some(reason);
                    self.guard.off(Mode::Stop);
                    self.pid = Controller::default();
                    return Some(self.output(Mode::Stop, [0; 4]));
                }
            }
            drive.motors
        } else {
            self.battery
                .step(s.battery_mv, dt, self.guard.mode == Mode::Idle, 0);
            self.safety.idle(valid.then_some(a[2]), dt);
            self.pid = Controller::default();
            [0; 4]
        };
        Some(self.output(self.guard.mode, motors))
    }
}

#[cfg(test)]
mod window_tests {
    use super::*;

    #[test]
    fn uniform_and_mixed_gyro_windows_match_wide_average() {
        for hz in [400, 500, 1000, 2000, 4000, 8000] {
            let cfg = Settings {
                hz,
                ..Settings::default()
            };
            let mut k = Kernel::new(&cfg);
            let mut ref_filter = Filter::new(hz).unwrap();
            let mut ref_sum = [0i64; 3];
            let mut ref_elapsed = 0u32;
            let p = 1_000_000 / hz;
            for step in 0..30u32 {
                let g = [
                    if step % 2 == 0 { 32000 } else { -31000 },
                    (step as i16).wrapping_mul(1234).wrapping_mul(7),
                    if step % 3 == 0 { -25000 } else { 25000 },
                ];
                let us = if step % 9 == 4 { p + 137 } else { p };
                k.integrate(g, us);
                let rate = ref_filter.step(g);
                for (s, r) in ref_sum.iter_mut().zip(rate) {
                    *s += i64::from(r) * i64::from(us);
                }
                ref_elapsed += us;
                assert_eq!(
                    k.window_rates(ref_elapsed),
                    ref_sum.map(|x| observer::average(x, ref_elapsed)),
                    "hz={hz} step={step}"
                );
                if ref_elapsed >= 2500 {
                    k.reset_window();
                    ref_sum = [0; 3];
                    ref_elapsed = 0;
                }
            }
            // Catch-up: 20 uniform slots at maximum magnitude must not overflow i32 raw_sum.
            k.reset_window();
            ref_sum = [0; 3];
            ref_elapsed = 0;
            for _ in 0..20 {
                k.integrate([i16::MAX, i16::MIN, i16::MAX], p);
                let rate = ref_filter.step([i16::MAX, i16::MIN, i16::MAX]);
                for (s, r) in ref_sum.iter_mut().zip(rate) {
                    *s += i64::from(r) * i64::from(p);
                }
                ref_elapsed += p;
            }
            assert_eq!(
                k.window_rates(ref_elapsed),
                ref_sum.map(|x| observer::average(x, ref_elapsed)),
                "catch-up hz={hz}"
            );
        }
    }
}
