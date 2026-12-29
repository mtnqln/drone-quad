//! Petit-drone 3S assumptions from vol/battery. Time in µs (125..5000 per tick),
//! throttle in millionths (0..1_000_000). A battery fault never cuts the motors.
use crate::observer;

/// Exact `(i64::from(d) * i64::from(dt) / 1_000_000) as i32` for `|d| <= 900_000_000`.
fn scale_us(d: i32, dt: u32) -> i32 {
    match dt {
        125 => d / 8000,
        250 => d / 4000,
        500 => d / 2000,
        1000 => d / 1000,
        2000 => d / 500,
        2500 => d / 400,
        1..=20_000 => {
            let q = d / 10_000;
            let r = d - q * 10_000;
            let us = dt as i32;
            (q * us + r * us / 10_000) / 100
        }
        _ => observer::divide_i32(i64::from(d) * i64::from(dt), 1_000_000),
    }
}

/// Exact unsigned `n / u64::from(d)` for `d > 0` without 64-bit division helpers.
fn div_u64_u32(n: u64, d: u32) -> i64 {
    let hi = (n >> 32) as u32;
    let q_hi = if hi >= d { hi / d } else { 0 };
    let rem = if hi >= d { hi % d } else { hi };
    let low_n = (u64::from(rem) << 32) | u64::from(n as u32);
    let q_lo = observer::div_u64_u32_fit(low_n, d);
    ((u64::from(q_hi) << 32) | u64::from(q_lo)) as i64
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Level {
    #[default]
    Unknown,
    Normal,
    Warning,
    Limited,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Fault {
    #[default]
    None,
    Missing,
    Frozen,
    Absurd,
}

#[derive(Default)]
pub(crate) struct Battery {
    pub(crate) level: Level,
    pub(crate) fault: Fault,
    filtered: Option<i32>,
    last_mv: u16,
    low: i32,
    high: i32,
    same_us: u32,
    missing_us: u32,
    bad_us: u32,
    hold_us: u32,
    limited_us: u32,
}

// 10 nV units. The 1 s low pass stays between 500_000_000 and 1_400_000_000.
const MV: i32 = 100_000;

impl Battery {
    pub(crate) fn can_arm(&self, mv: Option<u16>) -> bool {
        match self.filtered {
            Some(v) => v >= 10800 * MV,
            None => !matches!(mv, Some(5000..10800)),
        }
    }

    pub(crate) fn step(&mut self, mv: Option<u16>, dt: u32, idle: bool, throttle: i32) -> i32 {
        if idle {
            self.hold_us = 0;
            self.limited_us = 0;
            if self.level == Level::Limited {
                self.level = Level::Warning;
            }
        }
        self.missing_us = if mv.is_none() {
            self.missing_us.saturating_add(dt)
        } else {
            0
        };
        if let Some(v @ 5000..=14000) = mv {
            self.bad_us = 0;
            if !idle && throttle > 50_000 && self.last_mv == v {
                self.same_us = self.same_us.saturating_add(dt);
                self.low = self.low.min(throttle);
                self.high = self.high.max(throttle);
            } else {
                self.last_mv = v;
                self.same_us = 0;
                self.low = throttle;
                self.high = throttle;
            }
            if self.same_us >= 5_000_000
                || (self.same_us >= 2_000_000 && self.high - self.low >= 200_000)
            {
                self.fault = Fault::Frozen;
            } else {
                self.fault = Fault::None;
                self.update(i32::from(v) * MV, dt, idle);
            }
        } else {
            self.bad_us = self.bad_us.saturating_add(dt);
            if mv.is_some() {
                self.fault = Fault::Absurd;
            } else if self.missing_us >= 500_000 {
                self.fault = Fault::Missing;
            }
            if idle && self.bad_us >= 500_000 {
                self.level = Level::Unknown;
                self.filtered = None;
            }
        }
        // 4% per second down to 85%.
        throttle.min(1_000_000 - self.limited_us as i32 / 25)
    }

    fn update(&mut self, raw: i32, dt: u32, idle: bool) {
        use Level::*;
        let v = self.filtered.get_or_insert(raw);
        *v += scale_us(raw - *v, dt);
        if idle {
            self.level = if *v < 10500 * MV { Warning } else { Normal };
        } else if self.level == Limited {
            self.limited_us = (self.limited_us + dt).min(3_750_000);
        } else {
            if self.level == Unknown {
                self.level = Normal;
            }
            let threshold = if self.level == Normal { 10500 } else { 9900 };
            self.hold_us = if *v < threshold * MV {
                self.hold_us + dt
            } else {
                0
            };
            if self.hold_us >= 2_000_000 {
                self.hold_us = 0;
                self.level = if self.level == Normal {
                    Warning
                } else {
                    Limited
                };
            }
        }
    }
}

#[derive(Default)]
pub(crate) struct Descent {
    pub(crate) full_stick: bool,
    elapsed: u32,
    sum: [i32; 3],
    first_z: i32,
    changed_z: bool,
    throttle: i32,
    supported: u32,
    rebound: u8,
    unload: bool,
}

impl Descent {
    pub(crate) fn step(&mut self, accel: [i32; 3], dt: u32, age: u32, base: i32) -> Option<i32> {
        if age == 0 {
            self.throttle = if self.full_stick {
                base * 15 / 100
            } else {
                base
            };
        }
        if self.elapsed == 0 {
            self.first_z = accel[2];
            self.changed_z = false;
        }
        self.changed_z |= accel[2] != self.first_z;
        // |a| <= 32000 counts at 200 counts/(m/s²), window < 55000 µs.
        for (sum, a) in self.sum.iter_mut().zip(accel) {
            *sum += a * dt as i32;
        }
        self.elapsed += dt;
        if self.elapsed >= 50_000 {
            self.adjust(age, base);
            self.elapsed = 0;
            self.sum = [0; 3];
        }
        let landed = age >= 3_000_000 && self.supported >= 300_000;
        let t = if self.unload {
            self.throttle.min(base * 2 / 5)
        } else {
            self.throttle
        };
        (!landed && age < 10_000_000).then_some(t)
    }

    fn adjust(&mut self, age: u32, base: i32) {
        // Mean in µm/s² (±160e6), square <= 7.68e16. Same two Newton steps
        // as vol/descent. The first estimate is always >= 4_905_000.
        let [x, y, z] = self.sum.map(|s| {
            if self.elapsed == 50_000 {
                i64::from(s / 10)
            } else {
                // |s * 5000 / elapsed| <= 160e6, fits i32 without saturation.
                let n = i64::from(s) * 5000;
                let q = observer::div_u64_u32_fit(n.unsigned_abs(), self.elapsed) as i32;
                i64::from(if n < 0 { -q } else { q })
            }
        });
        let square = (x * x + y * y + z * z) as u64;
        let near = (9_810_000 + div_u64_u32(square, 9_810_000)) / 2;
        let force = (near + div_u64_u32(square, near as u32)) / 2;
        let before = self.throttle;
        if self.full_stick && age < 700_000 {
            self.throttle = base * 15 / 100;
        } else if !self.changed_z {
            self.throttle = base;
        } else if age >= 250_000 {
            let diff = (8_350_000 - force.min(13_350_000)) as i32;
            let change = (diff * 18 / 1000).max(-90_000).min(60_000);
            self.throttle = (before + change).clamp(base, base.max(650_000));
        }

        let carried = self.rebound > 0 && force >= 9_310_000;
        if age >= 250_000 && (square > 20_000_000_u64.pow(2) || carried) {
            self.rebound = self.rebound.max(if carried { 10 } else { 2 });
        }
        self.unload = self.rebound > 0;
        if self.unload {
            self.rebound -= 1;
            self.throttle = if carried {
                base
            } else {
                self.throttle.min(before)
            };
        }
        if age >= 2_600_000 && (force - 9_810_000).abs() < 500_000 {
            self.supported = self.supported.saturating_add(self.elapsed);
            self.throttle = base * 2 / 5;
        } else {
            self.supported = 0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resting_voltage_and_missing_adc() {
        let mut b = Battery::default();
        assert!(b.can_arm(Some(10800)));
        assert!(!b.can_arm(Some(10799)));
        assert!(b.can_arm(Some(4999)));
        b.step(Some(10499), 1000, true, 0);
        assert_eq!(b.level, Level::Warning);
        b.step(Some(14001), 1000, true, 0);
        assert_eq!(b.fault, Fault::Absurd);
        for _ in 0..498 {
            b.step(None, 1000, true, 0);
        }
        assert!(!b.can_arm(None));
        b.step(None, 1000, true, 0);
        assert!(b.can_arm(None));
        assert_eq!(b.level, Level::Unknown);
        b.step(None, 1000, true, 0);
        assert_eq!(b.fault, Fault::Missing);
    }

    #[test]
    fn warning_then_slow_limit_and_frozen_adc() {
        let mut b = Battery::default();
        for i in 1..=8000 {
            let out = b.step(Some(9200 + i % 2), 1000, false, 1_000_000);
            assert_eq!(
                b.level,
                match i {
                    1..=1999 => Level::Normal,
                    2000..=3999 => Level::Warning,
                    _ => Level::Limited,
                }
            );
            assert_eq!(
                out,
                (1_000_000 - (i as i32 - 4000).max(0) * 40).max(850_000)
            );
        }
        for i in 1..=2000 {
            assert_eq!(b.step(Some(9200), 1000, false, 800_000), 800_000);
            assert_eq!(b.fault, if i < 2000 { Fault::None } else { Fault::Frozen });
        }
        assert_eq!(b.step(None, 1000, false, 1_000_000), 850_000);
        b.step(Some(12000), 1000, true, 0);
        assert_eq!(b.fault, Fault::None);
        assert_eq!(b.step(None, 1000, false, 1_000_000), 1_000_000);
    }

    #[test]
    fn support_at_any_tilt_or_hard_timeout() {
        for (accel, end) in [
            ([1962, 0, 0], 3_000_000),
            ([0; 3], 10_000_000),
            ([-32000; 3], 10_000_000),
        ] {
            let mut d = Descent {
                full_stick: true,
                ..Default::default()
            };
            for age in (0..end).step_by(5000) {
                let t = d.step(accel, 5000, age, 250_000).unwrap();
                let carried = accel == [-32000; 3] && age >= 345_000;
                let supported = accel == [1962, 0, 0] && age >= 2_645_000;
                let expected = if carried || supported {
                    100_000
                } else if age < 745_000 {
                    37_500
                } else {
                    250_000
                };
                assert_eq!(t, expected, "{accel:?} at {age} µs");
            }
            assert_eq!(d.step(accel, 5000, end, 250_000), None);
        }
    }

    #[test]
    fn live_thrust_axis_can_raise_throttle_until_impact() {
        let mut d = Descent::default();
        let mut last = None;
        for i in 0..400 {
            let z = if i < 350 { 1400 + (i % 2) as i32 } else { 4200 };
            last = d.step([0, 0, z], 1000, i * 1000, 250_000);
            if i == 349 {
                assert!(last.unwrap() > 250_000);
            }
        }
        assert_eq!(last, Some(100_000));
    }

    #[test]
    fn fast_power_math_matches_wide_division() {
        for dt in [125, 250, 500, 999, 1000, 1001, 2000, 2500, 4999, 5000, 7500] {
            for d in [
                -900_000_000,
                -500_000_000,
                -10_001,
                -10_000,
                -9_999,
                -1,
                0,
                1,
                9_999,
                10_000,
                10_001,
                500_000_000,
                900_000_000,
            ] {
                assert_eq!(
                    scale_us(d, dt),
                    (i64::from(d) * i64::from(dt) / 1_000_000) as i32,
                    "d={d} dt={dt}"
                );
            }
        }
        for d in [4_905_000u32, 9_810_000, 10_000_000, 138_564_065, u32::MAX] {
            for n in [
                0u64,
                1,
                u64::from(u32::MAX),
                u64::from(u32::MAX) + 1,
                76_800_000_000_000_000,
            ] {
                assert_eq!(div_u64_u32(n, d), (n / u64::from(d)) as i64, "n={n} d={d}");
            }
        }
        let mut seed = 0x3450_0201u32;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed
        };
        for _ in 0..200_000 {
            let d = (next() % 1_800_000_001) as i32 - 900_000_000;
            let dt = next() % 7500 + 1;
            assert_eq!(
                scale_us(d, dt),
                (i64::from(d) * i64::from(dt) / 1_000_000) as i32
            );
            let n = (u64::from(next()) << 24 ^ u64::from(next())) % 76_800_000_000_000_001;
            let div = next() % (u32::MAX - 4_905_000) + 4_905_000;
            assert_eq!(div_u64_u32(n, div), (n / u64::from(div)) as i64);
        }
        for force in [
            0i64,
            4_905_000,
            8_350_000,
            13_349_999,
            13_350_000,
            13_350_001,
            280_000_000,
        ] {
            let old = ((8_350_000 - force) * 18 / 1000).clamp(-90_000, 60_000) as i32;
            let diff = (8_350_000 - force.min(13_350_000)) as i32;
            let new = (diff * 18 / 1000).max(-90_000).min(60_000);
            assert_eq!(new, old, "force={force}");
        }
    }
}
