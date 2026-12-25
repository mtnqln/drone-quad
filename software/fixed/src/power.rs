//! Petit-drone 3S assumptions from vol/battery. Time in µs (125..5000 per tick),
//! throttle in millionths (0..1_000_000). A battery fault never cuts the motors.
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
        *v += (i64::from(raw - *v) * i64::from(dt) / 1_000_000) as i32;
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
        let [x, y, z] = self
            .sum
            .map(|s| i64::from(s) * 5000 / i64::from(self.elapsed));
        let square = x * x + y * y + z * z;
        let near = (9_810_000 + square / 9_810_000) / 2;
        let force = (near + square / near) / 2;
        let before = self.throttle;
        if self.full_stick && age < 700_000 {
            self.throttle = base * 15 / 100;
        } else if !self.changed_z {
            self.throttle = base;
        } else if age >= 250_000 {
            let change = ((8_350_000 - force) * 18 / 1000).clamp(-90_000, 60_000);
            self.throttle = (before + change as i32).clamp(base, base.max(650_000));
        }

        let carried = self.rebound > 0 && force >= 9_310_000;
        if age >= 250_000 && (square > 20_000_000_i64.pow(2) || carried) {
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
}
