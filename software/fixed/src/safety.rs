//! Thresholds and persistence from vol/safety, in millionths and µs.
//! Acceleration enters at 200 counts per m/s². Only vertical force is needed.
use crate::control::Drive;

/// Exact `(i64::from(d) * i64::from(dt) / 30_000) as i32` for `|d| <= 327_680_000`, `dt <= 7500`.
fn filter_delta(d: i32, dt: u32) -> i32 {
    match dt {
        500 => d / 60,
        1000 => d / 30,
        2000 => d / 15,
        2500 => d / 12,
        _ => {
            let q = d / 30_000;
            let r = d - q * 30_000;
            let us = dt as i32;
            q * us + r * us / 30_000
        }
    }
}

/// Exact `n / 1_000_000` for `n <= 3.3e16` without 64-bit division helpers.
fn div_u64_1m(n: u64) -> u64 {
    let m = n >> 6;
    if m <= u32::MAX as u64 {
        u64::from(m as u32 / 15625)
    } else {
        let hi = (m >> 32) as u32;
        let q2 = hi / 15625;
        let r2 = hi % 15625;
        let mid = (r2 << 16) | ((m as u32) >> 16);
        let q1 = mid / 15625;
        let r1 = mid % 15625;
        let lo = (r1 << 16) | (m as u32 & 0xffff);
        let q0 = lo / 15625;
        (u64::from(q2) << 32) | (u64::from(q1) << 16) | u64::from(q0)
    }
}

/// Exact `diff * i64::from(dt) / 10000` for `|diff| <= 33_000_000_000`, `dt <= 7500`.
fn scale_10k(diff: i64, dt: u32) -> i64 {
    let neg = diff < 0;
    let mag = match dt {
        2500 => diff.unsigned_abs() >> 2,
        _ => {
            let m = (diff.unsigned_abs() * u64::from(dt)) >> 4;
            if m <= u32::MAX as u64 {
                u64::from(m as u32 / 625)
            } else {
                let hi = (m >> 16) as u32;
                let q1 = hi / 625;
                let r1 = hi % 625;
                let lo = (r1 << 16) | (m as u32 & 0xffff);
                let q0 = lo / 625;
                (u64::from(q1) << 16) | u64::from(q0)
            }
        }
    };
    if neg {
        -(mag as i64)
    } else {
        mag as i64
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CutReason {
    WildTakeoff,
    Blocked,
    UpsideDown,
    Crash,
}

#[derive(Default)]
struct Axis {
    sign: i32,
    min: i32,
    runaway: u32,
    tumble: u32,
}

impl Axis {
    fn track(&mut self, drive: i32, g: i32, threshold: i32) -> (i32, i32) {
        let s = drive.signum();
        let r = -s * g;
        if drive.abs() < threshold || r <= 0 {
            *self = Self::default();
            return (0, 0);
        }
        if self.sign != s {
            *self = Self {
                sign: s,
                min: r,
                ..Self::default()
            };
        }
        self.min = self.min.min(r);
        (r, r - self.min)
    }
}

fn hold(timer: &mut u32, yes: bool, dt: u32, limit: u32) -> bool {
    *timer = if yes {
        timer.saturating_add(dt)
    } else {
        timer.saturating_sub(2 * dt)
    };
    *timer >= limit && yes
}

fn spinning(timer: &mut u32, peak: &mut i32, r: i32, dt: u32, limit: u32) -> bool {
    if *timer == 0 || r > *peak {
        *peak = r;
    }
    *timer = timer.saturating_add(dt);
    if *timer < limit {
        return false;
    }
    if i64::from(r) * 100 >= i64::from(*peak) * 99 {
        return true;
    }
    *timer = 0;
    false
}

#[derive(Default)]
pub(crate) struct Safety {
    z: Option<i32>,
    inverted: u32,
    confirmed: bool,
    healthy: u32,
    axes: [Axis; 3],
    blocked: u32,
    diagonal: u32,
    corner: u32,
    spin: u32,
    flip: u32,
    peak: i64,
    yaw_peak: i32,
    spin_peak: i32,
    spiral_min: Option<i64>,
    spiral: u32,
    pub reason: Option<CutReason>,
}

impl Safety {
    pub fn can_arm(&self, z: i32) -> bool {
        self.z.unwrap_or(z * 5000) >= -2_000_000
    }
    pub fn arm(&mut self, z: i32) {
        self.reason = None;
        self.z.get_or_insert(z * 5000);
    }
    fn filter(&mut self, z: i32, dt: u32) {
        let z = z * 5000;
        let old = self.z.get_or_insert(z);
        *old += filter_delta(z - *old, dt);
    }
    pub fn idle(&mut self, z: Option<i32>, dt: u32) {
        if let Some(z) = z {
            self.filter(z, dt);
        }
        *self = Self {
            reason: self.reason,
            z: self.z,
            ..Self::default()
        };
    }

    pub fn check(
        &mut self,
        target: [i32; 3],
        angles: [i32; 3],
        gyro: [i32; 3],
        z: i32,
        drive: &Drive,
        timing: [u32; 2],
    ) -> Option<CutReason> {
        use CutReason::*;
        let [dt, throttle] = timing; // dt <= 7500 us
        if z.abs() < 31380 {
            self.filter(z, dt);
        }
        let vertical = self.z.unwrap_or(0);
        if hold(&mut self.inverted, vertical < -3_500_000, dt, 80_000) {
            return Some(UpsideDown);
        }
        if throttle <= 50_000 {
            *self = Self {
                z: self.z,
                inverted: self.inverted,
                confirmed: self.confirmed,
                healthy: self.healthy,
                ..Self::default()
            };
            return None;
        }
        let d = drive.axes;
        let mag = d.map(i32::abs);
        let tilt = angles[0].abs().max(angles[1].abs());
        let yaw = gyro[2].abs();
        let mut r = [0; 3];
        let mut gain = [0; 3];
        for i in 0..3 {
            (r[i], gain[i]) = self.axes[i].track(d[i], gyro[i], if i == 2 { 60000 } else { 80000 });
        }
        if self.confirmed {
            if hold(
                &mut self.spin,
                yaw >= 6_000_000 && mag[0] + mag[1] >= 350000,
                dt,
                100000,
            ) && z >= 31380
            {
                return Some(Crash);
            }
            self.spin = self.spin.min(200000);
            let mut flipping = false;
            for i in 0..2 {
                let strong = mag[i] >= 200000;
                if hold(
                    &mut self.axes[i].tumble,
                    tilt >= 1_000_000 && strong && r[i] >= 5_000_000 && gain[i] >= 1_500_000,
                    dt,
                    100000,
                ) {
                    return Some(Crash);
                }
                flipping |= strong && r[i] >= 2_500_000 && gain[i] >= 1_000_000;
            }
            if hold(&mut self.flip, tilt >= 1_250_000 && flipping, dt, 100000) {
                return Some(Crash);
            }
            let timer = &mut self.axes[2].tumble;
            if mag[2] >= 250000 && r[2] >= 6_000_000 && gain[2] >= 1_500_000 {
                if spinning(timer, &mut self.yaw_peak, r[2], dt, 80000) {
                    return Some(Crash);
                }
            } else {
                *timer = timer.saturating_sub(2 * dt);
            }
        } else {
            if throttle > 120000 && yaw >= 7_000_000 {
                if spinning(&mut self.spin, &mut self.spin_peak, yaw, dt, 100000) {
                    return Some(WildTakeoff);
                }
            } else {
                self.spin = 0;
            }
            if throttle > 350000
                && mag[0] >= 200000
                && mag[1] >= 200000
                && r[0] > 0
                && r[1] > 0
                && tilt >= 160000
            {
                self.diagonal += dt;
                if self.diagonal >= 200000 {
                    return Some(Blocked);
                }
            } else {
                self.diagonal = 0;
            }
            let corner = throttle > 350000
                && (350000..=3000000).contains(&r[0])
                && (350000..=3000000).contains(&r[1])
                && target[0].abs() <= 40000
                && target[1].abs() <= 40000
                && angles[0].signum() * gyro[0] > 0
                && angles[1].signum() * gyro[1] > 0;
            if corner {
                self.corner += dt;
                if self.corner >= 70000 {
                    return Some(Blocked);
                }
            } else {
                self.corner = self.corner.saturating_sub(dt);
            }
            let healthy = throttle > 150000
                && vertical > 4_000_000
                && tilt < 750000
                && r[2] < 350000
                && (target[2].abs() > 250000 || (yaw < 100000 && mag[2] < 100000))
                && self.axes.iter().all(|a| a.runaway == 0)
                && self.spiral == 0
                && self.corner == 0
                && self.blocked == 0
                && gain[0] < 800000
                && gain[1] < 800000;
            self.confirmed = hold(&mut self.healthy, healthy, dt, 1_500_000);
            if throttle > 120000 {
                // Products < 129e6 * 128e6. Squared rate in millionths < 33e9.
                let dot = |v: [i32; 3]| {
                    i64::from(v[0]) * i64::from(gyro[0]) + i64::from(v[1]) * i64::from(gyro[1])
                };
                let speed = div_u64_1m(dot(gyro) as u64) as i64;
                let held = self.axes[0]
                    .runaway
                    .max(self.axes[1].runaway)
                    .max(self.spiral);
                if held == 0 || held >= 55000 {
                    self.peak += scale_10k(speed - self.peak, dt);
                }
                self.peak = self.peak.max(speed);
                let diverging = tilt >= 160000 && speed * 10 >= self.peak * 9;
                for i in 0..2 {
                    let a = &mut self.axes[i];
                    if (angles[i] - target[i]).signum() * gyro[i] > 0
                        && r[i] >= 1_800_000
                        && gain[i] >= 1_200_000
                        && r[i] * 2 >= 3 * a.min
                    {
                        a.runaway = a.runaway.saturating_add(dt);
                        if diverging && a.runaway >= 55000 {
                            return Some(WildTakeoff);
                        }
                    } else {
                        a.runaway = 0;
                    }
                }
                if -dot(d) >= 250_000_000_000 && dot(angles) > dot(target) {
                    let min = self.spiral_min.unwrap_or(speed).min(speed);
                    self.spiral_min = Some(min);
                    if speed >= 4_840_000 && speed - min >= 4_000_000 && speed * 4 >= 9 * min {
                        self.spiral = self.spiral.saturating_add(dt);
                        if diverging && self.spiral >= 55000 {
                            return Some(WildTakeoff);
                        }
                    } else {
                        self.spiral = 0;
                    }
                } else {
                    self.spiral_min = None;
                    self.spiral = 0;
                }
                let a = &mut self.axes[2];
                if r[2] >= 1_200_000 && gain[2] >= 800000 && r[2] * 2 >= 3 * a.min {
                    if spinning(&mut a.runaway, &mut self.yaw_peak, r[2], dt, 60000) {
                        return Some(WildTakeoff);
                    }
                } else {
                    a.runaway = a.runaway.saturating_sub(2 * dt);
                }
            }
        }
        let (t, p, e) = if self.confirmed {
            (200000, 240000, 2_200_000)
        } else {
            (350000, 120000, 1_000_000)
        };
        let stuck = throttle > t
            && (0..2).any(|i| mag[i] >= p && drive.error[i].abs() >= e && gyro[i].abs() <= 350000);
        hold(&mut self.blocked, stuck, dt, 580000).then_some(Blocked)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fast_safety_math_matches_wide_division() {
        for dt in [1, 125, 250, 500, 1000, 1999, 2000, 2001, 2500, 5000, 7500] {
            for d in [
                -327_680_000,
                -30_001,
                -30_000,
                -29_999,
                -1,
                0,
                1,
                29_999,
                30_000,
                30_001,
                327_680_000,
            ] {
                assert_eq!(
                    filter_delta(d, dt),
                    (i64::from(d) * i64::from(dt) / 30_000) as i32,
                    "d={d} dt={dt}"
                );
            }
            for diff in [
                -33_000_000_000i64,
                -10_001,
                -10_000,
                -9_999,
                -4,
                -3,
                -1,
                0,
                1,
                3,
                4,
                9_999,
                10_000,
                10_001,
                33_000_000_000,
            ] {
                assert_eq!(
                    scale_10k(diff, dt),
                    diff * i64::from(dt) / 10000,
                    "diff={diff} dt={dt}"
                );
            }
        }
        for n in [
            0u64,
            1,
            999_999,
            1_000_000,
            (u64::from(u32::MAX) << 6),
            (u64::from(u32::MAX) << 6) + 64,
            33_000_000_000_000_000,
        ] {
            assert_eq!(div_u64_1m(n), n / 1_000_000, "n={n}");
        }
        let mut seed = 0x3450_0202u32;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed
        };
        for _ in 0..200_000 {
            let d = (next() % 655_360_001) as i32 - 327_680_000;
            let dt = next() % 7500 + 1;
            assert_eq!(
                filter_delta(d, dt),
                (i64::from(d) * i64::from(dt) / 30_000) as i32
            );
            let n = (u64::from(next()) << 24 ^ u64::from(next())) % 33_000_000_000_000_001;
            assert_eq!(div_u64_1m(n), n / 1_000_000);
            let mag = (u64::from(next()) << 10 ^ u64::from(next())) % 33_000_000_001;
            let diff = if next() & 1 == 0 {
                mag as i64
            } else {
                -(mag as i64)
            };
            assert_eq!(scale_10k(diff, dt), diff * i64::from(dt) / 10000);
        }
    }
}
