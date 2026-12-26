//! Thresholds and persistence from vol/safety, in millionths and µs.
//! Acceleration enters at 200 counts per m/s². Only vertical force is needed.
use crate::control::Drive;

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
    /// Highest uncommanded yaw rate since arming, at least 100000.
    calm_yaw: i32,
    lifted: bool,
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
        *old += (i64::from(z - *old) * i64::from(dt) / 30_000) as i32;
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

        // At most 15 m/s²: a short knock must not stay in the filter.
        self.filter(z.clamp(-3000, 3000), dt);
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
                calm_yaw: self.calm_yaw,
                lifted: self.lifted,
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
            // One weak motor can keep a slow turn. With a reversed drive the rate grows.
            let turning = target[2].abs() > 250000;
            // A faulty drone held on the ground can turn slowly too: wait for a lift.
            self.lifted |= (vertical - 9_800_000).abs() > 3_000_000;
            let mut calm = self.calm_yaw.max(100000);
            if self.lifted && !turning && yaw > calm {
                calm = (yaw + yaw / 4).min(350000);
                self.calm_yaw = calm;
                self.healthy = 0;
            }
            let healthy = throttle > 150000
                && vertical > 4_000_000
                && tilt < 750000
                && r[2] < 350000
                && (turning || (yaw <= calm && mag[2] < 100000))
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
                let speed = dot(gyro) / 1_000_000;
                let held = self.axes[0]
                    .runaway
                    .max(self.axes[1].runaway)
                    .max(self.spiral);
                if held == 0 || held >= 55000 {
                    self.peak += (speed - self.peak) * i64::from(dt) / 10000;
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

    /// One tick at 400 Hz in flight, level, with this yaw rate and vertical acceleration (counts).
    fn tick(s: &mut Safety, yaw: i32, z: i32) -> Option<CutReason> {
        // The drive that the yaw control gives against this rate.
        let drive = Drive {
            axes: [0, 0, -yaw.clamp(-400_000, 400_000) / 4],
            error: [0, 0, -yaw],
            motors: [0; 4],
        };
        s.check([0; 3], [0; 3], [0, 0, yaw], z, &drive, [2500, 400_000])
    }

    #[test]
    fn a_steady_slow_turn_ends_the_takeoff_check() {
        for yaw in [200_000, -200_000, 300_000] {
            let mut s = Safety::default();
            for i in 0..680 {
                let z = if i < 60 { 2800 } else { 1960 };
                assert_eq!(tick(&mut s, yaw / 10 * i.min(10), z), None);
            }
            assert!(s.confirmed, "{yaw}");
        }
    }

    #[test]
    fn a_growing_turn_keeps_the_takeoff_check() {
        let mut s = Safety::default();
        let mut yaw = 90_000;
        // A lift and almost enough healthy time, then a reversed drive.
        for i in 0..580 {
            let z = if i < 60 { 2800 } else { 1960 };
            assert_eq!(tick(&mut s, yaw, z), None);
        }
        let mut ticks = 0;
        let stop = loop {
            if let Some(stop) = tick(&mut s, yaw, 1960) {
                break stop;
            }
            assert!(!s.confirmed);
            yaw += yaw / 100;
            ticks += 1;
            assert!(ticks < 2000 && yaw < 4_000_000, "{yaw}");
        };
        assert_eq!(stop, CutReason::WildTakeoff);
    }

    #[test]
    fn a_slow_turn_without_a_lift_keeps_the_takeoff_check() {
        let mut s = Safety::default();
        for _ in 0..2000 {
            assert_eq!(tick(&mut s, 200_000, 1960), None);
        }
        assert!(!s.confirmed);
    }

    #[test]
    fn a_short_push_down_is_not_upside_down() {
        for (push, ticks) in [(-31200, 8), (-20000, 12), (-12000, 24)] {
            let mut s = Safety::default();
            for i in 0..400 {
                let z = if (100..100 + ticks).contains(&i) {
                    push
                } else {
                    1400
                };
                assert_eq!(tick(&mut s, 0, z), None, "{push} tick {i}");
            }
        }
        let mut s = Safety::default();
        for _ in 0..100 {
            tick(&mut s, 0, 1960);
        }
        let stop = (0..100).find_map(|i| tick(&mut s, 0, -1960).map(|r| (i, r)));
        assert!(
            matches!(stop, Some((0..50, CutReason::UpsideDown))),
            "{stop:?}"
        );
    }
}
