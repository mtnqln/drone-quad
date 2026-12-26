//! Rates, angles, thrust and effort in millionths. Time in µs.
#[derive(Default)]
pub(crate) struct Filter {
    state: [[i32; 3]; 3],
    coeff: [i32; 4],
}

impl Filter {
    // Q29 coefficients from vol/gyro, 120 Hz Q=2 notch then 90 Hz low pass.
    pub fn new(hz: u32) -> Option<Self> {
        let coeff = match hz {
            400 => [433742503, 268067609, 330614095, 314445922],
            500 => [429666299, -53957940, 322461687, 284933969],
            1000 => [458418626, -668345593, 379966340, 193929053],
            2000 => [491626011, -914204609, 446381109, 118337527],
            4000 => [512846451, -1007525062, 488821991, 66497478],
            8000 => [524530248, -1044404728, 512189584, 35443794],
            _ => return None,
        };
        Some(Self {
            coeff,
            ..Self::default()
        })
    }
    pub fn step(&mut self, raw: [i16; 3]) -> [i32; 3] {
        // State Q23, saturated to ±127 rad/s. Differences fit i32.
        // Each product < 2^61, all sums after shifting fit i64.
        let [b, c, d, a] = self.coeff;
        let mul = |k: i32, x: i32| (i64::from(k) * i64::from(x) + (1 << 28)) >> 29;
        let bound = |v: i32| v.clamp(-127 << 23, 127 << 23);
        core::array::from_fn(|i| {
            let x = i32::from(raw[i]) << 13;
            let [z1, z2, low] = self.state[i];
            // b,d,a in [0,1]. bx ± state fits ±159 Q23, next stays
            // between low and y. Only |c| can exceed one.
            let bx = mul(b, x) as i32;
            let y = bound(bx + z1);
            let next = low + mul(a, y - low) as i32;
            self.state[i] = [
                (mul(c, x - y) + i64::from(z2)).clamp(-127 << 23, 127 << 23) as i32,
                bound(bx - mul(d, y) as i32),
                next,
            ];
            ((i64::from(next) * 1_000_000 + (1 << 22)) >> 23) as i32
        })
    }
}

/// Flight-trim integral authority (issue 313), matching `vol/src/cascade.rs`.
/// Roll/pitch integral stays in `effort * 25` units so `next[i] / 25` matches `Present`
/// bit-for-bit before `TRIM_HOLD_US` with zero extra division on the hot path.
const TRIM_THROTTLE_MIN: i32 = 220_000;
const TRIM_HOLD_US: u32 = 1_500_000;
const TRIM_BASE_CAP: i32 = 200_000;
const TRIM_MAX_CAP: i32 = 3_125_000; // 0.125 * 25
const TRIM_CALM_RATE: i32 = 2_500_000;
const TRIM_FREEZE_RATE: i32 = 3_000_000;

#[derive(Default)]
pub(crate) struct Controller {
    integral: [i32; 3],
    flight_us: u32,
    previous: Option<[i32; 3]>,
}

pub(crate) struct Drive {
    pub axes: [i32; 3],
    pub error: [i32; 3],
    pub motors: [u16; 4],
}

// dt in 125..=5000. Split at 1000 with like-signed remainders.
// |e| <= 133e6, so both products and the sum fit i32.
fn integrate(e: i32, dt: u32) -> i32 {
    if dt == 500 {
        return e / 2000;
    }
    if dt == 250 {
        return e / 4000;
    }
    let us = dt as i32;
    ((e / 1000) * us + (e % 1000) * us / 1000) / 1000
}

fn derivative(diff: i32, dt: u32) -> i32 {
    // At 5000 us even 108334 already saturates.
    (diff.clamp(-108334, 108334) * 3000 / dt.max(1) as i32).clamp(-65000, 65000)
}

// Long division with two base-64 digits. |x| < 16.1e6, cap <= 500000.
// Product < 2^43, remainder < span < 2^25, quotient <= cap.
fn scale(x: i32, cap: i32, span: i32) -> i32 {
    let n = u64::from(x.unsigned_abs()) * cap as u64;
    let d = (span as u32).max(1);
    let hi = (n >> 12) as u32;
    let mid = (hi % d) * 64 + ((n as u32 >> 6) & 63);
    let lo = (mid % d) * 64 + (n as u32 & 63);
    x.signum() * ((hi / d) * 4096 + (mid / d) * 64 + lo / d) as i32
}

pub(crate) fn rates(target: [i32; 3], tilt: [i32; 3]) -> [i32; 3] {
    // |tilt| <= 128 rad after saturation.
    let axis = |i: usize| ((target[i] - tilt[i]) * 9 / 2).clamp(-4_000_000, 4_000_000);
    [axis(0), axis(1), target[2]]
}

impl Controller {
    pub fn step(&mut self, rates: [i32; 3], gyro: [i32; 3], throttle: i32, dt: u32) -> Drive {
        // |gyro| <= 127.02 rad/s. Corrected rate <= 4.8 rad/s.
        // Rate error < 133e6. Effort < 16.1e6 on roll/pitch, < 34e6 yaw.
        if throttle < 80_000 {
            self.flight_us = 0;
        } else if throttle >= TRIM_THROTTLE_MIN
            && gyro[0].abs() < TRIM_CALM_RATE
            && gyro[1].abs() < TRIM_CALM_RATE
        {
            self.flight_us = self.flight_us.saturating_add(dt).min(TRIM_HOLD_US);
        } else {
            self.flight_us = self.flight_us.saturating_sub(dt);
        }
        let boosted = self.flight_us >= TRIM_HOLD_US;
        let (rp_cap, freeze_rp) = if boosted {
            let extra = (throttle - TRIM_THROTTLE_MIN).max(0) * 25 / 4;
            let cap = (TRIM_BASE_CAP + extra).min(TRIM_MAX_CAP);
            let high_w = gyro[0].abs() > TRIM_FREEZE_RATE || gyro[1].abs() > TRIM_FREEZE_RATE;
            (cap, high_w)
        } else {
            (TRIM_BASE_CAP, false)
        };
        let mut next = [0; 3];
        let mut error = [0; 3];
        let effort = core::array::from_fn(|i| {
            let rate = rates[i];
            let e = rate - gyro[i];
            error[i] = e;
            if i == 2 {
                if throttle >= 80_000 {
                    next[2] = (self.integral[2] + integrate(e, dt)).clamp(-200_000, 200_000);
                }
                e / 4 + next[2] / 20
            } else {
                if throttle >= 80_000 {
                    next[i] = if freeze_rp {
                        self.integral[i].clamp(-rp_cap, rp_cap)
                    } else {
                        let inc = integrate(e, dt);
                        let delta = if boosted { inc * 25 / 2 } else { inc };
                        (self.integral[i] + delta).clamp(-rp_cap, rp_cap)
                    };
                }
                let diff = self.previous.map_or(0, |p| gyro[i] - p[i]);
                let d = derivative(diff, dt);
                e * 3 / 25 + next[i] / 25 - d
            }
        });
        self.previous = Some(gyro);
        let (axes, motors, limited) = mix(throttle, effort);
        for (old, new) in self.integral.iter_mut().zip(next) {
            if !limited || new.abs() < old.abs() {
                *old = new;
            } else if old.signum() != new.signum() {
                *old = 0;
            }
        }
        Drive {
            axes,
            error,
            motors,
        }
    }
}

fn mix(t: i32, [mut x, mut y, z]: [i32; 3]) -> ([i32; 3], [u16; 4], bool) {
    // Quad X. Keep roll/pitch direction, then shift thrust, then fit yaw.
    let span = x.abs() + y.abs();
    let cap = t.max(150_000).max((t + span) / 2).min(500_000);
    if span > cap {
        x = scale(x, cap, span);
        y = y.signum() * (cap - x.abs());
    }
    let width = span.min(cap);
    let mid = t.clamp(width, 1_000_000 - width);
    let [a, b, c, d] = [mid - x + y, mid - x - y, mid + x + y, mid + x - y];
    let room = if z >= 0 {
        (1_000_000 - a.max(d)).min(b.min(c))
    } else {
        a.min(d).min(1_000_000 - b.max(c))
    };
    let room = room.max(0);
    let yaw = z.clamp(-room, room);
    let limited = span > cap || mid != t || t == width || t == 1_000_000 - width || z.abs() >= room;
    (
        [x, y, yaw],
        [a + yaw, b - yaw, c - yaw, d + yaw].map(|m| ((m + 250) / 500) as u16),
        limited,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn filter_extremes_match_wide_saturation() {
        for hz in [400, 500, 1000, 2000, 4000, 8000] {
            for raw in [i16::MIN, -1, 0, 1, i16::MAX] {
                for bits in 0..8 {
                    let mut f = Filter::new(hz).unwrap();
                    let [b, c, d, a] = f.coeff;
                    let limit = 127_i64 << 23;
                    let [z1, z2, low] = core::array::from_fn(|i| {
                        if bits & (1usize << i) == 0 {
                            -limit
                        } else {
                            limit
                        }
                    });
                    f.state[0] = [z1 as i32, z2 as i32, low as i32];
                    let mul = |k: i32, v: i64| (i64::from(k) * v + (1 << 28)) >> 29;
                    let x = i64::from(raw) << 13;
                    let y = (mul(b, x) + z1).clamp(-limit, limit);
                    let wide = [
                        mul(c, x - y) + z2,
                        mul(b, x) - mul(d, y),
                        low + mul(a, y - low),
                    ];
                    f.step([raw; 3]);
                    assert_eq!(f.state[0], wide.map(|v| v.clamp(-limit, limit) as i32));
                }
            }
        }
    }

    #[test]
    fn fast_math_matches_wide_division() {
        let compare = |e: i32, dt: u32, x: i32, y: i32, cap: i32| {
            assert_eq!(
                integrate(e, dt),
                (i64::from(e) * i64::from(dt) / 1_000_000) as i32
            );
            assert_eq!(
                derivative(e, dt),
                (i64::from(e) * 3000 / i64::from(dt)).clamp(-65000, 65000) as i32
            );
            let span = x.abs() + y;
            if span > cap {
                assert_eq!(
                    scale(x, cap, span),
                    (i64::from(x) * i64::from(cap) / i64::from(span)) as i32
                );
            }
        };
        for dt in [125, 250, 500, 1000, 2000, 2500, 4999, 5000] {
            for e in [
                -133000000, -108334, -108333, -1, 0, 1, 108333, 108334, 133000000,
            ] {
                for x in [-16100000, -500001, -1, 0, 1, 500001, 16100000] {
                    for y in [0, 500000, 16100000] {
                        compare(e, dt, x, y, 500000);
                    }
                }
            }
        }
        let mut seed = 210_u32;
        let mut rand = |n| {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            (seed % n) as i32
        };
        for _ in 0..10_000_000 {
            compare(
                rand(266000001) - 133000000,
                rand(4876) as u32 + 125,
                rand(32200001) - 16100000,
                rand(16100001),
                rand(350001) + 150000,
            );
        }
    }
}
