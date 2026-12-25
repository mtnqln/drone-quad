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
        let bound = |v: i64| v.clamp(-127 << 23, 127 << 23) as i32;
        core::array::from_fn(|i| {
            let x = i32::from(raw[i]) << 13;
            let [z1, z2, low] = self.state[i];
            let bx = mul(b, x);
            let y = bound(bx + i64::from(z1));
            let next = bound(i64::from(low) + mul(a, y - low));
            self.state[i] = [
                bound(mul(c, x - y) + i64::from(z2)),
                bound(bx - mul(d, y)),
                next,
            ];
            ((i64::from(next) * 1_000_000 + (1 << 22)) >> 23) as i32
        })
    }
}

#[derive(Default)]
pub(crate) struct Controller {
    integral: [i32; 3],
    previous: Option<[i32; 3]>,
}

pub(crate) struct Drive {
    pub axes: [i32; 3],
    pub error: [i32; 3],
    pub motors: [u16; 4],
}

impl Controller {
    pub fn step(
        &mut self,
        target: [i32; 3],
        tilt: [i32; 3],
        gyro: [i32; 3],
        throttle: i32,
        dt: u32,
    ) -> Drive {
        // |tilt| <= 128 rad after saturation, |gyro| < 128 rad/s.
        // Rate error < 133e6. D numerator < 768e9. Effort < 34e6.
        let mut next = [0; 3];
        let mut error = [0; 3];
        let effort = core::array::from_fn(|i| {
            let rate = if i == 2 {
                target[i]
            } else {
                ((target[i] - tilt[i]) * 9 / 2).clamp(-4_000_000, 4_000_000)
            };
            let e = rate - gyro[i];
            error[i] = e;
            if throttle >= 80_000 {
                next[i] = (self.integral[i] + (i64::from(e) * i64::from(dt) / 1_000_000) as i32)
                    .clamp(-200_000, 200_000);
            }
            if i == 2 {
                e / 4 + next[i] / 20
            } else {
                let diff = self.previous.map_or(0, |p| gyro[i] - p[i]);
                let d = (i64::from(diff) * 3000 / i64::from(dt.max(1))).clamp(-65000, 65000);
                e * 3 / 25 + next[i] / 25 - d as i32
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
        x = (i64::from(x) * i64::from(cap) / i64::from(span)) as i32;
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
