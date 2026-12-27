//! Slows the fall after a radio loss, from the accelerometer alone. No speed or height estimate.
//! Uses the length of the mean acceleration: on the ground it is one g at any tilt.

/// The motors stop here whatever the sensor says, in us. From 20 m the ground comes in about 4 s.
const LONGEST: u32 = 10_000_000;
/// Windows at reduced thrust after a shock alone.
const KNOCK: u8 = 2;

#[derive(Default)]
pub(crate) struct Descent {
    elapsed: u32,
    sum: [f32; 3],
    first_z: f32,
    changed_z: bool,
    throttle: f32,
    supported: u32,
    rebound: u8, // 50 ms windows left at reduced thrust
    unload: bool,
    pub full_stick: bool,
}

impl Descent {
    pub fn step(&mut self, accel: [f32; 3], dt: u32, age: u32, base: f32) -> Option<f32> {
        if age == 0 {
            self.throttle = if self.full_stick { base * 0.15 } else { base };
        }
        if self.elapsed == 0 {
            self.first_z = accel[2];
            self.changed_z = false;
        }
        self.changed_z |= accel[2] != self.first_z;
        for (sum, a) in self.sum.iter_mut().zip(accel) {
            *sum += a * dt as f32;
        }
        self.elapsed += dt;
        if self.elapsed >= 50_000 {
            let [x, y, z] = self.sum.map(|v| v / self.elapsed as f32);
            // Two Newton steps from one g overestimate the length by up to
            // 0.041 m/s² over 6..=14 m/s² (largest error at 6, before rounding).
            let square = x * x + y * y + z * z;
            let near = 0.5 * (9.81 + square / 9.81);
            let force = 0.5 * (near + square / near);
            let window = self.elapsed;
            self.elapsed = 0;
            self.sum = [0.; 3];
            let before = self.throttle;
            // Strong thrust at entry can leave substantial upward momentum.
            if self.full_stick && age < 700_000 {
                self.throttle = base * 0.15;
            } else if !self.changed_z {
                // A frozen thrust-axis reading cannot justify increasing thrust.
                self.throttle = base;
            } else if age >= 250_000 {
                let change = ((8.35 - force) * 0.018).clamp(-0.09, 0.06);
                self.throttle = (self.throttle + change).clamp(base, 0.65_f32.max(base));
            }
            // A hard contact can bounce, and a knock in the air looks the same at first.
            // Unload briefly, longer once something carries the drone, else resume the thrust.
            let carried = self.rebound > 0 && force >= 9.81 - 0.5;
            if age >= 250_000 && (square > 20. * 20. || carried) {
                self.rebound = self.rebound.max(if carried { 10 } else { KNOCK });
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
            // Test for support by unloading the motors. Terminal descent
            // also reads one g, but responds to the reduction in thrust.
            if age >= 2_600_000 && (force - 9.81).abs() < 0.5 {
                self.supported += window;
                self.throttle = base * 0.4;
            } else {
                self.supported = 0;
            }
        }
        let landed = age >= 3_000_000 && self.supported >= 300_000;
        let throttle = if self.unload {
            self.throttle.min(base * 0.4)
        } else {
            self.throttle
        };
        (!landed && age < LONGEST).then_some(throttle)
    }
}

#[cfg(test)]
mod tests {
    use super::Descent;

    #[test]
    fn alternating_vertical_samples_at_lower_end_of_force_range() {
        let mut descent = Descent::default();
        let mut throttle = 0.;
        for tick in 0..120 {
            let z = if tick % 2 == 0 { 5.5 } else { 6.5 };
            throttle = descent.step([0., 0., z], 2500, tick * 2500, 0.25).unwrap();
        }
        // First braking window, neither throttle nor increment is clipped.
        let inferred_force = 8.35 - (throttle - 0.25) / 0.018;
        assert!((inferred_force - 6.04061).abs() < 0.00001);
        assert!((inferred_force - 6.).abs() < 0.041);
    }
}
