//! Attitude and gyro bias from the gyro, the accelerometer and a linear drag model.
//!
//! In flight the accelerometer does not measure gravity. Across the propeller axis it only
//! measures the air drag `f = -k * v` (body axes, v relative to the air). With the speed
//! equation this gives `f' = k * (g_body - f) - gyro x f`: the drag follows the tilt with a
//! delay of 1/k seconds. The observer predicts f. The gap with the measurement corrects the
//! drag, the tilt and the gyro bias, so a held tilt is not mistaken for level flight.
//!
//! At rest on the ground f is gravity itself, and the same equations converge too.
//! A gust or a wrong k also makes a gap, so the correction of the tilt is slow and bounded.
//! Not observable here: the yaw bias, an accelerometer bias (it looks like a tilt), and any
//! tilt or bias if there is no drag at all.
use crate::attitude::EstimateurAttitude;

const G: f32 = 9.81;
// All values below are simulation choices, checked by the campaign and by tests/gyro_bias.rs.
/// Pole of the drag tracking, in rad/s.
const FAST: f32 = 2.;
/// Double pole of the tilt and bias, in rad/s.
const SLOW: f32 = 0.3;
/// Time constant of the filter that removes vibration before the bound, in seconds.
const SMOOTH: f32 = 0.1;
/// Largest drag gap that corrects tilt and bias, in m/s².
const GAP_MAX: f32 = 0.03;
/// Largest learned bias in rad/s, twice the bias of the campaign. Assumption.
const BIAS_MAX: f32 = 0.02;
/// The bias is learned only below this sine of tilt: an error on k grows with the tilt.
const LEVEL: f32 = 0.15;

pub(crate) struct Observer {
    attitude: EstimateurAttitude,
    /// Drag divided by mass, in 1/s.
    drag: f32,
    /// Gains on the drag (1/s), the tilt (rad.s/m) and the bias (rad/m).
    gains: [f32; 3],
    gap: [f32; 2],
    force: [f32; 2],
    bias: [f32; 2],
}

impl Observer {
    /// Start angles in rad, drag divided by mass in 1/s.
    pub fn new(angles: [f32; 3], drag: f32) -> Option<Self> {
        if !(0.02..=1.).contains(&drag) {
            return None;
        }
        // The error of the drag, tilt and bias chain follows (s + FAST) (s + SLOW)^2.
        let tilt = 1. / (drag * G);
        Some(Self {
            attitude: EstimateurAttitude::new(angles)?,
            drag,
            gains: [
                FAST + 2. * SLOW - drag,
                (2. * FAST + SLOW) * SLOW * tilt,
                FAST * SLOW * SLOW * tilt,
            ],
            gap: [0.; 2],
            force: [0.; 2],
            bias: [0.; 2],
        })
    }

    pub fn angles(&self) -> [f32; 3] {
        self.attitude.angles()
    }

    /// Rates in rad/s without the learned roll and pitch bias.
    pub fn unbias(&self, [x, y, z]: [f32; 3]) -> [f32; 3] {
        [x - self.bias[0], y - self.bias[1], z]
    }

    /// Filtered gyro in rad/s, acceleration in m/s² if it is a new one, step in seconds.
    pub fn update(&mut self, gyro: [f32; 3], accel: Option<[f32; 3]>, dt: f32) -> Option<()> {
        let gyro = self.unbias(gyro);
        let [ux, uy] = self.attitude.propager(gyro, dt)?;
        let [fx, fy] = self.force;
        let [on_force, on_tilt, on_bias] = self.gains;
        let mut force = [
            fx + dt * (self.drag * (G * ux - fx) + gyro[2] * fy),
            fy + dt * (self.drag * (G * uy - fy) - gyro[2] * fx),
        ];
        if let Some([x, y, _]) = accel {
            let part = dt / (SMOOTH + dt);
            for ((f, gap), raw) in force.iter_mut().zip(&mut self.gap).zip([x - fx, y - fy]) {
                *f += on_force * dt * raw;
                // Smooth the gap, not the measurement: a delay on one side would look like drag.
                *gap += part * (raw - *gap);
            }
        }
        self.force = force;
        let [ex, ey] = self.gap;
        // Roll tilts the drag to +y, pitch tilts it to -x.
        let [roll, pitch] = [ey, -ex].map(|e| e.clamp(-GAP_MAX, GAP_MAX) * dt);
        self.attitude.corriger([on_tilt * roll, on_tilt * pitch]);
        if ux * ux + uy * uy < LEVEL * LEVEL {
            for (bias, e) in self.bias.iter_mut().zip([roll, pitch]) {
                *bias = (*bias - on_bias * e).clamp(-BIAS_MAX, BIAS_MAX);
            }
        }
        Some(())
    }
}
