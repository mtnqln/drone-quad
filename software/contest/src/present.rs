//! Present kernel cascade PID and parameterized cascade (`PredictorGains`, `PresentTuned`).

use crate::{
    math::mix_limited,
    shell::{ControlLaw, LawInput},
};

/// Exact cascade PID gains from `software/vol/src/cascade.rs`.
#[derive(Clone, Copy, Debug)]
pub struct CascadeGains {
    pub angle_kp: f32,
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub yaw_kp: f32,
    pub yaw_ki: f32,
    pub d_clamp: f32,
}

impl CascadeGains {
    /// Current `software/vol/src/cascade.rs` gains.
    pub const PRESENT: Self = Self {
        angle_kp: 4.5,
        kp: 0.12,
        ki: 0.04,
        kd: 0.003,
        yaw_kp: 0.25,
        yaw_ki: 0.05,
        d_clamp: 0.065,
    };

    /// Gains reported in `software/simu/predictor.md`.
    pub const PREDICTOR: Self = Self {
        angle_kp: 10.5,
        kp: 0.12,
        ki: 0.20,
        kd: 0.0015,
        yaw_kp: 0.25,
        yaw_ki: 0.05,
        d_clamp: 0.065,
    };
}

/// Exact replica of `controle::cascade::Cascade` with configurable gains.
#[derive(Clone, Copy)]
pub struct TunedCascadeLaw {
    gains: CascadeGains,
    integral: [f32; 3],
    inhibited: bool,
    trim: bool,
    previous: Option<[f32; 3]>,
}

impl TunedCascadeLaw {
    pub fn new(gains: CascadeGains) -> Self {
        Self {
            gains,
            integral: [0.; 3],
            inhibited: false,
            trim: false,
            previous: None,
        }
    }

    pub fn gains(&self) -> CascadeGains {
        self.gains
    }
}

impl Default for TunedCascadeLaw {
    fn default() -> Self {
        Self::new(CascadeGains::PRESENT)
    }
}

impl ControlLaw for TunedCascadeLaw {
    fn reset(&mut self) {
        self.integral = [0.; 3];
        self.inhibited = false;
        self.trim = false;
        self.previous = None;
    }

    #[inline(always)]
    fn step(&mut self, inp: &LawInput) -> Option<[f32; 4]> {
        let g = self.gains;
        let (throttle, target, gyro) = (inp.throttle, inp.target, inp.filt_gyro);
        // A load already present at low thrust may be a trapped corner.
        let [x, y, z] = self.integral;
        if throttle < 0.08 {
            self.inhibited = false;
        } else if throttle < 0.22 && x.abs().max(y.abs()) >= 0.008 {
            self.inhibited = true;
        }
        // Require persistent demand on all axes and measurable uncommanded yaw.
        // Leave the safety monitor independent. A knock ends the boost.
        let calm = throttle >= 0.22
            && !self.inhibited
            && g.ki == 0.04
            && g.yaw_ki == 0.05
            && gyro.iter().all(|v| v.abs() < 1.5);
        self.trim = calm
            && (self.trim
                || (target[2] == 0.
                    && gyro[2].abs() >= 0.08
                    && z.abs() >= 0.025
                    && x.abs().min(y.abs()) >= 0.025));
        // Default ki=0.04. Boost to 0.50 and scale extra effort by headroom.
        // Limit the change to 0.001 effort per axis even when closing the gate.
        let cap = if self.trim {
            (0.2 + (throttle - 0.22) * 25. * 0.375).min(0.85)
        } else {
            0.2
        };
        let mut next_i = [0.; 3];
        let mut effort = [0.; 3];
        for axis in 0..3 {
            let (rate, kp, ki, kd) = if axis == 2 {
                (inp.target[2], g.yaw_kp, g.yaw_ki, 0.)
            } else {
                (
                    (g.angle_kp * (inp.target[axis] - inp.angles[axis])).clamp(-4., 4.),
                    g.kp,
                    g.ki,
                    g.kd,
                )
            };
            let error = rate - inp.filt_gyro[axis];
            next_i[axis] = if inp.throttle >= 0.08 {
                let delta = error * inp.dt;
                let old = self.integral[axis];
                if axis == 2 || (!self.trim && x.abs().max(y.abs()) <= 0.2) {
                    (old + delta).clamp(-0.2, 0.2)
                } else {
                    let step = if self.trim { delta * 12.5 } else { delta };
                    (old + step)
                        .clamp(-cap, cap)
                        .clamp(old - 0.025, old + 0.025)
                }
            } else if axis < 2 && g.ki == 0.04 && g.yaw_ki == 0.05 {
                // While armed, spend the jump budget left by the yaw reset.
                // Disarm and every safety stop still reset everything immediately.
                let limit = (0.12 - 0.625 * z.abs()).max(0.);
                let old = self.integral[axis];
                old - old.clamp(-limit, limit)
            } else {
                0.
            };
            let derivative = self
                .previous
                .map_or(0., |prev| (inp.filt_gyro[axis] - prev[axis]) * inp.hz);
            effort[axis] =
                kp * error + ki * next_i[axis] - (kd * derivative).clamp(-g.d_clamp, g.d_clamp);
        }
        let (result, saturated) = mix_limited(inp.throttle, effort)?;
        self.previous = Some(inp.filt_gyro);
        if !saturated {
            self.integral = next_i;
        } else {
            for (kept, next) in self.integral.iter_mut().zip(next_i) {
                if next.abs() < kept.abs() {
                    *kept = next;
                } else if *kept * next < 0.0 {
                    *kept = 0.0;
                }
            }
        }
        Some(result)
    }
}

/// Present `software/vol` cascade PID baseline.
pub type PresentLaw = TunedCascadeLaw;

pub fn present() -> PresentLaw {
    TunedCascadeLaw::new(CascadeGains::PRESENT)
}

pub fn predictor_gains() -> TunedCascadeLaw {
    TunedCascadeLaw::new(CascadeGains::PREDICTOR)
}
