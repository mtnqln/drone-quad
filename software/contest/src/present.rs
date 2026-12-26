//! Present kernel cascade PID and parameterized cascade (`PredictorGains`, `PresentTuned`).

use crate::{
    math::{mix_limited, pt1_alpha},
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
/// With `STICK`, the change of the pilot's angle also gives an effort, as in [`crate::lab`]
/// (prototype of issue 278, to count its cycles).
#[derive(Clone, Copy)]
pub struct TunedCascadeLaw<const STICK: bool = false> {
    gains: CascadeGains,
    stick_ff: f32,
    stick: Option<[f32; 2]>,
    integral: [f32; 3],
    previous: Option<[f32; 3]>,
}

impl TunedCascadeLaw<true> {
    pub fn with_stick(gains: CascadeGains, stick_ff: f32) -> Self {
        Self {
            gains,
            stick_ff,
            stick: None,
            integral: [0.; 3],
            previous: None,
        }
    }
}

impl TunedCascadeLaw {
    pub fn new(gains: CascadeGains) -> Self {
        Self {
            gains,
            stick_ff: 0.,
            stick: None,
            integral: [0.; 3],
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

impl<const STICK: bool> ControlLaw for TunedCascadeLaw<STICK> {
    fn reset(&mut self) {
        self.integral = [0.; 3];
        self.previous = None;
        self.stick = None;
    }

    #[inline(always)]
    fn step(&mut self, inp: &LawInput) -> Option<[f32; 4]> {
        let g = self.gains;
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
                (self.integral[axis] + error * inp.dt).clamp(-0.2, 0.2)
            } else {
                0.
            };
            let derivative = self
                .previous
                .map_or(0., |prev| (inp.filt_gyro[axis] - prev[axis]) * inp.hz);
            effort[axis] =
                kp * error + ki * next_i[axis] - (kd * derivative).clamp(-g.d_clamp, g.d_clamp);
        }
        if STICK {
            let alpha = pt1_alpha(inp.dt, 40.);
            let mut s = self.stick.unwrap_or([inp.target[0], inp.target[1]]);
            for axis in 0..2 {
                let step = alpha * (inp.target[axis] - s[axis]);
                s[axis] += step;
                effort[axis] += (self.stick_ff * (step * inp.hz)).clamp(-0.25, 0.25);
            }
            self.stick = (inp.throttle >= 0.08).then_some(s);
        }
        let (result, saturated) = mix_limited(inp.throttle, effort)?;
        self.previous = Some(inp.filt_gyro);
        if inp.throttle < 0.08 {
            self.integral = [0.; 3];
        } else if !saturated {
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
