//! 1 kHz / 2 kHz flight controller wrapping `controle`'s filter, attitude estimator, and Quad-X mixer.
//!
//! Safety separation: the predictor ONLY adds a bounded delta to the P term of the rate loop
//! during `Mode::Pilot`. It never decides on arming, radio loss, descent, or motor stop.

use crate::model::{Kind, PredictorWeights, SafePredictor, N_FEAT};
use controle::{attitude::EstimateurAttitude, cascade::mix};
use simu::{
    controleur::{Consigne, Controleur, Mesures, Mode, Sortie},
    params_generes::PETIT_DRONE,
    V3,
};
use std::f32::consts::TAU;

/// Same Q=2 notch + 90 Hz PT1 filter as `controle::gyro::GyroFilter`.
#[derive(Clone, Copy, Default)]
struct AxisFilter {
    z1: f32,
    z2: f32,
    low: f32,
}

#[derive(Clone, Copy)]
struct LocalGyroFilter {
    axes: [AxisFilter; 3],
    coeff: [f32; 3],
    alpha: f32,
}

impl LocalGyroFilter {
    fn new(freq_hz: f32, dt: f32) -> Self {
        let angle = TAU * freq_hz * dt;
        let a = angle.sin() / 4.0;
        let coeff = [
            1.0 / (1.0 + a),
            -2.0 * angle.cos() / (1.0 + a),
            (1.0 - a) / (1.0 + a),
        ];
        let alpha = dt / (dt + 1.0 / (TAU * 90.0));
        Self {
            axes: [AxisFilter::default(); 3],
            coeff,
            alpha,
        }
    }
    fn update(&mut self, mut gyro: [f32; 3]) -> Option<[f32; 3]> {
        let [b, c, d] = self.coeff;
        for (sample, st) in gyro.iter_mut().zip(&mut self.axes) {
            let y = b * *sample + st.z1;
            st.z1 = c * *sample - c * y + st.z2;
            st.z2 = b * *sample - d * y;
            st.low += self.alpha * (y - st.low);
            *sample = st.low;
            if !(st.low.is_finite() && st.z1.is_finite() && st.z2.is_finite()) {
                return None;
            }
        }
        Some(gyro)
    }
}

pub const DEFAULT_ANGLE_KP: f32 = 4.5;
pub const MAX_RATE_CMD: f32 = 4.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RateGains {
    pub angle_kp: f32,
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
}

impl RateGains {
    /// Default gains matching `software/vol/src/cascade.rs`.
    pub const DEFAULT: Self = Self {
        angle_kp: DEFAULT_ANGLE_KP,
        kp: 0.12,
        ki: 0.04,
        kd: 0.003,
    };
}

/// Optional per-tick trace recorded for data collection and prediction-error measurement.
#[derive(Clone, Copy, Debug)]
pub struct TraceTick {
    pub gyro_filt: [f32; 3],
    pub rate_target: [f32; 3],
    pub tilt_err: [f32; 2],
    pub effort: [f32; 3],
    pub prev_effort_i16: [i16; 3],
    pub pred_delta_mrad: [i16; 3],
    pub features: [Option<[i16; N_FEAT]>; 3],
    pub q_phys_q15: [i32; 3],
    pub valid: bool,
}

pub struct PredictController {
    filter: LocalGyroFilter,
    attitude: EstimateurAttitude,
    pub predictor: SafePredictor,
    pub gains: RateGains,
    pub dt: f32,
    pub hz: f32,
    integral: [f32; 3],
    prev_gyro: Option<[f32; 3]>,
    prev_effort_i16: [i16; 3],
    pub last_rate_target: [f32; 3],
    pub last_effort: [f32; 3],
    pub last_gyro_filt: [f32; 3],
    pub last_pred_mrad: [i16; 3],
    pub trace: Option<Vec<TraceTick>>,
}

impl PredictController {
    pub fn new(
        kind: Kind,
        weights: PredictorWeights,
        gains: RateGains,
        loop_hz: u32,
        record: bool,
    ) -> Self {
        let hz = loop_hz.max(1000) as f32;
        let dt = 1.0 / hz;
        let mut predictor = SafePredictor::new(kind, weights);
        predictor.set_rate_div((loop_hz / 1000).max(1) as u8);
        Self {
            filter: LocalGyroFilter::new(PETIT_DRONE.filtre_coupe_bande_hz as f32, dt),
            attitude: EstimateurAttitude::new([0.0; 3]).expect("valid attitude"),
            predictor,
            gains,
            dt,
            hz,
            integral: [0.0; 3],
            prev_gyro: None,
            prev_effort_i16: [0; 3],
            last_rate_target: [0.0; 3],
            last_effort: [0.0; 3],
            last_gyro_filt: [0.0; 3],
            last_pred_mrad: [0; 3],
            trace: record.then(Vec::new),
        }
    }
}

#[inline]
fn to_mrad_i16(rad_s: f32) -> (i16, bool) {
    if !rad_s.is_finite() {
        return (i16::MIN, false);
    }
    let m = (rad_s * 1000.0).round();
    if !(-32_000.0..=32_000.0).contains(&m) {
        return (i16::MIN, false);
    }
    (m as i16, true)
}

#[inline]
fn effort_to_i16(u: f32) -> i16 {
    if !u.is_finite() {
        return 0;
    }
    (u.clamp(-1.0, 1.0) * 1000.0).round() as i16
}

impl Controleur for PredictController {
    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, _aide: Option<Consigne>) -> Sortie {
        let gyro_in = m.gyro.map(|x| x as f32);
        let accel_in = m.accel.map(|x| x as f32);
        let raw_ok = gyro_in.iter().all(|v| v.is_finite());

        let Some(radio) = radio else {
            // Radio loss: cut/stop path never consults the predictor.
            self.predictor.reset();
            self.integral = [0.0; 3];
            return Sortie {
                moteurs: [0.0; 4],
                angles: self.attitude.angles().map(f64::from),
                mode: Mode::Descente,
                aide_suivie: false,
                regime_suivi: false,
            };
        };

        if !radio.active {
            self.predictor.reset();
            self.integral = [0.0; 3];
            return Sortie {
                moteurs: [0.0; 4],
                angles: self.attitude.angles().map(f64::from),
                mode: Mode::Repos,
                aide_suivie: false,
                regime_suivi: false,
            };
        }

        let gyro_filt = if raw_ok {
            self.filter.update(gyro_in)
        } else {
            None
        };

        let Some(gf) = gyro_filt else {
            self.predictor
                .step([i16::MIN; 3], self.prev_effort_i16, false);
            return Sortie {
                moteurs: [0.0; 4],
                angles: self.attitude.angles().map(f64::from),
                mode: Mode::Coupure,
                aide_suivie: false,
                regime_suivi: false,
            };
        };

        let angles = self
            .attitude
            .update(gf, accel_in, self.dt)
            .unwrap_or_else(|| self.attitude.angles());

        let mut g_mrad = [0i16; 3];
        let mut valid = true;
        for i in 0..3 {
            let (v, ok) = to_mrad_i16(gf[i]);
            g_mrad[i] = v;
            valid &= ok;
        }

        let pred_mrad = self.predictor.step(g_mrad, self.prev_effort_i16, valid);
        let pred_rad = pred_mrad.map(|v| v as f32 * 0.001);

        let target = radio.axes.map(|x| x as f32);
        let throttle = (radio.gaz as f32).clamp(0.0, 1.0);
        let mut rate_target = [0.0f32; 3];
        let mut effort = [0.0f32; 3];
        let mut next_i = [0.0f32; 3];

        for axis in 0..3 {
            let (rt, kp, ki, kd) = if axis == 2 {
                // Scales with rp gains; matches vol/cascade.rs exactly at DEFAULT (0.25, 0.05, 0.0).
                (
                    target[2].clamp(-4.5, 4.5),
                    self.gains.kp * (0.25 / 0.12),
                    self.gains.ki * (0.05 / 0.04),
                    0.0,
                )
            } else {
                (
                    (self.gains.angle_kp * (target[axis] - angles[axis]))
                        .clamp(-MAX_RATE_CMD, MAX_RATE_CMD),
                    self.gains.kp,
                    self.gains.ki,
                    self.gains.kd,
                )
            };
            rate_target[axis] = rt;

            // Predictor enters ONLY the P term as a bounded correction to the rate loop.
            // Integral and derivative use raw filtered gyro to prevent drift or D noise blowup.
            let err_p = rt - (gf[axis] + pred_rad[axis]);
            let err_i = rt - gf[axis];
            next_i[axis] = if throttle >= 0.08 {
                (self.integral[axis] + err_i * self.dt).clamp(-0.2, 0.2)
            } else {
                0.0
            };
            let deriv = self
                .prev_gyro
                .map_or(0.0, |p| (gf[axis] - p[axis]) * self.hz);
            effort[axis] = kp * err_p + ki * next_i[axis] - (kd * deriv).clamp(-0.065, 0.065);
        }

        let moteurs = mix(throttle, effort).unwrap_or([0.0; 4]);
        let saturated = effort.iter().any(|e| e.abs() > 0.5);
        if throttle < 0.08 {
            self.integral = [0.0; 3];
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

        if let Some(t) = &mut self.trace {
            let lm = self.predictor.lag_mul;
            let feats = [
                self.predictor.axes[0].features(lm),
                self.predictor.axes[1].features(lm),
                self.predictor.axes[2].features(lm),
            ];
            let qs = [
                self.predictor.axes[0].q_phys_q15,
                self.predictor.axes[1].q_phys_q15,
                self.predictor.axes[2].q_phys_q15,
            ];
            t.push(TraceTick {
                gyro_filt: gf,
                rate_target,
                tilt_err: [target[0] - angles[0], target[1] - angles[1]],
                effort,
                prev_effort_i16: self.prev_effort_i16,
                pred_delta_mrad: pred_mrad,
                features: feats,
                q_phys_q15: qs,
                valid,
            });
        }

        self.prev_gyro = Some(gf);
        self.prev_effort_i16 = effort.map(effort_to_i16);
        self.last_rate_target = rate_target;
        self.last_effort = effort;
        self.last_gyro_filt = gf;
        self.last_pred_mrad = pred_mrad;

        Sortie {
            moteurs: moteurs.map(f64::from),
            angles: angles.map(f64::from) as V3,
            mode: Mode::Pilote,
            aide_suivie: false,
            regime_suivi: false,
        }
    }
}
