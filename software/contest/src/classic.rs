//! Classic multirotor flight controller: RPM notch bank, Regalia moving notch,
//! gyro low-pass, and 2-DOF cascaded angle/rate PID with stick feedforward and
//! I-term relax.
//!
//! No GPL flight-controller source code was read or copied. Architecture and
//! terminology follow only public documentation and peer-reviewed literature:
//! - Betaflight public documentation: *DSHOT RPM Filtering*, *PID Tuning Tab*,
//!   and *Feed-Forward 2.0* (concepts only; no source code read).
//! - P. A. Regalia, "An improved lattice-based adaptive IIR notch filter,"
//!   *IEEE Transactions on Signal Processing*, 39(9):2124-2128, 1991.
//!   DOI: `10.1109/78.134453`.
//! - K. J. Åström and T. Hägglund, *PID Controllers: Theory, Design, and Tuning*
//!   (2-DOF PID with setpoint feedforward and derivative on measurement).

use core::f32::consts::TAU;

use crate::{
    math::{cos_sin, fmax, fmin, mix_limited, pt1_alpha, LatticeNotch},
    shell::{ControlLaw, LawInput},
};

/// Minimum tracked frequency (Hz) for the RPM notch bank.
const RPM_MIN_HZ: f32 = 25.0;
/// Maximum fraction of sample rate for the RPM notch bank.
const RPM_MAX_FRAC_FS: f32 = 0.44;
/// Rate-setpoint PT1 smoothing cutoff (Hz) used for feedforward and I-term relax.
const SP_LPF_HZ: f32 = 40.0;
/// Clamp for filtered rate-setpoint derivative (rad/s^2).
const SP_DERIV_CLAMP: f32 = 250.0;
/// Roll/pitch angle loop rate setpoint limit (rad/s).
const RATE_SP_CLAMP: f32 = 4.0;
/// Roll/pitch stick feedforward effort limit.
const FF_CLAMP: f32 = 0.25;
/// Roll/pitch D-term effort limit.
const D_CLAMP: f32 = 0.12;
/// Integral state limit across all axes.
const I_CLAMP: f32 = 0.2;
/// Throttle threshold below which integrators and derivative history are cleared.
const LOW_THROTTLE: f32 = 0.08;
/// Inverse sensitivity (s/rad^2) for roll/pitch I-term relax:
/// `relax = 1 / (1 + |d_sp| / 15)`.
const I_RELAX_INV: f32 = 1.0 / 15.0;

/// Tunable parameters for [`ClassicLaw`].
#[derive(Clone, Copy, Debug)]
pub struct ClassicParams {
    pub angle_kp: f32,
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub k_ff: f32,
    pub d_lpf_hz: f32,
    pub gyro_lpf_hz: f32,
    pub yaw_kp: f32,
    pub yaw_ki: f32,
}

impl ClassicParams {
    /// Default generic parameters (no frame-specific notch frequency).
    pub const DEFAULT: Self = Self {
        angle_kp: 6.5,
        kp: 0.12,
        ki: 0.08,
        kd: 0.0025,
        k_ff: 0.003,
        d_lpf_hz: 60.0,
        gyro_lpf_hz: 110.0,
        yaw_kp: 0.25,
        yaw_ki: 0.06,
    };

    /// Build parameters from a slice in struct field order, falling back to
    /// [`Self::DEFAULT`] for missing or non-finite entries.
    pub fn from_vec(v: &[f32]) -> Self {
        let get = |i: usize, def: f32| match v.get(i).copied() {
            Some(x) if x.is_finite() => x,
            _ => def,
        };
        let d = Self::DEFAULT;
        Self {
            angle_kp: get(0, d.angle_kp),
            kp: get(1, d.kp),
            ki: get(2, d.ki),
            kd: get(3, d.kd),
            k_ff: get(4, d.k_ff),
            d_lpf_hz: get(5, d.d_lpf_hz),
            gyro_lpf_hz: get(6, d.gyro_lpf_hz),
            yaw_kp: get(7, d.yaw_kp),
            yaw_ki: get(8, d.yaw_ki),
        }
    }
}

impl Default for ClassicParams {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Apply cascaded 1st- and 2nd-harmonic RPM-tracking notches to one gyro axis.
///
/// For harmonic `h` in `{1, 2}`, the stage is applied when `rpm` is finite and
/// `25.0 <= h * (rpm / 60.0) <= 0.44 * fs_hz`; otherwise it is reset and bypassed.
#[inline(always)]
pub fn step_rpm_notch(
    notches: &mut [LatticeNotch; 2],
    sample: f32,
    rpm: Option<f32>,
    fs_hz: f32,
) -> f32 {
    step_rpm_notch_bw(notches, sample, rpm, fs_hz, LatticeNotch::DEFAULT_BW)
}

/// Width of a notch that stays the same in Hz over 2 kHz. The default one is a constant angle per
/// sample: four times wider at 8 kHz than at 2 kHz, with much more delay.
pub fn even_bw(fs_hz: f32) -> (f32, f32) {
    let (_, sin) = LatticeNotch::DEFAULT_BW;
    if fs_hz <= 2000.0 {
        return LatticeNotch::DEFAULT_BW;
    }
    // The angle is small: `sin` grows like it.
    let (cos, sin) = cos_sin(sin * 1.014 * 2000.0 / fs_hz);
    (cos, sin)
}

/// [`step_rpm_notch`] with a chosen width.
#[inline(always)]
pub fn step_rpm_notch_bw(
    notches: &mut [LatticeNotch; 2],
    sample: f32,
    rpm: Option<f32>,
    fs_hz: f32,
    bw: (f32, f32),
) -> f32 {
    if !sample.is_finite() {
        notches[0].reset();
        notches[1].reset();
        return 0.0;
    }
    let Some(rpm) = rpm else {
        notches[0].reset();
        notches[1].reset();
        return sample;
    };
    if !rpm.is_finite() || !fs_hz.is_finite() || fs_hz <= 0.0 {
        notches[0].reset();
        notches[1].reset();
        return sample;
    }
    let rpm_hz = rpm * (1.0 / 60.0);
    if !rpm_hz.is_finite() || rpm_hz <= 0.0 {
        notches[0].reset();
        notches[1].reset();
        return sample;
    }
    let max_hz = RPM_MAX_FRAC_FS * fs_hz;
    let mut y = sample;
    for (idx, notch) in notches.iter_mut().enumerate() {
        let f_hz = (idx + 1) as f32 * rpm_hz;
        if f_hz >= RPM_MIN_HZ && f_hz <= max_hz {
            let rot = cos_sin(TAU * f_hz / fs_hz);
            y = notch.apply_with_bw(y, rot, bw);
        } else {
            notch.reset();
        }
    }
    y
}

/// Adaptive Regalia (1991) normalized lattice notch filter for a single axis.
///
/// The frequency estimator runs on a 25 Hz 1st-order high-pass copy of the
/// input so slow flight maneuvers (1-5 Hz) do not pull the notch away from
/// structural vibration. Both `est_notch` and `main_notch` share the same
/// frequency rotation `(cos_w, sin_w)` and bandwidth [`Self::BW`].
///
/// Sign derivation for [`LatticeNotch::apply_with_bw`]:
/// With `u = outer`, `v = inner`, `c_b = cos_b`, `s_b = sin_b`, `c_w = cos_w0`,
/// `s_w = sin_w0`, and `D(z) = 1 - c_w (1 + c_b) z^-1 + c_b z^-2`:
/// - `H_notch(e^{jw}) = (1 + c_b) * e^{-jw} * (cos(w) - cos(w0)) / D(e^{jw})`
/// - `V_pre(e^{jw})   = (s_b * s_w) * e^{-jw} / D(e^{jw})`
///
/// Thus `E[y[n] * v[n]]` is proportional to `(cos(w) - cos(w0)) / |D|^2`, which
/// is negative when `w > w0` and positive when `w < w0`. Updating
/// `w0 <- w0 - mu * sin(w0) * y[n] * v[n] / E[v^2]` drives `w0` to `w`.
#[derive(Clone, Copy)]
pub struct RegaliaNotch {
    main_notch: LatticeNotch,
    est_notch: LatticeNotch,
    hpf_prev_x: f32,
    hpf_prev_y: f32,
    power: f32,
    w0: f32,
    rot: (f32, f32),
    freq_hz: f32,
    fs_hz: f32,
    initialized: bool,
    /// Width of both notches, [`Self::BW`] at first.
    pub bw: (f32, f32),
}

impl RegaliaNotch {
    /// Generic initial notch frequency (Hz), independent of any frame.
    pub const INIT_HZ: f32 = 75.0;
    /// Minimum tracked frequency (Hz).
    pub const MIN_HZ: f32 = 30.0;
    /// Upper cap on tracked frequency (Hz), also bounded by `0.42 * fs_hz`.
    pub const MAX_HZ: f32 = 220.0;
    /// Maximum fraction of sample rate for tracked frequency.
    pub const MAX_FRAC_FS: f32 = 0.42;
    /// 1st-order HPF cutoff (Hz) feeding the frequency estimator.
    pub const HPF_HZ: f32 = 25.0;
    /// Shared lattice bandwidth `(cos_b, sin_b)` (`< 2 deg` phase lag below 25 Hz at 75 Hz).
    pub const BW: (f32, f32) = LatticeNotch::DEFAULT_BW;
    /// Normalized gradient step size.
    pub const MU: f32 = 0.015;
    /// Maximum per-sample frequency slew (Hz/sample).
    pub const MAX_STEP_HZ: f32 = 0.5;
    /// Minimum estimated state power required to update frequency.
    pub const POWER_FLOOR: f32 = 1e-4;
    /// Regularization added to power denominator.
    pub const POWER_EPS: f32 = 1e-4;
    /// Smoothing cutoff (Hz) for state power estimate.
    pub const POWER_LPF_HZ: f32 = 10.0;

    pub fn new() -> Self {
        Self {
            main_notch: LatticeNotch::default(),
            est_notch: LatticeNotch::default(),
            hpf_prev_x: 0.0,
            hpf_prev_y: 0.0,
            power: 0.0,
            w0: 0.0,
            rot: (1.0, 0.0),
            freq_hz: Self::INIT_HZ,
            fs_hz: 0.0,
            initialized: false,
            bw: Self::BW,
        }
    }

    pub fn reset(&mut self) {
        self.main_notch.reset();
        self.est_notch.reset();
        self.hpf_prev_x = 0.0;
        self.hpf_prev_y = 0.0;
        self.power = 0.0;
        self.w0 = 0.0;
        self.rot = (1.0, 0.0);
        self.freq_hz = Self::INIT_HZ;
        self.fs_hz = 0.0;
        self.initialized = false;
    }

    /// Current adaptive notch center frequency in Hz.
    #[inline(always)]
    pub fn freq_hz(&self) -> f32 {
        self.freq_hz
    }

    /// Filter one sample and optionally adapt the notch frequency.
    ///
    /// Pass `update_freq = false` on zero-order-hold ticks so the estimator
    /// does not drift when no fresh IMU sample arrived.
    #[inline(always)]
    pub fn step(&mut self, sample: f32, fs_hz: f32, update_freq: bool) -> f32 {
        if !sample.is_finite() {
            self.reset();
            return 0.0;
        }
        if !fs_hz.is_finite() || fs_hz <= 0.0 {
            return sample;
        }
        let f_max = fmin(Self::MAX_HZ, Self::MAX_FRAC_FS * fs_hz);
        if f_max < Self::MIN_HZ || !f_max.is_finite() {
            return sample;
        }
        let w_scale = TAU / fs_hz;
        let w_min = Self::MIN_HZ * w_scale;
        let w_max = f_max * w_scale;

        if !self.initialized {
            let f0 = fmin(fmax(Self::INIT_HZ, Self::MIN_HZ), f_max);
            self.w0 = (f0 * w_scale).clamp(w_min, w_max);
            self.rot = cos_sin(self.w0);
            self.freq_hz = self.w0 * fs_hz * (1.0 / TAU);
            self.fs_hz = fs_hz;
            self.initialized = true;
        } else if (fs_hz - self.fs_hz).abs() > 1e-6 * fs_hz {
            self.w0 = (self.freq_hz * w_scale).clamp(w_min, w_max);
            self.rot = cos_sin(self.w0);
            self.freq_hz = self.w0 * fs_hz * (1.0 / TAU);
            self.fs_hz = fs_hz;
        }

        let rot = self.rot;

        if update_freq {
            let dt = 1.0 / fs_hz;
            let rc = 1.0 / (TAU * Self::HPF_HZ);
            let hpf_a = rc / (rc + dt);
            let x_hp = hpf_a * (self.hpf_prev_y + sample - self.hpf_prev_x);
            if !x_hp.is_finite() {
                self.reset();
                return 0.0;
            }
            self.hpf_prev_x = sample;
            self.hpf_prev_y = x_hp;

            // Pre-update inner state v[n] is strictly in-phase / anti-phase with y[n].
            let pre_inner = self.est_notch.inner();
            let y_est = self.est_notch.apply_with_bw(x_hp, rot, self.bw);
            let p_alpha = pt1_alpha(dt, Self::POWER_LPF_HZ);
            self.power += p_alpha * (pre_inner * pre_inner - self.power);
            if !self.power.is_finite() || self.power < 0.0 {
                self.power = 0.0;
            }

            if self.power > Self::POWER_FLOOR && y_est.is_finite() && pre_inner.is_finite() {
                let max_step = Self::MAX_STEP_HZ * w_scale;
                let dw = (-Self::MU * rot.1 * (y_est * pre_inner) / (self.power + Self::POWER_EPS))
                    .clamp(-max_step, max_step);
                if dw.is_finite() {
                    let next_w0 = (self.w0 + dw).clamp(w_min, w_max);
                    self.w0 = next_w0;
                    self.rot = cos_sin(next_w0);
                    self.freq_hz = next_w0 * fs_hz * (1.0 / TAU);
                }
            }
        }

        self.main_notch.apply_with_bw(sample, rot, self.bw)
    }
}

impl Default for RegaliaNotch {
    fn default() -> Self {
        Self::new()
    }
}

/// Classic multirotor control law implementing [`ControlLaw`].
#[derive(Clone, Copy)]
pub struct ClassicLaw {
    params: ClassicParams,
    rpm_notches: [[LatticeNotch; 2]; 3],
    dyn_notches: [RegaliaNotch; 3],
    gyro_lpf: [f32; 3],
    sp_filt: [f32; 3],
    prev_sp_filt: Option<[f32; 3]>,
    prev_gyro: Option<[f32; 3]>,
    d_filt: [f32; 2],
    integral: [f32; 3],
}

impl ClassicLaw {
    pub fn new(params: ClassicParams) -> Self {
        Self {
            params,
            rpm_notches: [[LatticeNotch::default(); 2]; 3],
            dyn_notches: [RegaliaNotch::new(); 3],
            gyro_lpf: [0.0; 3],
            sp_filt: [0.0; 3],
            prev_sp_filt: None,
            prev_gyro: None,
            d_filt: [0.0; 2],
            integral: [0.0; 3],
        }
    }

    pub fn params(&self) -> ClassicParams {
        self.params
    }

    /// Diagnostic getter returning the adaptive notch frequency in Hz for `axis < 3`.
    #[inline(always)]
    pub fn dyn_notch_hz(&self, axis: usize) -> f32 {
        if axis < 3 {
            self.dyn_notches[axis].freq_hz()
        } else {
            0.0
        }
    }
}

impl Default for ClassicLaw {
    fn default() -> Self {
        Self::new(ClassicParams::DEFAULT)
    }
}

impl ControlLaw for ClassicLaw {
    fn reset(&mut self) {
        for pair in &mut self.rpm_notches {
            pair[0].reset();
            pair[1].reset();
        }
        for notch in &mut self.dyn_notches {
            notch.reset();
        }
        self.gyro_lpf = [0.0; 3];
        self.sp_filt = [0.0; 3];
        self.prev_sp_filt = None;
        self.prev_gyro = None;
        self.d_filt = [0.0; 2];
        self.integral = [0.0; 3];
    }

    #[inline(always)]
    fn step(&mut self, inp: &LawInput) -> Option<[f32; 4]> {
        if !inp.throttle.is_finite()
            || !inp.raw_gyro.iter().all(|v| v.is_finite())
            || !inp.angles.iter().all(|v| v.is_finite())
            || !inp.target.iter().all(|v| v.is_finite())
            || !inp.bias.iter().all(|v| v.is_finite())
        {
            return None;
        }

        let dt_eff = if inp.dt.is_finite() {
            inp.dt.clamp(0.0001, 0.02)
        } else {
            0.001
        };
        let hz_eff = if inp.hz.is_finite() && inp.hz > 0.0 {
            inp.hz.clamp(50.0, 10_000.0)
        } else {
            1.0 / dt_eff
        };

        let alpha_g = pt1_alpha(dt_eff, self.params.gyro_lpf_hz);
        let alpha_sp = pt1_alpha(dt_eff, SP_LPF_HZ);
        let alpha_d = pt1_alpha(dt_eff, self.params.d_lpf_hz);
        let low_throttle = inp.throttle < LOW_THROTTLE;

        let mut gyro_ub = [0.0; 3];
        for (a, out_g) in gyro_ub.iter_mut().enumerate() {
            let g_rpm = step_rpm_notch(&mut self.rpm_notches[a], inp.raw_gyro[a], inp.rpm, hz_eff);
            let g_dyn = self.dyn_notches[a].step(g_rpm, hz_eff, inp.imu_fresh);
            self.gyro_lpf[a] += alpha_g * (g_dyn - self.gyro_lpf[a]);
            if !self.gyro_lpf[a].is_finite() {
                self.gyro_lpf[a] = 0.0;
            }
            *out_g = if a < 2 {
                self.gyro_lpf[a] - inp.bias[a]
            } else {
                self.gyro_lpf[a]
            };
        }

        let mut next_sp_filt = self.sp_filt;
        let mut next_d_filt = self.d_filt;
        let mut next_i = [0.0; 3];
        let mut effort = [0.0; 3];

        for a in 0..3 {
            let rate_sp = if a == 2 {
                inp.target[2]
            } else {
                (self.params.angle_kp * (inp.target[a] - inp.angles[a]))
                    .clamp(-RATE_SP_CLAMP, RATE_SP_CLAMP)
            };

            let sp = self.sp_filt[a] + alpha_sp * (rate_sp - self.sp_filt[a]);
            next_sp_filt[a] = if sp.is_finite() { sp } else { 0.0 };
            let d_sp = match self.prev_sp_filt {
                Some(prev) => {
                    ((next_sp_filt[a] - prev[a]) * hz_eff).clamp(-SP_DERIV_CLAMP, SP_DERIV_CLAMP)
                }
                None => 0.0,
            };
            let error = rate_sp - gyro_ub[a];

            if a < 2 {
                let ff = (self.params.k_ff * d_sp).clamp(-FF_CLAMP, FF_CLAMP);
                let d_raw = match self.prev_gyro {
                    Some(prev) => -(gyro_ub[a] - prev[a]) * hz_eff,
                    None => 0.0,
                };
                let df = self.d_filt[a] + alpha_d * (d_raw - self.d_filt[a]);
                next_d_filt[a] = if df.is_finite() { df } else { 0.0 };
                let d_term = (self.params.kd * next_d_filt[a]).clamp(-D_CLAMP, D_CLAMP);

                let relax = 1.0 / (1.0 + d_sp.abs() * I_RELAX_INV);
                next_i[a] = if low_throttle {
                    0.0
                } else {
                    (self.integral[a] + error * dt_eff * relax).clamp(-I_CLAMP, I_CLAMP)
                };
                effort[a] = self.params.kp * error + self.params.ki * next_i[a] + d_term + ff;
            } else {
                next_i[2] = if low_throttle {
                    0.0
                } else {
                    (self.integral[2] + error * dt_eff).clamp(-I_CLAMP, I_CLAMP)
                };
                effort[2] = self.params.yaw_kp * error + self.params.yaw_ki * next_i[2];
            }
        }

        let (result, saturated) = mix_limited(inp.throttle, effort)?;

        if low_throttle {
            self.integral = [0.0; 3];
            self.prev_gyro = None;
            self.prev_sp_filt = None;
            self.d_filt = [0.0; 2];
            self.sp_filt = [0.0; 3];
        } else {
            self.sp_filt = next_sp_filt;
            self.d_filt = next_d_filt;
            self.prev_gyro = Some(gyro_ub);
            self.prev_sp_filt = Some(next_sp_filt);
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
        }

        Some(result)
    }
}
