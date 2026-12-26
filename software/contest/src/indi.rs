//! Synchronized Incremental Nonlinear Dynamic Inversion (`IndiLaw`) and
//! adaptive INDI with online control-effectiveness / actuator-lag estimation
//! and bumpless fallback to `PresentLaw` (`IndiAdaptLaw`).
//!
//! `no_std`, `f32`, zero heap allocation, bounded time per tick.
//!
//! # References
//! - S. Sieberling, Q. P. Chu, J. A. Mulder, "Robust Flight Control Using
//!   Incremental Nonlinear Dynamic Inversion and Angular Acceleration
//!   Prediction," *Journal of Guidance, Control, and Dynamics*,
//!   33(6):1732-1742, 2010. DOI: `10.2514/1.49978`.
//! - E. J. J. Smeur, Q. Chu, G. C. H. E. de Croon, "Adaptive Incremental
//!   Nonlinear Dynamic Inversion for Attitude Control of Micro Air Vehicles,"
//!   *Journal of Guidance, Control, and Dynamics*, 39(3):450-461, 2016.
//!   DOI: `10.2514/1.G001490`.
//! - E. Tal, S. Karaman, "Accurate Tracking of Aggressive Quadrotor
//!   Trajectories Using Incremental Nonlinear Dynamic Inversion and Differential
//!   Flatness," *IEEE Transactions on Control Systems Technology*,
//!   29(3):1203-1218, 2021.

use core::f32::consts::TAU;

use crate::{
    math::{self, Biquad, LatticeNotch},
    present::{present, PresentLaw},
    shell::{ControlLaw, LawInput},
};

const THROTTLE_IDLE: f32 = 0.08;
const THROTTLE_LEARN: f32 = 0.15;
const HPF_HZ: f32 = 1.5;
const RATE_SP_LPF_HZ: f32 = 40.0;
const RATE_SP_MAX: f32 = 4.0;
const D_SP_MAX: f32 = 60.0;
const NU_MAX_RP: f32 = 400.0;
const NU_MAX_YAW: f32 = 120.0;
const U_CMD_MAX: f32 = 0.6;
const FIXED_NOTCH_Q: f32 = 2.0;

const G_MIN_SCALE: f32 = 0.35;
const G_MAX_SCALE: f32 = 2.5;
const TAU_MIN_S: f32 = 0.010;
const TAU_MAX_S: f32 = 0.060;

const EWMA_TAU_S: f32 = 0.1;
const EWMA_ANG_TAU_S: f32 = 0.25;
const PINNED_TRIP_US: u32 = 120_000;
const DIV_TRIP_US: u32 = 200_000;
const DIV_ANG_ERR_RAD: f32 = 0.14;
const CHATTER_TRIP_US: u32 = 80_000;
const CHATTER_LIMIT_PERMILLE_MS: f32 = 220.0;
const HELD_TRIP_US: u32 = 1_500;
const FALLBACK_RAMP_S: f32 = 0.05;
const ARMED_SETTLE_TICKS: u32 = 20;

/// Physical prior for a quadrotor platform used by [`IndiLaw`] and [`IndiAdaptLaw`].
#[derive(Clone, Copy, Debug)]
pub struct DronePrior {
    /// Analytical control effectiveness (`rad/s²` per unit normalized mixer effort)
    /// for `[roll, pitch, yaw]`:
    /// - `g0[0] = 4.0 * L * F_max / I_x`
    /// - `g0[1] = 4.0 * L * F_max / I_y`
    /// - `g0[2] = 4.0 * k_tau * F_max / I_z`
    pub g0: [f32; 3],
    /// Nominal first-order motor/ESC time constant (`s`), e.g. `0.025`.
    pub tau0: f32,
    /// Frame first structural vibration mode (`Hz`). Disabled when `<= 0` or `>= 0.45 * hz`.
    pub notch_hz: f32,
    /// Optional RPM notch band `[min_hz, max_hz]` (`Hz`).
    pub rpm_band: Option<[f32; 2]>,
}

impl DronePrior {
    pub const fn new(g0: [f32; 3], tau0: f32, notch_hz: f32, rpm_band: Option<[f32; 2]>) -> Self {
        Self {
            g0,
            tau0,
            notch_hz,
            rpm_band,
        }
    }

    #[inline(always)]
    fn is_valid(&self) -> bool {
        self.g0[0].is_finite()
            && self.g0[0] > 0.0
            && self.g0[1].is_finite()
            && self.g0[1] > 0.0
            && self.g0[2].is_finite()
            && self.g0[2] > 0.0
            && self.tau0.is_finite()
            && self.tau0 > 0.0
    }
}

/// Tuning parameters for [`IndiLaw`] and [`IndiAdaptLaw`].
#[derive(Clone, Copy, Debug)]
pub struct IndiParams {
    /// Outer attitude loop proportional gain (`rad/s` per `rad`).
    pub angle_kp: f32,
    /// Inner angular-rate proportional gain on roll/pitch (`s⁻¹`).
    pub k_rate: f32,
    /// Rate setpoint derivative feedforward gain on roll/pitch.
    pub k_ff: f32,
    /// Synchronized 2nd-order Butterworth LPF cutoff (`Hz`) applied identically
    /// to both the gyro (before angular acceleration differentiation) and the
    /// actuator model output `u_act` (Smeur et al. 2016, Sec. II).
    pub fc_hz: f32,
    /// Bounded incremental feedback weight in `[0.70, 1.0]`. Slightly `< 1.0`
    /// trades negligible steady-state trim error for robustness against
    /// unmodelled delay and sensor noise.
    pub lambda: f32,
    /// Yaw angular-rate proportional gain (`s⁻¹`).
    pub k_rate_z: f32,
    /// NLMS step size for control effectiveness `g_hat` in [`IndiAdaptLaw`].
    pub mu_g: f32,
    /// NLMS step size for actuator time constant `tau_hat` in [`IndiAdaptLaw`].
    pub mu_tau: f32,
}

impl IndiParams {
    pub const DEFAULT: Self = Self {
        angle_kp: 7.5,
        k_rate: 14.0,
        k_ff: 0.35,
        fc_hz: 28.0,
        lambda: 0.92,
        k_rate_z: 6.0,
        mu_g: 0.08,
        mu_tau: 0.002,
    };

    pub const DEFAULT_ADAPT: Self = Self::DEFAULT;
}

/// `no_std` IEEE-754 `f32` square root via bit-hack seed and 3 Newton steps.
#[inline(always)]
fn sqrt_f32(x: f32) -> f32 {
    if x <= 0.0 || !x.is_finite() {
        return 0.0;
    }
    let mut y = f32::from_bits(0x1fc0_0000_u32.wrapping_add(x.to_bits() >> 1));
    y = 0.5 * (y + x / y);
    y = 0.5 * (y + x / y);
    y = 0.5 * (y + x / y);
    y
}

#[inline(always)]
fn finite3(v: [f32; 3]) -> bool {
    v[0].is_finite() && v[1].is_finite() && v[2].is_finite()
}

#[inline(always)]
fn finite4(v: [f32; 4]) -> bool {
    v[0].is_finite() && v[1].is_finite() && v[2].is_finite() && v[3].is_finite()
}

#[inline(always)]
fn input_finite(inp: &LawInput) -> bool {
    finite3(inp.target)
        && finite3(inp.angles)
        && finite3(inp.raw_gyro)
        && inp.bias[0].is_finite()
        && inp.bias[1].is_finite()
        && finite4(inp.prev_motors)
        && inp.throttle.is_finite()
        && (0.0..=1.0).contains(&inp.throttle)
        && inp.dt.is_finite()
        && inp.dt > 0.0
        && inp.hz.is_finite()
        && inp.hz > 1.0
}

#[inline(always)]
fn invert_mixer([m0, m1, m2, m3]: [f32; 4]) -> [f32; 3] {
    [
        0.25 * (-m0 - m1 + m2 + m3),
        0.25 * (m0 - m1 + m2 - m3),
        0.25 * (m0 - m1 - m2 + m3),
    ]
}

#[inline(always)]
fn safe_zero_effort(throttle: f32) -> Option<[f32; 4]> {
    let t = if throttle.is_finite() {
        throttle.clamp(0.0, 1.0)
    } else {
        0.0
    };
    math::mix_limited(t, [0.0; 3]).map(|(m, _)| m)
}

#[inline(always)]
fn safe_fc_hz(fc_hz: f32, hz: f32) -> f32 {
    let raw = if fc_hz.is_finite() { fc_hz } else { 28.0 };
    raw.clamp(1.0, 0.45 * hz)
}

#[derive(Clone, Copy)]
struct SyncSample {
    alpha_f: [f32; 3],
    u_f: [f32; 3],
    du_dt: [f32; 3],
    nu: [f32; 3],
}

/// Shared synchronized INDI signal path used by both [`IndiLaw`] and [`IndiAdaptLaw`].
#[derive(Clone, Copy)]
struct IndiCore {
    prior: DronePrior,
    params: IndiParams,
    last_hz: f32,
    use_fixed_notch: bool,
    has_prev: bool,
    fixed_notch: [Biquad; 3],
    rpm_notch: [LatticeNotch; 3],
    last_rpm: f32,
    rpm_rot: (f32, f32),
    gyro_lpf: [Biquad; 3],
    u_lpf: [Biquad; 3],
    prev_omega_f: [f32; 3],
    u_act: [f32; 3],
    rate_sp_f: [f32; 2],
    prev_rate_sp_f: [f32; 2],
}

impl IndiCore {
    fn new(prior: DronePrior, params: IndiParams) -> Self {
        Self {
            prior,
            params,
            last_hz: 0.0,
            use_fixed_notch: false,
            has_prev: false,
            fixed_notch: [Biquad::default(); 3],
            rpm_notch: [LatticeNotch::default(); 3],
            last_rpm: -1.0,
            rpm_rot: (1.0, 0.0),
            gyro_lpf: [Biquad::default(); 3],
            u_lpf: [Biquad::default(); 3],
            prev_omega_f: [0.0; 3],
            u_act: [0.0; 3],
            rate_sp_f: [0.0; 2],
            prev_rate_sp_f: [0.0; 2],
        }
    }

    fn reset_states(&mut self) {
        self.last_hz = 0.0;
        self.use_fixed_notch = false;
        self.has_prev = false;
        self.fixed_notch = [Biquad::default(); 3];
        self.rpm_notch = [LatticeNotch::default(); 3];
        self.last_rpm = -1.0;
        self.rpm_rot = (1.0, 0.0);
        self.gyro_lpf = [Biquad::default(); 3];
        self.u_lpf = [Biquad::default(); 3];
        self.prev_omega_f = [0.0; 3];
        self.u_act = [0.0; 3];
        self.rate_sp_f = [0.0; 2];
        self.prev_rate_sp_f = [0.0; 2];
    }

    /// Ensures filter coefficients match `hz`. Returns `(init, changed)`.
    fn ensure_hz(&mut self, hz: f32) -> (bool, bool) {
        if self.last_hz == 0.0 {
            let fc = safe_fc_hz(self.params.fc_hz, hz);
            self.gyro_lpf = [Biquad::butterworth_lpf(hz, fc); 3];
            self.u_lpf = [Biquad::butterworth_lpf(hz, fc); 3];
            let f0 = self.prior.notch_hz;
            self.use_fixed_notch = f0.is_finite() && f0 > 0.0 && f0 < 0.45 * hz;
            if self.use_fixed_notch {
                self.fixed_notch = [Biquad::notch(hz, f0, FIXED_NOTCH_Q); 3];
            } else {
                self.fixed_notch = [Biquad::default(); 3];
            }
            self.last_rpm = -1.0;
            self.last_hz = hz;
            (true, true)
        } else if (hz - self.last_hz).abs() > 1.0 {
            let fc = safe_fc_hz(self.params.fc_hz, hz);
            for f in &mut self.gyro_lpf {
                f.set_butterworth_lpf(hz, fc);
            }
            for f in &mut self.u_lpf {
                f.set_butterworth_lpf(hz, fc);
            }
            let f0 = self.prior.notch_hz;
            self.use_fixed_notch = f0.is_finite() && f0 > 0.0 && f0 < 0.45 * hz;
            if self.use_fixed_notch {
                self.fixed_notch = [Biquad::notch(hz, f0, FIXED_NOTCH_Q); 3];
            } else {
                self.fixed_notch = [Biquad::default(); 3];
            }
            self.last_rpm = -1.0;
            self.last_hz = hz;
            (false, true)
        } else {
            (false, false)
        }
    }

    #[inline(always)]
    fn apply_rpm_notch(&mut self, g: &mut [f32; 3], rpm: Option<f32>, hz: f32) {
        let (Some([min_hz, max_hz]), Some(r)) = (self.prior.rpm_band, rpm) else {
            return;
        };
        if !(r.is_finite()
            && min_hz.is_finite()
            && max_hz.is_finite()
            && min_hz > 0.0
            && min_hz < max_hz
            && max_hz < 0.45 * hz
            && (min_hz * 60.0..=max_hz * 60.0).contains(&r))
        {
            return;
        }
        if r != self.last_rpm {
            let angle = r * (TAU / (60.0 * hz));
            self.rpm_rot = math::cos_sin(angle);
            self.last_rpm = r;
        }
        for (n, v) in self.rpm_notch.iter_mut().zip(g.iter_mut()) {
            *v = n.apply(*v, self.rpm_rot);
        }
    }

    /// Runs the synchronized gyro / actuator filter chain and returns filtered
    /// angular acceleration, filtered actuator state, actuator derivative, and
    /// virtual control `nu`. Returns `None` on any non-finite intermediate value.
    #[inline(always)]
    fn update_sync(&mut self, inp: &LawInput, tau: f32) -> Option<SyncSample> {
        let mut g = inp.raw_gyro;
        if self.use_fixed_notch {
            for (n, v) in self.fixed_notch.iter_mut().zip(g.iter_mut()) {
                *v = n.apply(*v);
            }
        }
        self.apply_rpm_notch(&mut g, inp.rpm, inp.hz);

        // Subtract observer-estimated roll/pitch gyro bias.
        g[0] -= inp.bias[0];
        g[1] -= inp.bias[1];

        let mut omega_f = [0.0; 3];
        let mut alpha_f = [0.0; 3];
        for a in 0..3 {
            omega_f[a] = self.gyro_lpf[a].apply(g[a]);
            alpha_f[a] = if self.has_prev {
                (omega_f[a] - self.prev_omega_f[a]) * inp.hz
            } else {
                0.0
            };
        }

        // Reconstruct actual post-saturation mixer effort from previous motor commands.
        let u_mix = invert_mixer(inp.prev_motors);
        let alpha_m = inp.dt / (tau + inp.dt);
        let mut u_f = [0.0; 3];
        let mut du_dt = [0.0; 3];
        for a in 0..3 {
            self.u_act[a] += alpha_m * (u_mix[a] - self.u_act[a]);
            // Exact discrete derivative: (u_mix - u_act[k]) / tau == (u_mix - u_act[k-1]) / (tau + dt).
            du_dt[a] = (u_mix[a] - self.u_act[a]) / tau;
            u_f[a] = self.u_lpf[a].apply(self.u_act[a]);
        }

        // Desired angular acceleration (virtual control nu).
        let a_sp = math::pt1_alpha(inp.dt, RATE_SP_LPF_HZ);
        let mut nu = [0.0; 3];
        for (a, nu_a) in nu.iter_mut().enumerate().take(2) {
            let rate_sp = (self.params.angle_kp * (inp.target[a] - inp.angles[a]))
                .clamp(-RATE_SP_MAX, RATE_SP_MAX);
            self.rate_sp_f[a] += a_sp * (rate_sp - self.rate_sp_f[a]);
            let d_sp = if self.has_prev {
                ((self.rate_sp_f[a] - self.prev_rate_sp_f[a]) * inp.hz).clamp(-D_SP_MAX, D_SP_MAX)
            } else {
                0.0
            };
            *nu_a = (self.params.k_rate * (rate_sp - inp.filt_gyro[a]) + self.params.k_ff * d_sp)
                .clamp(-NU_MAX_RP, NU_MAX_RP);
        }
        nu[2] = (self.params.k_rate_z * (inp.target[2] - inp.filt_gyro[2]))
            .clamp(-NU_MAX_YAW, NU_MAX_YAW);

        self.prev_omega_f = omega_f;
        self.prev_rate_sp_f = self.rate_sp_f;
        self.has_prev = true;

        if !(finite3(omega_f) && finite3(alpha_f) && finite3(u_f) && finite3(du_dt) && finite3(nu))
        {
            return None;
        }
        Some(SyncSample {
            alpha_f,
            u_f,
            du_dt,
            nu,
        })
    }

    #[inline(always)]
    fn compute_u_cmd(&self, s: &SyncSample, g: [f32; 3]) -> Option<[f32; 3]> {
        let lam = self.params.lambda.clamp(0.70, 1.0);
        let mut u_cmd = [0.0; 3];
        for a in 0..3 {
            let inv_g = 1.0 / g[a];
            let v = lam * (s.u_f[a] - s.alpha_f[a] * inv_g) + s.nu[a] * inv_g;
            if !v.is_finite() {
                return None;
            }
            u_cmd[a] = v.clamp(-U_CMD_MAX, U_CMD_MAX);
        }
        Some(u_cmd)
    }
}

/// Non-adaptive synchronized INDI flight control law (Sieberling et al. 2010;
/// Smeur et al. 2016; Tal & Karaman 2021).
pub struct IndiLaw {
    core: IndiCore,
}

impl IndiLaw {
    pub fn new(prior: DronePrior, params: IndiParams) -> Self {
        Self {
            core: IndiCore::new(prior, params),
        }
    }

    pub fn params(&self) -> IndiParams {
        self.core.params
    }
}

impl ControlLaw for IndiLaw {
    fn reset(&mut self) {
        self.core.reset_states();
    }

    fn step(&mut self, inp: &LawInput) -> Option<[f32; 4]> {
        if !input_finite(inp) {
            self.core.reset_states();
            return safe_zero_effort(inp.throttle);
        }
        if !self.core.prior.is_valid() {
            self.core.reset_states();
            return safe_zero_effort(inp.throttle);
        }
        if inp.throttle < THROTTLE_IDLE {
            self.core.reset_states();
            return safe_zero_effort(inp.throttle);
        }

        let _ = self.core.ensure_hz(inp.hz);
        let Some(sync) = self.core.update_sync(inp, self.core.prior.tau0) else {
            self.core.reset_states();
            return safe_zero_effort(inp.throttle);
        };
        let Some(u_cmd) = self.core.compute_u_cmd(&sync, self.core.prior.g0) else {
            self.core.reset_states();
            return safe_zero_effort(inp.throttle);
        };
        match math::mix_limited(inp.throttle, u_cmd) {
            Some((motors, _)) if finite4(motors) => Some(motors),
            _ => {
                self.core.reset_states();
                safe_zero_effort(inp.throttle)
            }
        }
    }
}

/// Adaptive synchronized INDI with online NLMS estimation of control
/// effectiveness `g_hat` and motor time constant `tau_hat` (Smeur et al. 2016,
/// Sec. III), strict excitation/safety gating, and smooth bumpless fallback
/// to a hot shadow [`PresentLaw`] on model failure, chatter, stale IMU, or
/// numerical fault.
pub struct IndiAdaptLaw {
    core: IndiCore,
    present: PresentLaw,
    g_hat: [f32; 3],
    tau_hat: f32,
    updates: u32,
    // Actuator-lag sensitivity path (roll & pitch).
    s_act: [f32; 2],
    s_lpf: [Biquad; 2],
    // 1.5 Hz high-pass filter states for regression signals.
    hp_alpha: [f32; 3],
    hp_u: [f32; 3],
    hp_s: [f32; 2],
    // Excitation / safety gate state.
    armed_ticks: u32,
    prev_sat: bool,
    // Health monitor & bumpless fallback state.
    ewma_err: f32,
    ewma_acc: f32,
    ewma_ang_err: f32,
    ewma_du_ms: f32,
    prev_u_indi: [f32; 4],
    has_prev_u: bool,
    pinned_us: u32,
    div_us: u32,
    chatter_us: u32,
    held_us: u32,
    fell_back: bool,
    blend: f32,
}

impl IndiAdaptLaw {
    pub fn new(prior: DronePrior, params: IndiParams) -> Self {
        let tau_init = if prior.tau0.is_finite() && prior.tau0 > 0.0 {
            prior.tau0.clamp(TAU_MIN_S, TAU_MAX_S)
        } else {
            prior.tau0
        };
        Self {
            core: IndiCore::new(prior, params),
            present: present(),
            g_hat: prior.g0,
            tau_hat: tau_init,
            updates: 0,
            s_act: [0.0; 2],
            s_lpf: [Biquad::default(); 2],
            hp_alpha: [0.0; 3],
            hp_u: [0.0; 3],
            hp_s: [0.0; 2],
            armed_ticks: 0,
            prev_sat: false,
            ewma_err: 0.0,
            ewma_acc: 0.0,
            ewma_ang_err: 0.0,
            ewma_du_ms: 0.0,
            prev_u_indi: [0.0; 4],
            has_prev_u: false,
            pinned_us: 0,
            div_us: 0,
            chatter_us: 0,
            held_us: 0,
            fell_back: false,
            blend: 1.0,
        }
    }

    pub fn g_hat(&self) -> [f32; 3] {
        self.g_hat
    }

    pub fn tau_hat(&self) -> f32 {
        self.tau_hat
    }

    pub fn fell_back(&self) -> bool {
        self.fell_back
    }

    pub fn updates(&self) -> u32 {
        self.updates
    }

    /// Resets transient filter states and health timers while preserving
    /// learned `g_hat`, `tau_hat`, `updates`, and latched `fell_back` / `blend`.
    fn soft_reset(&mut self) {
        self.core.reset_states();
        self.s_act = [0.0; 2];
        self.s_lpf = [Biquad::default(); 2];
        self.hp_alpha = [0.0; 3];
        self.hp_u = [0.0; 3];
        self.hp_s = [0.0; 2];
        self.armed_ticks = 0;
        self.prev_sat = false;
        self.ewma_err = 0.0;
        self.ewma_acc = 0.0;
        self.ewma_ang_err = 0.0;
        self.ewma_du_ms = 0.0;
        self.prev_u_indi = [0.0; 4];
        self.has_prev_u = false;
        self.pinned_us = 0;
        self.div_us = 0;
        self.chatter_us = 0;
        self.held_us = 0;
    }

    #[inline(always)]
    fn latch_fallback(&mut self) {
        self.fell_back = true;
    }

    #[inline(always)]
    fn is_model_pinned(&self) -> bool {
        let g0 = self.core.prior.g0;
        let g_pinned = (0..2).any(|a| {
            self.g_hat[a] <= G_MIN_SCALE * g0[a] * 1.001
                || self.g_hat[a] >= G_MAX_SCALE * g0[a] * 0.999
        });
        let tau_pinned = self.tau_hat <= TAU_MIN_S + 1e-5 || self.tau_hat >= TAU_MAX_S - 1e-5;
        g_pinned || tau_pinned
    }

    #[inline(always)]
    fn blend_output(&mut self, u_indi: [f32; 4], u_present: [f32; 4], dt: f32) -> [f32; 4] {
        if self.fell_back {
            self.blend = math::fmax(0.0, self.blend - dt / FALLBACK_RAMP_S);
        }
        if self.blend <= 0.0 {
            u_present
        } else if self.blend >= 1.0 {
            u_indi
        } else {
            let b = self.blend;
            let ob = 1.0 - b;
            core::array::from_fn(|i| {
                math::fmin(math::fmax(b * u_indi[i] + ob * u_present[i], 0.0), 1.0)
            })
        }
    }
}

impl ControlLaw for IndiAdaptLaw {
    fn reset(&mut self) {
        self.soft_reset();
        self.present.reset();
        self.g_hat = self.core.prior.g0;
        self.tau_hat = if self.core.prior.tau0.is_finite() && self.core.prior.tau0 > 0.0 {
            self.core.prior.tau0.clamp(TAU_MIN_S, TAU_MAX_S)
        } else {
            self.core.prior.tau0
        };
        self.updates = 0;
        self.fell_back = false;
        self.blend = 1.0;
    }

    fn step(&mut self, inp: &LawInput) -> Option<[f32; 4]> {
        // Step shadow PresentLaw on every tick so it stays hot and synchronized.
        let present_out = self.present.step(inp);

        if !input_finite(inp) || !self.core.prior.is_valid() {
            self.latch_fallback();
            self.blend = 0.0;
            self.soft_reset();
            return present_out.or_else(|| safe_zero_effort(inp.throttle));
        }

        let u_present = match present_out {
            Some(m) if finite4(m) => m,
            _ => {
                self.soft_reset();
                return safe_zero_effort(inp.throttle);
            }
        };

        if inp.throttle < THROTTLE_IDLE {
            self.soft_reset();
            return Some(u_present);
        }

        // If fallback has already completed its ramp, stay purely on PresentLaw.
        if self.fell_back && self.blend <= 0.0 {
            return Some(u_present);
        }

        let (init_hz, changed_hz) = self.core.ensure_hz(inp.hz);
        if changed_hz {
            let fc = safe_fc_hz(self.core.params.fc_hz, inp.hz);
            if init_hz {
                self.s_lpf = [Biquad::butterworth_lpf(inp.hz, fc); 2];
            } else {
                for f in &mut self.s_lpf {
                    f.set_butterworth_lpf(inp.hz, fc);
                }
            }
        }

        let Some(sync) = self.core.update_sync(inp, self.tau_hat) else {
            self.latch_fallback();
            self.blend = 0.0;
            self.soft_reset();
            return Some(u_present);
        };

        // Actuator-lag sensitivity: d(u_act)/d(tau) = -(1/(tau*s + 1)) * du_act/dt,
        // passed through the exact same synchronized Butterworth LPF.
        let alpha_m = inp.dt / (self.tau_hat + inp.dt);
        let mut s_f = [0.0; 2];
        for (a, sf_a) in s_f.iter_mut().enumerate() {
            self.s_act[a] += alpha_m * (-sync.du_dt[a] - self.s_act[a]);
            *sf_a = self.s_lpf[a].apply(self.s_act[a]);
        }

        // 1.5 Hz 1st-order high-pass filter on regression signals (drops steady trim/drag).
        let a_hp = math::pt1_alpha(inp.dt, HPF_HZ);
        let mut d_alpha = [0.0; 3];
        let mut d_u_act = [0.0; 3];
        for a in 0..3 {
            self.hp_alpha[a] += a_hp * (sync.alpha_f[a] - self.hp_alpha[a]);
            self.hp_u[a] += a_hp * (sync.u_f[a] - self.hp_u[a]);
            d_alpha[a] = sync.alpha_f[a] - self.hp_alpha[a];
            d_u_act[a] = sync.u_f[a] - self.hp_u[a];
        }
        let mut psi_tau = [0.0; 2];
        for a in 0..2 {
            self.hp_s[a] += a_hp * (s_f[a] - self.hp_s[a]);
            psi_tau[a] = s_f[a] - self.hp_s[a];
        }

        if !(finite3(d_alpha)
            && finite3(d_u_act)
            && psi_tau[0].is_finite()
            && psi_tau[1].is_finite())
        {
            self.latch_fallback();
            self.blend = 0.0;
            self.soft_reset();
            return Some(u_present);
        }

        // Freshness counter for stale-IMU monitoring.
        if inp.imu_fresh {
            self.held_us = 0;
        } else {
            self.held_us = self.held_us.saturating_add(inp.dt_us);
        }

        self.armed_ticks = self.armed_ticks.saturating_add(1);

        // Update roll/pitch prediction error EWMA for health monitoring.
        let a_ewma = inp.dt / (EWMA_TAU_S + inp.dt);
        let err_rp = 0.5
            * ((d_alpha[0] - self.g_hat[0] * d_u_act[0]).abs()
                + (d_alpha[1] - self.g_hat[1] * d_u_act[1]).abs());
        let acc_rp = 0.5 * (d_alpha[0].abs() + d_alpha[1].abs());
        self.ewma_err += a_ewma * (err_rp - self.ewma_err);
        self.ewma_acc += a_ewma * (acc_rp - self.ewma_acc);
        let a_ang = inp.dt / (EWMA_ANG_TAU_S + inp.dt);
        let ang_err = math::fmax(
            (inp.target[0] - inp.angles[0]).abs(),
            (inp.target[1] - inp.angles[1]).abs(),
        );
        self.ewma_ang_err += a_ang * (ang_err - self.ewma_ang_err);

        // Strict excitation & safety gate for online NLMS adaptation.
        if inp.throttle >= THROTTLE_LEARN
            && !self.prev_sat
            && inp.imu_fresh
            && self.held_us == 0
            && !self.fell_back
            && self.armed_ticks > ARMED_SETTLE_TICKS
        {
            let scale = math::fmin(inp.dt * 2000.0, 4.0);
            let mu_g = if self.core.params.mu_g.is_finite() {
                self.core.params.mu_g
            } else {
                0.0
            };
            let mu_tau = if self.core.params.mu_tau.is_finite() {
                self.core.params.mu_tau
            } else {
                0.0
            };
            let mu_g_eff = math::fmin(math::fmax(mu_g, 0.0) * scale, 0.5);
            let mu_tau_eff = math::fmin(math::fmax(mu_tau, 0.0) * scale, 0.02);
            let g0 = self.core.prior.g0;
            let mut updated_any = false;

            for a in 0..3 {
                let u_min = if a == 2 { 0.015 } else { 0.008 };
                let a_min = if a == 2 { 0.5 } else { 1.5 };
                if d_u_act[a].abs() > u_min && d_alpha[a].abs() > a_min {
                    let e = d_alpha[a] - self.g_hat[a] * d_u_act[a];
                    let e_max = if a == 2 { 8.0 } else { 40.0 };
                    let e_clip = e.clamp(-e_max, e_max);

                    let denom = d_u_act[a] * d_u_act[a] + 0.002;
                    self.g_hat[a] = (self.g_hat[a] + mu_g_eff * d_u_act[a] * e_clip / denom)
                        .clamp(G_MIN_SCALE * g0[a], G_MAX_SCALE * g0[a]);
                    updated_any = true;

                    if a < 2 && psi_tau[a].abs() > 0.25 {
                        let reg = self.g_hat[a] * psi_tau[a];
                        let denom_t = reg * reg + 400.0;
                        self.tau_hat = (self.tau_hat + mu_tau_eff * reg * e_clip / denom_t)
                            .clamp(TAU_MIN_S, TAU_MAX_S);
                    }
                }
            }

            if updated_any {
                self.updates = self.updates.saturating_add(1);
            }
        }

        if !(finite3(self.g_hat) && self.tau_hat.is_finite()) {
            self.g_hat = self.core.prior.g0;
            self.tau_hat = self.core.prior.tau0.clamp(TAU_MIN_S, TAU_MAX_S);
            self.latch_fallback();
            self.blend = 0.0;
            self.soft_reset();
            return Some(u_present);
        }

        let Some(u_cmd) = self.core.compute_u_cmd(&sync, self.g_hat) else {
            self.latch_fallback();
            self.blend = 0.0;
            self.soft_reset();
            return Some(u_present);
        };
        let Some((u_indi, sat)) = math::mix_limited(inp.throttle, u_cmd) else {
            self.latch_fallback();
            self.blend = 0.0;
            self.soft_reset();
            return Some(u_present);
        };
        if !finite4(u_indi) {
            self.latch_fallback();
            self.blend = 0.0;
            self.soft_reset();
            return Some(u_present);
        }
        self.prev_sat = sat;

        // Chatter monitor: smoothed RMS motor step rate in permille/ms.
        if self.has_prev_u {
            let mut sum_sq = 0.0;
            for (u_now, u_prev) in u_indi.iter().zip(&self.prev_u_indi) {
                let d = u_now - u_prev;
                sum_sq += d * d;
            }
            // (|du| * 1000 permille) / (dt * 1000 ms) == |du| / dt.
            let rms_du_ms = sqrt_f32(0.25 * sum_sq) / inp.dt;
            self.ewma_du_ms += a_ewma * (rms_du_ms - self.ewma_du_ms);
            if self.ewma_du_ms > CHATTER_LIMIT_PERMILLE_MS {
                self.chatter_us = self.chatter_us.saturating_add(inp.dt_us);
            } else {
                self.chatter_us = 0;
            }
        }
        self.prev_u_indi = u_indi;
        self.has_prev_u = true;

        // Pinned-parameter health monitor.
        if self.is_model_pinned() && self.ewma_err > 0.65 * (self.ewma_acc + 2.0) {
            self.pinned_us = self.pinned_us.saturating_add(inp.dt_us);
        } else {
            self.pinned_us = 0;
        }

        // Sustained attitude divergence with model residual (unsaturated).
        if inp.throttle >= THROTTLE_LEARN
            && !self.prev_sat
            && self.ewma_ang_err > DIV_ANG_ERR_RAD
            && self.ewma_err > 0.5 * (self.ewma_acc + 1.5)
        {
            self.div_us = self.div_us.saturating_add(inp.dt_us);
        } else {
            self.div_us = 0;
        }

        // Trip latches.
        if self.pinned_us >= PINNED_TRIP_US
            || self.div_us >= DIV_TRIP_US
            || self.chatter_us >= CHATTER_TRIP_US
            || (self.held_us >= HELD_TRIP_US && self.ewma_err > 1.5 * (self.ewma_acc + 6.0))
        {
            self.latch_fallback();
        }

        let out = self.blend_output(u_indi, u_present, inp.dt);
        if finite4(out) {
            Some(out)
        } else {
            self.latch_fallback();
            self.blend = 0.0;
            self.soft_reset();
            Some(u_present)
        }
    }
}
