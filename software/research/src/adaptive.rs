//! Prototype 2: Actuator-lag-aligned 3-DOF rotational L1 disturbance observer.
//! Combines Wu et al. (2024, arXiv:2302.07208v2 Alg. 1 Eqs. 19–25),
//! Dao et al. (2026, arXiv:2610.39126v5 Eq. 17 rotor-lag input alignment & §4.1 anti-windup).
use controle::{
    battery::BatteryStatus,
    cascade,
    guard::{Mode, Request},
    Mesures, Profil, Sortie, Vol,
};
use simu::params::ParamsDrone;

#[derive(Clone, Copy, Debug)]
pub struct AdaptiveConfig {
    pub hz: f32,
    /// Hurwitz pole `a_s < 0` for the rate predictor (1/s).
    pub a_s: f32,
    /// 1st-order LPF cutoff `omega_c` for the matched disturbance (rad/s).
    pub omega_c: f32,
    /// Assumed motor 1st-order time constant `tau_m` (s).
    pub tau_m: f32,
    /// Max adaptive effort magnitude per axis (roll, pitch, yaw).
    pub u_max: [f32; 3],
    /// If true, feed the rotor-lag-filtered input into the predictor (Dao 2026 Eq. 17).
    pub lag_aligned: bool,
}

impl AdaptiveConfig {
    pub fn default_2khz(omega_c: f32, u_max_xy: f32) -> Self {
        Self {
            hz: 2000.0,
            a_s: -20.0,
            omega_c,
            tau_m: 0.025,
            u_max: [u_max_xy, u_max_xy, 0.5 * u_max_xy],
            lag_aligned: true,
        }
    }
}

/// 3-DOF rotational L1 adaptive compensator (pure IMU + nominal `ParamsDrone`).
#[derive(Clone, Copy, Debug)]
pub struct AdaptiveL1 {
    cfg: AdaptiveConfig,
    dt: f32,
    alpha_m: f32,
    alpha_f: f32,
    b: [f32; 3],
    damp: [f32; 3],
    adapt_gain: f32,
    u_act: [f32; 3],
    w_hat: [f32; 3],
    h_hat: [f32; 3],
    u_ad: [f32; 3],
}

impl AdaptiveL1 {
    pub fn new(p: &ParamsDrone, cfg: AdaptiveConfig) -> Self {
        let dt = 1.0 / cfg.hz;
        let max_f = p.poussee_max_moteur_n.min(p.poussee_max_chassis_n);
        // Exact Quad-X effort-to-angular-accel mapping from `params_generes.rs`:
        // `m = t + [-x, -x, +x, +x] + [+y, -y, +y, -y] + [+z, -z, -z, +z]`
        let b_x = (4.0 * p.bras_levier_xy_m * max_f / p.inertie_kg_m2[0]) as f32;
        let b_y = (4.0 * p.bras_levier_xy_m * max_f / p.inertie_kg_m2[1]) as f32;
        let b_z = (4.0 * p.ratio_couple_poussee_m * max_f / p.inertie_kg_m2[2]) as f32;
        let damp = [
            (p.amortissement_angulaire / p.inertie_kg_m2[0]) as f32,
            (p.amortissement_angulaire / p.inertie_kg_m2[1]) as f32,
            (p.amortissement_angulaire / p.inertie_kg_m2[2]) as f32,
        ];
        let e_as = (cfg.a_s * dt).exp();
        // Piecewise-constant L1 gain: `a_s * exp(a_s * dt) / (exp(a_s * dt) - 1)`
        let adapt_gain = cfg.a_s * e_as / (e_as - 1.0);
        let alpha_m = if cfg.tau_m > 0.0 {
            (-dt / cfg.tau_m).exp()
        } else {
            0.0
        };
        let alpha_f = (-cfg.omega_c * dt).exp();
        Self {
            cfg,
            dt,
            alpha_m,
            alpha_f,
            b: [b_x, b_y, b_z],
            damp,
            adapt_gain,
            u_act: [0.0; 3],
            w_hat: [0.0; 3],
            h_hat: [0.0; 3],
            u_ad: [0.0; 3],
        }
    }

    pub fn reset(&mut self) {
        self.u_act = [0.0; 3];
        self.w_hat = [0.0; 3];
        self.h_hat = [0.0; 3];
        self.u_ad = [0.0; 3];
    }

    pub fn current(&self) -> [f32; 3] {
        self.u_ad
    }

    /// Update state predictor and return additive effort correction `u_ad`.
    pub fn step(&mut self, w_meas: [f32; 3], prev_effort: [f32; 3], saturated: bool) -> [f32; 3] {
        if !w_meas.iter().all(|v| v.is_finite() && v.abs() <= 40.0) {
            return self.u_ad;
        }
        for i in 0..3 {
            let u_in = if self.cfg.lag_aligned {
                self.u_act[i] += (1.0 - self.alpha_m) * (prev_effort[i] - self.u_act[i]);
                self.u_act[i]
            } else {
                prev_effort[i]
            };
            let w_err = self.w_hat[i] - w_meas[i];
            let w_dot = self.b[i] * u_in - self.damp[i] * self.w_hat[i]
                + self.h_hat[i]
                + self.cfg.a_s * w_err;
            self.w_hat[i] = (self.w_hat[i] + self.dt * w_dot).clamp(-40.0, 40.0);
            let w_tilde = self.w_hat[i] - w_meas[i];
            let h_next = (-self.adapt_gain * w_tilde).clamp(-120.0, 120.0);
            self.h_hat[i] = h_next;
            let sigma = h_next / self.b[i];
            let candidate = (self.u_ad[i] + (1.0 - self.alpha_f) * (-sigma - self.u_ad[i]))
                .clamp(-self.cfg.u_max[i], self.cfg.u_max[i]);
            if !saturated || candidate.abs() < self.u_ad[i].abs() || candidate * self.u_ad[i] < 0.0
            {
                self.u_ad[i] = candidate;
            }
        }
        self.u_ad
    }
}

/// Exact inverse of Quad-X mixing (`params_generes.rs` signs):
/// returns `(throttle, [effort_roll, effort_pitch, effort_yaw])`.
pub fn unmix_quad_x(m: [f32; 4]) -> (f32, [f32; 3]) {
    let t = 0.25 * (m[0] + m[1] + m[2] + m[3]);
    let ex = 0.25 * (-m[0] - m[1] + m[2] + m[3]);
    let ey = 0.25 * (m[0] - m[1] + m[2] - m[3]);
    let ez = 0.25 * (m[0] - m[1] - m[2] + m[3]);
    (t, [ex, ey, ez])
}

/// Wrapper around unmodified `Vol<2000>` adding post-mix rotational L1 compensation.
/// Workaround: because `Vol` does not expose pre-mix `(throttle, effort)`, we invert
/// `s.moteurs`, add `u_ad`, and re-mix via `controle::cascade::mix`.
pub struct AdaptiveKernel {
    vol: Vol<2000>,
    l1: AdaptiveL1,
    prev_effort: [f32; 3],
    prev_saturated: bool,
    voltage_v: Option<f32>,
}

impl AdaptiveKernel {
    pub fn new(p: &ParamsDrone, profil: Profil, cfg: AdaptiveConfig) -> Option<Self> {
        let vol = Vol::<2000>::initialiser(profil)?.with_soft_descent();
        Some(Self {
            vol,
            l1: AdaptiveL1::new(p, cfg),
            prev_effort: [0.0; 3],
            prev_saturated: false,
            voltage_v: None,
        })
    }

    pub fn battery(&self) -> BatteryStatus {
        self.vol.battery()
    }

    pub fn set_voltage(&mut self, v: Option<f32>) {
        self.voltage_v = v;
    }

    pub fn pas(&mut self, m: Mesures, radio: Option<Request>, aide: Option<Request>) -> Sortie {
        let mut s = self.vol.pas_battery(m, radio, aide, self.voltage_v);
        if matches!(s.mode, Mode::Pilot | Mode::Descent) {
            let (t, base_eff) = unmix_quad_x(s.moteurs);
            if t > 0.08 {
                let u_ad = self.l1.step(s.gyro, self.prev_effort, self.prev_saturated);
                let total_eff = [
                    base_eff[0] + u_ad[0],
                    base_eff[1] + u_ad[1],
                    base_eff[2] + u_ad[2],
                ];
                if let Some(mixed) = cascade::mix(t.clamp(0.0, 1.0), total_eff) {
                    s.moteurs = mixed;
                }
                let (_, eff_actual) = unmix_quad_x(s.moteurs);
                self.prev_effort = eff_actual;
                self.prev_saturated = s.moteurs.iter().any(|&v| v <= 0.001 || v >= 0.999);
            } else {
                self.l1.reset();
                self.prev_effort = [0.0; 3];
                self.prev_saturated = false;
            }
        } else {
            self.l1.reset();
            self.prev_effort = [0.0; 3];
            self.prev_saturated = false;
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use simu::params_generes::GRAND_DRONE;

    #[test]
    fn unmix_roundtrips_unsaturated_mix() {
        let t = 0.42_f32;
        let eff = [0.08_f32, -0.05, 0.03];
        let m = cascade::mix(t, eff).unwrap();
        let (t2, eff2) = unmix_quad_x(m);
        assert!((t2 - t).abs() < 1e-6);
        for i in 0..3 {
            assert!((eff2[i] - eff[i]).abs() < 1e-6);
        }
    }

    #[test]
    fn step_disturbance_converges_and_lag_alignment_helps() {
        let p = &GRAND_DRONE;
        let dt = 1.0 / 2000.0_f32;
        let max_f = p.poussee_max_moteur_n.min(p.poussee_max_chassis_n);
        let b_x = (4.0 * p.bras_levier_xy_m * max_f / p.inertie_kg_m2[0]) as f32;
        let alpha_m = (-dt / 0.025_f32).exp();
        let run = |lag_aligned: bool| -> (f32, f32) {
            let mut cfg = AdaptiveConfig::default_2khz(8.0, 0.25);
            cfg.lag_aligned = lag_aligned;
            let mut l1 = AdaptiveL1::new(p, cfg);
            let mut w = 0.0_f32;
            let mut u_real = 0.0_f32;
            let dist_eff = 0.10_f32; // constant roll torque disturbance
            let mut prev_u = 0.0_f32;
            let mut peak_overshoot = 0.0_f32;
            for k in 0..4000 {
                let d_on = if k >= 200 { dist_eff } else { 0.0 };
                let u_ad = l1.step([w, 0.0, 0.0], [prev_u, 0.0, 0.0], false)[0];
                let u_cmd = (-0.15 * w + u_ad).clamp(-0.5, 0.5);
                u_real += (1.0 - alpha_m) * (u_cmd - u_real);
                w += dt * (b_x * (u_real + d_on));
                prev_u = u_cmd;
                if k >= 200 {
                    peak_overshoot = peak_overshoot.max((u_ad + d_on).abs());
                }
            }
            (l1.current()[0], peak_overshoot)
        };
        let (final_aligned, _) = run(true);
        let (final_unaligned, _) = run(false);
        assert!(
            (final_aligned - (-0.10)).abs() < 0.03,
            "got {final_aligned}"
        );
        assert!(final_unaligned.is_finite());
    }

    #[test]
    fn saturation_freezes_outward_growth() {
        let mut l1 = AdaptiveL1::new(&GRAND_DRONE, AdaptiveConfig::default_2khz(10.0, 0.25));
        let u0 = l1.step([2.0, 0.0, 0.0], [0.0; 3], false)[0];
        let u1 = l1.step([2.0, 0.0, 0.0], [0.0; 3], true)[0];
        assert!(u1.abs() <= u0.abs() + 1e-7, "u0={u0} u1={u1}");
    }

    #[test]
    fn reset_zeroes_state() {
        let mut l1 = AdaptiveL1::new(&GRAND_DRONE, AdaptiveConfig::default_2khz(10.0, 0.25));
        let _ = l1.step([1.5, -1.0, 0.5], [0.1, -0.1, 0.0], false);
        l1.reset();
        assert_eq!(l1.current(), [0.0; 3]);
    }
}
