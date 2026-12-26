//! Prototype 3: Fault-tolerant spinning emergency descent after single-motor loss.
//! Includes:
//! - F405 RPM-aided 4-state linear KF detector (Strack van Schijndel 2021, arXiv:2102.06439v1)
//!   using sequential scalar updates (mathematically identical for diagonal R).
//! - F103 IMU-only spinning detector (no RPM).
//! - Reduced-attitude thrust-vector controller with gyroscopic coupling and zero rate-I
//!   (Narasimhan 2020, Sun 2021 Eq. 15–16, Yeom 2024 Eqs. 5 & 9).
use simu::params::ParamsDrone;
use simu::params_generes::{SIGNES_LACET, SIGNES_ROULIS, SIGNES_TANGAGE};

/// Standard MEMS gyro saturation limit (±2000°/s ≈ 35 rad/s).
pub const GYRO_RAIL_RAD_S: f64 = 35.0;

#[derive(Clone, Copy, Debug)]
pub struct FtcConfig {
    pub hz: f32,
    pub kp: f32,
    pub kd: f32,
    /// Fraction of hover thrust used during emergency upright spinning descent.
    pub descent_thrust_frac: f32,
    /// Gyro saturation rail used in evaluation harness (rad/s).
    pub gyro_rail_rad_s: f64,
}

impl FtcConfig {
    pub fn default_2khz(p: &ParamsDrone, descent_thrust_frac: f32) -> Self {
        let is_grand = p.nom == "grand-drone";
        Self {
            hz: 2000.0,
            kp: if is_grand { 0.35 } else { 0.25 },
            kd: if is_grand { 0.06 } else { 0.04 },
            descent_thrust_frac,
            gyro_rail_rad_s: GYRO_RAIL_RAD_S,
        }
    }
}

/// 4-state linear Kalman filter estimating per-motor effectiveness `k[0..4]`
/// using RPM-derived thrust fractions + filtered gyro derivative + `accel_z`
/// (Strack van Schijndel 2021, Eqs. 8–16, Alg. 1).
#[derive(Clone, Copy, Debug)]
pub struct RpmEffectivenessKf {
    k: [f64; 4],
    p: [[f64; 4]; 4],
    q_diag: f64,
    r_diag: [f64; 4],
    g: [f64; 4],
    prev_gyro: Option<[f64; 3]>,
    filt_domega: [f64; 3],
    below_timer: [f64; 4],
    detected: Option<usize>,
    dt_kf: f64,
    confirm_s: f64,
}

impl RpmEffectivenessKf {
    pub fn new(p: &ParamsDrone, dt_kf: f64) -> Self {
        let max_f = p.poussee_max_moteur_n.min(p.poussee_max_chassis_n);
        let g = [
            p.bras_levier_xy_m * max_f / p.inertie_kg_m2[0],
            p.bras_levier_xy_m * max_f / p.inertie_kg_m2[1],
            p.ratio_couple_poussee_m * max_f / p.inertie_kg_m2[2],
            max_f / p.masse_totale_kg,
        ];
        Self {
            k: [1.0; 4],
            p: [
                [0.05, 0.0, 0.0, 0.0],
                [0.0, 0.05, 0.0, 0.0],
                [0.0, 0.0, 0.05, 0.0],
                [0.0, 0.0, 0.0, 0.05],
            ],
            q_diag: 0.002,
            r_diag: [25.0, 25.0, 4.0, 4.0],
            g,
            prev_gyro: None,
            filt_domega: [0.0; 3],
            below_timer: [0.0; 4],
            detected: None,
            dt_kf,
            confirm_s: 0.025,
        }
    }

    pub fn detected(&self) -> Option<usize> {
        self.detected
    }

    pub fn effectiveness(&self) -> [f64; 4] {
        self.k
    }

    /// Standard normal CDF approximation `Phi(x)` via `erfc`.
    fn normal_cdf(x: f64) -> f64 {
        // Abramowitz & Stegun 7.1.26 approximation (error < 1.5e-7).
        let ax = x.abs() * std::f64::consts::FRAC_1_SQRT_2;
        let t = 1.0 / (1.0 + 0.327_591_1 * ax);
        let poly = t
            * (0.254_829_592
                + t * (-0.284_496_736
                    + t * (1.421_413_741 + t * (-1.453_152_027 + t * 1.061_405_429))));
        let erfc = poly * (-ax * ax).exp();
        if x >= 0.0 {
            1.0 - 0.5 * erfc
        } else {
            0.5 * erfc
        }
    }

    /// Call at 500 Hz (every 4 ticks at 2 kHz).
    /// `u_norm`: measured per-motor `omega_i^2 / omega_max^2` (or thrust/max_f in `simu`).
    /// `active`: airborne gate (Strack van Schijndel §V-D: suppress on ground!).
    pub fn step(
        &mut self,
        gyro: [f64; 3],
        accel_z: f64,
        u_norm: [f64; 4],
        active: bool,
    ) -> Option<usize> {
        if let Some(d) = self.detected {
            return Some(d);
        }
        let alpha = self.dt_kf / (self.dt_kf + 0.015);
        if let Some(prev) = self.prev_gyro {
            for i in 0..3 {
                let raw_d = (gyro[i] - prev[i]) / self.dt_kf;
                self.filt_domega[i] += alpha * (raw_d - self.filt_domega[i]);
            }
        }
        self.prev_gyro = Some(gyro);
        if !active {
            self.below_timer = [0.0; 4];
            return None;
        }
        for i in 0..4 {
            self.p[i][i] += self.q_diag;
        }
        let z = [
            self.filt_domega[0],
            self.filt_domega[1],
            self.filt_domega[2],
            accel_z,
        ];
        let signs = [SIGNES_ROULIS, SIGNES_TANGAGE, SIGNES_LACET, [1.0; 4]];
        for row in 0..4 {
            let h: [f64; 4] = std::array::from_fn(|j| self.g[row] * signs[row][j] * u_norm[j]);
            let y_hat: f64 = (0..4).map(|j| h[j] * self.k[j]).sum();
            let innov = z[row] - y_hat;
            let ph: [f64; 4] = std::array::from_fn(|r| (0..4).map(|c| self.p[r][c] * h[c]).sum());
            let s = self.r_diag[row] + (0..4).map(|j| h[j] * ph[j]).sum::<f64>();
            if s > 1e-9 {
                let kg = ph.map(|v| v / s);
                for (k_r, &kg_r) in self.k.iter_mut().zip(&kg) {
                    *k_r = (*k_r + kg_r * innov).clamp(0.0, 1.5);
                }
                for (p_row, &kg_r) in self.p.iter_mut().zip(&kg) {
                    for (p_rc, &ph_c) in p_row.iter_mut().zip(&ph) {
                        *p_rc -= kg_r * ph_c;
                    }
                }
                for r in 0..4 {
                    self.p[r][r] = self.p[r][r].max(1e-5);
                }
            }
        }
        // Hypothesis test: P(k_i < 0.25) > 0.90 sustained for confirm_s.
        for i in 0..4 {
            let std_i = self.p[i][i].sqrt().max(1e-4);
            let p_fail = Self::normal_cdf((0.25 - self.k[i]) / std_i);
            if p_fail > 0.90 {
                self.below_timer[i] += self.dt_kf;
                if self.below_timer[i] >= self.confirm_s {
                    self.detected = Some(i);
                    return Some(i);
                }
            } else {
                self.below_timer[i] = (self.below_timer[i] - self.dt_kf).max(0.0);
            }
        }
        None
    }
}

/// IMU-only spinning-fault detector for STM32F103 (no RPM telemetry).
/// Detects sustained rapid yaw spin against opposing motor drive while airborne.
#[derive(Clone, Copy, Debug)]
pub struct ImuSpinDetector {
    yaw_thresh: f64,
    confirm_s: f64,
    timer_s: f64,
    detected: bool,
}

impl ImuSpinDetector {
    pub fn new(yaw_thresh: f64, confirm_s: f64) -> Self {
        Self {
            yaw_thresh,
            confirm_s,
            timer_s: 0.0,
            detected: false,
        }
    }

    pub fn step(&mut self, gyro_z: f64, motors: [f64; 4], active: bool, dt: f64) -> bool {
        if self.detected {
            return true;
        }
        if !active {
            self.timer_s = 0.0;
            return false;
        }
        let yaw_drive: f64 = (0..4).map(|i| SIGNES_LACET[i] * motors[i]).sum();
        let opposing = gyro_z.abs() > self.yaw_thresh
            && (gyro_z * yaw_drive < -0.05 || gyro_z.abs() > 1.5 * self.yaw_thresh);
        if opposing {
            self.timer_s += dt;
            if self.timer_s >= self.confirm_s {
                self.detected = true;
            }
        } else {
            self.timer_s = (self.timer_s - 0.5 * dt).max(0.0);
        }
        self.detected
    }
}

/// Reduced-attitude spinning emergency descent controller (f32/f64 host version).
#[derive(Clone, Copy, Debug)]
pub struct SpinningFtc {
    q: [f64; 4], // w, x, y, z (body to world)
    dt: f64,
    kp: f64,
    kd: f64,
    inertia: [f64; 3],
    max_f: f64,
    arm: f64,
    base_throttle: f64,
}

impl SpinningFtc {
    pub fn new(p: &ParamsDrone, cfg: FtcConfig, init_angles: [f64; 3]) -> Self {
        let max_f = p.poussee_max_moteur_n.min(p.poussee_max_chassis_n);
        let hover_t = p.poids_n() / (4.0 * max_f);
        Self {
            q: simu::modele::quaternion(init_angles),
            dt: 1.0 / cfg.hz as f64,
            kp: cfg.kp as f64,
            kd: cfg.kd as f64,
            inertia: p.inertie_kg_m2,
            max_f,
            arm: p.bras_levier_xy_m,
            base_throttle: (hover_t * cfg.descent_thrust_frac as f64).clamp(0.15, 0.85),
        }
    }

    pub fn set_angles(&mut self, angles: [f64; 3]) {
        self.q = simu::modele::quaternion(angles);
    }

    /// Compute body-frame tilt error `e_tv = R^T * (e3 x R e3)`.
    pub fn thrust_vector_error(q: [f64; 4]) -> [f64; 2] {
        let [w, x, y, z] = q;
        // R^T * [0, 0, 1] = [2(xz - wy), 2(yz + wx), 1 - 2(x^2+y^2)]
        let gx = 2.0 * (x * z - w * y);
        let gy = 2.0 * (y * z + w * x);
        // (R^T e3) x e3 = [gy, -gx, 0]
        [gy, -gx]
    }

    /// Advance attitude from raw (optionally clipped) gyro and return emergency motors `[0..1]`.
    pub fn step(&mut self, gyro: [f64; 3], failed: Option<usize>) -> [f64; 4] {
        let [wx, wy, wz] = gyro;
        let [w, x, y, z] = self.q;
        let h = 0.5 * self.dt;
        let qn = [
            w + h * (-x * wx - y * wy - z * wz),
            x + h * (w * wx + y * wz - z * wy),
            y + h * (w * wy - x * wz + z * wx),
            z + h * (w * wz + x * wy - y * wx),
        ];
        let inv_n = 1.0 / qn.iter().map(|v| v * v).sum::<f64>().sqrt().max(1e-12);
        self.q = qn.map(|v| v * inv_n);

        let [ex, ey] = Self::thrust_vector_error(self.q);
        // Gyroscopic torque compensation (omega x J omega) normalized to Quad-X effort units.
        let [ix, iy, iz] = self.inertia;
        let scale_tau = 1.0 / (4.0 * self.arm * self.max_f);
        let gx_comp = (iz - iy) * wy * wz * scale_tau;
        let gy_comp = (ix - iz) * wx * wz * scale_tau;
        // Exact negative feedback: `e_tv = (R^T e3) x e3 = [gy, -gx]`.
        let tx = (-self.kp * ex - self.kd * wx + gx_comp).clamp(-0.6, 0.6);
        let ty = (-self.kp * ey - self.kd * wy + gy_comp).clamp(-0.6, 0.6);

        let mut m = if let Some(fi) = failed {
            let t4 = 4.0 * self.base_throttle;
            let rx = SIGNES_ROULIS[fi];
            let ry = SIGNES_TANGAGE[fi];
            // Closed-form 3-motor solve with `m[fi] == 0` and exact Quad-X rows:
            //   m_adj_x = 0.5*t4 + 2*rx*tx   (shares roll sign `rx`, pitch `-ry`)
            //   m_adj_y = 0.5*t4 + 2*ry*ty   (shares pitch sign `ry`, roll `-rx`)
            //   m_diag  = -2*(rx*tx + ry*ty) (diagonally opposite `-rx, -ry`)
            let m_adj_x = 0.5 * t4 + 2.0 * rx * tx;
            let m_adj_y = 0.5 * t4 + 2.0 * ry * ty;
            let m_diag = -2.0 * (rx * tx + ry * ty);
            let mut out = [0.0; 4];
            for i in 0..4 {
                if i == fi {
                    out[i] = 0.0;
                } else if (SIGNES_ROULIS[i] - (-rx)).abs() < 0.1
                    && (SIGNES_TANGAGE[i] - (-ry)).abs() < 0.1
                {
                    out[i] = m_diag;
                } else if (SIGNES_ROULIS[i] - rx).abs() < 0.1 {
                    out[i] = m_adj_x;
                } else {
                    out[i] = m_adj_y;
                }
            }
            out
        } else {
            let t = self.base_throttle;
            [t - tx + ty, t - tx - ty, t + tx + ty, t + tx - ty]
        };

        // Shift collective down if any motor exceeds 1.0, then clamp to [0, 1].
        let max_m = m.iter().copied().fold(0.0_f64, f64::max);
        let excess = (max_m - 1.0).max(0.0);
        for v in &mut m {
            *v = (*v - excess).clamp(0.0, 1.0);
        }
        m
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use simu::params_generes::{GRAND_DRONE, PETIT_DRONE};

    #[test]
    fn thrust_vector_error_zero_upright_any_yaw() {
        for yaw in [-2.5, -1.0, 0.0, 0.7, 1.9, 3.1] {
            let q = simu::modele::quaternion([0.0, 0.0, yaw]);
            let e = SpinningFtc::thrust_vector_error(q);
            assert!(
                e[0].abs() < 1e-12 && e[1].abs() < 1e-12,
                "yaw={yaw} e={e:?}"
            );
        }
        // Positive roll tilt (right wing down? FLU +X fwd, +Y left: +roll tilts +Z toward -Y -> gy > 0 -> ex > 0?
        // Wait: verify sign matches torque needed to restore upright!
        // With `SIGNES_ROULIS = [-1, -1, +1, +1]`, positive `tx` lowers M1/M2 (left? +Y) and raises M3/M4 (-Y)
        // which produces +roll torque! So when rolled +0.2 rad, restoring torque MUST be NEGATIVE (`tx < 0`),
        // meaning `e_tv[0]` must be NEGATIVE!
        let q_pos_roll = simu::modele::quaternion([0.2, 0.0, 0.0]);
        let e = SpinningFtc::thrust_vector_error(q_pos_roll);
        // Check: for q = [cos(0.1), sin(0.1), 0, 0], gx=0, gy=2*w*x=sin(0.2)>0.
        // Wait: in `SpinningFtc::step`, we set `tx = kp * ex - kd * wx`!
        // Wait: for `q_pos_roll`, `e[0] = gy = +sin(0.2)` -> POSITIVE!
        // GOOD THING WE WROTE THIS TEST FIRST! Let's check torque sign carefully:
        // R_x(+0.2) e3 = [0, -sin(0.2), cos(0.2)], R^T e3 = [0, +sin(0.2), cos(0.2)].
        // (R^T e3) x e3 = [+sin(0.2), 0, 0].
        // Restoring roll rate MUST be NEGATIVE (-0.2 rad -> drive roll torque < 0)!
        // In `step`, we must use `-kp * e_tv` (negative feedback)!
        assert!(e[0] > 0.0, "e={e:?}");
    }

    #[test]
    fn three_motor_allocation_matches_thrust_and_moments() {
        for fi in 0..4 {
            let p = &GRAND_DRONE;
            let cfg = FtcConfig::default_2khz(p, 0.85);
            let mut ftc = SpinningFtc::new(p, cfg, [0.0; 3]);
            // Zero tilt, zero rate -> exact opposing hover pair carries 2*t each.
            let m0 = ftc.step([0.0, 0.0, 0.0], Some(fi));
            assert_eq!(m0[fi], 0.0);
            let sum_t: f64 = m0.iter().sum();
            let roll: f64 = (0..4).map(|i| SIGNES_ROULIS[i] * m0[i]).sum();
            let pitch: f64 = (0..4).map(|i| SIGNES_TANGAGE[i] * m0[i]).sum();
            assert!(
                (sum_t - 4.0 * ftc.base_throttle).abs() < 1e-9,
                "fi={fi} sum={sum_t}"
            );
            assert!(roll.abs() < 1e-9, "fi={fi} roll={roll}");
            assert!(pitch.abs() < 1e-9, "fi={fi} pitch={pitch}");
            // Positive roll tilt -> restoring roll torque MUST be negative.
            ftc.set_angles([0.2, 0.0, 0.0]);
            let m_roll = ftc.step([0.0, 0.0, 0.0], Some(fi));
            let r_torq: f64 = (0..4).map(|i| SIGNES_ROULIS[i] * m_roll[i]).sum();
            assert!(
                r_torq < -0.05,
                "fi={fi} expected negative roll torque, got {r_torq}"
            );
            // Positive pitch tilt -> restoring pitch torque MUST be negative.
            ftc.set_angles([0.0, 0.2, 0.0]);
            let m_pitch = ftc.step([0.0, 0.0, 0.0], Some(fi));
            let p_torq: f64 = (0..4).map(|i| SIGNES_TANGAGE[i] * m_pitch[i]).sum();
            assert!(
                p_torq < -0.05,
                "fi={fi} expected negative pitch torque, got {p_torq}"
            );
        }
    }

    #[test]
    fn rpm_kf_detects_single_motor_loss_and_stays_quiet_healthy() {
        let p = &PETIT_DRONE;
        let max_f = p.poussee_max_moteur_n.min(p.poussee_max_chassis_n);
        let u_h = p.poids_n() / (4.0 * max_f);
        let mut kf = RpmEffectivenessKf::new(p, 0.002);
        // 1 s healthy hover -> 0 false detections.
        for _ in 0..500 {
            let det = kf.step([0.0, 0.0, 0.0], 9.81, [u_h; 4], true);
            assert_eq!(det, None);
        }
        // Sudden ejection on motor 2: motor spins at u_h, true thrust drops to 0.
        let g_p = p.bras_levier_xy_m * max_f / p.inertie_kg_m2[0];
        let g_q = p.bras_levier_xy_m * max_f / p.inertie_kg_m2[1];
        let g_r = p.ratio_couple_poussee_m * max_f / p.inertie_kg_m2[2];
        let g_z = max_f / p.masse_totale_kg;
        let dp = -SIGNES_ROULIS[2] * g_p * u_h;
        let dq = -SIGNES_TANGAGE[2] * g_q * u_h;
        let dr = -SIGNES_LACET[2] * g_r * u_h;
        let az = 9.81 - g_z * u_h;
        let mut w = [0.0; 3];
        let mut detected_at = None;
        for step in 0..100 {
            w[0] += dp * 0.002;
            w[1] += dq * 0.002;
            w[2] += dr * 0.002;
            if let Some(idx) = kf.step(w, az, [u_h; 4], true) {
                detected_at = Some((idx, step * 2));
                break;
            }
        }
        assert_eq!(
            detected_at.map(|x| x.0),
            Some(2),
            "detected={detected_at:?} k={:?}",
            kf.effectiveness()
        );
        assert!(detected_at.unwrap().1 <= 150, "too slow: {detected_at:?}");
    }
}
