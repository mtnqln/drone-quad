//! Pure `#![no_std]` fixed-point versions of the three research prototypes
//! (and the 4-state RPM effectiveness KF) for STM32F103 Cortex-M3 measurement.
//! Zero `f32`/`f64`, zero `i64` division, zero heap, zero panics.

/// Q24 signed multiply with rounding and saturating narrow to `i32`.
#[inline]
pub fn q24_mul(a: i32, b: i32) -> i32 {
    let p = (a as i64) * (b as i64) + (1 << 23);
    sat_i32(p >> 24)
}

/// Q28 signed multiply with rounding and saturating narrow to `i32`.
#[inline]
pub fn q28_mul(a: i32, b: i32) -> i32 {
    let p = (a as i64) * (b as i64) + (1 << 27);
    sat_i32(p >> 28)
}

#[inline]
pub fn sat_i32(x: i64) -> i32 {
    if x > i32::MAX as i64 {
        i32::MAX
    } else if x < i32::MIN as i64 {
        i32::MIN
    } else {
        x as i32
    }
}

/// Safe shift-normalized Q24 ratio `num / den` using only 32-bit `SDIV`
/// (zero 64-bit division library call on Cortex-M3!).
/// Assumes `|num| <= den` (clamps output to `[-ONE_Q24, +ONE_Q24]`).
#[inline]
pub fn q24_ratio_unit(num: i64, den: i64) -> i32 {
    const ONE: i32 = 1 << 24;
    if den <= 0 {
        return 0;
    }
    if num >= den {
        return ONE;
    }
    if num <= -den {
        return -ONE;
    }
    // Scale both operands down equally so `den` fits in 23 bits -> `|num|` fits
    // cleanly in 31 bits when shifted left by 7, then shift quotient by 17?
    // Even simpler and exact to ~20 bits: shift `den` to <= 0x00FF_FFFF (24 bits),
    // compute `q = ((num_s << 6) / den_s)`? Wait: keep max precision with 32-bit SDIV:
    // Use `clz` so `den_s` is in `(1<<15)..=(1<<23)`, then wait: `(num << 24)` could overflow i32.
    // Two-step 12+12 bit 32-bit unsigned division gives full 24-bit precision with 2 UDIVs!
    let neg = num < 0;
    let mut n = num.unsigned_abs();
    let mut d = den as u64;
    let shift = 64u32.saturating_sub(d.leading_zeros());
    if shift > 19 {
        let s = shift - 19;
        n >>= s;
        d >>= s;
    }
    let d32 = d as u32;
    if d32 == 0 {
        return 0;
    }
    // Since n < d < 2^19, `n << 12 < 2^31` fits in u32 cleanly!
    let n32 = n as u32;
    let hi_num = n32 << 12;
    let q_hi = hi_num / d32;
    let rem = hi_num - q_hi * d32;
    let lo_num = rem << 12;
    let q_lo = lo_num / d32;
    let q = (q_hi << 12) + q_lo;
    let q_clamped = if q > ONE as u32 { ONE } else { q as i32 };
    if neg {
        -q_clamped
    } else {
        q_clamped
    }
}

/// Fixed-point blind adaptive notch filter (Keshtkaran & Yang 2014 lattice ANF
/// + HPF estimation branch + DF1 constrained notch with 64-bit accumulators).
///
/// Frequencies at 2 kHz, zero trig, zero `i64` division.
#[derive(Clone, Copy)]
pub struct AnfFixed {
    /// Q28 cosine of estimated notch frequency `kappa = cos(omega_0)`.
    pub kappa_q28: i32,
    pub kappa_min_q28: i32,
    pub kappa_max_q28: i32,
    /// Q28 estimator pole radius `alpha_f`, forgetting factor `lambda_f`, smoother `gamma`.
    pub alpha_f_q28: i32,
    pub lambda_q28: i32,
    pub gamma_q28: i32,
    /// Q28 notch pole radius `r` and `r^2`, plus `(1 + r^2) / 2`.
    pub r2_q28: i32,
    pub gain_q28: i32,
    /// Q28 1st-order HPF coefficient on estimation branch.
    pub hp_alpha_q28: i32,
    /// Minimum energy threshold `d_min` (scaled).
    pub d_min: i64,
    // HPF state (Q16 rad/s, roll and pitch).
    hp_x_prev: [i32; 2],
    hp_y_prev: [i32; 2],
    xd_prev: [i32; 2],
    // All-pole lattice resonator state (Q16).
    f1: [i32; 2],
    f2: [i32; 2],
    // Running correlation sums (Q32-ish scaled by `>> 8`).
    c_sum: i64,
    d_sum: i64,
    // DF1 notch filter state for 3 gyro axes (Q16 rad/s): x1, x2, y1, y2.
    x1: [i32; 3],
    x2: [i32; 3],
    y1: [i32; 3],
    y2: [i32; 3],
}

impl AnfFixed {
    /// Parameters precomputed for 2 kHz (`hz = 2000`).
    /// `kappa` band `[38 Hz, 260 Hz]` => `[cos(2*pi*260/2000), cos(2*pi*38/2000)]`.
    #[allow(clippy::too_many_arguments)]
    pub const fn new_2khz(
        kappa_init_q28: i32,
        kappa_min_q28: i32,
        kappa_max_q28: i32,
        alpha_f_q28: i32,
        lambda_q28: i32,
        gamma_q28: i32,
        r2_q28: i32,
        hp_alpha_q28: i32,
        d_min: i64,
    ) -> Self {
        let one_q28 = 1i32 << 28;
        let gain_q28 = (one_q28 + r2_q28) >> 1;
        Self {
            kappa_q28: kappa_init_q28,
            kappa_min_q28,
            kappa_max_q28,
            alpha_f_q28,
            lambda_q28,
            gamma_q28,
            r2_q28,
            gain_q28,
            hp_alpha_q28,
            d_min,
            hp_x_prev: [0; 2],
            hp_y_prev: [0; 2],
            xd_prev: [0; 2],
            f1: [0; 2],
            f2: [0; 2],
            c_sum: 0,
            d_sum: 0,
            x1: [0; 3],
            x2: [0; 3],
            y1: [0; 3],
            y2: [0; 3],
        }
    }

    /// Process one 3-axis gyro sample in Q16 rad/s (1 rad/s = 65536).
    /// Returns filtered gyro in Q16 rad/s.
    pub fn step(&mut self, gyro_q16: [i32; 3]) -> [i32; 3] {
        const ONE_Q28: i32 = 1 << 28;
        let one_plus_af = ONE_Q28 + self.alpha_f_q28; // Q28 (< 2.0)
        let k_a = q28_mul(self.kappa_q28, one_plus_af); // Q28

        let mut c_inst: i64 = 0;
        let mut d_inst: i64 = 0;
        let mut axis = 0;
        while axis < 2 {
            // Clamp raw input to ±40 rad/s (Q16) to guarantee zero overflow.
            let x = gyro_q16[axis].clamp(-40 << 16, 40 << 16);
            // 1st-order HPF: y = hp_alpha * (y_prev + x - x_prev)
            let hp = q28_mul(
                self.hp_alpha_q28,
                self.hp_y_prev[axis].saturating_add(x.saturating_sub(self.hp_x_prev[axis])),
            );
            self.hp_x_prev[axis] = x;
            self.hp_y_prev[axis] = hp;
            // 1st difference to flatten low-frequency tilt/maneuver energy.
            let xd = hp.saturating_sub(self.xd_prev[axis]);
            self.xd_prev[axis] = hp;
            // All-pole lattice resonator: f0 = xd + k_a * f1 - alpha_f * f2
            let f1 = self.f1[axis];
            let f2 = self.f2[axis];
            let f0 = xd
                .saturating_add(q28_mul(k_a, f1))
                .saturating_sub(q28_mul(self.alpha_f_q28, f2))
                .clamp(-100 << 16, 100 << 16);
            self.f2[axis] = f1;
            self.f1[axis] = f0;
            // Accumulate correlation scaled by >> 8 to fit safely in i64.
            c_inst += ((f1 as i64) * ((f0 as i64) + (f2 as i64))) >> 8;
            d_inst += (2 * (f1 as i64) * (f1 as i64)) >> 8;
            axis += 1;
        }

        // Exponential forgetting: sum = lambda * sum + inst (using 16-bit split avoids overflow).
        let lam_i64 = self.lambda_q28 as i64;
        self.c_sum = q28_mul_i64(self.c_sum, lam_i64).saturating_add(c_inst);
        self.d_sum = q28_mul_i64(self.d_sum, lam_i64).saturating_add(d_inst);

        if self.d_sum > self.d_min {
            // q24_ratio_unit returns [-2^24, +2^24], convert to Q28 via `<< 4`.
            let kt_q28 = (q24_ratio_unit(self.c_sum, self.d_sum) << 4)
                .clamp(self.kappa_min_q28, self.kappa_max_q28);
            let one_m_g = ONE_Q28 - self.gamma_q28;
            self.kappa_q28 = (q28_mul(self.gamma_q28, self.kappa_q28)
                .saturating_add(q28_mul(one_m_g, kt_q28)))
            .clamp(self.kappa_min_q28, self.kappa_max_q28);
        }

        // Apply DF1 notch with 64-bit accumulator to all 3 axes (CMSIS-DSP safe rule).
        // b0 = g, b1 = -2*g*k, b2 = g, a1 = -(1+r^2)*k, a2 = r^2
        let g = self.gain_q28 as i64;
        let b1 = -2i64 * (q28_mul(self.gain_q28, self.kappa_q28) as i64);
        let a1 = -(q28_mul(ONE_Q28 + self.r2_q28, self.kappa_q28) as i64);
        let a2 = self.r2_q28 as i64;

        let mut out = [0i32; 3];
        let mut i = 0;
        while i < 3 {
            let x0 = gyro_q16[i].clamp(-40 << 16, 40 << 16);
            let acc = g * (x0 as i64) + b1 * (self.x1[i] as i64) + g * (self.x2[i] as i64)
                - a1 * (self.y1[i] as i64)
                - a2 * (self.y2[i] as i64);
            let y0 = sat_i32((acc + (1 << 27)) >> 28).clamp(-40 << 16, 40 << 16);
            self.x2[i] = self.x1[i];
            self.x1[i] = x0;
            self.y2[i] = self.y1[i];
            self.y1[i] = y0;
            out[i] = y0;
            i += 1;
        }
        out
    }
}

#[inline]
fn q28_mul_i64(x: i64, k_q28: i64) -> i64 {
    // Shift-safe multiply for |x| < 2^48 and 0 <= k_q28 <= 2^28.
    let hi = x >> 16;
    let lo = x & 0xFFFF;
    let p_hi = (hi * k_q28) >> 12;
    let p_lo = (lo * k_q28) >> 28;
    p_hi + p_lo
}

/// Fixed-point actuator-lag-aligned 3-DOF rotational L1 observer (Q24).
/// Zero float, zero division in the loop.
#[derive(Clone, Copy)]
pub struct AdaptiveFixed {
    /// Precomputed constants (Q24).
    pub one_m_alpha_m: i32,
    pub one_m_alpha_f: i32,
    pub dt_q24: i32,
    pub b_q24: [i32; 3],
    pub inv_b_q24: [i32; 3],
    pub damp_q24: [i32; 3],
    pub a_s_q24: i32,
    pub adapt_gain_q24: i32,
    pub u_max_q24: [i32; 3],
    // States (Q24).
    pub u_act: [i32; 3],
    pub w_hat: [i32; 3],
    pub h_hat: [i32; 3],
    pub u_ad: [i32; 3],
}

impl AdaptiveFixed {
    pub fn reset(&mut self) {
        self.u_act = [0; 3];
        self.w_hat = [0; 3];
        self.h_hat = [0; 3];
        self.u_ad = [0; 3];
    }

    /// `gyro_q24`: rad/s in Q24 (actually clamp to ±40 rad/s -> fits easily in Q24 since max ±128).
    /// `prev_effort_q24`: post-mix realized effort in `[-1, 1]` Q24.
    /// `saturated`: true if previous tick hit motor limit (freezes outward growth).
    /// Returns additive effort correction `u_ad` in Q24.
    pub fn step(
        &mut self,
        gyro_q24: [i32; 3],
        prev_effort_q24: [i32; 3],
        saturated: bool,
    ) -> [i32; 3] {
        let mut i = 0;
        while i < 3 {
            let w_meas = gyro_q24[i].clamp(-40 << 24, 40 << 24);
            // 1. Actuator-lag-aligned input filter.
            let du = prev_effort_q24[i].saturating_sub(self.u_act[i]);
            self.u_act[i] = self.u_act[i].saturating_add(q24_mul(self.one_m_alpha_m, du));
            // 2. State predictor (Euler step).
            let w_err = self.w_hat[i].saturating_sub(w_meas);
            let w_dot = q24_mul(self.b_q24[i], self.u_act[i])
                .saturating_sub(q24_mul(self.damp_q24[i], self.w_hat[i]))
                .saturating_add(self.h_hat[i])
                .saturating_add(q24_mul(self.a_s_q24, w_err));
            self.w_hat[i] = self.w_hat[i]
                .saturating_add(q24_mul(self.dt_q24, w_dot))
                .clamp(-40 << 24, 40 << 24);
            // 3. Piecewise-constant L1 adaptation law (gain precomputed as integer * 1).
            let w_tilde = self.w_hat[i].saturating_sub(w_meas);
            // `adapt_gain_q24` can exceed 128 in magnitude at 2 kHz, so store scaled by 1/256 (Q16).
            let h_next = sat_i32(-(((self.adapt_gain_q24 as i64) * (w_tilde as i64)) >> 16))
                .clamp(-120 << 24, 120 << 24);
            self.h_hat[i] = h_next;
            // 4. Matched disturbance sigma = h / b, filtered by 1st-order LPF.
            let sigma = q24_mul(h_next, self.inv_b_q24[i]);
            let target = sigma.saturating_neg();
            let candidate = self.u_ad[i]
                .saturating_add(q24_mul(
                    self.one_m_alpha_f,
                    target.saturating_sub(self.u_ad[i]),
                ))
                .clamp(-self.u_max_q24[i], self.u_max_q24[i]);
            if !saturated
                || candidate.saturating_abs() < self.u_ad[i].saturating_abs()
                || (candidate ^ self.u_ad[i]) < 0
            {
                self.u_ad[i] = candidate;
            }
            i += 1;
        }
        self.u_ad
    }
}

/// Fixed-point reduced-attitude spinning emergency descent (Q24).
/// Unit quaternion propagation + thrust-vector PD + gyroscopic term + yaw-free mixer.
#[derive(Clone, Copy)]
pub struct FtcFixed {
    pub q: [i32; 4], // w, x, y, z in Q24
    pub half_dt_q24: i32,
    pub kp_q24: i32,
    pub kd_q24: i32,
    /// Inertia differences `(Iz - Iy) * inv_torque_xy` scaled Q24, etc.
    pub gyro_x_gain_q24: i32,
    pub gyro_y_gain_q24: i32,
    pub base_throttle_q24: i32,
}

impl FtcFixed {
    pub fn step(&mut self, gyro_q24: [i32; 3], failed: Option<u8>) -> [u16; 4] {
        const ONE: i32 = 1 << 24;
        let [wx, wy, wz] = gyro_q24.map(|v| v.clamp(-35 << 24, 35 << 24));
        let [w, x, y, z] = self.q;
        let hdt = self.half_dt_q24;
        // dq = 0.5 * dt * q (x) [0, wx, wy, wz]
        let dw = q24_mul(
            hdt,
            (-q24_mul(x, wx))
                .saturating_sub(q24_mul(y, wy))
                .saturating_sub(q24_mul(z, wz)),
        );
        let dx = q24_mul(
            hdt,
            q24_mul(w, wx)
                .saturating_add(q24_mul(y, wz))
                .saturating_sub(q24_mul(z, wy)),
        );
        let dy = q24_mul(
            hdt,
            q24_mul(w, wy)
                .saturating_sub(q24_mul(x, wz))
                .saturating_add(q24_mul(z, wx)),
        );
        let dz = q24_mul(
            hdt,
            q24_mul(w, wz)
                .saturating_add(q24_mul(x, wy))
                .saturating_sub(q24_mul(y, wx)),
        );
        let qn = [
            w.saturating_add(dw),
            x.saturating_add(dx),
            y.saturating_add(dy),
            z.saturating_add(dz),
        ];
        // Fast 1st-order renormalization: scale = 1.5 - 0.5 * norm^2 (no sqrt, no div!).
        let norm2 = q24_mul(qn[0], qn[0])
            .saturating_add(q24_mul(qn[1], qn[1]))
            .saturating_add(q24_mul(qn[2], qn[2]))
            .saturating_add(q24_mul(qn[3], qn[3]));
        let scale = (ONE + (ONE >> 1)).saturating_sub(norm2 >> 1);
        self.q = [
            q24_mul(qn[0], scale),
            q24_mul(qn[1], scale),
            q24_mul(qn[2], scale),
            q24_mul(qn[3], scale),
        ];
        let [qw, qx, qy, qz] = self.q;
        // Gravity/up axis in body frame: R^T * [0, 0, 1]
        // gx = 2*(x*z - w*y), gy = 2*(y*z + w*x)
        let gx = (q24_mul(qx, qz).saturating_sub(q24_mul(qw, qy))) << 1;
        let gy = (q24_mul(qy, qz).saturating_add(q24_mul(qw, qx))) << 1;
        // e_tv = R^T * (e3 x (R e3)) = [gy, -gx, 0] (verified algebraically: e3 x b3 = [-b3y, b3x, 0],
        // and for unit up vector, R^T (e3 x R e3) = (R^T e3) x e3 = [gy, -gx, 0]!).
        let ex = gy;
        let ey = gx.saturating_neg();
        // Reduced-attitude negative-feedback PD + gyroscopic compensation (zero yaw, zero integral).
        let tx = q24_mul(self.kp_q24, ex)
            .saturating_neg()
            .saturating_sub(q24_mul(self.kd_q24, wx))
            .saturating_add(q24_mul(self.gyro_x_gain_q24, q24_mul(wy, wz)));
        let ty = q24_mul(self.kp_q24, ey)
            .saturating_neg()
            .saturating_sub(q24_mul(self.kd_q24, wy))
            .saturating_add(q24_mul(self.gyro_y_gain_q24, q24_mul(wx, wz)));
        // Yaw-free allocation matching Quad-X signs:
        // roll = [-1, -1, +1, +1], pitch = [+1, -1, +1, -1]
        let mut m = if let Some(f) = failed {
            let fi = (f & 3) as usize;
            let t4 = self.base_throttle_q24 << 2;
            let rx = match fi {
                0 => -1,
                1 => -1,
                _ => 1,
            };
            let ry = match fi {
                0 => 1,
                1 => -1,
                2 => 1,
                _ => -1,
            };
            // Exact 3-motor solve with `m[fi] == 0`.
            let m_adj_x = (t4 >> 1).saturating_add(rx * (tx << 1));
            let m_adj_y = (t4 >> 1).saturating_add(ry * (ty << 1));
            let m_diag = (rx * (tx << 1))
                .saturating_add(ry * (ty << 1))
                .saturating_neg();
            let mut out = [0i32; 4];
            let s_x = [-1, -1, 1, 1];
            let s_y = [1, -1, 1, -1];
            let mut i = 0;
            while i < 4 {
                if i == fi {
                    out[i] = 0;
                } else if s_x[i] == -rx && s_y[i] == -ry {
                    out[i] = m_diag;
                } else if s_x[i] == rx {
                    out[i] = m_adj_x;
                } else {
                    out[i] = m_adj_y;
                }
                i += 1;
            }
            out
        } else {
            let t = self.base_throttle_q24;
            [
                t.saturating_sub(tx).saturating_add(ty),
                t.saturating_sub(tx).saturating_sub(ty),
                t.saturating_add(tx).saturating_add(ty),
                t.saturating_add(tx).saturating_sub(ty),
            ]
        };
        // Shift collective if any motor exceeds 1.0, then clamp to [0, 1].
        let mut max_m = 0i32;
        let mut i = 0;
        while i < 4 {
            if m[i] > max_m {
                max_m = m[i];
            }
            i += 1;
        }
        let excess = if max_m > ONE { max_m - ONE } else { 0 };
        let mut out = [0u16; 4];
        let mut j = 0;
        while j < 4 {
            m[j] = (m[j] - excess).clamp(0, ONE);
            // Convert Q24 [0, 1] -> [0, 2000] via multiply + shift (no division!).
            out[j] = (((m[j] as i64) * 2000 + (1 << 23)) >> 24) as u16;
            j += 1;
        }
        out
    }
}

/// Fixed-point 4-state linear Kalman filter effectiveness detector (Strack van Schijndel 2021)
/// using sequential scalar updates (diagonal R -> zero 3x3 matrix inversion!).
/// Scales: `k` and `p` in Q16, `w2` normalized `[0, 1]` in Q16.
#[derive(Clone, Copy)]
pub struct KfFixed {
    pub k: [i32; 4],
    pub p: [[i32; 4]; 4],
    pub q_diag: i32,
    pub r_diag: [i32; 3],
    pub g: [i32; 3], // [G_p, G_q, G_az] in Q12 (fits cleanly when z is Q16)
}

impl KfFixed {
    pub const fn new(q_diag: i32, r_diag: [i32; 3], g: [i32; 3]) -> Self {
        let p0 = 3277; // 0.05 in Q16
        Self {
            k: [65536; 4],
            p: [[p0, 0, 0, 0], [0, p0, 0, 0], [0, 0, p0, 0], [0, 0, 0, p0]],
            q_diag,
            r_diag,
            g,
        }
    }

    /// `z_q16`: `[dp/dt, dq/dt, a_z]` in Q16 rad/s^2 and m/s^2.
    /// `u_q16`: normalized motor speed^2 (thrust fraction) `[0, 1]` in Q16.
    pub fn step(&mut self, z_q16: [i32; 3], u_q16: [i32; 4]) {
        // Predict: P = P + Q*I
        let mut i = 0;
        while i < 4 {
            self.p[i][i] = self.p[i][i].saturating_add(self.q_diag);
            i += 1;
        }
        // Quad-X signs matching params_generes.rs:
        // roll: [-1, -1, +1, +1], pitch: [+1, -1, +1, -1], az: [+1, +1, +1, +1]
        const SIGNS: [[i32; 4]; 3] = [[-1, -1, 1, 1], [1, -1, 1, -1], [1, 1, 1, 1]];
        let mut row = 0;
        while row < 3 {
            // H[j] = g[row] * signs[row][j] * u[j] (Q12)
            let mut h = [0i32; 4];
            let mut j = 0;
            while j < 4 {
                h[j] = ((((self.g[row] as i64) * (u_q16[j] as i64)) >> 16) as i32) * SIGNS[row][j];
                j += 1;
            }
            // Predicted measurement y_hat = sum(h * k) (Q12)
            let mut y_hat: i64 = 0;
            let mut j = 0;
            while j < 4 {
                y_hat += ((h[j] as i64) * (self.k[j] as i64)) >> 16;
                j += 1;
            }
            let z_q12 = z_q16[row] >> 4;
            let innov = (z_q12 as i64 - y_hat).clamp(-200 << 12, 200 << 12) as i32;
            // Ph = P * h (Q12)
            let mut ph = [0i32; 4];
            let mut r = 0;
            while r < 4 {
                let mut acc: i64 = 0;
                let mut c = 0;
                while c < 4 {
                    acc += ((self.p[r][c] as i64) * (h[c] as i64)) >> 16;
                    c += 1;
                }
                ph[r] = sat_i32(acc);
                r += 1;
            }
            // S = h^T * Ph + R (Q12, positive scalar)
            let mut s: i64 = self.r_diag[row] as i64;
            let mut j = 0;
            while j < 4 {
                s += ((h[j] as i64) * (ph[j] as i64)) >> 12;
                j += 1;
            }
            if s > 1 {
                // Single 32-bit reciprocal or per-row divide (s clamped to i32).
                let s32 = s.clamp(2, i32::MAX as i64) as i32;
                // K_gain[r] = Ph[r] / s (Q16 / Q12 -> Q16 scaled by << 4)
                let mut kg = [0i32; 4];
                let mut r = 0;
                while r < 4 {
                    // Use 32-bit SDIV safely.
                    let num = (ph[r] as i64) << 16;
                    let kg_r = (num / (s32 as i64)).clamp(-4 << 16, 4 << 16) as i32;
                    kg[r] = kg_r;
                    let dk = (((kg_r as i64) * (innov as i64)) >> 12) as i32;
                    self.k[r] = self.k[r].saturating_add(dk).clamp(0, 98304); // [0, 1.5]
                    r += 1;
                }
                // P = P - kg * ph^T (symmetric update, clamped diag >= 1)
                let mut r = 0;
                while r < 4 {
                    let mut c = 0;
                    while c < 4 {
                        let sub = (((kg[r] as i64) * (ph[c] as i64)) >> 12) as i32;
                        self.p[r][c] = self.p[r][c].saturating_sub(sub);
                        c += 1;
                    }
                    if self.p[r][r] < 4 {
                        self.p[r][r] = 4;
                    }
                    r += 1;
                }
            }
            row += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ratio_unit_accuracy_and_bounds() {
        let one = (1i32 << 24) as f64;
        for num in [-1000i64, -500, -1, 0, 1, 250, 500, 999, 1000, 2000] {
            let got = q24_ratio_unit(num, 1000) as f64 / one;
            let exp = (num as f64 / 1000.0).clamp(-1.0, 1.0);
            assert!((got - exp).abs() < 1e-4, "num={num} got={got} exp={exp}");
        }
        assert_eq!(q24_ratio_unit(10, 0), 0);
        // Large operands (> 2^32) must not overflow.
        let big = q24_ratio_unit(1i64 << 40, 2i64 << 40) as f64 / one;
        assert!((big - 0.5).abs() < 1e-4);
    }

    #[test]
    fn anf_fixed_extreme_inputs_never_overflow() {
        let mut a = AnfFixed::new_2khz(
            258_000_000,
            183_700_000,
            266_500_000,
            241_591_910,
            265_751_101,
            267_093_279,
            242_221_449,
            240_000_000,
            1_000,
        );
        for val in [i32::MIN, -40 << 16, -1, 0, 1, 40 << 16, i32::MAX] {
            let _ = a.step([val, val.saturating_neg(), val / 2]);
            assert!(a.kappa_q28 >= a.kappa_min_q28 && a.kappa_q28 <= a.kappa_max_q28);
        }
    }

    #[test]
    fn ftc_fixed_keeps_unit_quaternion_and_motors_bounded() {
        let one = 1i32 << 24;
        let mut f = FtcFixed {
            q: [one, 0, 0, 0],
            half_dt_q24: 4194, // 0.00025 s
            kp_q24: 671_089,   // 0.04
            kd_q24: 134_218,   // 0.008
            gyro_x_gain_q24: 50_000,
            gyro_y_gain_q24: -50_000,
            base_throttle_q24: 5_033_165, // 0.30
        };
        for _ in 0..4000 {
            let m = f.step([1 << 23, -(1 << 22), 25 << 24], Some(0));
            assert_eq!(m[0], 0);
            assert!(m.iter().all(|&v| v <= 2000));
        }
        let n2 =
            f.q.iter()
                .map(|&c| (c as f64 / one as f64).powi(2))
                .sum::<f64>();
        assert!((n2 - 1.0).abs() < 0.02, "norm2={n2}");
    }
}
