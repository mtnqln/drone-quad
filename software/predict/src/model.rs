//! Pure `no_std` integer-only predictor types and safety wrapper for STM32F103 (Cortex-M3, no FPU).
//!
//! No floating-point operations anywhere in this module. Fixed weights only: no learning in flight.
//! All out-of-range, invalid, frozen, or overflowing states return `0` (falls back to candidate A).

/// Maximum valid gyro sample (mrad/s). Outside ±8 rad/s -> output 0.
pub const RATE_LIMIT_MRAD: i16 = 8_000;
/// Maximum valid normalized torque effort (±1.0 mapped to ±1000).
pub const EFFORT_LIMIT: i16 = 1_000;
/// Hard bound on predicted rate correction (mrad/s, ±0.3 rad/s; tightened from 600 in round 2).
pub const MAX_CORR_MRAD: i16 = 300;
/// Consecutive identical gyro samples treated as a frozen sensor (20 ms at 1 kHz).
pub const FROZEN_TICKS: usize = 20;
/// Base history span in ms / 1 kHz ticks (covers lags 0..25 ms).
pub const HIST_LEN: usize = 26;
/// Ring buffer capacity (covers lags 0..24 ms at up to 2 kHz, i.e. lag_mul <= 2).
pub const BUF_LEN: usize = 50;
/// Number of integer features shared by C, D, and E.
pub const N_FEAT: usize = 16;
/// Hidden units in candidate D (16*16 + 16 = 272 i8 weights).
pub const D_HIDDEN: usize = 16;
/// Hidden units and latent dimension in candidate E (16*11 + 11*8 + 8 = 272 i8 weights).
pub const E_HIDDEN: usize = 11;
pub const E_LATENT: usize = 8;
/// Prediction horizon in 1 kHz ticks (5 ms ahead).
pub const HORIZON_TICKS: usize = 5;
/// Nominal pure loop + sensor + ESC delay in 1 kHz ticks for physics model B.
pub const RETARD_NOM: usize = 3;
/// Exact `i8` weight counts (excluding biases and scales).
pub const D_WEIGHTS: usize = N_FEAT * D_HIDDEN + D_HIDDEN;
pub const E_WEIGHTS: usize = N_FEAT * E_HIDDEN + E_HIDDEN * E_LATENT + E_LATENT;

/// Motor EMA gains in Q15 for dt = 1 ms:
/// alpha_fast = 1/25 = 0.04 -> 1311/32768 (tau = 25 ms).
/// alpha_slow = 1/45 = 0.0222 -> 728/32768 (tau = 45 ms).
pub const ALPHA_FAST_Q15: i16 = 1311;
pub const ALPHA_SLOW_Q15: i16 = 728;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    None,
    Physics,
    Linear,
    Mlp,
    Jepa,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BaseKind {
    Physics,
    Linear,
}

/// Candidate B: analytical first-order motor + rigid-body delta predictor (integer Q12).
/// `delta_w = (c_u * u_now + c_q * q_phys - c_w * w_now) / 4096`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PhysicsParams {
    pub c_u_q12: i16,
    pub c_q_q12: i16,
    pub c_w_q12: i16,
    pub alpha_q15: i16,
    pub retard: u8,
}

impl PhysicsParams {
    pub const fn zero() -> Self {
        Self {
            c_u_q12: 0,
            c_q_q12: 0,
            c_w_q12: 0,
            alpha_q15: 936, // dt=1ms, tau=35ms -> 1/35 * 32768
            retard: RETARD_NOM as u8,
        }
    }
}

/// Candidate C: linear ridge predictor with zero bias for exact odd symmetry.
/// Uses adaptive power-of-two `shift` so weights (e.g. collinear `q_fast`/`q_slow`) never clip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinearParams {
    pub w: [i16; N_FEAT],
    pub shift: u8,
}

impl LinearParams {
    pub const fn zero() -> Self {
        Self {
            w: [0; N_FEAT],
            shift: 12,
        }
    }
}

/// Candidate D: 16 -> 16 (ReLU) -> 1 neural network with `i8` weights on residual of B or C.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MlpParams {
    pub in_scale_q12: [i16; N_FEAT],
    pub w1: [[i8; N_FEAT]; D_HIDDEN],
    pub b1: [i16; D_HIDDEN],
    pub h_shift: u8,
    pub w2: [i8; D_HIDDEN],
    pub b2: i16,
    pub out_scale: i16,
    pub out_shift: u8,
}

impl MlpParams {
    pub const fn zero() -> Self {
        Self {
            in_scale_q12: [0; N_FEAT],
            w1: [[0; N_FEAT]; D_HIDDEN],
            b1: [0; D_HIDDEN],
            h_shift: 7,
            w2: [0; D_HIDDEN],
            b2: 0,
            out_scale: 0,
            out_shift: 8,
        }
    }
}

/// Candidate E: JEPA on-board predictor (16 -> 11 -> 8) + linear readout (8 -> 1).
/// Same exact 272 `i8` weights as D. Target encoder stays on the PC only.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct JepaParams {
    pub in_scale_q12: [i16; N_FEAT],
    pub w1: [[i8; N_FEAT]; E_HIDDEN],
    pub b1: [i16; E_HIDDEN],
    pub h1_shift: u8,
    pub w2: [[i8; E_HIDDEN]; E_LATENT],
    pub b2: [i16; E_LATENT],
    pub h2_shift: u8,
    pub w_out: [i8; E_LATENT],
    pub b_out: i16,
    pub out_scale: i16,
    pub out_shift: u8,
}

impl JepaParams {
    pub const fn zero() -> Self {
        Self {
            in_scale_q12: [0; N_FEAT],
            w1: [[0; N_FEAT]; E_HIDDEN],
            b1: [0; E_HIDDEN],
            h1_shift: 7,
            w2: [[0; E_HIDDEN]; E_LATENT],
            b2: [0; E_LATENT],
            h2_shift: 7,
            w_out: [0; E_LATENT],
            b_out: 0,
            out_scale: 0,
            out_shift: 8,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AxisModel {
    pub physics: PhysicsParams,
    pub linear: LinearParams,
    pub base: BaseKind,
    pub mlp: MlpParams,
    pub jepa: JepaParams,
}

impl AxisModel {
    pub const fn zero() -> Self {
        Self {
            physics: PhysicsParams::zero(),
            linear: LinearParams::zero(),
            base: BaseKind::Linear,
            mlp: MlpParams::zero(),
            jepa: JepaParams::zero(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PredictorWeights {
    /// Shared for roll (axis 0) and pitch (axis 1) by Quad-X symmetry.
    pub rp: AxisModel,
    /// Dedicated weights for yaw (axis 2).
    pub yaw: AxisModel,
}

impl PredictorWeights {
    pub const fn zero() -> Self {
        Self {
            rp: AxisModel::zero(),
            yaw: AxisModel::zero(),
        }
    }
}

#[inline]
fn div_pow2_trunc(x: i32, shift: u8) -> i32 {
    if shift == 0 {
        return x;
    }
    if shift >= 31 {
        return 0;
    }
    let bias = if x < 0 { (1i32 << shift) - 1 } else { 0 };
    x.saturating_add(bias) >> shift
}

#[inline]
fn div_pow2_trunc_i64(x: i64, shift: u8) -> i64 {
    if shift == 0 {
        return x;
    }
    if shift >= 62 {
        return 0;
    }
    let bias = if x < 0 { (1i64 << shift) - 1 } else { 0 };
    x.saturating_add(bias) >> shift
}

#[inline]
fn ema_step(q_q15: i32, target: i16, alpha_q15: i16) -> i32 {
    let target_q15 = (target as i32) * 32_768;
    let diff = target_q15 - q_q15;
    // Split so diff * alpha never overflows i32: |diff| <= 6.6e7, |alpha| <= 32767.
    let step = ((diff / 256) * (alpha_q15 as i32)) / 128;
    q_q15 + step
}

#[inline]
fn valid_gyro(g: i16) -> bool {
    g != i16::MIN && (-RATE_LIMIT_MRAD..=RATE_LIMIT_MRAD).contains(&g)
}

#[inline]
fn valid_effort(u: i16) -> bool {
    u != i16::MIN && (-EFFORT_LIMIT..=EFFORT_LIMIT).contains(&u)
}

#[inline]
fn clamp_corr(v: i32) -> i16 {
    if v > MAX_CORR_MRAD as i32 {
        MAX_CORR_MRAD
    } else if v < -(MAX_CORR_MRAD as i32) {
        -MAX_CORR_MRAD
    } else {
        v as i16
    }
}

#[inline]
fn clamp_corr_i64(v: i64) -> i32 {
    let lim = MAX_CORR_MRAD as i64;
    if v > lim {
        MAX_CORR_MRAD as i32
    } else if v < -lim {
        -(MAX_CORR_MRAD as i32)
    } else {
        v as i32
    }
}

#[inline]
fn norm_mul(lag_mul: u8) -> usize {
    if lag_mul <= 1 {
        1
    } else {
        2
    }
}

#[inline]
fn quantize_input(x: &[i16; N_FEAT], scale_q12: &[i16; N_FEAT]) -> [i8; N_FEAT] {
    let mut q = [0i8; N_FEAT];
    let mut i = 0;
    while i < N_FEAT {
        let v = div_pow2_trunc((x[i] as i32).saturating_mul(scale_q12[i] as i32), 12);
        q[i] = if v > 127 {
            127
        } else if v < -127 {
            -127
        } else {
            v as i8
        };
        i += 1;
    }
    q
}

#[derive(Clone, Copy)]
pub struct AxisBuffer {
    pub gyro: [i16; BUF_LEN],
    pub effort: [i16; BUF_LEN],
    pub head: usize,
    pub warmed: u8,
    pub frozen: u8,
    pub last_gyro: i16,
    pub q_fast_q15: i32,
    pub q_slow_q15: i32,
    pub q_phys_q15: i32,
}

impl AxisBuffer {
    pub const fn new() -> Self {
        Self {
            gyro: [0; BUF_LEN],
            effort: [0; BUF_LEN],
            head: 0,
            warmed: 0,
            frozen: 0,
            last_gyro: 0,
            q_fast_q15: 0,
            q_slow_q15: 0,
            q_phys_q15: 0,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    #[inline]
    pub fn gyro_lag(&self, lag: usize) -> i16 {
        let idx = (self.head + BUF_LEN - lag.min(BUF_LEN - 1)) % BUF_LEN;
        self.gyro[idx]
    }

    #[inline]
    pub fn effort_lag(&self, lag: usize) -> i16 {
        let idx = (self.head + BUF_LEN - lag.min(BUF_LEN - 1)) % BUF_LEN;
        self.effort[idx]
    }

    /// Push one tick. Returns `true` only if the sample is valid and history is ready.
    pub fn push(
        &mut self,
        gyro_mrad: i16,
        prev_effort: i16,
        alpha_phys_q15: i16,
        retard: u8,
        lag_mul: u8,
        valid: bool,
    ) -> bool {
        if !valid || !valid_gyro(gyro_mrad) || !valid_effort(prev_effort) {
            self.warmed = 0;
            self.frozen = 0;
            return false;
        }

        let m = norm_mul(lag_mul);
        if self.warmed > 0 && gyro_mrad == self.last_gyro {
            self.frozen = self.frozen.saturating_add(1);
        } else {
            self.frozen = 1;
        }
        self.last_gyro = gyro_mrad;

        self.head = (self.head + 1) % BUF_LEN;
        self.gyro[self.head] = gyro_mrad;
        self.effort[self.head] = prev_effort;

        let alpha_fast = ALPHA_FAST_Q15 / m as i16;
        let alpha_slow = ALPHA_SLOW_Q15 / m as i16;
        self.q_fast_q15 = ema_step(self.q_fast_q15, prev_effort, alpha_fast);
        self.q_slow_q15 = ema_step(self.q_slow_q15, prev_effort, alpha_slow);

        let lag = (retard as usize).min(BUF_LEN - 1);
        let u_del = if self.warmed as usize >= lag {
            self.effort_lag(lag)
        } else {
            0
        };
        let alpha = alpha_phys_q15.clamp(0, 32_767);
        self.q_phys_q15 = ema_step(self.q_phys_q15, u_del, alpha);

        let warm_need = HIST_LEN * m;
        let frozen_need = FROZEN_TICKS * m;
        if (self.warmed as usize) < warm_need {
            self.warmed += 1;
        }
        (self.warmed as usize) >= warm_need && (self.frozen as usize) < frozen_need
    }

    /// Build the shared 16-element integer feature vector at fixed millisecond lags.
    pub fn features(&self, lag_mul: u8) -> Option<[i16; N_FEAT]> {
        let m = norm_mul(lag_mul);
        if (self.warmed as usize) < HIST_LEN * m || (self.frozen as usize) >= FROZEN_TICKS * m {
            return None;
        }
        let g0 = self.gyro_lag(0);
        let u0 = self.effort_lag(0);
        let q_fast = (self.q_fast_q15 / 32_768) as i16;
        let q_slow = (self.q_slow_q15 / 32_768) as i16;
        Some([
            g0,
            g0 - self.gyro_lag(m),
            g0 - self.gyro_lag(2 * m),
            g0 - self.gyro_lag(4 * m),
            g0 - self.gyro_lag(8 * m),
            g0 - self.gyro_lag(14 * m),
            g0 - self.gyro_lag(22 * m),
            u0,
            self.effort_lag(2 * m),
            self.effort_lag(4 * m),
            self.effort_lag(8 * m),
            self.effort_lag(14 * m),
            self.effort_lag(24 * m),
            q_fast,
            q_slow,
            u0 - q_fast,
        ])
    }
}

impl Default for AxisBuffer {
    fn default() -> Self {
        Self::new()
    }
}

fn eval_physics(p: &PhysicsParams, q_phys_q15: i32, u_now: i16, w_now: i16) -> Option<i32> {
    let q_now = q_phys_q15 / 32_768;
    let a = (u_now as i32).checked_mul(p.c_u_q12 as i32)?;
    let b = q_now.checked_mul(p.c_q_q12 as i32)?;
    let c = (w_now as i32).checked_mul(p.c_w_q12 as i32)?;
    let acc = a.checked_add(b)?.checked_sub(c)?;
    Some(div_pow2_trunc(acc, 12))
}

fn eval_linear(p: &LinearParams, x: &[i16; N_FEAT]) -> Option<i32> {
    let mut acc: i64 = 0;
    let mut i = 0;
    while i < N_FEAT {
        acc += (x[i] as i64) * (p.w[i] as i64);
        i += 1;
    }
    Some(clamp_corr_i64(div_pow2_trunc_i64(acc, p.shift)))
}

fn eval_mlp(p: &MlpParams, x: &[i16; N_FEAT]) -> Option<i32> {
    let xq = quantize_input(x, &p.in_scale_q12);
    let mut h = [0i8; D_HIDDEN];
    let mut j = 0;
    while j < D_HIDDEN {
        let mut acc: i32 = p.b1[j] as i32;
        let mut i = 0;
        while i < N_FEAT {
            acc = acc.checked_add((xq[i] as i32) * (p.w1[j][i] as i32))?;
            i += 1;
        }
        let a = div_pow2_trunc(acc, p.h_shift);
        h[j] = if a <= 0 {
            0
        } else if a >= 127 {
            127
        } else {
            a as i8
        };
        j += 1;
    }
    let mut out_acc: i32 = p.b2 as i32;
    j = 0;
    while j < D_HIDDEN {
        out_acc = out_acc.checked_add((h[j] as i32) * (p.w2[j] as i32))?;
        j += 1;
    }
    let scaled = out_acc.checked_mul(p.out_scale as i32)?;
    Some(div_pow2_trunc(scaled, p.out_shift))
}

fn eval_jepa(p: &JepaParams, x: &[i16; N_FEAT]) -> Option<i32> {
    let xq = quantize_input(x, &p.in_scale_q12);
    let mut h = [0i8; E_HIDDEN];
    let mut j = 0;
    while j < E_HIDDEN {
        let mut acc: i32 = p.b1[j] as i32;
        let mut i = 0;
        while i < N_FEAT {
            acc = acc.checked_add((xq[i] as i32) * (p.w1[j][i] as i32))?;
            i += 1;
        }
        let a = div_pow2_trunc(acc, p.h1_shift);
        h[j] = if a <= 0 {
            0
        } else if a >= 127 {
            127
        } else {
            a as i8
        };
        j += 1;
    }
    let mut z = [0i8; E_LATENT];
    let mut k = 0;
    while k < E_LATENT {
        let mut acc: i32 = p.b2[k] as i32;
        j = 0;
        while j < E_HIDDEN {
            acc = acc.checked_add((h[j] as i32) * (p.w2[k][j] as i32))?;
            j += 1;
        }
        let a = div_pow2_trunc(acc, p.h2_shift);
        z[k] = if a > 127 {
            127
        } else if a < -127 {
            -127
        } else {
            a as i8
        };
        k += 1;
    }
    let mut out_acc: i32 = p.b_out as i32;
    k = 0;
    while k < E_LATENT {
        out_acc = out_acc.checked_add((z[k] as i32) * (p.w_out[k] as i32))?;
        k += 1;
    }
    let scaled = out_acc.checked_mul(p.out_scale as i32)?;
    Some(div_pow2_trunc(scaled, p.out_shift))
}

#[derive(Clone, Copy)]
pub struct SafePredictor {
    pub kind: Kind,
    pub weights: PredictorWeights,
    pub axes: [AxisBuffer; 3],
    /// Ticks per millisecond: `1` for 1 kHz, `2` for 2 kHz.
    pub lag_mul: u8,
    /// Test hook for saturated-output safety tests. Always `None` in normal flight.
    pub forced_output: Option<i16>,
}

impl SafePredictor {
    pub const fn new(kind: Kind, weights: PredictorWeights) -> Self {
        Self {
            kind,
            weights,
            axes: [AxisBuffer::new(); 3],
            lag_mul: 1,
            forced_output: None,
        }
    }

    pub fn set_rate_div(&mut self, lag_mul: u8) {
        self.lag_mul = norm_mul(lag_mul) as u8;
        self.reset();
    }

    pub fn reset(&mut self) {
        self.axes = [AxisBuffer::new(); 3];
    }

    /// Evaluate the predictor directly on raw features without updating the buffer.
    /// Returns `0` on internal overflow.
    pub fn eval_raw_features(
        kind: Kind,
        m: &AxisModel,
        x: &[i16; N_FEAT],
        q_phys_q15: i32,
        u_now: i16,
        w_now: i16,
    ) -> i16 {
        let base_val = |b: BaseKind| match b {
            BaseKind::Physics => eval_physics(&m.physics, q_phys_q15, u_now, w_now),
            BaseKind::Linear => eval_linear(&m.linear, x),
        };
        let raw = match kind {
            Kind::None => Some(0),
            Kind::Physics => eval_physics(&m.physics, q_phys_q15, u_now, w_now),
            Kind::Linear => eval_linear(&m.linear, x),
            Kind::Mlp => match (base_val(m.base), eval_mlp(&m.mlp, x)) {
                (Some(b), Some(r)) => b.checked_add(r),
                _ => None,
            },
            Kind::Jepa => match (base_val(m.base), eval_jepa(&m.jepa, x)) {
                (Some(b), Some(r)) => b.checked_add(r),
                _ => None,
            },
        };
        match raw {
            Some(v) => clamp_corr(v),
            None => 0,
        }
    }

    /// Update one axis and return the bounded correction `delta_w` in mrad/s.
    /// Returns `0` on any safety check failure.
    pub fn step_axis(&mut self, axis: usize, gyro_mrad: i16, prev_effort: i16, valid: bool) -> i16 {
        if axis >= 3 || self.kind == Kind::None {
            return 0;
        }
        let m = if axis < 2 {
            &self.weights.rp
        } else {
            &self.weights.yaw
        };
        let ok = self.axes[axis].push(
            gyro_mrad,
            prev_effort,
            m.physics.alpha_q15,
            m.physics.retard,
            self.lag_mul,
            valid,
        );
        if !ok {
            return 0;
        }
        if let Some(forced) = self.forced_output {
            return clamp_corr(forced as i32);
        }
        let x = match self.axes[axis].features(self.lag_mul) {
            Some(v) => v,
            None => return 0,
        };
        Self::eval_raw_features(
            self.kind,
            m,
            &x,
            self.axes[axis].q_phys_q15,
            self.axes[axis].effort_lag(0),
            self.axes[axis].gyro_lag(0),
        )
    }

    pub fn step(&mut self, gyro_mrad: [i16; 3], prev_effort: [i16; 3], valid: bool) -> [i16; 3] {
        [
            self.step_axis(0, gyro_mrad[0], prev_effort[0], valid),
            self.step_axis(1, gyro_mrad[1], prev_effort[1], valid),
            self.step_axis(2, gyro_mrad[2], prev_effort[2], valid),
        ]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CostEstimate {
    pub mul_ops_per_axis: u32,
    pub add_ops_per_axis: u32,
    pub flash_weight_bytes: u32,
    pub ram_state_bytes: u32,
    /// Estimated cycles for all 3 axes on Cortex-M3 (72 MHz, no FPU, 2 flash wait states).
    /// ESTIMATE ONLY — not measured on a real STM32F103 board.
    pub est_cycles_3axes: u32,
}

/// Static operation counts, weight bytes (RP + Yaw), RAM state bytes, and Cortex-M3 cycle estimate.
pub const fn cost_estimate(kind: Kind, base: BaseKind) -> CostEstimate {
    let base_ram = (3 * core::mem::size_of::<AxisBuffer>()) as u32;
    let phys_flash = 2 * core::mem::size_of::<PhysicsParams>() as u32;
    let lin_flash = 2 * core::mem::size_of::<LinearParams>() as u32;
    let mlp_flash = 2 * core::mem::size_of::<MlpParams>() as u32;
    let jepa_flash = 2 * core::mem::size_of::<JepaParams>() as u32;

    let (base_mul, base_add, base_flash) = match base {
        BaseKind::Physics => (4, 3, phys_flash),
        BaseKind::Linear => (N_FEAT as u32, N_FEAT as u32, lin_flash),
    };

    // Rough Cortex-M3 model (estimate): 4 cycles/MAC incl. load/loop/wait-states,
    // 2 cycles/add, + 90 cycles/axis buffer/guard overhead.
    let (mul, add, flash, ram) = match kind {
        Kind::None => (0, 0, 0, 0),
        Kind::Physics => (6, 6, phys_flash, base_ram),
        Kind::Linear => (N_FEAT as u32 + 2, N_FEAT as u32 + 12, lin_flash, base_ram),
        Kind::Mlp => (
            base_mul + N_FEAT as u32 + D_WEIGHTS as u32 + 1,
            base_add + D_WEIGHTS as u32 + D_HIDDEN as u32 + 12,
            base_flash + mlp_flash,
            base_ram + (N_FEAT + D_HIDDEN) as u32,
        ),
        Kind::Jepa => (
            base_mul + N_FEAT as u32 + E_WEIGHTS as u32 + 1,
            base_add + E_WEIGHTS as u32 + (E_HIDDEN + E_LATENT) as u32 + 12,
            base_flash + jepa_flash,
            base_ram + (N_FEAT + E_HIDDEN + E_LATENT) as u32,
        ),
    };

    let cycles_3axes = match kind {
        Kind::None => 0,
        _ => 3 * (90 + mul * 4 + add * 2),
    };

    CostEstimate {
        mul_ops_per_axis: mul,
        add_ops_per_axis: add,
        flash_weight_bytes: flash,
        ram_state_bytes: ram,
        est_cycles_3axes: cycles_3axes,
    }
}

/// Optional `no_std` entry points compiled during `thumbv7m-none-eabi` size checks.
#[cfg(feature = "embedded")]
#[inline(never)]
pub fn predict_linear_thumb(
    p: &mut SafePredictor,
    gyro_mrad: [i16; 3],
    prev_effort: [i16; 3],
    valid: bool,
) -> [i16; 3] {
    p.kind = Kind::Linear;
    p.step(gyro_mrad, prev_effort, valid)
}

#[cfg(feature = "embedded")]
#[inline(never)]
pub fn predict_mlp_thumb(
    p: &mut SafePredictor,
    gyro_mrad: [i16; 3],
    prev_effort: [i16; 3],
    valid: bool,
) -> [i16; 3] {
    p.kind = Kind::Mlp;
    p.step(gyro_mrad, prev_effort, valid)
}

#[cfg(feature = "embedded")]
#[inline(never)]
pub fn predict_jepa_thumb(
    p: &mut SafePredictor,
    gyro_mrad: [i16; 3],
    prev_effort: [i16; 3],
    valid: bool,
) -> [i16; 3] {
    p.kind = Kind::Jepa;
    p.step(gyro_mrad, prev_effort, valid)
}
