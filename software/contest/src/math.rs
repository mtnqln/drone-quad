//! `no_std`, `f32`, zero-allocation DSP and mixer helpers.

use core::f32::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

/// Finite-only min: avoids IEEE NaN checks on Cortex-M4F after inputs are validated.
#[inline(always)]
pub fn fmin(a: f32, b: f32) -> f32 {
    if a < b {
        a
    } else {
        b
    }
}

/// Finite-only max: avoids IEEE NaN checks on Cortex-M4F after inputs are validated.
#[inline(always)]
pub fn fmax(a: f32, b: f32) -> f32 {
    if a > b {
        a
    } else {
        b
    }
}

/// Quadrant-reduced Taylor series `(cos, sin)` for angles in `[0, PI]`.
/// Matches `software/vol/src/notch.rs`.
#[inline(always)]
pub fn cos_sin(angle: f32) -> (f32, f32) {
    let negative = angle > FRAC_PI_2;
    let angle = if negative { PI - angle } else { angle };
    let swap = angle > FRAC_PI_4;
    let angle = if swap { FRAC_PI_2 - angle } else { angle };
    let z = angle * angle;
    let cos = 1.0 + z * (-0.5 + z * (1.0 / 24.0 + z * (-1.0 / 720.0 + z * (1.0 / 40320.0))));
    let sin = angle * (1.0 + z * (-1.0 / 6.0 + z * (1.0 / 120.0 - z * (1.0 / 5040.0))));
    let (cos, sin) = if swap { (sin, cos) } else { (cos, sin) };
    let cos = if negative { -cos } else { cos };
    (cos, sin)
}

/// Signed `(cos, sin)` for arbitrary finite angle in `[-TAU, TAU]` (or wider).
#[inline(always)]
pub fn cos_sin_signed(angle: f32) -> (f32, f32) {
    let mut a = angle;
    if a.abs() >= TAU {
        a %= TAU;
    }
    if a.abs() > PI {
        a -= TAU.copysign(a);
    }
    let (c, s) = cos_sin(a.abs());
    (c, s.copysign(a))
}

/// Exact `PT1` smoothing coefficient for step `dt` (s) and cutoff `fc_hz` (Hz).
#[inline(always)]
pub fn pt1_alpha(dt: f32, fc_hz: f32) -> f32 {
    if !(fc_hz > 0.0 && dt > 0.0) {
        return 0.0;
    }
    let rc = 1.0 / (TAU * fc_hz);
    dt / (dt + rc)
}

/// Direct Form II Transposed biquad filter.
#[derive(Clone, Copy, Default)]
pub struct Biquad {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: f32,
    z2: f32,
}

impl Biquad {
    /// 2nd-order Butterworth low-pass filter (`Q = 1/sqrt(2)`).
    pub fn butterworth_lpf(fs_hz: f32, fc_hz: f32) -> Self {
        let fc = fc_hz.clamp(1.0, 0.45 * fs_hz);
        let (cos_w, sin_w) = cos_sin(TAU * fc / fs_hz);
        // alpha = sin(w) / (2 * Q) = sin(w) / sqrt(2)
        let alpha = sin_w * core::f32::consts::FRAC_1_SQRT_2;
        let a0_inv = 1.0 / (1.0 + alpha);
        let one_m_cos = 1.0 - cos_w;
        Self {
            b0: 0.5 * one_m_cos * a0_inv,
            b1: one_m_cos * a0_inv,
            b2: 0.5 * one_m_cos * a0_inv,
            a1: -2.0 * cos_w * a0_inv,
            a2: (1.0 - alpha) * a0_inv,
            z1: 0.0,
            z2: 0.0,
        }
    }

    /// Update coefficients in place while preserving filter state (useful for adaptive cutoffs).
    pub fn set_butterworth_lpf(&mut self, fs_hz: f32, fc_hz: f32) {
        let next = Self::butterworth_lpf(fs_hz, fc_hz);
        self.b0 = next.b0;
        self.b1 = next.b1;
        self.b2 = next.b2;
        self.a1 = next.a1;
        self.a2 = next.a2;
    }

    /// Direct Form II Transposed notch filter with quality factor `q`.
    pub fn notch(fs_hz: f32, f0_hz: f32, q: f32) -> Self {
        let f0 = f0_hz.clamp(1.0, 0.45 * fs_hz);
        let (cos_w, sin_w) = cos_sin(TAU * f0 / fs_hz);
        let alpha = sin_w / (2.0 * fmax(q, 0.1));
        let a0_inv = 1.0 / (1.0 + alpha);
        Self {
            b0: a0_inv,
            b1: -2.0 * cos_w * a0_inv,
            b2: a0_inv,
            a1: -2.0 * cos_w * a0_inv,
            a2: (1.0 - alpha) * a0_inv,
            z1: 0.0,
            z2: 0.0,
        }
    }

    #[inline(always)]
    pub fn reset(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }

    #[inline(always)]
    pub fn apply(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        if !y.is_finite() || !self.z1.is_finite() || !self.z2.is_finite() {
            self.reset();
            return 0.0;
        }
        y
    }
}

/// Energy-preserving normalized lattice all-pass notch filter (Regalia 1991).
/// Average of direct signal and 2nd-order lattice all-pass output.
#[derive(Clone, Copy, Default)]
pub struct LatticeNotch {
    inner: f32,
    outer: f32,
}

impl LatticeNotch {
    /// Default bandwidth rotation matching `software/vol/src/notch.rs`.
    pub const DEFAULT_BW: (f32, f32) = (0.96, 0.28);

    #[inline(always)]
    pub fn reset(&mut self) {
        self.inner = 0.0;
        self.outer = 0.0;
    }

    /// Apply one sample given frequency rotation `(cos_w0, sin_w0)` and bandwidth `(cos_b, sin_b)`.
    /// Also returns `(notched_output, prev_outer)` for optional adaptive frequency updates.
    #[inline(always)]
    pub fn apply_with_bw(
        &mut self,
        sample: f32,
        (cos_w, sin_w): (f32, f32),
        (cos_b, sin_b): (f32, f32),
    ) -> f32 {
        let allpass = cos_b * sample + sin_b * self.outer;
        let forward = sin_b * sample - cos_b * self.outer;
        self.outer = -cos_w * forward + sin_w * self.inner;
        self.inner = sin_w * forward + cos_w * self.inner;
        let output = 0.5 * (sample + allpass);
        if !output.is_finite() || !self.inner.is_finite() || !self.outer.is_finite() {
            self.reset();
            return 0.0;
        }
        output
    }

    #[inline(always)]
    pub fn apply(&mut self, sample: f32, rot: (f32, f32)) -> f32 {
        self.apply_with_bw(sample, rot, Self::DEFAULT_BW)
    }

    /// Regalia (1991) gradient signal `outer` state before update.
    #[inline(always)]
    pub fn inner(&self) -> f32 {
        self.inner
    }

    /// Regalia (1991) delayed state `outer`.
    #[inline(always)]
    pub fn outer(&self) -> f32 {
        self.outer
    }
}

/// Low-throttle boost cap matching `software/vol/src/cascade.rs`.
pub const LOW_THROTTLE_BOOST_CAP: f32 = 0.15;

/// Priority Quad-X mixer: roll and pitch first, then throttle, yaw last.
/// Identical to `software/vol/src/cascade.rs::mix_limited`.
/// Returns bounded motor commands in `[0, 1]` and whether any motor or axis hit a limit.
#[inline(always)]
pub fn mix_limited(throttle: f32, [mut x, mut y, z]: [f32; 3]) -> Option<([f32; 4], bool)> {
    if !(0.0..=1.0).contains(&throttle) || !x.is_finite() || !y.is_finite() || !z.is_finite() {
        return None;
    }
    let rp_max = x.abs() + y.abs();
    if !rp_max.is_finite() {
        return None;
    }
    let knocked = 0.5 * (throttle + rp_max);
    let rp_cap = fmin(fmax(fmax(throttle, LOW_THROTTLE_BOOST_CAP), knocked), 0.5);
    let rp_clipped = rp_max > rp_cap;
    let rp_span = if rp_clipped {
        let scale = rp_cap / rp_max;
        x *= scale;
        y *= scale;
        rp_cap
    } else {
        rp_max
    };
    let t = fmin(fmax(throttle, rp_span), 1.0 - rp_span);
    let b0 = t - x + y;
    let b1 = t - x - y;
    let b2 = t + x + y;
    let b3 = t + x - y;
    let (z_eff, room) = if z >= 0.0 {
        let room = fmin(fmin(1.0 - b0, b1), fmin(b2, 1.0 - b3));
        (fmin(z, fmax(0.0, room)), room)
    } else {
        let room = fmin(fmin(b0, 1.0 - b1), fmin(1.0 - b2, b3));
        (fmax(z, -fmax(0.0, room)), room)
    };
    let out = [b0 + z_eff, b1 - z_eff, b2 - z_eff, b3 + z_eff].map(|v| fmin(fmax(v, 0.0), 1.0));
    let saturated =
        rp_clipped || throttle <= rp_span || throttle >= 1.0 - rp_span || z.abs() >= room;
    Some((out, saturated))
}
