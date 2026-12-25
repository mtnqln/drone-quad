//! FLU kinematics with ZYX angles in radians.
use core::f32::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

// Reduce to |t| <= tan(pi/8), then use the alternating series through degree 17.
fn atan2(y: f32, x: f32) -> f32 {
    let (a, b) = (y.abs(), x.abs());
    let mut angle = 0.;
    if a.max(b) > 0. {
        let mut t = a.min(b) / a.max(b);
        if t > core::f32::consts::SQRT_2 - 1. {
            angle = FRAC_PI_4;
            t = (t - 1.) / (t + 1.);
        }
        let mut term = t;
        for i in 0..9 {
            angle += term / (2 * i + 1) as f32;
            term *= -t * t;
        }
        if a > b {
            angle = FRAC_PI_2 - angle;
        }
    }
    if x.is_sign_negative() {
        angle = PI - angle;
    }
    angle.copysign(y)
}

// Use Newton's method on [1,2] after scaling.
fn hypot(y: f32, z: f32) -> f32 {
    let scale = y.abs().max(z.abs());
    if scale == 0. {
        return 0.;
    }
    let r = y.abs().min(z.abs()) / scale;
    let n = 1. + r * r;
    let mut x = 1.;
    for _ in 0..5 {
        x = 0.5 * (x + n / x);
    }
    scale * x
}

// Kahan summation retains increments smaller than the floating-point spacing.
fn add(angle: &mut f32, residual: &mut f32, increment: f32) {
    let delta = increment - *residual;
    let sum = *angle + delta;
    *residual = (sum - *angle) - delta;
    *angle = sum;
}

// Convert body rates to ZYX angle derivatives using the inverse transform.
// This representation is singular at vertical, outside the flight envelope.
// Also return the x and y components of the vertical in body coordinates.
#[inline(always)]
fn derivee([r, t, _]: [f32; 3], [p, q, w]: [f32; 3]) -> Option<([f32; 3], [f32; 2])> {
    let trig = |a: f32| {
        let mut a = if a.abs() > PI { a % TAU } else { a };
        if a.abs() > PI {
            a -= TAU.copysign(a);
        }
        let (c, s) = crate::notch::cos_sin(a.abs());
        (c, s.copysign(a))
    };
    let (cr, sr) = trig(r);
    let (ct, st) = trig(t);
    if ct.abs() < 1e-4 {
        return None;
    }
    let lacet = (sr * q + cr * w) / ct;
    Some(([p + st * lacet, cr * q - sr * w, lacet], [-st, sr * ct]))
}

pub struct EstimateurAttitude {
    angles: [f32; 3],
    residual: [f32; 3],
    alpha: Option<f32>,
    tau: f32,
}

impl EstimateurAttitude {
    pub fn new(angles: [f32; 3]) -> Option<Self> {
        Self::with_filter(angles, None, 2.)
    }

    /// Fixed gyro weight or time constant in seconds if alpha is absent.
    pub fn with_filter(angles: [f32; 3], alpha: Option<f32>, tau: f32) -> Option<Self> {
        if !angles.iter().all(|v| v.is_finite())
            || alpha.is_some_and(|a| !(0.0..=1.).contains(&a))
            || !tau.is_finite()
            || tau <= 0.
        {
            return None;
        }
        Some(Self {
            angles,
            alpha,
            tau,
            residual: [0.; 3],
        })
    }
    pub fn angles(&self) -> [f32; 3] {
        self.angles
    }

    /// Filtered gyro in rad/s, acceleration in m/s², time step in seconds.
    /// Invalid input leaves the angles (rad) unchanged.
    pub fn update(&mut self, gyro: [f32; 3], accel: [f32; 3], dt: f32) -> Option<[f32; 3]> {
        if dt <= 0. || !dt.is_finite() || !accel.iter().all(|v| v.is_finite()) {
            return None;
        }
        let gain = self.alpha.map_or_else(|| dt / (self.tau + dt), |a| 1. - a);
        self.propager(gyro, dt)?;
        let [x, y, z] = accel;
        const G: f32 = 9.81; // GRAVITE_M_S2 from software/specs.py
        let norm2 = x * x + y * y + z * z;
        // Allow for rounding of the components and then the square at the 0.5 g threshold.
        let low = ((0.5 * G) * (0.5 * G)).next_down().next_down();
        if (low..=(1.5 * G) * (1.5 * G)).contains(&norm2) {
            let [r, t, _] = self.angles;
            self.corriger([
                gain * (atan2(y, z) - r),
                gain * (atan2(-x, hypot(y, z)) - t),
            ]);
        }
        Some(self.angles)
    }

    /// Gyro only. Gives the x and y parts of the upward unit vector in body axes, at mid step.
    /// The state does not change on error.
    pub(crate) fn propager(&mut self, gyro: [f32; 3], dt: f32) -> Option<[f32; 2]> {
        let mut next = self.angles;
        let mut residual = self.residual;
        // Use the midpoint to account for axis rotation during the step.
        let (debut, _) = derivee(next, gyro)?;
        let (vitesse, haut) = derivee(
            core::array::from_fn(|i| next[i] + debut[i] * (dt * 0.5)),
            gyro,
        )?;
        for ((angle, error), rate) in next.iter_mut().zip(&mut residual).zip(vitesse) {
            add(angle, error, rate * dt);
        }
        if !next.iter().chain(&residual).all(|v| v.is_finite()) {
            return None;
        }
        if !(-PI..PI).contains(&next[2]) {
            next[2] %= TAU;
            if next[2] >= PI {
                next[2] -= TAU;
            } else if next[2] < -PI {
                next[2] += TAU;
            }
        }
        self.residual = residual;
        self.angles = next;
        Some(haut)
    }

    /// Small finite corrections of roll and pitch, in rad.
    pub(crate) fn corriger(&mut self, corrections: [f32; 2]) {
        for (i, c) in corrections.into_iter().enumerate() {
            add(&mut self.angles[i], &mut self.residual[i], c);
        }
    }
}
