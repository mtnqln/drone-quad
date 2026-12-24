//! Filtre complémentaire FLU de controleur.py.
use core::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

// Réduction à |t| <= tan(pi/8), puis série alternée jusqu'au degré 35.
fn atan2(y: f64, x: f64) -> f64 {
    let (a, b) = (y.abs(), x.abs());
    let mut angle = 0.;
    if a.max(b) > 0. {
        let mut t = a.min(b) / a.max(b);
        if t > core::f64::consts::SQRT_2 - 1. {
            angle = FRAC_PI_4;
            t = (t - 1.) / (t + 1.);
        }
        let mut term = t;
        for i in 0..18 {
            angle += term / f64::from(2 * i + 1);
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

// Newton sur [1,2] après mise à l'échelle.
fn hypot(y: f64, z: f64) -> f64 {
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

pub struct EstimateurAttitude {
    angles: [f64; 3],
    alpha: Option<f64>,
    tau: f64,
}

impl EstimateurAttitude {
    pub fn new(angles: [f64; 3]) -> Option<Self> {
        Self::with_filter(angles, None, 2.)
    }

    /// Poids fixe du gyro ou constante de temps en secondes si alpha est absent.
    pub fn with_filter(angles: [f64; 3], alpha: Option<f64>, tau: f64) -> Option<Self> {
        if !angles.iter().all(|v| v.is_finite())
            || alpha.is_some_and(|a| !(0.0..=1.).contains(&a))
            || !tau.is_finite()
            || tau <= 0.
        {
            return None;
        }
        Some(Self { angles, alpha, tau })
    }
    pub fn angles(&self) -> [f64; 3] {
        self.angles
    }

    /// Gyro filtré en rad/s, accélération en m/s², pas en secondes.
    /// Une entrée invalide laisse les angles (rad) inchangés.
    pub fn update(&mut self, gyro: [f64; 3], accel: [f64; 3], dt: f64) -> Option<[f64; 3]> {
        if dt <= 0. || !dt.is_finite() || !accel.iter().all(|v| v.is_finite()) {
            return None;
        }
        let mut next = self.angles;
        for (angle, rate) in next.iter_mut().zip(gyro) {
            *angle += rate * dt;
        }
        if !next.iter().all(|v| v.is_finite()) {
            return None;
        }
        let yaw = (next[2] + PI) % TAU;
        next[2] = if yaw < 0. { yaw + TAU } else { yaw } - PI;
        let [x, y, z] = accel;
        const G: f64 = 9.81; // GRAVITE_M_S2 de software/specs.py
        let norm2 = x * x + y * y + z * z;
        // En f64, la racine du carré précédent arrondit encore à 0,5 g en Python.
        let low = ((0.5 * G) * (0.5 * G)).next_down();
        if (low..=(1.5 * G) * (1.5 * G)).contains(&norm2) {
            let weight = self.alpha.unwrap_or_else(|| self.tau / (self.tau + dt));
            for (angle, measure) in next.iter_mut().zip([atan2(y, z), atan2(-x, hypot(y, z))]) {
                *angle = weight * *angle + (1. - weight) * measure;
            }
        }
        self.angles = next;
        Some(next)
    }
}
