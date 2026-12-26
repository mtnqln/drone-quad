//! Prototype 1: Blind Adaptive Notch Filter (no RPM telemetry).
//! Based on Keshtkaran & Yang (2014, arXiv:1402.6862v2 Eqs. 5–7) with a
//! high-pass estimation guard (Ruderman 2021) and frequency-band clamp
//! (noting the multi-tone failure mode of Soner & Ott 2026, arXiv:2610.13443).
use controle::{battery::BatteryStatus, guard::Request, Mesures, Profil, Sortie, Vol};
use std::f32::consts::TAU;

/// Workaround frequency used to initialize `Vol<2000>`'s fixed notch near Nyquist
/// so `BlindAnf` replaces the notch without modifying `software/vol`.
pub const BYPASS_NOTCH_HZ: f32 = 950.0;

#[derive(Clone, Copy, Debug)]
pub struct AnfConfig {
    pub hz: f32,
    pub min_hz: f32,
    pub max_hz: f32,
    pub init_hz: f32,
    /// All-pole lattice resonator pole radius (0.85..0.96).
    pub alpha_f: f32,
    /// Correlation forgetting factor (0.98..0.998).
    pub lambda: f32,
    /// Smoothing factor for `kappa` (0.95..0.999).
    pub gamma: f32,
    /// Notch filter pole radius (0.90..0.98).
    pub r: f32,
    /// Estimation-branch high-pass cutoff (Hz) to ignore pilot maneuvers.
    pub hp_hz: f32,
    /// Minimum correlation denominator energy before updating frequency.
    pub d_min: f32,
}

impl AnfConfig {
    pub fn default_2khz(init_hz: f32) -> Self {
        Self {
            hz: 2000.0,
            min_hz: 38.0,
            max_hz: 260.0,
            init_hz,
            alpha_f: 0.90,
            lambda: 0.990,
            gamma: 0.992,
            r: 0.95,
            hp_hz: 35.0,
            d_min: 1e-4,
        }
    }
}

/// Float32 blind adaptive notch filter (zero trigonometry inside `step`).
#[derive(Clone, Copy, Debug)]
pub struct BlindAnf {
    cfg: AnfConfig,
    kappa: f32,
    kappa_min: f32,
    kappa_max: f32,
    hp_alpha: f32,
    hp_x_prev: [f32; 2],
    hp_y_prev: [f32; 2],
    xd_prev: [f32; 2],
    f1: [f32; 2],
    f2: [f32; 2],
    c_sum: f32,
    d_sum: f32,
    // DF2T biquad states for 3 gyro axes.
    z1: [f32; 3],
    z2: [f32; 3],
}

impl BlindAnf {
    pub fn new(cfg: AnfConfig) -> Self {
        let kappa_of = |f: f32| (TAU * f / cfg.hz).cos();
        let kappa_min = kappa_of(cfg.max_hz);
        let kappa_max = kappa_of(cfg.min_hz);
        let rc = 1.0 / (TAU * cfg.hp_hz);
        let dt = 1.0 / cfg.hz;
        let hp_alpha = rc / (rc + dt);
        Self {
            cfg,
            kappa: kappa_of(cfg.init_hz).clamp(kappa_min, kappa_max),
            kappa_min,
            kappa_max,
            hp_alpha,
            hp_x_prev: [0.0; 2],
            hp_y_prev: [0.0; 2],
            xd_prev: [0.0; 2],
            f1: [0.0; 2],
            f2: [0.0; 2],
            c_sum: 0.0,
            d_sum: 0.0,
            z1: [0.0; 3],
            z2: [0.0; 3],
        }
    }

    pub fn estimated_hz(&self) -> f32 {
        self.kappa.clamp(-1.0, 1.0).acos() * self.cfg.hz / TAU
    }

    pub fn reset(&mut self) {
        *self = Self::new(self.cfg);
    }

    /// Filter one fresh 3-axis gyro sample. Non-finite or out-of-range samples
    /// bypass the filter untouched so `Vol`'s own safety guards see them raw.
    pub fn step(&mut self, gyro: [f32; 3]) -> [f32; 3] {
        if !gyro.iter().all(|v| v.is_finite() && v.abs() <= 35.0) {
            return gyro;
        }
        let cfg = self.cfg;
        let k_a = self.kappa * (1.0 + cfg.alpha_f);
        let mut c_inst = 0.0_f32;
        let mut d_inst = 0.0_f32;
        for (axis, &x) in gyro.iter().enumerate().take(2) {
            let hp = self.hp_alpha * (self.hp_y_prev[axis] + x - self.hp_x_prev[axis]);
            self.hp_x_prev[axis] = x;
            self.hp_y_prev[axis] = hp;
            let xd = hp - self.xd_prev[axis];
            self.xd_prev[axis] = hp;
            let f1 = self.f1[axis];
            let f2 = self.f2[axis];
            let f0 = (xd + k_a * f1 - cfg.alpha_f * f2).clamp(-100.0, 100.0);
            self.f2[axis] = f1;
            self.f1[axis] = f0;
            c_inst += f1 * (f0 + f2);
            d_inst += 2.0 * f1 * f1;
        }
        self.c_sum = cfg.lambda * self.c_sum + c_inst;
        self.d_sum = cfg.lambda * self.d_sum + d_inst;
        if self.d_sum > cfg.d_min {
            let kt = (self.c_sum / self.d_sum).clamp(self.kappa_min, self.kappa_max);
            self.kappa = (cfg.gamma * self.kappa + (1.0 - cfg.gamma) * kt)
                .clamp(self.kappa_min, self.kappa_max);
        }
        let r2 = cfg.r * cfg.r;
        let g = 0.5 * (1.0 + r2);
        let b0 = g;
        let b1 = -2.0 * g * self.kappa;
        let b2 = g;
        let a1 = -(1.0 + r2) * self.kappa;
        let a2 = r2;
        let mut out = [0.0_f32; 3];
        for i in 0..3 {
            let x = gyro[i];
            let y = b0 * x + self.z1[i];
            self.z1[i] = b1 * x - a1 * y + self.z2[i];
            self.z2[i] = b2 * x - a2 * y;
            out[i] = if y.is_finite() { y } else { x };
        }
        out
    }
}

/// 2-stage cascaded Local-Gradient Blind ANF (Soner & Ott 2026 idea) to avoid
/// parking between two equal-power tones. Only updates stage 2 on the residual.
#[derive(Clone, Copy, Debug)]
pub struct DualBlindAnf {
    pub s1: BlindAnf,
    pub s2: BlindAnf,
}

impl DualBlindAnf {
    pub fn new(cfg1: AnfConfig, cfg2: AnfConfig) -> Self {
        Self {
            s1: BlindAnf::new(cfg1),
            s2: BlindAnf::new(cfg2),
        }
    }

    pub fn step(&mut self, gyro: [f32; 3]) -> [f32; 3] {
        let mid = self.s1.step(gyro);
        self.s2.step(mid)
    }
}

/// Wrapper around unmodified `Vol<2000>` injecting `BlindAnf` on fresh IMU samples.
pub struct AnfKernel {
    vol: Vol<2000>,
    anf: BlindAnf,
    last_imu_us: Option<u64>,
    last_filtered: [f32; 3],
    voltage_v: Option<f32>,
}

impl AnfKernel {
    pub fn new(mut profil: Profil, cfg: AnfConfig) -> Option<Self> {
        profil.frequence = BYPASS_NOTCH_HZ;
        profil.bande = None; // Blind ANF is evaluated without RPM telemetry.
        let vol = Vol::<2000>::initialiser(profil)?.with_soft_descent();
        Some(Self {
            vol,
            anf: BlindAnf::new(cfg),
            last_imu_us: None,
            last_filtered: [0.0; 3],
            voltage_v: None,
        })
    }

    pub fn battery(&self) -> BatteryStatus {
        self.vol.battery()
    }

    pub fn estimated_hz(&self) -> f32 {
        self.anf.estimated_hz()
    }

    pub fn set_voltage(&mut self, v: Option<f32>) {
        self.voltage_v = v;
    }

    pub fn pas(&mut self, mut m: Mesures, radio: Option<Request>, aide: Option<Request>) -> Sortie {
        if m.gyro.iter().all(|v| v.is_finite() && v.abs() <= 35.0) {
            if self.last_imu_us != Some(m.imu_us) {
                self.last_imu_us = Some(m.imu_us);
                self.last_filtered = self.anf.step(m.gyro);
            }
            m.gyro = self.last_filtered;
        }
        self.vol.pas_battery(m, radio, aide, self.voltage_v)
    }
}

/// Measure magnitude/phase distortion of `Vol<2000>`'s fixed notch workaround at `BYPASS_NOTCH_HZ`.
pub fn check_bypass_notch_response(tone_hz: f32) -> (f32, f32) {
    // Same Q=2 biquad formula as `vol/src/gyro.rs` `GyroFilter::at::<2000>`.
    let dt = 1.0 / 2000.0_f32;
    let angle = TAU * BYPASS_NOTCH_HZ * dt;
    let (cos, sin) = (angle.cos(), angle.sin());
    let a = sin / 4.0;
    let (b, c, d) = (
        1.0 / (1.0 + a),
        -2.0 * cos / (1.0 + a),
        (1.0 - a) / (1.0 + a),
    );
    let (mut z1, mut z2) = (0.0_f32, 0.0_f32);
    let mut in_re = 0.0_f64;
    let mut in_im = 0.0_f64;
    let mut out_re = 0.0_f64;
    let mut out_im = 0.0_f64;
    for k in 0..4000 {
        let ph = std::f64::consts::TAU * tone_hz as f64 * k as f64 / 2000.0;
        let x = ph.sin() as f32;
        let y = b * x + z1;
        z1 = c * x - c * y + z2;
        z2 = b * x - d * y;
        if k >= 2000 {
            let cs = ph.cos();
            let sn = ph.sin();
            in_re += x as f64 * sn;
            in_im += x as f64 * cs;
            out_re += y as f64 * sn;
            out_im += y as f64 * cs;
        }
    }
    let gain = ((out_re * out_re + out_im * out_im) / (in_re * in_re + in_im * in_im)).sqrt();
    let phase = (out_im.atan2(out_re) - in_im.atan2(in_re)).to_degrees();
    (gain as f32, phase as f32)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone_rms(anf: &mut BlindAnf, tone_hz: f32, pilot_hz: Option<f32>) -> (f32, f32) {
        let mut out_tone = 0.0_f64;
        let mut out_pilot = 0.0_f64;
        let mut n = 0.0_f64;
        for k in 0..4000 {
            let t = k as f64 / 2000.0;
            let s_tone = 0.3 * (std::f64::consts::TAU * tone_hz as f64 * t).sin();
            let s_pilot = pilot_hz.map_or(0.0, |ph| {
                3.0 * (std::f64::consts::TAU * ph as f64 * t).sin()
            });
            let x = (s_tone + s_pilot) as f32;
            let y = anf.step([x, 0.85 * x, 0.35 * x])[0] as f64;
            if k >= 2000 {
                let st = (std::f64::consts::TAU * tone_hz as f64 * t).sin();
                out_tone += y * st;
                if let Some(ph) = pilot_hz {
                    let sp = (std::f64::consts::TAU * ph as f64 * t).sin();
                    out_pilot += y * sp;
                }
                n += 1.0;
            }
        }
        let tone_amp = (2.0 * out_tone / n).abs() as f32;
        let pilot_amp = (2.0 * out_pilot / n).abs() as f32;
        (tone_amp / 0.3, pilot_amp / 3.0)
    }

    #[test]
    fn bypass_notch_is_transparent_below_300hz() {
        for hz in [1.0, 20.0, 68.0, 150.0, 250.0, 300.0] {
            let (gain, phase_deg) = check_bypass_notch_response(hz);
            assert!((gain - 1.0).abs() < 0.015, "hz={hz} gain={gain}");
            assert!(phase_deg.abs() < 3.0, "hz={hz} phase={phase_deg}");
        }
    }

    #[test]
    fn converges_on_shifted_single_tones() {
        for target_hz in [45.0_f32, 68.0, 110.0, 180.0] {
            let mut anf = BlindAnf::new(AnfConfig::default_2khz(70.0));
            let (atten, _) = tone_rms(&mut anf, target_hz, None);
            let err = (anf.estimated_hz() - target_hz).abs();
            assert!(
                err < 3.0,
                "target={target_hz} est={} err={err}",
                anf.estimated_hz()
            );
            assert!(
                atten < 0.10,
                "target={target_hz} atten={atten} (>20 dB expected)"
            );
        }
    }

    #[test]
    fn ignores_strong_low_frequency_pilot_maneuver() {
        let mut anf = BlindAnf::new(AnfConfig::default_2khz(68.0));
        let (atten, pilot_gain) = tone_rms(&mut anf, 110.0, Some(2.0));
        assert!(
            (anf.estimated_hz() - 110.0).abs() < 5.0,
            "est={}",
            anf.estimated_hz()
        );
        assert!(atten < 0.15, "atten={atten}");
        assert!(pilot_gain > 0.95, "pilot_gain={pilot_gain}");
    }

    #[test]
    fn tracks_frequency_chirp_without_divergence() {
        let mut anf = BlindAnf::new(AnfConfig::default_2khz(68.0));
        let mut phase = 0.0_f64;
        for k in 0..6000 {
            let f = 60.0 + 90.0 * (k as f64 / 6000.0);
            phase += std::f64::consts::TAU * f / 2000.0;
            let x = (0.25 * phase.sin()) as f32;
            let y = anf.step([x, 0.8 * x, 0.3 * x]);
            assert!(y.iter().all(|v| v.is_finite()));
        }
        assert!(
            anf.estimated_hz() > 110.0 && anf.estimated_hz() < 165.0,
            "est={}",
            anf.estimated_hz()
        );
    }

    #[test]
    fn dual_tone_behavior_documented() {
        let mut anf = BlindAnf::new(AnfConfig::default_2khz(68.0));
        for k in 0..4000 {
            let t = k as f64 / 2000.0;
            let x = (0.2 * (std::f64::consts::TAU * 68.0 * t).sin()
                + 0.2 * (std::f64::consts::TAU * 160.0 * t).sin()) as f32;
            let y = anf.step([x, 0.85 * x, 0.35 * x]);
            assert!(y.iter().all(|v| v.is_finite()));
        }
        // Single-stage ANF must stay strictly inside [min_hz, max_hz] even on dual equal tones.
        let est = anf.estimated_hz();
        assert!((38.0..=260.0).contains(&est), "est={est}");
    }

    #[test]
    fn nonfinite_passes_through_untouched() {
        let mut anf = BlindAnf::new(AnfConfig::default_2khz(68.0));
        let y = anf.step([f32::NAN, 1.0, 2.0]);
        assert!(y[0].is_nan());
    }
}
