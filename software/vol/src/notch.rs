//! Filtre expérimental monaxe pour la simulation de la demande 0003.
//! Pour le grand à 1 kHz synthétique, 60–90 Hz encadrent la plage estimée de 66–80 Hz.
//! Le régime doit être mécanique, synchronisé et renouvelé à chaque pas.
//! La télémétrie ESC et le cadencement du matériel restent à confirmer.

/// Une instance par axe et par fréquence fondamentale suivie.
#[derive(Default)]
pub struct RpmNotch {
    inner: f32,
    outer: f32,
}

impl RpmNotch {
    pub const DEFAULT_HZ: [f32; 2] = [60., 90.];
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Un échantillon à 1 kHz, régime en tours/minute. La sortie conserve
    /// l'unité d'entrée. Envoyer zéro tr/min si la télémétrie manque.
    /// Hors plage ou calcul non fini, oublie l'historique et renvoie None.
    pub fn update(&mut self, sample: f32, mechanical_rpm: f32) -> Option<f32> {
        self.update_in_band(sample, mechanical_rpm, Self::DEFAULT_HZ)
    }

    pub fn update_in_band(
        &mut self,
        sample: f32,
        mechanical_rpm: f32,
        [min, max]: [f32; 2],
    ) -> Option<f32> {
        if !sample.is_finite()
            || !(0. < min && min < max && max < 500.)
            || !(min * 60. ..=max * 60.).contains(&mechanical_rpm)
        {
            self.reset();
            return None;
        }
        let angle = mechanical_rpm * (core::f32::consts::TAU / 60_000.0);
        let (cos, sin) = cos_sin(angle);
        // Moyenne du signal direct et d'un passe-tout en treillis normalisé.
        // Deux réflexions préservent l'énergie signal + état même quand le
        // régime varie. Le couple (0,96 ; 0,28) de norme 1 fixe la largeur.
        self.apply(sample, (cos, sin))
    }
    pub(crate) fn apply(&mut self, sample: f32, (cos, sin): (f32, f32)) -> Option<f32> {
        let allpass = 0.96 * sample + 0.28 * self.outer;
        let forward = 0.28 * sample - 0.96 * self.outer;
        self.outer = -cos * forward + sin * self.inner;
        self.inner = sin * forward + cos * self.inner;
        let output = 0.5 * sample + 0.5 * allpass;
        if !output.is_finite() || !self.inner.is_finite() || !self.outer.is_finite() {
            self.reset();
            return None;
        }
        Some(output)
    }
}

pub(crate) fn cos_sin(angle: f32) -> (f32, f32) {
    // Réduction au premier quadrant pour conserver la précision du développement.
    let negative = angle > core::f32::consts::FRAC_PI_2;
    let angle = if negative {
        core::f32::consts::PI - angle
    } else {
        angle
    };
    let swap = angle > core::f32::consts::FRAC_PI_4;
    let angle = if swap {
        core::f32::consts::FRAC_PI_2 - angle
    } else {
        angle
    };
    let z = angle * angle;
    let cos = 1.0 + z * (-0.5 + z * (1.0 / 24.0 + z * (-1.0 / 720.0 + z * (1.0 / 40320.0))));
    let sin = angle * (1.0 + z * (-1.0 / 6.0 + z * (1.0 / 120.0 - z * (1.0 / 5040.0))));

    let (cos, sin) = if swap { (sin, cos) } else { (cos, sin) };
    let cos = if negative { -cos } else { cos };
    (cos, sin)
}
#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use core::f32::consts::TAU;

    // Mesure sur deux secondes entières, après une seconde d'établissement.
    fn amplitude(tone_hz: f32, rotor_hz: f32) -> f32 {
        let mut filter = RpmNotch::default();
        let mut energy = 0.0;
        for i in 0..3000 {
            let input = (TAU * tone_hz * (i % 1000) as f32 / 1000.0).sin();
            let output = filter.update(input, rotor_hz * 60.0).unwrap();
            if i >= 1000 {
                energy += output * output;
            }
        }
        (energy / 1000.0).sqrt()
    }

    #[test]
    fn petit_drone() {
        let mut filter = RpmNotch::default();
        for hz in [180., 200., 220.] {
            for i in 0..2000 {
                let x = (TAU * hz * (i % 1000) as f32 / 1000.).sin();
                let y = filter.update_in_band(x, hz * 60., [180., 220.]).unwrap();
                if i > 1000 {
                    assert!(y.abs() < 0.001);
                }
            }
        }
        assert_eq!(filter.update_in_band(1., 4200., [180., 220.]), None);
    }

    #[test]
    fn rejects_fundamental_across_range_but_preserves_slow_motion() {
        for hz in 60..=90 {
            let center = hz as f32;
            assert!(amplitude(center, center) < 0.001, "centre {center}");
            for tone in [1.0, 10.0, 20.0, 200.0] {
                assert!((amplitude(tone, center) - 1.0).abs() < 0.005);
            }
        }
    }

    #[test]
    fn tracks_synthetic_sweep_from_request_0003() {
        let mut filter = RpmNotch::default();
        let mut phase = 0.0_f32;
        let mut energy = 0.0;
        for i in 0..5000 {
            let hz = 66.0 + 14.0 * i as f32 / 5000.0;
            let out = filter.update(phase.sin(), hz * 60.0).unwrap();
            phase = (phase + TAU * hz / 1000.0) % TAU;
            if i >= 1000 {
                energy += out * out;
            }
        }
        assert!((energy / 2000.0).sqrt() < 0.01);
    }

    #[test]
    fn abrupt_changes_do_not_amplify_total_energy() {
        let mut filter = RpmNotch::default();
        let (mut input, mut output) = (0.0_f64, 0.0_f64);
        for i in 0..100_000 {
            let rpm = if i % 2 == 0 { 3600.0 } else { 5400.0 };
            let sample = (i as f32 * 0.4).sin();
            let out = filter.update(sample, rpm).unwrap();
            input += f64::from(sample).powi(2);
            output += f64::from(out).powi(2);
            assert!(output <= input * 1.0001);
        }
    }

    #[test]
    fn internal_overflow_resets_history() {
        let mut filter = RpmNotch::default();
        assert!((0..10).any(|_| filter.update(f32::MAX, 4200.0).is_none()));
        assert_eq!(filter.update(0.0, 4200.0), Some(0.0));
    }

    #[test]
    fn rejects_bad_samples_and_discards_history() {
        let mut filter = RpmNotch::default();
        for bad in [
            f32::NAN,
            f32::INFINITY,
            f32::NEG_INFINITY,
            0.0,
            -1.0,
            3599.0,
            5401.0,
        ] {
            filter.update(1.0, 4200.0).unwrap();
            assert_eq!(filter.update(1.0, bad), None);
            assert_eq!(filter.update(0.0, 4200.0), Some(0.0));
            if !bad.is_finite() {
                filter.update(1.0, 4200.0).unwrap();
                assert_eq!(filter.update(bad, 4200.0), None);
                assert_eq!(filter.update(0.0, 4200.0), Some(0.0));
            }
        }
    }
}
