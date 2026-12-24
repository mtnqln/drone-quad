//! Régulateur de vitesse angulaire pour le simulateur uniquement.

/// Trois axes indépendants (roulis, tangage, lacet). Aucun accès matériel.
#[derive(Default)]
pub struct RateController {
    integral: [f32; 3],
}

impl RateController {
    pub fn new() -> Self {
        Self::default()
    }

    /// Efface la mémoire des trois axes, notamment après une interruption.
    pub fn reset(&mut self) {
        self.integral = [0.0; 3];
    }

    /// Consignes et mesures en rad/s, pas en secondes, couples normalisés à ±1.
    /// Hors du domaine synthétique (±32 rad/s, 0,5 à 20 ms), renvoie
    /// `None` sans modifier la mémoire. L'appelant décide du repli.
    pub fn update(&mut self, target: [f32; 3], measured: [f32; 3], dt: f32) -> Option<[f32; 3]> {
        // Hypothèses pour dω/dt = 10u − ω. Pôles continus en −3 et −4.
        const KP: f32 = 0.6;
        const KI: f32 = 1.2;
        if !(0.0005..=0.02).contains(&dt)
            || !target.iter().chain(&measured).all(|x| x.abs() <= 32.0)
        {
            return None;
        }

        let mut torque = [0.0; 3];
        for axis in 0..3 {
            let error = target[axis] - measured[axis];
            let candidate = self.integral[axis] + KI * dt * error;
            let raw = KP * error + candidate;
            torque[axis] = raw.clamp(-1.0, 1.0);
            // Bloquer l'intégration uniquement si elle aggrave la saturation.
            if raw.abs() <= 1.0 || raw * error < 0.0 {
                self.integral[axis] = candidate;
            }
        }
        Some(torque)
    }
}

#[cfg(test)]
mod tests {
    use super::RateController;

    const ZERO: [f32; 3] = [0.0; 3];

    #[test]
    fn zero_and_reset() {
        let mut pi = RateController::default();
        assert_eq!(pi.update(ZERO, ZERO, 0.01), Some(ZERO));
        pi.update([0.5; 3], ZERO, 0.01).unwrap();
        assert!(pi.update(ZERO, ZERO, 0.01).unwrap()[0] > 0.0);
        pi.reset();
        assert_eq!(pi.update(ZERO, ZERO, 0.01), Some(ZERO));
    }

    #[test]
    fn saturation_does_not_accumulate_error_or_block_other_axes() {
        let mut pi = RateController::new();
        for _ in 0..10_000 {
            let [x, y, z] = pi.update([32.0, -32.0, 0.1], ZERO, 0.001).unwrap();
            assert_eq!([x, y], [1.0, -1.0]);
            assert!((0.0..=1.0).contains(&z));
        }
        let [x, y, z] = pi.update(ZERO, ZERO, 0.001).unwrap();
        assert_eq!([x, y], [0.0; 2]);
        assert!(z > 0.9);
    }

    #[test]
    fn invalid_sample_never_partially_updates_state() {
        let mut pi = RateController::new();
        pi.update([0.25; 3], ZERO, 0.01).unwrap();
        let initial = pi.update(ZERO, ZERO, 0.01);
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 32.01, -32.01] {
            for axis in 0..3 {
                let mut rates = [1.0; 3];
                rates[axis] = bad;
                assert_eq!(pi.update(rates, ZERO, 0.01), None);
                assert_eq!(pi.update(ZERO, rates, 0.01), None);
                assert_eq!(pi.update(ZERO, ZERO, 0.01), initial);
            }
        }
        for dt in [-1.0, 0.0, 0.00049, 0.02001, f32::NAN, f32::INFINITY] {
            assert_eq!(pi.update([1.0; 3], ZERO, dt), None);
            assert_eq!(pi.update(ZERO, ZERO, 0.01), initial);
        }
    }

    #[test]
    fn tracks_independent_rates_on_synthetic_plant() {
        for hz in [50, 100, 250, 500, 1000, 2000] {
            let dt = 1.0 / hz as f32;
            let target = [1.0, -0.5, 0.0];
            let mut pi = RateController::new();
            let mut rates = ZERO;
            for _ in 0..4 * hz {
                let torque = pi.update(target, rates, dt).unwrap();
                for (rate, u) in rates.iter_mut().zip(torque) {
                    assert!(u.abs() <= 1.0);
                    *rate += dt * (10.0 * u - *rate);
                }
                assert_eq!(rates[2], 0.0);
            }
            for (rate, goal) in rates.into_iter().zip(target) {
                assert!((rate - goal).abs() < 0.001, "{hz} Hz, {rates:?}");
            }
        }
    }
}
