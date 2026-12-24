//! Port du modèle de simulation vol/controleur.py (GainsPID par défaut).
//! Les sorties sont des fractions de poussée virtuelles, sans périphérique.

/// Ordre et signes de contrats.MOTEURS_QUAD_X en repère FLU.
pub fn mix(throttle: f32, [x, y, z]: [f32; 3]) -> Option<[f32; 4]> {
    if !(0.0..=1.0).contains(&throttle) || ![x, y, z].iter().all(|v| v.is_finite()) {
        return None;
    }
    let raw = [
        throttle - x + y + z,
        throttle - x - y - z,
        throttle + x + y - z,
        throttle + x - y + z,
    ];
    raw.iter()
        .all(|v| v.is_finite())
        .then(|| raw.map(|v| v.clamp(0., 1.)))
}

#[derive(Default)]
pub struct Cascade {
    integral: [f32; 3],
    previous: Option<[f32; 3]>,
}

impl Cascade {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Cibles roulis, tangage (rad), vitesse de lacet (rad/s).
    /// Attitude en rad, gyro filtré en rad/s, pas en secondes.
    pub fn step(
        &mut self,
        target: [f32; 3],
        tilt: [f32; 2],
        gyro: [f32; 3],
        throttle: f32,
        dt: f32,
    ) -> Option<[f32; 4]> {
        if !(0.0005..=0.02).contains(&dt)
            || !target
                .iter()
                .chain(&tilt)
                .chain(&gyro)
                .all(|v| v.is_finite())
            || target[0].abs() > 0.65
            || target[1].abs() > 0.65
            || target[2].abs() > 4.5
        {
            return None;
        }
        self.control(target, tilt, gyro, throttle, dt, 1. / dt)
    }
    pub(crate) fn control(
        &mut self,
        target: [f32; 3],
        tilt: [f32; 2],
        gyro: [f32; 3],
        throttle: f32,
        dt: f32,
        hz: f32,
    ) -> Option<[f32; 4]> {
        let mut i = self.integral;
        let mut effort = [0.; 3];
        for axis in 0..3 {
            let (rate, kp, ki, kd) = if axis == 2 {
                (target[2], 0.25, 0.05, 0.)
            } else {
                (
                    (4.5 * (target[axis] - tilt[axis])).clamp(-4., 4.),
                    0.12,
                    0.04,
                    0.003,
                )
            };
            let error = rate - gyro[axis];
            i[axis] = if throttle >= 0.08 {
                (i[axis] + error * dt).clamp(-0.2, 0.2)
            } else {
                0.
            };
            let derivative = self
                .previous
                .map_or(0., |prev| (gyro[axis] - prev[axis]) * hz);
            // Limiter la contribution des pics de vibration sans ajouter de retard.
            // Seuil de simulation vérifié par la campagne et le banc de phase.
            effort[axis] = kp * error + ki * i[axis] - (kd * derivative).clamp(-0.065, 0.065);
        }
        let result = mix(throttle, effort)?;
        self.previous = Some(gyro);
        self.integral = i;
        Some(result)
    }
}
