#![forbid(unsafe_code)]
//! Adaptateur du simulateur local. Une trame texte par pas, aucun matériel.
use controle::{
    cascade::Cascade,
    guard::{Guard, Input, Mode, Request, HZ},
};
use std::{
    f64::consts::{PI, TAU},
    io::{self, BufRead, Write},
};

const DT: f64 = 1. / HZ as f64;

#[derive(Default, Clone, Copy)]
struct Axis {
    z1: f64,
    z2: f64,
    low: f64,
}

struct Estimator {
    axes: [Axis; 3],
    coeff: [f64; 3],
    attitude: [f64; 3],
}

impl Estimator {
    // Même coupe-bande Q=2, PT1 à 90 Hz et complémentaire que vol/{filtres,controleur}.py.
    fn new(freq: f64, attitude: [f64; 3]) -> Result<Self, &'static str> {
        if !(freq > 0. && freq < 0.5 / DT && attitude.iter().all(|v| v.is_finite())) {
            return Err("Fréquence ou attitude initiale invalide");
        }
        let angle = TAU * freq * DT;
        let a = angle.sin() / 4.;
        let coeff = [
            1. / (1. + a),
            -2. * angle.cos() / (1. + a),
            (1. - a) / (1. + a),
        ];
        Ok(Self {
            coeff,
            attitude,
            axes: [Axis::default(); 3],
        })
    }
    fn update(&mut self, mut gyro: [f64; 3], [ax, ay, az]: [f64; 3]) -> [f64; 3] {
        let [b, c, d] = self.coeff;
        let alpha = DT / (DT + 1. / (TAU * 90.));
        for ((sample, state), angle) in gyro.iter_mut().zip(&mut self.axes).zip(&mut self.attitude)
        {
            let y = b * *sample + state.z1;
            state.z1 = c * *sample - c * y + state.z2;
            state.z2 = b * *sample - d * y;
            state.low += alpha * (y - state.low);
            *sample = state.low;
            *angle += state.low * DT;
        }
        self.attitude[2] = (self.attitude[2] + PI).rem_euclid(TAU) - PI;
        let norm = (ax * ax + ay * ay + az * az).sqrt();
        // GRAVITE_M_S2 de software/specs.py
        if (0.5 * 9.81..=1.5 * 9.81).contains(&norm) {
            let weight = 2. / (2. + DT);
            for (angle, measure) in self
                .attitude
                .iter_mut()
                .zip([ay.atan2(az), (-ax).atan2(ay.hypot(az))])
            {
                *angle = weight * *angle + (1. - weight) * measure;
            }
        }
        gyro
    }
}

fn flag(value: f64) -> Result<bool, &'static str> {
    match value {
        0. => Ok(false),
        1. => Ok(true),
        _ => Err("Indicateur invalide"),
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args = std::env::args()
        .skip(1)
        .map(|s| s.parse::<f64>())
        .collect::<Result<Vec<_>, _>>()?;
    let &[freq, x, y, z] = args.as_slice() else {
        return Err("Fréquence et trois angles attendus".into());
    };
    let mut estimator = Estimator::new(freq, [x, y, z])?;
    let mut guard = Guard::default();
    let mut pid = Cascade::default();
    let mut out = io::stdout().lock();
    for (index, line) in io::stdin().lock().lines().enumerate() {
        let line = line?;
        let fields = line
            .split_whitespace()
            .map(str::parse::<f64>)
            .collect::<Result<Vec<_>, _>>()?;
        let assist = match fields.get(18..) {
            Some(&[]) => None,
            Some(&[age, active, x, y, z, throttle]) => Some(Request {
                age,
                enabled: flag(active)?,
                axes: [x, y, z],
                throttle,
            }),
            _ => return Err("Taille de trame incorrecte".into()),
        };
        let &[t, stamp, link, enabled, throttle, roll, pitch, yaw, rssi, imu_t, valid, gx, gy, gz, ax, ay, az, requested] =
            &fields[..18]
        else {
            return Err("Trame incomplète".into());
        };
        if !t.is_finite() || (t - index as f64 * DT).abs() > 1e-9 {
            return Err("Pas de simulation irrégulier".into());
        }
        let request = Request {
            age: t - stamp,
            enabled: flag(enabled)?,
            axes: [roll, pitch, yaw],
            throttle,
        };
        let radio = (flag(link)? && rssi.is_finite()).then_some(request);
        let gyro = [gx, gy, gz];
        let accel = [ax, ay, az];
        let healthy =
            flag(valid)? && imu_t == t && gyro.iter().chain(&accel).all(|v| v.is_finite());
        let decision = guard.step(Input {
            radio,
            assist,
            assist_requested: flag(requested)?,
            gyro: if healthy { gyro } else { [f64::NAN; 3] },
            accel,
        });
        let filtered = if healthy
            && gyro.iter().all(|v| v.abs() <= 35.)
            && accel.iter().all(|v| v.abs() <= 160.)
        {
            estimator.update(gyro, accel)
        } else {
            [0.; 3]
        };
        let [a, b, c] = estimator.attitude;
        let [m1, m2, m3, m4] = if let Some(req) = decision.request {
            pid.step(
                req.axes.map(|v| v as f32),
                [a as f32, b as f32],
                filtered.map(|v| v as f32),
                req.throttle as f32,
                DT as f32,
            )
            .ok_or("Entrée PID incorrecte")?
        } else {
            pid.reset();
            [0.; 4]
        };
        let state = match decision.mode {
            Mode::Idle => "desarme",
            Mode::Pilot => "arme",
            Mode::Descent => "failsafe_descente",
            Mode::Cut => "failsafe_coupure",
            Mode::Stop => "arret_urgence",
        };
        let source = match decision.mode {
            Mode::Idle => "DESARME",
            Mode::Pilot if decision.assisted => "IA_SUPERVISEE",
            Mode::Pilot => "RADIO",
            _ => "FAILSAFE",
        };
        writeln!(out, "{state} {m1} {m2} {m3} {m4} {a} {b} {c} {source}")?;
        out.flush()?;
    }
    Ok(())
}
