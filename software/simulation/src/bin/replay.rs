#![forbid(unsafe_code)]
//! Adaptateur du simulateur local. Une trame texte par pas, aucun matériel.
use controle::{
    attitude::EstimateurAttitude,
    cascade::Cascade,
    guard::{Guard, Input, Mode, Request, HZ},
};
use std::{
    f64::consts::TAU,
    io::{self, BufRead, Write},
};

const DT: f64 = 1. / HZ as f64;

#[derive(Default, Clone, Copy)]
struct Axis {
    z1: f64,
    z2: f64,
    low: f64,
}

struct GyroFilter {
    axes: [Axis; 3],
    coeff: [f64; 3],
}

impl GyroFilter {
    // Même coupe-bande Q=2, PT1 à 90 Hz que vol/filtres.py.
    fn new(freq: f64) -> Result<Self, &'static str> {
        if !(freq > 0. && freq < 0.5 / DT) {
            return Err("Fréquence invalide");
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
            axes: [Axis::default(); 3],
        })
    }
    fn update(&mut self, mut gyro: [f64; 3]) -> [f64; 3] {
        let [b, c, d] = self.coeff;
        let alpha = DT / (DT + 1. / (TAU * 90.));
        for (sample, state) in gyro.iter_mut().zip(&mut self.axes) {
            let y = b * *sample + state.z1;
            state.z1 = c * *sample - c * y + state.z2;
            state.z2 = b * *sample - d * y;
            state.low += alpha * (y - state.low);
            *sample = state.low;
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
    let mut filter = GyroFilter::new(freq)?;
    let mut estimator = EstimateurAttitude::new([x, y, z]).ok_or("Attitude initiale invalide")?;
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
            let filtered = filter.update(gyro);
            estimator
                .update(filtered, accel, DT)
                .ok_or("Attitude invalide")?;
            filtered
        } else {
            [0.; 3]
        };
        let [a, b, c] = estimator.angles();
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
