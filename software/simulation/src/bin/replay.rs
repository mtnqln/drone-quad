#![forbid(unsafe_code)]
//! Adaptateur du simulateur local. Une trame texte par pas, aucun matériel.
use controle::{
    attitude::EstimateurAttitude,
    cascade::Cascade,
    guard::{Guard, Input, Mode, Request, HZ},
    gyro::{GyroFilter, DT},
};
use std::io::{self, BufRead, Write};

// Seul le décodage des secondes du protocole texte exige la double précision.
// Refuser les dates hors grille à la microseconde, sans arrondir un âge futur.
fn micros(s: &str) -> Option<i64> {
    let us = s.parse::<f64>().ok()? * 1e6;
    (us.abs() < 9e15 && (us - us.round()).abs() <= 0.001).then_some(us.round() as i64)
}

fn flag(value: &str) -> Result<bool, &'static str> {
    match value {
        "0" | "0.0" => Ok(false),
        "1" | "1.0" => Ok(true),
        _ => Err("Indicateur invalide"),
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args = std::env::args()
        .skip(1)
        .map(|s| s.parse::<f32>())
        .collect::<Result<Vec<_>, _>>()?;
    let &[freq, x, y, z] = args.as_slice() else {
        return Err("Fréquence et trois angles attendus".into());
    };
    let mut filter = GyroFilter::new(freq).ok_or("Fréquence invalide")?;
    let mut estimator = EstimateurAttitude::new([x, y, z]).ok_or("Attitude initiale invalide")?;
    let mut guard = Guard::default();
    let mut pid = Cascade::default();
    let mut out = io::stdout().lock();
    for (index, line) in io::stdin().lock().lines().enumerate() {
        let line = line?;
        let fields = line.split_whitespace().collect::<Vec<_>>();
        let assist = match fields.get(18..) {
            Some(&[]) => None,
            Some(&[age, active, x, y, z, throttle]) => Some(Request {
                age_us: micros(age).unwrap_or(i64::MAX),
                enabled: flag(active)?,
                axes: [x.parse()?, y.parse()?, z.parse()?],
                throttle: throttle.parse()?,
            }),
            _ => return Err("Taille de trame incorrecte".into()),
        };
        let &[t, stamp, link, enabled, throttle, roll, pitch, yaw, rssi, imu_t, valid, gx, gy, gz, ax, ay, az, requested] =
            &fields[..18]
        else {
            return Err("Trame incomplète".into());
        };
        let t = micros(t).ok_or("Temps invalide")?;
        if t != index as i64 * (1_000_000 / HZ as i64) {
            return Err("Pas de simulation irrégulier".into());
        }
        let request = Request {
            age_us: micros(stamp).map_or(i64::MAX, |stamp| t - stamp),
            enabled: flag(enabled)?,
            axes: [roll.parse()?, pitch.parse()?, yaw.parse()?],
            throttle: throttle.parse()?,
        };
        let radio = (flag(link)? && rssi.parse::<f32>()?.is_finite()).then_some(request);
        let gyro = [gx.parse::<f32>()?, gy.parse()?, gz.parse()?];
        let accel = [ax.parse::<f32>()?, ay.parse()?, az.parse()?];
        let healthy = flag(valid)?
            && micros(imu_t) == Some(t)
            && gyro.iter().chain(&accel).all(|v| v.is_finite());
        let input = Input {
            radio,
            assist,
            assist_requested: flag(requested)?,
            gyro: if healthy { gyro } else { [f32::NAN; 3] },
            accel,
        };
        let decision = guard.step(input);
        let filtered = if input.valid_imu() {
            let filtered = filter.update(gyro).ok_or("Gyro invalide")?;
            estimator
                .update(filtered, accel, DT)
                .ok_or("Attitude invalide")?;
            filtered
        } else {
            [0.; 3]
        };
        let [a, b, c] = estimator.angles();
        let [m1, m2, m3, m4] = if let Some(req) = decision.request {
            pid.step(req.axes, [a, b], filtered, req.throttle, DT)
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
        let [gx, gy, gz] = filtered;
        writeln!(
            out,
            "{state} {m1} {m2} {m3} {m4} {a} {b} {c} {source} {gx} {gy} {gz}"
        )?;
        out.flush()?;
    }
    Ok(())
}
