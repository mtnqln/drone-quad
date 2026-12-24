#![forbid(unsafe_code)]
use controle::{notch::RpmNotch, Fault, Frame, Loop};
use std::process::ExitCode;

// Dernière trame radio à 1000 ms, les autres pannes démarrent à 1001 ms.
const FAULTS: [(Fault, u64); 5] = [
    (Fault::Radio, 1051),
    (Fault::Gyro, 1001),
    (Fault::Signal, 1001),
    (Fault::Clock, 1001),
    (Fault::Rpm, 1001),
];

fn run(
    band: [f32; 2],
    gain: f32,
    hz: Option<f32>,
    fault: Option<Fault>,
) -> Result<f32, (Fault, u64)> {
    let mut control = Loop::default();
    let mut rates = [0.0; 3];
    let mut peak = 0.0_f32;
    for t in 0..8000 {
        let target = if t < 4000 {
            [1., -0.5, 0.25]
        } else {
            [-1., 0.5, 0.]
        };
        let noise =
            0.25 * (std::f32::consts::TAU * hz.unwrap_or_default() * (t as f32 * 0.001)).sin();
        let mut f = Frame {
            tick_ms: t,
            gyro_ms: t,
            radio_ms: t / 20 * 20,
            rpm: hz.map(|freq| (t, freq * 60.)),
            target,
            gyro: rates.map(|rate| rate + noise),
        };
        if t > 1000 {
            match fault {
                Some(Fault::Radio) => f.radio_ms = 1000,
                Some(Fault::Gyro) => f.gyro_ms = 1000,
                Some(Fault::Clock) => f.tick_ms += 1,
                Some(Fault::Signal) => f.gyro[1] = f32::NAN,
                Some(Fault::Rpm) => f.rpm = None,
                None => {}
            }
        }
        let torque = control.step_in_band(f, band).map_err(|why| (why, t))?;
        for i in 0..3 {
            rates[i] += 0.001 * (gain * torque[i] - rates[i]);
            if t % 4000 >= 3500 {
                peak = peak.max((rates[i] - target[i]).abs());
            }
        }
    }
    Ok(peak)
}

fn main() -> ExitCode {
    let args = std::env::args()
        .skip(1)
        .map(|s| s.parse::<f32>())
        .collect::<Result<Vec<_>, _>>();
    let (freq, band) = match args.as_deref() {
        Ok([]) => (70., RpmNotch::DEFAULT_HZ),
        Ok([hz]) => (*hz, RpmNotch::DEFAULT_HZ),
        Ok([hz, low, high]) => (*hz, [*low, *high]),
        _ => return ExitCode::FAILURE,
    };
    println!("Banc virtuel · 3 axes · aucun matériel connecté par ce programme");
    for (name, hz) in [
        ("Inversion des consignes", None),
        (&format!("Vibrations à {freq} Hz"), Some(freq)),
    ] {
        match run(band, 10., hz, None) {
            Ok(err) if err < 0.01 => {
                println!("✓ {name}   erreur maximale après stabilisation {err:.6} rad/s")
            }
            other => {
                eprintln!("Échec de l'essai {name} ({other:?})");
                return ExitCode::FAILURE;
            }
        }
    }
    for (cause, tick) in FAULTS {
        let label = match cause {
            Fault::Clock => "Pas de temps irrégulier",
            Fault::Gyro => "Gyroscope périmé",
            Fault::Signal => "Mesure invalide",
            Fault::Radio => "Perte radio",
            Fault::Rpm => "Perte de régime moteur",
        };
        let result = run(band, 10., Some(freq), Some(cause));
        if result != Err((cause, tick)) {
            eprintln!("Détection incorrecte pour {label} ({result:?})");
            return ExitCode::FAILURE;
        }
        println!("✓ {label}   essai interrompu à {tick} ms");
    }
    println!(
        "7 essais réussis · état de la boucle {} octets sur cet hôte",
        std::mem::size_of::<Loop>()
    );
    ExitCode::SUCCESS
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn balayage_des_gains_du_modele_et_regimes() {
        for gain in [6., 8., 10., 12., 14.] {
            for hz in 63..=80 {
                let err = run(RpmNotch::DEFAULT_HZ, gain, Some(hz as f32), None).unwrap();
                assert!(err < 0.01, "gain={gain}, Hz={hz}, erreur={err}");
            }
        }
    }

    #[test]
    fn detection_exacte_et_reproductible() {
        for (cause, tick) in FAULTS {
            assert_eq!(
                run(RpmNotch::DEFAULT_HZ, 10., Some(70.), Some(cause)),
                Err((cause, tick))
            );
        }
        assert_eq!(
            run(RpmNotch::DEFAULT_HZ, 10., None, None),
            run(RpmNotch::DEFAULT_HZ, 10., None, None)
        );
    }
}
