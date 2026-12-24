//! Gusts: the wind itself, then the physics with a known answer.
use simu::{
    effects::{Gusts, Wind},
    modele::{Dynamique, Erreur, Etat, ParamsPhysique},
    params_generes::TOUS,
};

/// The wind of a seed does not depend on the loop rate, and another seed gives another wind.
#[test]
fn wind_depends_only_on_the_seed() {
    let wind = |seed, period: usize| {
        let mut w = Wind::new(Gusts::STRONG, seed).unwrap();
        let all: Vec<_> = (0..60_000_000).step_by(period).map(|t| w.at(t)).collect();
        all.into_iter().step_by(5_000 / period).collect::<Vec<_>>()
    };
    assert_eq!(wind(3, 2_500), wind(3, 125));
    assert_ne!(wind(3, 2_500), wind(4, 2_500));
}

#[test]
fn continuous_part_has_the_requested_strength_and_memory() {
    let g = Gusts {
        peak: 0.0,
        ..Gusts::STRONG
    };
    let mut w = Wind::new(g, 1).unwrap();
    let n = 2_000_000; // 10 000 s, so about 5 000 independent values
    let x: Vec<_> = (0..n).map(|k| w.at(k * 5_000)).collect();
    for (axis, rms) in g.rms.into_iter().enumerate() {
        let mean = |f: &dyn Fn(usize) -> f64, n| (0..n).map(f).sum::<f64>() / n as f64;
        let n = n as usize;
        let variance = mean(&|k| x[k][axis].powi(2), n);
        // One time constant later, 1/e of the correlation must be left.
        let later = mean(&|k| x[k][axis] * x[k + 200][axis], n - 200) / variance;
        assert!((variance.sqrt() / rms - 1.0).abs() < 0.05);
        assert!((later - (-1.0_f64).exp()).abs() < 0.05, "{later}");
    }
}

/// Single gusts alone: they stay under the peak, reach half of it, and leave calm air between.
#[test]
fn single_gusts() {
    let g = Gusts {
        rms: [0.0; 3],
        ..Gusts::STRONG
    };
    let mut w = Wind::new(g, 1).unwrap();
    let speed: Vec<_> = (0..12_000)
        .map(|k| w.at(k * 5_000))
        .map(|[x, y, _]| x.hypot(y))
        .collect();
    let top = speed.iter().fold(0.0, |a: f64, b| a.max(*b));
    assert!((0.5 * g.peak - 0.01..=g.peak).contains(&top), "{top}");
    let calm = speed.iter().filter(|x| **x == 0.0).count() as f64 / 12_000.0;
    assert!((0.6..0.95).contains(&calm), "{calm}");
}

/// Level drone, thrust equal to weight, wind step W: v = W (1 - exp(-t k / m)).
#[test]
fn step_of_wind_gives_the_exact_drift() {
    for p in TOUS {
        let start = Etat::stationnaire(p, 100.0, [0.0; 3]);
        let mut d = Dynamique::new(ParamsPhysique::nominal(p), start, 0.0025).unwrap();
        d.set_wind([4.0, -2.0, 0.0]).unwrap();
        let tau = p.masse_totale_kg / p.trainee_lineaire_n_s_m;
        for k in 1..=24_000 {
            d.pas([p.commande_equilibre(); 4]).unwrap();
            let part = 1.0 - (-0.0025 * f64::from(k) / tau).exp();
            let v = d.etat().vitesse;
            assert!((v[0] - 4.0 * part).abs() < 1e-9 && (v[1] + 2.0 * part).abs() < 1e-9);
            assert!(v[2].abs() < 1e-9);
            // The accelerometer sees the drag of the air speed that is left.
            assert!((d.force()[0] - 4.0 * (1.0 - part) / tau).abs() < 1e-9);
        }
    }
}

#[test]
fn invalid_gusts_are_refused() {
    for g in [
        Gusts {
            tau_s: 0.0,
            ..Gusts::STRONG
        },
        Gusts::STRONG.scaled(-1.0),
        Gusts::STRONG.scaled(f64::NAN),
    ] {
        assert_eq!(Wind::new(g, 1).err(), Some(Erreur::Parametre));
    }
    let start = Etat::default();
    let mut d = Dynamique::new(ParamsPhysique::nominal(TOUS[0]), start, 0.01).unwrap();
    assert!(d.set_wind([f64::INFINITY, 0.0, 0.0]).is_err());
}
