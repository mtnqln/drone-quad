//! Backtest of the old Python tests, map.md section 2 (ia) and 3 (simulation):
//! rows 29, 30, 31 (diagnosis), 33, 35, 36, 37 (physics), 40 (sensors), 44 (scenarios).
//! Each test names its row and keeps the old limits. Simple English in code and comments.
use simu::{
    alea::Alea,
    boucle::{simuler, Essai},
    controleur::Fixe,
    diagnostic::{analyser, pic_spectral, Statut},
    modele::{Dynamique, Erreur, Etat, ParamsPhysique},
    params_generes::{SIGNES_LACET, SIGNES_ROULIS, SIGNES_TANGAGE, TOUS},
    pilote::Pilote,
    scenarios,
};

/// A pure sine, like `_generer_sinus` of ia/test_ia.py without its noise.
fn sine(freq_hz: f64, fs_hz: f64, n: usize, amplitude: f64) -> Vec<f64> {
    (0..n)
        .map(|i| amplitude * (std::f64::consts::TAU * freq_hz * i as f64 / fs_hz).sin())
        .collect()
}

/// Row 29, old test `test_pic_decale_74_hz_dans_tolerance_15_pct` (ia/test_ia.py:347).
/// Old limits: status "decalage_detecte", pic and filter within 1.0 Hz of 74, update required,
/// tolerance band == (57.8, 78.2) at places=2 around the 68 Hz mode.
/// The Rust `Diagnostic` has no band field and no recommendation string (only the label is
/// lost), so the band is tested through the public `analyser`: a peak 0.1 Hz inside each
/// endpoint must classify `DecalageDetecte`, 0.1 Hz outside `HorsToleranceModele` (the field
/// itself, precise to 0.005 Hz, does not exist in Rust).
#[test]
fn row29_tolerance_band_at_the_limits() {
    let p = TOUS[0]; // grand-drone, mode 68 Hz, band [57.8, 78.2] as in the old test.
    let mode = p.premier_mode_vibration_hz;
    assert_eq!(mode, 68.0);
    let (low, high) = (mode * 0.85, mode * 1.15);
    assert!((low - 57.8).abs() < 5e-3 && (high - 78.2).abs() < 5e-3);
    // Measured peak of a pure sine is within 0.012 Hz of its frequency (see println), so a
    // 0.1 Hz bracket around each endpoint classifies without ambiguity.
    for (f, expected) in [
        (low + 0.1, Statut::DecalageDetecte),
        (low - 0.1, Statut::HorsToleranceModele),
        (high - 0.1, Statut::DecalageDetecte),
        (high + 0.1, Statut::HorsToleranceModele),
    ] {
        let d = analyser(p, &sine(f, 500.0, 1000, 0.5), 500.0).unwrap();
        println!("row29 f={f} pic={:?} status={:?}", d.frequence_hz, d.statut);
        assert_eq!(d.statut, expected, "f={f}");
        let pic = d.frequence_hz.unwrap();
        assert!((pic - f).abs() <= 1.0, "pic {pic} vs {f}");
        assert!(d.changer_filtre);
    }
    // The 74 Hz case of the old test, same limits (delta 1.0 on pic and filter).
    let d = analyser(p, &sine(74.0, 500.0, 1000, 0.5), 500.0).unwrap();
    assert_eq!(d.statut, Statut::DecalageDetecte);
    assert!((d.frequence_hz.unwrap() - 74.0).abs() <= 1.0);
    assert!((d.filtre_conseille_hz.unwrap() - 74.0).abs() <= 1.0);
    assert!(d.changer_filtre);
}

/// Row 30, old test `test_signal_calme_sans_fausse_alerte` (ia/test_ia.py:364).
/// Old limits: low noise (gauss 0.005 x 1000, fs 500) -> "signal_calme", no pic, no filter,
/// no update; flat zeros x 256 -> "signal_calme".
#[test]
fn row30_quiet_signal_no_false_alarm() {
    let p = TOUS[0];
    // Flat zeros, the case the map says was only asserted as `is_some()` before.
    let d = analyser(p, &[0.0; 256], 500.0).unwrap();
    println!(
        "row30 flat: {:?} amp={} ratio={}",
        d.statut, d.amplitude, d.rapport
    );
    assert_eq!(d.statut, Statut::SignalCalme);
    assert_eq!(d.frequence_hz, None);
    assert_eq!(d.filtre_conseille_hz, None);
    assert!(!d.changer_filtre);
    // Low noise: standard gaussian draws of `Alea` scaled to the old 0.005 std.
    let mut alea = Alea::new(123);
    let noise: Vec<f64> = (0..167)
        .flat_map(|_| {
            let [g, a] = alea.bruit();
            g.into_iter().chain(a)
        })
        .take(1000)
        .map(|v| 0.005 * v)
        .collect();
    let d = analyser(p, &noise, 500.0).unwrap();
    println!(
        "row30 noise: {:?} amp={} ratio={}",
        d.statut, d.amplitude, d.rapport
    );
    assert_eq!(d.statut, Statut::SignalCalme);
    assert_eq!(d.frequence_hz, None);
    assert_eq!(d.filtre_conseille_hz, None);
    assert!(!d.changer_filtre);
}

/// Row 31, old test `test_rejet_entrees_invalides` (ia/test_ia.py:378).
/// Old limits: ValueError for a 10-sample signal, fs in (0, -100, NaN, +Inf),
/// NaN at index 42, +Inf at index 10. Rust answers `None` instead of raising.
#[test]
fn row31_rejects_invalid_inputs() {
    let p = TOUS[0];
    let ok = [0.0; 256];
    assert!(analyser(p, &[0.0; 10], 500.0).is_none(), "10 samples");
    for fs in [0.0, -100.0, f64::NAN, f64::INFINITY] {
        assert!(analyser(p, &ok, fs).is_none(), "fs={fs}");
    }
    let mut nan = ok;
    nan[42] = f64::NAN;
    assert!(analyser(p, &nan, 500.0).is_none(), "NaN at index 42");
    let mut inf = ok;
    inf[10] = f64::INFINITY;
    assert!(analyser(p, &inf, 500.0).is_none(), "Inf at index 10");
}

/// Row 33, old test `test_au_sol_moteurs_coupes_ne_traverse_pas_le_sol`
/// (simulation/test_simulation.py:75). Old limits, per step: 400 steps motors off from the
/// ground -> z == 0, vz == 0, on_ground; free fall from 0.5 m, 600 steps -> z >= 0 every step,
/// ends z == 0 and on_ground. dt = 0.0025 as in the old test.
#[test]
fn row33_ground_rest_and_free_fall() {
    for p in TOUS {
        let mut d = Dynamique::new(ParamsPhysique::nominal(p), Etat::default(), 0.0025).unwrap();
        for _ in 0..400 {
            d.pas([0.0; 4]).unwrap();
            let e = d.etat();
            assert_eq!(e.position[2], 0.0, "{}", p.nom);
            assert_eq!(e.vitesse[2], 0.0, "{}", p.nom);
            assert!(e.au_sol, "{}", p.nom);
        }
        let mut start = Etat::stationnaire(p, 0.5, [0.0; 3]);
        start.poussees = [0.0; 4];
        let mut d = Dynamique::new(ParamsPhysique::nominal(p), start, 0.0025).unwrap();
        for _ in 0..600 {
            d.pas([0.0; 4]).unwrap();
            assert!(d.etat().position[2] >= 0.0, "{}", p.nom);
        }
        assert_eq!(d.etat().position[2], 0.0, "{}", p.nom);
        assert!(d.etat().au_sol, "{}", p.nom);
    }
}

/// Row 35, old test `test_signes_physiques_coherents_moteurs_quad_x`
/// (simulation/test_simulation.py:133). Old limits: sign tables [-1,-1,+1,+1], [+1,-1,+1,-1],
/// [+1,-1,-1,+1]; 20 steps of +/-0.05 around equilibrium at dt 0.0025 -> own axis rate > 0,
/// cross axes == 0 at places=6 (here |x| < 5e-7).
#[test]
fn row35_quad_x_signs_and_zero_cross_axes() {
    assert_eq!(SIGNES_ROULIS, [-1.0, -1.0, 1.0, 1.0]);
    assert_eq!(SIGNES_TANGAGE, [1.0, -1.0, 1.0, -1.0]);
    assert_eq!(SIGNES_LACET, [1.0, -1.0, -1.0, 1.0]);
    const DELTA: f64 = 0.05;
    for p in TOUS {
        let eq = p.commande_equilibre();
        let start = Etat::stationnaire(p, 2.0, [0.0; 3]);
        for (axis, commands) in [
            (0, [eq - DELTA, eq - DELTA, eq + DELTA, eq + DELTA]),
            (1, [eq + DELTA, eq - DELTA, eq + DELTA, eq - DELTA]),
            (2, [eq + DELTA, eq - DELTA, eq - DELTA, eq + DELTA]),
        ] {
            let mut d = Dynamique::new(ParamsPhysique::nominal(p), start, 0.0025).unwrap();
            for _ in 0..20 {
                d.pas(commands).unwrap();
            }
            let o = d.etat().omega;
            println!("row35 {} axis {axis} omega={o:?}", p.nom);
            assert!(o[axis] > 0.0, "{} axis {axis} {o:?}", p.nom);
            for other in 0..3 {
                if other != axis {
                    assert!(
                        o[other].abs() < 5e-7,
                        "{} axis {axis} cross {other} {o:?}",
                        p.nom
                    );
                }
            }
        }
    }
}

/// Row 36, old test `test_entrees_invalides_levent_value_error`
/// (simulation/test_simulation.py:168). Old limits: ValueError for dt in
/// (0, -0.0025, NaN, +Inf, -Inf) and for commands (-0.01 at M1), (1.01 at M2),
/// (NaN at M3), (+Inf at M4). Rust fixes dt at construction and answers `Err`.
/// The old 3-tuple command has no Rust equivalent: a wrong length is a compile error.
#[test]
fn row36_invalid_inputs_refused() {
    for p in TOUS {
        let good = ParamsPhysique::nominal(p);
        let e = Etat::default();
        for dt in [0.0, -0.0025, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                Dynamique::new(good, e, dt).err(),
                Some(Erreur::Parametre),
                "{dt}"
            );
        }
        let mut d = Dynamique::new(good, e, 0.0025).unwrap();
        let before = *d.etat();
        for (i, c) in [(0, -0.01_f64), (1, 1.01), (2, f64::NAN), (3, f64::INFINITY)] {
            let mut cmd = [0.0; 4];
            cmd[i] = c;
            assert_eq!(d.pas(cmd), Err(Erreur::Commande), "motor {i}");
        }
        assert_eq!(*d.etat(), before, "{}", p.nom);
    }
}

/// Row 37, old test `test_limite_structurale_poussee_max_chassis`
/// (simulation/test_simulation.py:187). Old limits: full throttle 200 steps at dt 0.0025 from
/// 2 m -> every thrust <= poussee_max_chassis_N; with the motor overridden to 20 N (above the
/// 12 N chassis) -> every thrust <= 12 + 1e-12 and max == 12 at places=3 (here < 5e-4).
#[test]
fn row37_strict_saturation_at_chassis_limit() {
    for p in TOUS {
        let mut start = Etat::stationnaire(p, 2.0, [0.0; 3]);
        start.poussees = [0.0; 4];
        let mut d = Dynamique::new(ParamsPhysique::nominal(p), start, 0.0025).unwrap();
        for _ in 0..200 {
            d.pas([1.0; 4]).unwrap();
            assert!(
                d.etat()
                    .poussees
                    .iter()
                    .all(|f| *f <= p.poussee_max_chassis_n),
                "{}",
                p.nom
            );
        }
        let mut oversized = ParamsPhysique::nominal(p);
        oversized.poussee_max_moteur = 20.0;
        let mut d = Dynamique::new(oversized, start, 0.0025).unwrap();
        for _ in 0..200 {
            d.pas([1.0; 4]).unwrap();
            assert!(
                d.etat()
                    .poussees
                    .iter()
                    .all(|f| *f <= p.poussee_max_chassis_n + 1e-12),
                "{}",
                p.nom
            );
        }
        let max = d.etat().poussees.iter().copied().fold(0.0_f64, f64::max);
        println!(
            "row37 {} max={max} chassis={}",
            p.nom, p.poussee_max_chassis_n
        );
        assert!(
            (max - p.poussee_max_chassis_n).abs() < 5e-4,
            "{} max={max}",
            p.nom
        );
    }
}

/// Row 40, old test `test_vibration_structurale_detectable_fft_nominale_et_decalee`
/// (simulation/test_simulation.py:259). Old limits: for a relative shift of (0.0, -0.12, +0.12),
/// seed 77, 800 samples at 400 Hz -> FFT pic within 1.0 Hz of the shifted mode and snr > 20.
/// The samples come from the loop (hover at equilibrium), gyro x axis as in the old test.
#[test]
fn row40_fft_vibration_nominal_and_shifted() {
    for p in TOUS {
        let eq = p.commande_equilibre();
        for shift in [0.0, -0.12, 0.12] {
            let f_expected = p.premier_mode_vibration_hz * (1.0 + shift);
            let mut trial = Essai::new(p, Etat::stationnaire(p, 2.0, [0.0; 3]), 2_000_000, 77);
            trial.capteurs.frequence_vibration_hz = f_expected;
            let mut gyro = Vec::new();
            let pilot = Pilote::new(p, None);
            simuler(&trial, 400, &mut Fixe([eq; 4]), &pilot, None, |t| {
                gyro.push(t.imu.gyro[0]);
            })
            .unwrap();
            assert_eq!(gyro.len(), 800);
            let (f, ratio) = pic_spectral(&gyro, 400.0).unwrap();
            println!(
                "row40 {} shift={shift} f={f} expected={f_expected} snr={ratio}",
                p.nom
            );
            assert!((f - f_expected).abs() <= 1.0, "{} f={f}", p.nom);
            assert!(ratio > 20.0, "{} snr={ratio}", p.nom);
        }
    }
}

/// Row 44, old test `test_executer_scenarios_physique_tous_reussis`
/// (simulation/test_simulation.py:438). Old limits: at least 5 results, all `reussi`;
/// every input status in (hypothese, calcule, exigence, mesure, a_definir) and never "mesure".
/// The Rust `Scenario` has no parametres/statuts_entrees fields (row 42, obsolete); the
/// provenance lives in `ParamsDrone.statuts`, tested here.
#[test]
fn row44_scenarios_pass_and_statuses_never_measured() {
    for p in TOUS {
        let results = scenarios::physiques(p).unwrap();
        assert!(results.len() >= 5, "{}", p.nom);
        for s in &results {
            assert!(s.reussi, "{} {} {:?}", p.nom, s.nom, s.observe);
        }
        assert!(!p.statuts.is_empty(), "{}", p.nom);
        for &(key, status) in p.statuts {
            assert!(
                ["hypothese", "calcule", "exigence", "mesure", "a_definir"].contains(&status),
                "{key}={status}"
            );
            assert_ne!(status, "mesure", "{key} declared measured in V1");
        }
    }
}
