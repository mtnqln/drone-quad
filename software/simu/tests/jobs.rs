//! Determinism across thread counts (`--jobs`) and CLI flag checks.
use simu::{
    campagne::{campaign, jouer, play_gusts},
    effects::Gusts,
    params_generes::{GRAND_DRONE, PETIT_DRONE, TOUS},
    study::{worst_jobs, Case},
};
use std::process::Command;

#[test]
fn identical_across_thread_counts() {
    for drone in TOUS {
        let rc1 = campaign(drone, 400, 1, 64, 1, jouer);
        let rg1 = campaign(drone, 400, 1, 64, 1, play_gusts);
        for jobs in [2, 4] {
            assert_eq!(rc1, campaign(drone, 400, 1, 64, jobs, jouer));
            assert_eq!(rg1, campaign(drone, 400, 1, 64, jobs, play_gusts));
        }
    }

    let case = Case {
        drone: &PETIT_DRONE,
        hz: 400,
        held: false,
        wind: 3.0,
        gusts: Some(Gusts::STRONG),
        power: None,
        bias: 0.0,
    };
    let w1 = worst_jobs(&case, 8, 1);
    for jobs in [2, 4] {
        let w = worst_jobs(&case, 8, jobs);
        assert_eq!(w.tilt, w1.tilt);
        assert_eq!(w.error, w1.error);
        assert_eq!(w.saturated_s, w1.saturated_s);
        assert_eq!(w.lost, w1.lost);
    }
}

#[test]
fn cli_jobs_validation() {
    let bin = env!("CARGO_BIN_EXE_simu");
    for bad in [
        &["campagne", "10", "--jobs", "0"][..],
        &["campagne", "10", "--jobs=0"][..],
        &["campagne", "10", "--jobs", "abc"][..],
        &["campagne", "10", "--jobs"][..],
    ] {
        let status = Command::new(bin).args(bad).status().unwrap();
        assert_eq!(status.code(), Some(2), "expected exit 2 for {bad:?}");
    }
    let ok1 = Command::new(bin)
        .args(["campagne", "16", "1", "--jobs", "1"])
        .status()
        .unwrap();
    let ok2 = Command::new(bin)
        .args(["campagne", "16", "1", "--jobs=2"])
        .status()
        .unwrap();
    assert!(ok1.success() && ok2.success());
}

#[test]
fn non_multiple_radio_period_matches_lcm() {
    use simu::{
        boucle::{simuler, Essai},
        controleur::Fixe,
        modele::Etat,
        pilote::Pilote,
    };
    let p = &GRAND_DRONE;
    let mut e = Essai::new(p, Etat::stationnaire(p, 2.0, [0.0; 3]), 40_000, 1);
    e.periode_us = 3_000;
    let pilote = Pilote::new(p, None);
    let mut fresh_dates = Vec::new();
    simuler(&e, 400, &mut Fixe([0.0; 4]), &pilote, None, |t| {
        if t.radio.date_us == t.t_us {
            fresh_dates.push(t.t_us);
        }
    })
    .unwrap();
    assert_eq!(fresh_dates, vec![0, 15_000, 30_000]);
}
