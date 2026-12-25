//! Determinism across thread counts (`--jobs`), bit-exact replay hashes, and CLI flag checks.
use simu::{
    campagne::{campaign, jouer, play_gusts, Resultat},
    effects::Gusts,
    params_generes::{GRAND_DRONE, PETIT_DRONE, TOUS},
    study::{worst_jobs, Case},
};
use std::process::Command;

fn mix(h: &mut u64, v: u64) {
    *h ^= v;
    *h = h.wrapping_mul(0x1000_0000_01b3);
}

fn hash_results(rs: &[Resultat]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for r in rs {
        mix(&mut h, r.graine);
        mix(&mut h, r.incident as u64);
        mix(
            &mut h,
            r.echec.map_or(u64::MAX, |e| format!("{e:?}").len() as u64),
        );
        if let Ok(b) = r.bilan {
            for x in b.fin.position {
                mix(&mut h, x.to_bits());
            }
            for x in b.fin.vitesse {
                mix(&mut h, x.to_bits());
            }
            for x in b.fin.q {
                mix(&mut h, x.to_bits());
            }
            for x in b.fin.omega {
                mix(&mut h, x.to_bits());
            }
            for x in b.fin.poussees {
                mix(&mut h, x.to_bits());
            }
            mix(&mut h, b.fin.au_sol as u64);
            mix(&mut h, b.mode as u64);
            mix(&mut h, b.descente_us.unwrap_or(u64::MAX));
            mix(&mut h, b.coupure_us.unwrap_or(u64::MAX));
            mix(&mut h, b.arret_us.unwrap_or(u64::MAX));
            mix(&mut h, b.inclinaison_max.to_bits());
            mix(&mut h, b.erreur_angle_max.to_bits());
            mix(&mut h, b.agitation.to_bits());
            mix(&mut h, b.ecart_moteurs.to_bits());
            mix(&mut h, b.saturation.to_bits());
            mix(&mut h, b.saturated_s.to_bits());
            mix(&mut h, b.altitude_max.to_bits());
            mix(&mut h, b.montee_sans_radio.to_bits());
            mix(&mut h, b.impact.map_or(u64::MAX, f64::to_bits));
            mix(&mut h, b.aide_suivie as u64);
            mix(&mut h, b.moteurs_apres_arret as u64);
            mix(&mut h, b.commande_invalide as u64);
        }
    }
    h
}

/// Exact fingerprints captured on the unmodified simulator before issue 184 changes.
#[test]
fn baseline_bit_exact_hashes() {
    let expected = [
        (
            &GRAND_DRONE,
            400,
            0x9f36_3158_0b25_aeb6u64,
            0xb523_f61a_9abf_47e3u64,
        ),
        (
            &GRAND_DRONE,
            8000,
            0x5461_8dd1_2c04_c3a1u64,
            0xfe1d_a7ad_15da_3f08u64,
        ),
        (
            &PETIT_DRONE,
            400,
            0x474c_60e7_cc75_39e9u64,
            0xf118_92ea_e6ef_3748u64,
        ),
        (
            &PETIT_DRONE,
            8000,
            0xf45f_12df_37ff_2056u64,
            0xfc50_1ebe_1a5a_dd68u64,
        ),
    ];
    for (drone, hz, h_camp, h_gusts) in expected {
        let rc = campaign(drone, hz, 1, 64, 1, jouer);
        let rg = campaign(drone, hz, 1, 64, 1, play_gusts);
        assert_eq!(hash_results(&rc), h_camp, "{} {hz} Hz campagne", drone.nom);
        assert_eq!(hash_results(&rg), h_gusts, "{} {hz} Hz gusts", drone.nom);
    }
}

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
