//! Regression tests for issue 273:
//! 1. Contest seeds and low-battery charges for `grand-drone` and `petit-drone` match
//!    values recorded from `origin/main` (commit 7c3763e99e1c06356ec11fe285dd79d587c1f20b),
//!    and stay independent of `TOUS` ordering.
//! 2. `evaluate_rule` uses the provided drone names, never hardcoded `TOUS[1]`.
use contest::{
    fleets::{Attack, FlightSpec, Group, ATTACK_BASE, TRAIN_BASE},
    stats::{evaluate_rule, DroneAttackResults, DroneGroupResults, PairedCi},
};
use simu::params::ParamsDrone;

#[test]
fn real_drone_contest_seeds_match_origin_main() {
    let grand = ParamsDrone::par_nom("grand-drone").expect("grand-drone");
    let petit = ParamsDrone::par_nom("petit-drone").expect("petit-drone");

    let g_gust = FlightSpec::sample(grand, TRAIN_BASE, Group::Gust, 7, 2000);
    let g_low = FlightSpec::sample(grand, TRAIN_BASE, Group::LowBat, 7, 2000);
    let g_atk = FlightSpec::attack(grand, ATTACK_BASE, Attack::Thrust2x, 3, 2000);
    assert_eq!(g_gust.essai.graine, 0x2616_edf2_817b_47bf);
    assert_eq!(g_low.essai.graine, 0xef0f_f819_1c1d_016e);
    assert_eq!(
        g_low.essai.power.unwrap().charge.to_bits(),
        0x3fe9_ad15_7497_1dd2
    );
    assert_eq!(g_atk.essai.graine, 0x8988_8435_dcde_df1b);

    let p_gust = FlightSpec::sample(petit, TRAIN_BASE, Group::Gust, 7, 2000);
    let p_low = FlightSpec::sample(petit, TRAIN_BASE, Group::LowBat, 7, 2000);
    let p_atk = FlightSpec::attack(petit, ATTACK_BASE, Attack::Thrust2x, 3, 2000);
    assert_eq!(p_gust.essai.graine, 0x01e1_5bb9_c01c_abd7);
    assert_eq!(p_low.essai.graine, 0xacbc_8809_8abc_6961);
    assert_eq!(
        p_low.essai.power.unwrap().charge.to_bits(),
        0x3feb_0bbd_cd2b_4ec5
    );
    assert_eq!(p_atk.essai.graine, 0x6db6_f3be_2a1d_cd1a);
}

#[test]
fn evaluate_rule_reports_explicit_drone_names() {
    let empty_g = [DroneGroupResults::default(), DroneGroupResults::default()];
    let empty_a = [DroneAttackResults::default(), DroneAttackResults::default()];
    let failing_ci = [
        PairedCi {
            ci_hi: 0.0,
            ..PairedCi::default()
        },
        PairedCi {
            ci_hi: 0.0,
            ..PairedCi::default()
        },
    ];
    let verdict = evaluate_rule(
        ["alpha-drone", "omega-drone"],
        &empty_g,
        &empty_g,
        None,
        &empty_g,
        &empty_g,
        &empty_a,
        &empty_a,
        &failing_ci,
        Some(10_000.0),
    );
    assert!(!verdict.kept);
    assert!(verdict.reasons.iter().any(|r| r.contains("alpha-drone")));
    assert!(verdict.reasons.iter().any(|r| r.contains("omega-drone")));
}
