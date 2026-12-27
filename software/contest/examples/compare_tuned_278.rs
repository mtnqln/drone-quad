//! Compare active `Present` kernel vs refused `PresentTuned` gains (issue 278 / contest Round 3)
//! on tuning seeds only (`base = 1_390_000`), using both the corrected halfway step delay and
//! the legacy `delay_old_ms` measure. Simulation only.

use contest::{
    fleets::{FlightSpec, Group},
    present::CascadeGains,
    sim::{run_fleet, ControllerKind},
    stats::{composite_bootstrap_real, composite_score_point_real, DroneGroupResults},
};
use simu::params::ParamsDrone;
use simu::params_generes::{GRAND_DRONE, PETIT_DRONE};

const TUNE_BASE: u64 = 1_390_000;

fn tuned_gains(drone: &ParamsDrone) -> CascadeGains {
    if drone.nom == "grand-drone" {
        CascadeGains {
            angle_kp: 3.45,
            kp: 0.16,
            ki: 0.28,
            kd: 0.0019,
            yaw_kp: 0.72,
            yaw_ki: 0.35,
            d_clamp: 0.065,
        }
    } else {
        CascadeGains {
            angle_kp: 3.05,
            kp: 0.16,
            ki: 0.28,
            kd: 0.0016,
            yaw_kp: 0.85,
            yaw_ki: 0.35,
            d_clamp: 0.065,
        }
    }
}

fn with_old_delay(res: &DroneGroupResults) -> DroneGroupResults {
    let mut out = res.clone();
    for g in &mut out.by_group {
        for r in g {
            r.delay_ms = r.delay_old_ms;
        }
    }
    out
}

fn main() {
    println!("# Issue 278 Comparison: Present vs PresentTuned (tuning base {TUNE_BASE}, simulation only)\n");
    println!("| Drone | Hz | n/grp | Controller | S_real (new) | 95% CI vs P | S_real (old) | 95% CI old vs P | gust (°) | delay (ms) | delay_old (ms) | over (%) | wob_real | weak (°) | low_bat (°) | knock (°) | late (°) | dU/ms | crashes |");
    println!("|---|---:|---:|---|---:|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|");

    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        for (hz, per_group) in [(1000u32, 24u64), (2000, 24), (8000, 12)] {
            let specs = FlightSpec::fleet(drone, TUNE_BASE, &Group::ALL, per_group, hz);
            let p_res = DroneGroupResults::from_flat(
                &Group::ALL,
                per_group as usize,
                run_fleet(&specs, ControllerKind::Present, hz, 5),
            );
            let pt_res = DroneGroupResults::from_flat(
                &Group::ALL,
                per_group as usize,
                run_fleet(
                    &specs,
                    ControllerKind::PresentTuned(tuned_gains(drone)),
                    hz,
                    5,
                ),
            );

            let p_old = with_old_delay(&p_res);
            let pt_old = with_old_delay(&pt_res);
            let seed =
                TUNE_BASE ^ (u64::from(hz) << 8) ^ if drone.nom == "grand-drone" { 1 } else { 2 };

            let s_new = composite_score_point_real(&pt_res, &p_res);
            let ci_new = composite_bootstrap_real(&pt_res, &p_res, seed);
            let s_old = composite_score_point_real(&pt_old, &p_old);
            let ci_old = composite_bootstrap_real(&pt_old, &p_old, seed);

            for (label, r, sn, cin, so, cio) in [
                (
                    "Present",
                    &p_res,
                    1.0,
                    "baseline".to_string(),
                    1.0,
                    "baseline".to_string(),
                ),
                (
                    "PresentTuned",
                    &pt_res,
                    s_new,
                    format!(
                        "{:+.2}% [{:+.2}, {:+.2}]",
                        ci_new.rel_pct, ci_new.ci_lo, ci_new.ci_hi
                    ),
                    s_old,
                    format!(
                        "{:+.2}% [{:+.2}, {:+.2}]",
                        ci_old.rel_pct, ci_old.ci_lo, ci_old.ci_hi
                    ),
                ),
            ] {
                println!(
                    "| {} | {} | {} | {} | {:.4} | {} | {:.4} | {} | {:.3} | {:.2} | {:.2} | {:.2} | {:.4} | {:.2} | {:.2} | {:.2} | {:.2} | {:.2} | {} |",
                    drone.nom,
                    hz,
                    per_group,
                    label,
                    sn,
                    cin,
                    so,
                    cio,
                    r.mean_gust_err(),
                    r.mean_delay_ms(),
                    r.mean_delay_old_ms(),
                    r.mean_overshoot_pct(),
                    r.mean_wobble_real(),
                    r.mean_angle_err(Group::WeakMotor),
                    r.mean_angle_err(Group::LowBat),
                    r.mean_angle_err(Group::Knock),
                    r.mean_angle_err(Group::LateRead),
                    r.mean_motor_act(),
                    r.total_crashes(),
                );
            }
            let ord_old = if s_old < 1.0 {
                "PresentTuned < Present"
            } else {
                "Present <= PresentTuned"
            };
            let ord_new = if s_new < 1.0 {
                "PresentTuned < Present"
            } else {
                "Present <= PresentTuned"
            };
            let changed = if (s_old < 1.0) == (s_new < 1.0) {
                "NO"
            } else {
                "YES"
            };
            eprintln!(
                "{:11} {hz:4} Hz: old={s_old:.4} ({ord_old}) -> new={s_new:.4} ({ord_new}) | order changed: {changed}",
                drone.nom
            );
        }
    }
}
