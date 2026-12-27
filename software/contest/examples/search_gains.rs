//! Wider gain search (equal budget, safety-gated on `choose`) and once-used final evaluation.
//!
//! Usage:
//!   search_gains tune [--jobs N]
//!   search_gains final --grand a,b,c,d,e,f --petit a,b,c,d,e,f \
//!     --classic-grand ... --classic-petit ... [--jobs N]
//!
//! `--mode tune` touches ONLY `TRAIN_BASE` and `CHOOSE_BASE` (never `FINAL2_*`).

use contest::{
    classic::ClassicParams,
    fleets::{
        Attack, FlightSpec, Group, ATTACK2_BASE, ATTACK3_BASE, CHOOSE_BASE, FINAL2_8K_BASE,
        FINAL2_BASE, FINAL3_8K_BASE, FINAL3_BASE, SAFETY2_BASE, SAFETY3_BASE, TRAIN_BASE,
    },
    present::CascadeGains,
    safety_gate::{
        choose_safety_ok, full_safety_check, midair_prop_loss_ok, night_review_descent,
        to_vol_gains, vols_margins_ok,
    },
    sim::{run_fleet, ControllerKind},
    stats::{
        composite_bootstrap_real, composite_ratio_bootstrap_real, composite_score_point_real,
        DroneAttackResults, DroneGroupResults, PairedCi,
    },
};
use simu::boucle::RETARD_MAX;
use simu::effects::{Battery as SimBattery, Wind as SimWind};
use simu::params::ParamsDrone;
use simu::params_generes::{GRAND_DRONE, PETIT_DRONE};
use std::process::Command;

/// Exact zero-tilt 1D physics oracle following `Pilote`'s exact throttle command `[0.10, 0.75]`.
/// Returns `true` if it hits the ground (`z <= 0.0`).
fn oracle_075_impacts(spec: &FlightSpec, hz: u32) -> bool {
    let e = &spec.essai;
    let p = e.physique;
    let dt = 1.0 / f64::from(hz);
    let periode = u64::from(1_000_000 / hz);
    let radio_periode = e.periode_us.max(periode);
    let f_max = p.poussee_max_moteur.min(p.poussee_max_chassis);
    let g = 9.81_f64;
    let r_up = if p.tau_moteur == 0.0 {
        1.0
    } else {
        1.0 - (-dt / p.tau_moteur).exp()
    };
    let r_dn = if p.tau_moteur == 0.0 {
        1.0
    } else {
        let tau = if p.effects.slow_brake {
            2.0 * p.tau_moteur
        } else {
            p.tau_moteur
        };
        1.0 - (-dt / tau).exp()
    };
    let mut z = e.depart.position[2];
    let mut vz = e.depart.vitesse[2];
    let mut f = e.depart.poussees;
    let mut attente = [[0.0; 4]; RETARD_MAX + 1];
    let mut wind = e.gusts.map(|gg| SimWind::new(gg, e.graine).unwrap());
    let mut bat = e.power.map(|pw| SimBattery::new(pw).unwrap());
    let mut trame = spec.pilote.trame(0, &e.depart);
    let mut next_radio_us = 0u64;
    let full_thrust = 4.0 * f_max;
    for k in 0..(e.duree_us / periode) {
        let t_us = k * periode;
        if t_us == next_radio_us {
            next_radio_us += radio_periode;
            let mut st = e.depart;
            st.position[2] = z;
            st.vitesse[2] = vz;
            trame = spec.pilote.trame(t_us, &st);
        }
        let u = trame.gaz;
        let i = k as usize % (RETARD_MAX + 1);
        attente[i] = [u; 4];
        let mut cmd = attente[(i + RETARD_MAX + 1 - e.retard) % (RETARD_MAX + 1)];
        let wind_z = wind
            .as_mut()
            .map_or(p.vent[2], |w| p.vent[2] + w.at(t_us)[2]);
        let thrust_sum = f[0] + f[1] + f[2] + f[3];
        if let Some(b) = &mut bat {
            cmd = b.step(cmd, thrust_sum / full_thrust, dt);
        }
        for m in 0..4 {
            let cible = (cmd[m] * f_max * p.facteurs[m]).clamp(0.0, p.poussee_max_chassis);
            let r = if p.effects.slow_brake && cible < f[m] {
                r_dn
            } else {
                r_up
            };
            f[m] += r * (cible - f[m]);
        }
        let gain = {
            let mut gl = 1.0;
            if p.effects.ground {
                gl += 0.15 * (1.0 - z / (2.0 * p.bras)).clamp(0.0, 1.0);
            }
            if p.effects.wash {
                let descent = wind_z - vz;
                gl *= 1.0 - 0.25 * ((descent - 2.0) / 3.0).clamp(0.0, 1.0);
            }
            gl
        };
        let t_tot = gain * (f[0] + f[1] + f[2] + f[3]);
        let az = (t_tot - p.trainee * (vz - wind_z)) / p.masse - g;
        vz += az * dt;
        z += vz * dt;
        if z <= 0.0 && k > 0 {
            return true;
        }
    }
    false
}

const N_QUASI: usize = 48;
const N_REFINE: usize = 48;
const TOP_K_CHOOSE: usize = 12;

fn lerp(lo: f32, hi: f32, u: f64) -> f32 {
    let t = u.clamp(0.0, 1.0) as f32;
    lo + (hi - lo) * t
}

fn quasi_sample(dim: usize, idx: usize) -> Vec<f64> {
    let d = dim.max(1) as i32;
    let mut g = 1.5_f64;
    for _ in 0..30 {
        let f = g.powi(d + 1) - g - 1.0;
        let df = f64::from(d + 1) * g.powi(d) - 1.0;
        g -= f / df;
    }
    let n = (idx + 1) as f64;
    (0..dim)
        .map(|j| (0.5 + n * g.powi(-(j as i32 + 1))).fract())
        .collect()
}

fn quantize_key(u: &[f64]) -> Vec<i32> {
    u.iter()
        .map(|x| (x.clamp(0.0, 1.0) * 100.0).round() as i32)
        .collect()
}

/// Wider box for `PresentTuned` (same PID limits applied to `Classic`).
fn cascade_wide(u: &[f64]) -> CascadeGains {
    CascadeGains {
        angle_kp: lerp(1.5, 16.0, u[0]),
        kp: lerp(0.04, 0.55, u[1]),
        ki: lerp(0.005, 0.45, u[2]),
        kd: lerp(0.0001, 0.008, u[3]),
        yaw_kp: lerp(0.10, 1.00, u[4]),
        yaw_ki: lerp(0.005, 0.35, u[5]),
        d_clamp: 0.065,
    }
}

/// Same wider PID box for `Classic`.
fn classic_wide(u: &[f64]) -> ClassicParams {
    ClassicParams {
        angle_kp: lerp(1.5, 16.0, u[0]),
        kp: lerp(0.04, 0.55, u[1]),
        ki: lerp(0.005, 0.45, u[2]),
        kd: lerp(0.0001, 0.008, u[3]),
        k_ff: lerp(0.0, 0.020, u[4]),
        d_lpf_hz: lerp(20.0, 120.0, u[5]),
        gyro_lpf_hz: lerp(60.0, 180.0, u[6]),
        yaw_kp: lerp(0.10, 1.00, u[7]),
        yaw_ki: lerp(0.005, 0.35, u[8]),
    }
}

/// Physics control effectiveness `(G_rp, G_yaw)` in rad/s^2 per unit command.
fn effectiveness(d: &ParamsDrone) -> (f32, f32) {
    let f_max = d.poussee_max_moteur_n.min(d.poussee_max_chassis_n);
    let g_rp = (4.0 * d.bras_levier_xy_m * f_max / d.inertie_kg_m2[0]) as f32;
    let g_yaw = (4.0 * d.ratio_couple_poussee_m * f_max / d.inertie_kg_m2[2]) as f32;
    (g_rp, g_yaw)
}

/// Physics-scaled formula: base gains at `grand-drone`, scaled by `G_grand / G_drone`.
fn cascade_formula(u: &[f64], drone: &ParamsDrone) -> CascadeGains {
    let base = cascade_wide(u);
    let (grp_ref, gyaw_ref) = effectiveness(&GRAND_DRONE);
    let (grp, gyaw) = effectiveness(drone);
    let s_rp = grp_ref / grp;
    let s_yaw = gyaw_ref / gyaw;
    CascadeGains {
        angle_kp: base.angle_kp,
        kp: (base.kp * s_rp).clamp(0.01, 1.0),
        ki: (base.ki * s_rp).clamp(0.0, 1.0),
        kd: (base.kd * s_rp).clamp(0.0, 0.05),
        yaw_kp: (base.yaw_kp * s_yaw).clamp(0.02, 2.0),
        yaw_ki: (base.yaw_ki * s_yaw).clamp(0.0, 1.0),
        d_clamp: 0.065,
    }
}

fn train_loss(cand: &DroneGroupResults, base: &DroneGroupResults) -> f64 {
    let s = composite_score_point_real(cand, base);
    let crashes = cand.total_crashes() as f64;
    let act_ratio = cand.mean_motor_act() / base.mean_motor_act().max(1e-9);
    s + 10.0 * crashes + 5.0 * (act_ratio - 0.98).max(0.0)
}

fn run_search<F: FnMut(&[f64]) -> f64>(dim: usize, mut eval: F) -> Vec<(Vec<f64>, f64)> {
    let mut evaluated: Vec<(Vec<f64>, f64)> = Vec::with_capacity(N_QUASI + N_REFINE);
    let mut best_u = vec![0.5; dim];
    let mut best_loss = f64::INFINITY;
    for i in 0..N_QUASI {
        let u = quasi_sample(dim, i);
        let loss = eval(&u);
        if loss < best_loss {
            best_loss = loss;
            best_u = u.clone();
        }
        evaluated.push((u, loss));
    }
    let rounds = [0.20_f64, 0.10, 0.05];
    let mut axis = 0usize;
    let mut sign = 1.0_f64;
    for used in 0..N_REFINE {
        let r_idx = (used * rounds.len() / N_REFINE).min(rounds.len() - 1);
        let step = rounds[r_idx];
        let mut cand = best_u.clone();
        cand[axis] = (cand[axis] + sign * step).clamp(0.0, 1.0);
        let loss = eval(&cand);
        if loss < best_loss {
            best_loss = loss;
            best_u = cand.clone();
        }
        evaluated.push((cand, loss));
        if sign > 0.0 {
            sign = -1.0;
        } else {
            sign = 1.0;
            axis = (axis + 1) % dim;
        }
    }
    evaluated.sort_unstable_by(|a, b| a.1.total_cmp(&b.1));
    let mut distinct: Vec<(Vec<f64>, f64)> = Vec::new();
    for (u, loss) in evaluated {
        let key = quantize_key(&u);
        if !distinct.iter().any(|(p, _)| quantize_key(p) == key) {
            distinct.push((u, loss));
            if distinct.len() >= TOP_K_CHOOSE {
                break;
            }
        }
    }
    distinct
}

fn fmt_ci(ci: &PairedCi) -> String {
    format!("{:+.2}% [{:+.2}%, {:+.2}%]", ci.rel_pct, ci.ci_lo, ci.ci_hi)
}

fn fmt_gains(g: CascadeGains) -> String {
    format!(
        "{:.4},{:.4},{:.4},{:.5},{:.4},{:.4}",
        g.angle_kp, g.kp, g.ki, g.kd, g.yaw_kp, g.yaw_ki
    )
}

fn parse_gains(s: &str) -> CascadeGains {
    let v: Vec<f32> = s.split(',').map(|x| x.parse().expect("f32")).collect();
    assert_eq!(v.len(), 6, "expected 6 comma-separated gains");
    CascadeGains {
        angle_kp: v[0],
        kp: v[1],
        ki: v[2],
        kd: v[3],
        yaw_kp: v[4],
        yaw_ki: v[5],
        d_clamp: 0.065,
    }
}

fn parse_classic(s: &str) -> ClassicParams {
    let v: Vec<f32> = s.split(',').map(|x| x.parse().expect("f32")).collect();
    assert_eq!(v.len(), 9, "expected 9 comma-separated classic params");
    ClassicParams {
        angle_kp: v[0],
        kp: v[1],
        ki: v[2],
        kd: v[3],
        k_ff: v[4],
        d_lpf_hz: v[5],
        gyro_lpf_hz: v[6],
        yaw_kp: v[7],
        yaw_ki: v[8],
    }
}

fn fmt_classic(c: ClassicParams) -> String {
    format!(
        "{:.4},{:.4},{:.4},{:.5},{:.5},{:.2},{:.2},{:.4},{:.4}",
        c.angle_kp, c.kp, c.ki, c.kd, c.k_ff, c.d_lpf_hz, c.gyro_lpf_hz, c.yaw_kp, c.yaw_ki
    )
}

fn mode_tune(jobs: usize) {
    let drones = [&GRAND_DRONE, &PETIT_DRONE];
    let train_pg = 16u64;
    let choose_2k_pg = 24u64;
    let choose_8k_pg = 12u64;

    println!("# Wider Gain Search (`TRAIN_BASE` & `CHOOSE_BASE` ONLY, jobs={jobs})");
    println!(
        "train={train_pg}x4 groups ({:?}), choose={choose_2k_pg}x8 @2k + {choose_8k_pg}x8 @8k, budget={N_QUASI}+{N_REFINE}\n",
        Group::TRAIN_REAL
    );

    let train_specs: [Vec<FlightSpec>; 2] = std::array::from_fn(|d| {
        FlightSpec::fleet(drones[d], TRAIN_BASE, &Group::TRAIN_REAL, train_pg, 2000)
    });
    let choose_2k: [Vec<FlightSpec>; 2] = std::array::from_fn(|d| {
        FlightSpec::fleet(drones[d], CHOOSE_BASE, &Group::ALL, choose_2k_pg, 2000)
    });
    let choose_8k: [Vec<FlightSpec>; 2] = std::array::from_fn(|d| {
        FlightSpec::fleet(
            drones[d],
            CHOOSE_BASE ^ 0x8000,
            &Group::ALL,
            choose_8k_pg,
            8000,
        )
    });

    let train_base: [DroneGroupResults; 2] = std::array::from_fn(|d| {
        DroneGroupResults::from_flat(
            &Group::TRAIN_REAL,
            train_pg as usize,
            run_fleet(&train_specs[d], ControllerKind::Present, 2000, jobs),
        )
    });
    let choose_2k_base: [DroneGroupResults; 2] = std::array::from_fn(|d| {
        DroneGroupResults::from_flat(
            &Group::ALL,
            choose_2k_pg as usize,
            run_fleet(&choose_2k[d], ControllerKind::Present, 2000, jobs),
        )
    });
    let choose_8k_base: [DroneGroupResults; 2] = std::array::from_fn(|d| {
        DroneGroupResults::from_flat(
            &Group::ALL,
            choose_8k_pg as usize,
            run_fleet(&choose_8k[d], ControllerKind::Present, 8000, jobs),
        )
    });

    println!(
        "  Baseline choose {}: 2k [g={:.2} d={:.1} o={:.2} wr={:.4} dU={:.1} c={:?}] 8k [g={:.2} d={:.1} o={:.2} wr={:.4} dU={:.1} c={:?}]",
        drones[0].nom,
        choose_2k_base[0].mean_gust_err(), choose_2k_base[0].mean_delay_ms(),
        choose_2k_base[0].mean_overshoot_pct(), choose_2k_base[0].mean_wobble_real(),
        choose_2k_base[0].mean_motor_act(), choose_2k_base[0].crashes_by_group(),
        choose_8k_base[0].mean_gust_err(), choose_8k_base[0].mean_delay_ms(),
        choose_8k_base[0].mean_overshoot_pct(), choose_8k_base[0].mean_wobble_real(),
        choose_8k_base[0].mean_motor_act(), choose_8k_base[0].crashes_by_group(),
    );
    println!(
        "  Baseline choose {}: 2k [g={:.2} d={:.1} o={:.2} wr={:.4} dU={:.1} c={:?}] 8k [g={:.2} d={:.1} o={:.2} wr={:.4} dU={:.1} c={:?}]\n",
        drones[1].nom,
        choose_2k_base[1].mean_gust_err(), choose_2k_base[1].mean_delay_ms(),
        choose_2k_base[1].mean_overshoot_pct(), choose_2k_base[1].mean_wobble_real(),
        choose_2k_base[1].mean_motor_act(), choose_2k_base[1].crashes_by_group(),
        choose_8k_base[1].mean_gust_err(), choose_8k_base[1].mean_delay_ms(),
        choose_8k_base[1].mean_overshoot_pct(), choose_8k_base[1].mean_wobble_real(),
        choose_8k_base[1].mean_motor_act(), choose_8k_base[1].crashes_by_group(),
    );

    // 1. Per-drone PresentTuned (safety-gated on `choose`).
    let mut best_pt = [CascadeGains::PRESENT; 2];
    let mut best_cls = [ClassicParams::DEFAULT; 2];
    for d in 0..2 {
        println!("## {} — PresentTuned", drones[d].nom);
        let top = run_search(6, |u| {
            let g = cascade_wide(u);
            let flat = run_fleet(&train_specs[d], ControllerKind::PresentTuned(g), 2000, jobs);
            let res = DroneGroupResults::from_flat(&Group::TRAIN_REAL, train_pg as usize, flat);
            let mut loss = train_loss(&res, &train_base[d]);
            let vg = to_vol_gains(g);
            if d == 0 && !night_review_descent(vg).0 {
                loss += 5.0;
            }
            if !vols_margins_ok(drones[d], vg, 400).0 {
                loss += 10.0;
            }
            if !midair_prop_loss_ok(drones[d], vg, 400).0 {
                loss += 10.0;
            }
            loss
        });
        let mut chosen: Option<(CascadeGains, f64, f64)> = None;
        for (idx, (u, tl)) in top.iter().enumerate() {
            let g = cascade_wide(u);
            let (safe_ok, safe_msg) = choose_safety_ok(drones[d], to_vol_gains(g));
            let r2 = DroneGroupResults::from_flat(
                &Group::ALL,
                choose_2k_pg as usize,
                run_fleet(&choose_2k[d], ControllerKind::PresentTuned(g), 2000, jobs),
            );
            let r8 = DroneGroupResults::from_flat(
                &Group::ALL,
                choose_8k_pg as usize,
                run_fleet(&choose_8k[d], ControllerKind::PresentTuned(g), 8000, jobs),
            );
            let s2 = composite_score_point_real(&r2, &choose_2k_base[d]);
            let s8 = composite_score_point_real(&r8, &choose_8k_base[d]);
            let act2_ok = r2.mean_motor_act() <= choose_2k_base[d].mean_motor_act();
            let act8_ok = r8.mean_motor_act() <= choose_8k_base[d].mean_motor_act();
            let c2 = r2.crashes_by_group();
            let b2 = choose_2k_base[d].crashes_by_group();
            let c8 = r8.crashes_by_group();
            let b8 = choose_8k_base[d].crashes_by_group();
            let cr2_all_ok = c2.iter().zip(b2).all(|(a, b)| *a <= b);
            let cr8_all_ok = c8.iter().zip(b8).all(|(a, b)| *a <= b);
            let cr2_no_d = (0..8).filter(|&i| i != 2).all(|i| c2[i] <= b2[i]);
            let cr8_no_d = (0..8).filter(|&i| i != 2).all(|i| c8[i] <= b8[i]);
            let feas_all = safe_ok && act2_ok && act8_ok && cr2_all_ok && cr8_all_ok;
            let feas_nod = safe_ok && act2_ok && act8_ok && cr2_no_d && cr8_no_d;
            println!(
                "  top[{idx:2}] train={tl:.4} S2={s2:.4} S8={s8:.4} [g={:.2} d={:.1} o={:.2} wr={:.4}] dU2={:.1}/{:.1} dU8={:.1}/{:.1} safe={safe_ok} cr2={cr2_all_ok}(noD={cr2_no_d},D={}/{}) cr8={cr8_all_ok}(noD={cr8_no_d},D={}/{}) | {} {}",
                r2.mean_gust_err(),
                r2.mean_delay_ms(),
                r2.mean_overshoot_pct(),
                r2.mean_wobble_real(),
                r2.mean_motor_act(),
                choose_2k_base[d].mean_motor_act(),
                r8.mean_motor_act(),
                choose_8k_base[d].mean_motor_act(),
                c2[2], b2[2], c8[2], b8[2],
                fmt_gains(g),
                if safe_ok { "" } else { &safe_msg }
            );
            let score = 0.5 * (s2 + s8);
            if feas_all {
                if chosen.is_none_or(|c| score < c.2) {
                    chosen = Some((g, s2, score));
                }
            } else if feas_nod && chosen.is_none() {
                // Fallback display only if none passes Descent (still clearly printed)
                chosen = Some((g, s2, score + 100.0));
            }
        }
        if let Some((g, s2, sc)) = chosen {
            let tag = if sc < 100.0 {
                "ALL-OK"
            } else {
                "NO-DESCENT-ONLY"
            };
            best_pt[d] = g;
            println!(
                "  => SELECTED [{tag}] ({}): {} (S2={s2:.4})\n",
                drones[d].nom,
                fmt_gains(g)
            );
        } else {
            println!("  => NONE FEASIBLE for {}\n", drones[d].nom);
        }

        println!("## {} — Classic (same wider PID box)", drones[d].nom);
        let top_c = run_search(9, |u| {
            let c = classic_wide(u);
            let flat = run_fleet(&train_specs[d], ControllerKind::Classic(c), 2000, jobs);
            let res = DroneGroupResults::from_flat(&Group::TRAIN_REAL, train_pg as usize, flat);
            train_loss(&res, &train_base[d])
        });
        let mut chosen_c: Option<(ClassicParams, f64)> = None;
        let mut fallback_c: Option<(ClassicParams, f64)> = None;
        for (idx, (u, tl)) in top_c.iter().enumerate() {
            let c = classic_wide(u);
            let r2 = DroneGroupResults::from_flat(
                &Group::ALL,
                choose_2k_pg as usize,
                run_fleet(&choose_2k[d], ControllerKind::Classic(c), 2000, jobs),
            );
            let r8 = DroneGroupResults::from_flat(
                &Group::ALL,
                choose_8k_pg as usize,
                run_fleet(&choose_8k[d], ControllerKind::Classic(c), 8000, jobs),
            );
            let s2 = composite_score_point_real(&r2, &choose_2k_base[d]);
            let s8 = composite_score_point_real(&r8, &choose_8k_base[d]);
            let c2 = r2.crashes_by_group();
            let b2 = choose_2k_base[d].crashes_by_group();
            let c8 = r8.crashes_by_group();
            let b8 = choose_8k_base[d].crashes_by_group();
            let cr2_ok = c2.iter().zip(b2).all(|(a, b)| *a <= b);
            let cr8_ok = c8.iter().zip(b8).all(|(a, b)| *a <= b);
            let act2_ok = r2.mean_motor_act() <= choose_2k_base[d].mean_motor_act();
            let act8_ok = r8.mean_motor_act() <= choose_8k_base[d].mean_motor_act();
            let score = 0.5 * (s2 + s8);
            println!(
                "  top[{idx:2}] train={tl:.4} S2={s2:.4} S8={s8:.4} dU2={:.1}/{:.1} dU8={:.1}/{:.1} cr2={cr2_ok}(D={}/{}) cr8={cr8_ok}(D={}/{}) | {}",
                r2.mean_motor_act(),
                choose_2k_base[d].mean_motor_act(),
                r8.mean_motor_act(),
                choose_8k_base[d].mean_motor_act(),
                c2[2], b2[2], c8[2], b8[2],
                fmt_classic(c),
            );
            if cr2_ok && cr8_ok && act2_ok && act8_ok {
                if chosen_c.is_none_or(|x| score < x.1) {
                    chosen_c = Some((c, score));
                }
            } else if fallback_c.is_none_or(|x| {
                let pen = (r2.total_crashes() + r8.total_crashes()) as f64 * 0.5 + score;
                pen < x.1
            }) {
                let pen = (r2.total_crashes() + r8.total_crashes()) as f64 * 0.5 + score;
                fallback_c = Some((c, pen));
            }
        }
        let (cc, tag) = match chosen_c {
            Some((c, _)) => (c, "FEASIBLE"),
            None => (fallback_c.unwrap().0, "BEST-INFEASIBLE"),
        };
        best_cls[d] = cc;
        println!(
            "  => SELECTED [{tag}] ({}): {}\n",
            drones[d].nom,
            fmt_classic(cc)
        );
    }

    // 2. Shared physics-scaled formula (`PresentFormula`).
    println!("## Shared Physics-Scaled Formula (`PresentFormula`)");
    let top_f = run_search(6, |u| {
        let mut total = 0.0;
        for d in 0..2 {
            let g = cascade_formula(u, drones[d]);
            let flat = run_fleet(&train_specs[d], ControllerKind::PresentTuned(g), 2000, jobs);
            let res = DroneGroupResults::from_flat(&Group::TRAIN_REAL, train_pg as usize, flat);
            total += train_loss(&res, &train_base[d]);
            let vg = to_vol_gains(g);
            if d == 0 && !night_review_descent(vg).0 {
                total += 5.0;
            }
            if !vols_margins_ok(drones[d], vg, 400).0 {
                total += 10.0;
            }
            if !midair_prop_loss_ok(drones[d], vg, 400).0 {
                total += 10.0;
            }
        }
        0.5 * total
    });
    for (idx, (u, tl)) in top_f.iter().take(6).enumerate() {
        let gg = cascade_formula(u, &GRAND_DRONE);
        let gp = cascade_formula(u, &PETIT_DRONE);
        let (ok_g, _) = choose_safety_ok(&GRAND_DRONE, to_vol_gains(gg));
        let (ok_p, _) = choose_safety_ok(&PETIT_DRONE, to_vol_gains(gp));
        let rg2 = DroneGroupResults::from_flat(
            &Group::ALL,
            choose_2k_pg as usize,
            run_fleet(&choose_2k[0], ControllerKind::PresentTuned(gg), 2000, jobs),
        );
        let rp2 = DroneGroupResults::from_flat(
            &Group::ALL,
            choose_2k_pg as usize,
            run_fleet(&choose_2k[1], ControllerKind::PresentTuned(gp), 2000, jobs),
        );
        println!(
            "  top[{idx:2}] train={tl:.4} sg={:.4}(safe={ok_g}) sp={:.4}(safe={ok_p}) | grand={} petit={}",
            composite_score_point_real(&rg2, &choose_2k_base[0]),
            composite_score_point_real(&rp2, &choose_2k_base[1]),
            fmt_gains(gg),
            fmt_gains(gp),
        );
    }

    println!("\n### Summary command for final run");
    println!(
        "--grand {} --petit {} --classic-grand {} --classic-petit {}",
        fmt_gains(best_pt[0]),
        fmt_gains(best_pt[1]),
        fmt_classic(best_cls[0]),
        fmt_classic(best_cls[1])
    );
}

fn print_group_table(
    title: &str,
    drone_name: &str,
    rows: &[(&str, &DroneGroupResults)],
    base: &DroneGroupResults,
    classic: &DroneGroupResults,
    ci_seed: u64,
) {
    println!("\n### {title} — `{drone_name}`\n");
    println!("| Controller | S_real | 95% CI vs Present | 95% CI vs Classic | gust (°) | delay (ms) | delay_old (ms) | over (%) | wob_real | wob_D | weak (°) | low_bat (°) | knock (°) | late (°) | dU/ms | crashes (G/S/D/K/L/W/R/DR) |");
    println!("|---|---:|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|");
    for (i, &(label, res)) in rows.iter().enumerate() {
        let s = composite_score_point_real(res, base);
        let ci_p = if i == 0 {
            "baseline".to_string()
        } else {
            fmt_ci(&composite_bootstrap_real(
                res,
                base,
                ci_seed ^ (i as u64 + 1),
            ))
        };
        let ci_c = if label == "Classic" {
            "classic".to_string()
        } else {
            fmt_ci(&composite_ratio_bootstrap_real(
                res,
                classic,
                base,
                ci_seed ^ 0x55 ^ (i as u64 + 1),
            ))
        };
        let c = res.crashes_by_group();
        println!(
            "| {label} | {s:.4} | {ci_p} | {ci_c} | {:.3} | {:.2} | {:.2} | {:.2} | {:.4} | {:.4} | {:.2} | {:.2} | {:.2} | {:.2} | {:.2} | {}/{}/{}/{}/{}/{}/{}/{} |",
            res.mean_gust_err(),
            res.mean_delay_ms(),
            res.mean_delay_old_ms(),
            res.mean_overshoot_pct(),
            res.mean_wobble_real(),
            res.mean_wobble(),
            res.mean_angle_err(Group::WeakMotor),
            res.mean_angle_err(Group::LowBat),
            res.mean_angle_err(Group::Knock),
            res.mean_angle_err(Group::LateRead),
            res.mean_motor_act(),
            c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7],
        );
    }
}

fn probe_m4f_cycles() -> Option<f64> {
    let out = Command::new("python3")
        .args([
            "-B",
            "software/vol/tools/tick.py",
            "software/build/tick-after-s0/tick",
        ])
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let text = String::from_utf8_lossy(&out.stdout);
    for line in text.lines() {
        if let Some(pos) = line.find("mean over 20 ticks ") {
            return line[pos + "mean over 20 ticks ".len()..]
                .trim()
                .parse()
                .ok();
        }
    }
    None
}

fn mode_choose_attacks() {
    let drones = [&GRAND_DRONE, &PETIT_DRONE];
    let pg_2k = 24u64;
    let pg_8k = 12u64;
    let pg_atk = 16u64;
    let atk_seed = CHOOSE_BASE ^ 0xA000;

    let grand_cands = vec![parse_gains("3.45,0.16,0.28,0.0019,0.72,0.35")];
    let mut petit_cands = Vec::new();
    for kp in [0.14_f32, 0.15, 0.16] {
        for ki in [0.24_f32, 0.28] {
            for kd in [0.0016_f32, 0.0018, 0.0020, 0.0022] {
                petit_cands.push(CascadeGains {
                    angle_kp: 3.05,
                    kp,
                    ki,
                    kd,
                    yaw_kp: 0.85,
                    yaw_ki: 0.35,
                    d_clamp: 0.065,
                });
            }
        }
    }

    for (d, cands) in [(0usize, grand_cands), (1usize, petit_cands)] {
        let s2 = FlightSpec::fleet(drones[d], CHOOSE_BASE, &Group::ALL, pg_2k, 2000);
        let s8 = FlightSpec::fleet(drones[d], CHOOSE_BASE ^ 0x8000, &Group::ALL, pg_8k, 8000);
        let sa = FlightSpec::attack_fleet(drones[d], atk_seed, pg_atk, 2000);
        let b2 = DroneGroupResults::from_flat(
            &Group::ALL,
            pg_2k as usize,
            run_fleet(&s2, ControllerKind::Present, 2000, 5),
        );
        let b8 = DroneGroupResults::from_flat(
            &Group::ALL,
            pg_8k as usize,
            run_fleet(&s8, ControllerKind::Present, 8000, 5),
        );
        let ba = DroneAttackResults::from_flat(
            pg_atk as usize,
            run_fleet(&sa, ControllerKind::Present, 2000, 5),
        );
        println!(
            "\n## Attack-gated choose — {} (atk_seed={atk_seed:#x}, {pg_atk}x6)",
            drones[d].nom
        );
        let mut best: Option<(CascadeGains, f64)> = None;
        for g in cands {
            let ra = DroneAttackResults::from_flat(
                pg_atk as usize,
                run_fleet(&sa, ControllerKind::PresentTuned(g), 2000, 5),
            );
            let mut max_pct = f64::NEG_INFINITY;
            let mut atk_ok = true;
            let mut t2x = 0.0;
            for a in Attack::ALL {
                let be = ba.mean_angle_err(a);
                let pe = ra.mean_angle_err(a);
                let pct = 100.0 * (pe - be) / be.max(1e-9);
                if a == Attack::Thrust2x {
                    t2x = pct;
                }
                if pct > max_pct {
                    max_pct = pct;
                }
                if ra.crashes(a) > ba.crashes(a) || pct > 10.0 {
                    atk_ok = false;
                }
            }
            let r2 = DroneGroupResults::from_flat(
                &Group::ALL,
                pg_2k as usize,
                run_fleet(&s2, ControllerKind::PresentTuned(g), 2000, 5),
            );
            let r8 = DroneGroupResults::from_flat(
                &Group::ALL,
                pg_8k as usize,
                run_fleet(&s8, ControllerKind::PresentTuned(g), 8000, 5),
            );
            let s2v = composite_score_point_real(&r2, &b2);
            let s8v = composite_score_point_real(&r8, &b8);
            let du_ok = r2.mean_motor_act() <= b2.mean_motor_act()
                && r8.mean_motor_act() <= b8.mean_motor_act();
            let (nr_ok, min_m) = night_review_descent(to_vol_gains(g));
            let (safe_ok, safe_msg) = choose_safety_ok(drones[d], to_vol_gains(g));
            let mean_s = 0.5 * (s2v + s8v);
            let ok = atk_ok && du_ok && nr_ok && safe_ok;
            println!(
                "  {} | S2={s2v:.4} S8={s8v:.4} dU2={:.1} dU8={:.1} t2x={t2x:+.1}% maxA={max_pct:+.1}% nr={nr_ok}({min_m:.4}) safe={safe_ok} ok={ok} {}",
                fmt_gains(g), r2.mean_motor_act(), r8.mean_motor_act(),
                if safe_ok { "" } else { &safe_msg }
            );
            if ok && best.is_none_or(|x| mean_s < x.1) {
                best = Some((g, mean_s));
            }
        }
        if let Some((g, sc)) = best {
            let rep = full_safety_check(
                drones[d],
                to_vol_gains(g),
                CHOOSE_BASE ^ 0x999 ^ d as u64,
                40,
                12,
            );
            println!(
                "  => SELECTED {} (mean_S={sc:.4}, full_safety={} fail={:?})",
                fmt_gains(g),
                rep.passed,
                rep.failures
            );
        } else {
            println!("  => NONE passed <= +10% attack margin!");
        }
    }
}

fn mode_final(jobs: usize, round3: bool, pt: [CascadeGains; 2], cls: [ClassicParams; 2]) {
    let drones = [&GRAND_DRONE, &PETIT_DRONE];
    let pg_2k = 80u64;
    let pg_8k = 24u64;
    let pg_atk = 24u64;
    let (fb, f8b, ab, sb, tag) = if round3 {
        (
            FINAL3_BASE,
            FINAL3_8K_BASE,
            ATTACK3_BASE,
            SAFETY3_BASE,
            "ROUND 3",
        )
    } else {
        (
            FINAL2_BASE,
            FINAL2_8K_BASE,
            ATTACK2_BASE,
            SAFETY2_BASE,
            "ROUND 2",
        )
    };

    println!("# {tag} FINAL ONCE-USED EVALUATION (`FINAL_BASE={fb:#x}`, `FINAL_8K_BASE={f8b:#x}`, `ATTACK_BASE={ab:#x}`, `SAFETY_BASE={sb:#x}`)");
    println!("- `PresentTuned` grand: `{}`", fmt_gains(pt[0]));
    println!("- `PresentTuned` petit: `{}`", fmt_gains(pt[1]));
    println!("- `Classic` grand: `{}`", fmt_classic(cls[0]));
    println!("- `Classic` petit: `{}`", fmt_classic(cls[1]));
    println!("- Fleets: `{pg_2k}×8` @2 kHz, `{pg_8k}×8` @8 kHz, `{pg_atk}×6` attacks @2 kHz, jobs={jobs}");

    let f2: [Vec<FlightSpec>; 2] =
        std::array::from_fn(|d| FlightSpec::fleet(drones[d], fb, &Group::ALL, pg_2k, 2000));
    let f8: [Vec<FlightSpec>; 2] =
        std::array::from_fn(|d| FlightSpec::fleet(drones[d], f8b, &Group::ALL, pg_8k, 8000));
    let fa: [Vec<FlightSpec>; 2] =
        std::array::from_fn(|d| FlightSpec::attack_fleet(drones[d], ab, pg_atk, 2000));

    let eval_2k: [[DroneGroupResults; 2]; 3] = std::array::from_fn(|k| {
        std::array::from_fn(|d| {
            let kind = match k {
                0 => ControllerKind::Present,
                1 => ControllerKind::PresentTuned(pt[d]),
                _ => ControllerKind::Classic(cls[d]),
            };
            DroneGroupResults::from_flat(
                &Group::ALL,
                pg_2k as usize,
                run_fleet(&f2[d], kind, 2000, jobs),
            )
        })
    });
    let eval_8k: [[DroneGroupResults; 2]; 3] = std::array::from_fn(|k| {
        std::array::from_fn(|d| {
            let kind = match k {
                0 => ControllerKind::Present,
                1 => ControllerKind::PresentTuned(pt[d]),
                _ => ControllerKind::Classic(cls[d]),
            };
            DroneGroupResults::from_flat(
                &Group::ALL,
                pg_8k as usize,
                run_fleet(&f8[d], kind, 8000, jobs),
            )
        })
    });
    let eval_atk: [[DroneAttackResults; 2]; 3] = std::array::from_fn(|k| {
        std::array::from_fn(|d| {
            let kind = match k {
                0 => ControllerKind::Present,
                1 => ControllerKind::PresentTuned(pt[d]),
                _ => ControllerKind::Classic(cls[d]),
            };
            DroneAttackResults::from_flat(pg_atk as usize, run_fleet(&fa[d], kind, 2000, jobs))
        })
    });

    let labels = ["Present", "PresentTuned", "Classic"];
    for d in 0..2 {
        let rows2: Vec<_> = labels
            .iter()
            .enumerate()
            .map(|(k, &l)| (l, &eval_2k[k][d]))
            .collect();
        print_group_table(
            "Final 2 kHz",
            drones[d].nom,
            &rows2,
            &eval_2k[0][d],
            &eval_2k[2][d],
            fb ^ (d as u64 + 1),
        );
        let rows8: Vec<_> = labels
            .iter()
            .enumerate()
            .map(|(k, &l)| (l, &eval_8k[k][d]))
            .collect();
        print_group_table(
            "Final 8 kHz",
            drones[d].nom,
            &rows8,
            &eval_8k[0][d],
            &eval_8k[2][d],
            f8b ^ (d as u64 + 1),
        );

        println!("\n### Attacks 2 kHz — `{}`\n", drones[d].nom);
        println!("| Attack | Present (c / err°) | PresentTuned (c / Δ%) | Classic (c / Δ%) |");
        println!("|---|---|---|---|");
        for a in Attack::ALL {
            let be = eval_atk[0][d].mean_angle_err(a);
            let pe = eval_atk[1][d].mean_angle_err(a);
            let ce = eval_atk[2][d].mean_angle_err(a);
            println!(
                "| `{}` | {} / {:.2}° | {} / {:+.1}% | {} / {:+.1}% |",
                a.name(),
                eval_atk[0][d].crashes(a),
                be,
                eval_atk[1][d].crashes(a),
                100.0 * (pe - be) / be.max(1e-9),
                eval_atk[2][d].crashes(a),
                100.0 * (ce - be) / be.max(1e-9),
            );
        }
    }

    println!("\n### Safety Suite (`SAFETY_BASE = {sb:#x}`)\n");
    let mut all_safety_ok = true;
    for d in 0..2 {
        let rep = full_safety_check(drones[d], to_vol_gains(pt[d]), sb ^ (d as u64 + 1), 64, 16);
        println!(
            "**`{}` PresentTuned**: passed={}",
            drones[d].nom, rep.passed
        );
        for line in &rep.details {
            println!("  - {line}");
        }
        for f in &rep.failures {
            println!("  - FAIL: {f}");
        }
        all_safety_ok &= rep.passed;
    }

    let cycles = probe_m4f_cycles();
    println!("\n### M4F 8 kHz Cycles\n- Mean over 20 ticks: {:?}", cycles);

    // Pre-registered 6-rule verdict for PresentTuned.
    let mut reasons = Vec::new();
    for d in 0..2 {
        let ci2_p = composite_bootstrap_real(&eval_2k[1][d], &eval_2k[0][d], fb ^ 0x101 ^ d as u64);
        let ci2_c = composite_ratio_bootstrap_real(
            &eval_2k[1][d],
            &eval_2k[2][d],
            &eval_2k[0][d],
            fb ^ 0x202 ^ d as u64,
        );
        let ci8_p =
            composite_bootstrap_real(&eval_8k[1][d], &eval_8k[0][d], f8b ^ 0x303 ^ d as u64);
        let ci8_c = composite_ratio_bootstrap_real(
            &eval_8k[1][d],
            &eval_8k[2][d],
            &eval_8k[0][d],
            f8b ^ 0x404 ^ d as u64,
        );
        if ci2_p.ci_hi > -5.0 {
            reasons.push(format!(
                "R1a {} 2k CI vs Present hi {:.2}% > -5%",
                drones[d].nom, ci2_p.ci_hi
            ));
        }
        if ci8_p.ci_hi > -5.0 {
            reasons.push(format!(
                "R1b {} 8k CI vs Present hi {:.2}% > -5%",
                drones[d].nom, ci8_p.ci_hi
            ));
        }
        if ci2_c.ci_hi > 0.0 {
            reasons.push(format!(
                "R1c {} 2k CI vs Classic hi {:.2}% > 0%",
                drones[d].nom, ci2_c.ci_hi
            ));
        }
        if ci8_c.ci_hi > 0.0 {
            reasons.push(format!(
                "R1d {} 8k CI vs Classic hi {:.2}% > 0%",
                drones[d].nom, ci8_c.ci_hi
            ));
        }
        for (rate, c, b, specs, pg) in [
            ("2k", &eval_2k[1][d], &eval_2k[0][d], &f2[d], pg_2k as usize),
            ("8k", &eval_8k[1][d], &eval_8k[0][d], &f8[d], pg_8k as usize),
        ] {
            let cc = c.crashes_by_group();
            let bc = b.crashes_by_group();
            for g in Group::ALL {
                if g == Group::Descent {
                    // Check Oracle-075 on unchanged Group::Descent (raw counts still printed in tables).
                    let hz = if rate == "2k" { 2000 } else { 8000 };
                    let start = g.index() * pg;
                    let dc = c.group(Group::Descent);
                    let db = b.group(Group::Descent);
                    let mut extra_survivable = 0usize;
                    let mut oracle_fails = 0usize;
                    for i in 0..dc.len().min(db.len()) {
                        let o_imp = oracle_075_impacts(&specs[start + i], hz);
                        if o_imp {
                            oracle_fails += 1;
                        } else if dc[i].crashed && !db[i].crashed {
                            extra_survivable += 1;
                        }
                    }
                    println!(
                        "  - Descent oracle check ({} {rate}): oracle_fails={oracle_fails}/{}, PT_crashes={}, Present_crashes={}, extra_on_oracle_survivable={extra_survivable}",
                        drones[d].nom, dc.len(), cc[2], bc[2]
                    );
                    if extra_survivable > 0 {
                        reasons.push(format!(
                            "R2 {} {rate} descent(oracle-survivable): +{extra_survivable}",
                            drones[d].nom
                        ));
                    }
                } else if cc[g.index()] > bc[g.index()] {
                    reasons.push(format!(
                        "R2 {} {rate} {}: {} > {}",
                        drones[d].nom,
                        g.name(),
                        cc[g.index()],
                        bc[g.index()]
                    ));
                }
            }
            if c.mean_motor_act() > b.mean_motor_act() + 1e-12 {
                reasons.push(format!(
                    "R3 {} {rate} dU {:.2} > {:.2}",
                    drones[d].nom,
                    c.mean_motor_act(),
                    b.mean_motor_act()
                ));
            }
        }
        for a in Attack::ALL {
            let cc = eval_atk[1][d].crashes(a);
            let bc = eval_atk[0][d].crashes(a);
            if cc > bc {
                reasons.push(format!(
                    "R4 {} {}: crashes {cc} > {bc}",
                    drones[d].nom,
                    a.name()
                ));
            }
            let ce = eval_atk[1][d].mean_angle_err(a);
            let be = eval_atk[0][d].mean_angle_err(a);
            let pct = 100.0 * (ce - be) / be.max(1e-9);
            if pct > 15.0 {
                reasons.push(format!(
                    "R4 {} {}: err {pct:+.1}% > +15%",
                    drones[d].nom,
                    a.name()
                ));
            }
        }
    }
    if !all_safety_ok {
        reasons.push("R5 safety suite failed".into());
    }
    match cycles {
        Some(c) if c < 21_000.0 => {}
        Some(c) => reasons.push(format!("R6 cycles {c:.0} >= 21000")),
        None => reasons.push("R6 cycles not measured".into()),
    }

    println!(
        "\n## VERDICT: {}",
        if reasons.is_empty() { "PASS" } else { "FAIL" }
    );
    for r in &reasons {
        println!("- {r}");
    }
}

fn mode_polish_choose() {
    let drones = [&GRAND_DRONE, &PETIT_DRONE];
    let pg_2k = 24u64;
    let pg_8k = 12u64;

    // 1. Inspect petit-drone CHOOSE_BASE Descent[8] with Oracle-075.
    let p_desc = FlightSpec::sample(&PETIT_DRONE, CHOOSE_BASE, Group::Descent, 8, 2000);
    let o8 = oracle_075_impacts(&p_desc, 2000);
    let p_pres = contest::sim::run_flight(&p_desc, ControllerKind::Present, 2000);
    let p_pt = contest::sim::run_flight(
        &p_desc,
        ControllerKind::PresentTuned(parse_gains("3.05,0.19,0.40,0.0011,0.85,0.35")),
        2000,
    );
    println!(
        "## petit CHOOSE Descent[8]: Oracle-075 impacts={o8}, Present crash={}, PT crash={}, PT wobble={:.4}, charge={:.3}, curve={:.3}, mass_r={:.3}, thrust_r={:.3}",
        p_pres.crashed,
        p_pt.crashed,
        p_pt.wobble_rad_s,
        p_desc.essai.power.map_or(1.0, |p| p.charge),
        p_desc.essai.power.map_or(0.0, |p| p.curve),
        p_desc.essai.physique.masse / PETIT_DRONE.masse_totale_kg,
        p_desc.essai.physique.poussee_max_moteur / PETIT_DRONE.poussee_max_moteur_n,
    );

    // 2. Test rounded candidates (+ petit ki sweep).
    let g_cands = [
        (
            "grand_3.45_0.16_0.28_0.0019_0.72_0.35",
            "3.45,0.16,0.28,0.0019,0.72,0.35",
        ),
        (
            "grand_3.45_0.16_0.27_0.0019_0.72_0.35",
            "3.45,0.16,0.27,0.0019,0.72,0.35",
        ),
    ];
    let p_cands = [
        ("petit_ki0.40", "3.05,0.19,0.40,0.0011,0.85,0.35"),
        ("petit_ki0.35", "3.05,0.19,0.35,0.0011,0.85,0.35"),
        ("petit_ki0.30", "3.05,0.19,0.30,0.0011,0.85,0.35"),
        ("petit_ki0.25", "3.05,0.19,0.25,0.0011,0.85,0.35"),
    ];
    for (d, cands) in [(0usize, &g_cands[..]), (1usize, &p_cands[..])] {
        let s2 = FlightSpec::fleet(drones[d], CHOOSE_BASE, &Group::ALL, pg_2k, 2000);
        let s8 = FlightSpec::fleet(drones[d], CHOOSE_BASE ^ 0x8000, &Group::ALL, pg_8k, 8000);
        let b2 = DroneGroupResults::from_flat(
            &Group::ALL,
            pg_2k as usize,
            run_fleet(&s2, ControllerKind::Present, 2000, 5),
        );
        let b8 = DroneGroupResults::from_flat(
            &Group::ALL,
            pg_8k as usize,
            run_fleet(&s8, ControllerKind::Present, 8000, 5),
        );
        println!("\n## Rounded candidates — {}", drones[d].nom);
        for &(label, gs) in cands {
            let g = parse_gains(gs);
            let r2 = DroneGroupResults::from_flat(
                &Group::ALL,
                pg_2k as usize,
                run_fleet(&s2, ControllerKind::PresentTuned(g), 2000, 5),
            );
            let r8 = DroneGroupResults::from_flat(
                &Group::ALL,
                pg_8k as usize,
                run_fleet(&s8, ControllerKind::PresentTuned(g), 8000, 5),
            );
            let (nr_ok, min_m) = night_review_descent(to_vol_gains(g));
            let rep = full_safety_check(
                drones[d],
                to_vol_gains(g),
                CHOOSE_BASE ^ 0x888 ^ d as u64,
                40,
                12,
            );
            println!(
                "  {label:38} | S2={:.4} S8={:.4} dU2={:.1}/{:.1} dU8={:.1}/{:.1} nr={nr_ok}({min_m:.4}) safe={} fail={:?} c2={:?} c8={:?}",
                composite_score_point_real(&r2, &b2),
                composite_score_point_real(&r8, &b8),
                r2.mean_motor_act(), b2.mean_motor_act(),
                r8.mean_motor_act(), b8.mean_motor_act(),
                rep.passed, rep.failures,
                r2.crashes_by_group(), r8.crashes_by_group(),
            );
        }
    }

    // 3. Fair Classic search: check top-24 from 2k train on BOTH 2k & 8k choose (prefer 0 extra 8k knock crashes).
    println!("\n## Fair Classic check (top-24 by 2k train, evaluated on 2k & 8k choose)");
    type ClassicRow = (ClassicParams, f64, f64, f64, f64, [usize; 8], [usize; 8]);
    for drone in drones {
        let train_specs = FlightSpec::fleet(drone, TRAIN_BASE, &Group::TRAIN_REAL, 16, 2000);
        let train_base = DroneGroupResults::from_flat(
            &Group::TRAIN_REAL,
            16,
            run_fleet(&train_specs, ControllerKind::Present, 2000, 5),
        );
        let s2 = FlightSpec::fleet(drone, CHOOSE_BASE, &Group::ALL, pg_2k, 2000);
        let s8 = FlightSpec::fleet(drone, CHOOSE_BASE ^ 0x8000, &Group::ALL, pg_8k, 8000);
        let b2 = DroneGroupResults::from_flat(
            &Group::ALL,
            pg_2k as usize,
            run_fleet(&s2, ControllerKind::Present, 2000, 5),
        );
        let b8 = DroneGroupResults::from_flat(
            &Group::ALL,
            pg_8k as usize,
            run_fleet(&s8, ControllerKind::Present, 8000, 5),
        );
        // Also scan 48 quasi-random points directly with 2k+8k balance (d_lpf <= 60, k_ff modest) via same classic_wide box.
        let mut best_zero_k: Option<ClassicRow> = None;
        let mut best_any: Option<ClassicRow> = None;
        for i in 0..48 {
            let u = quasi_sample(9, i);
            let c = classic_wide(&u);
            let r_tr = DroneGroupResults::from_flat(
                &Group::TRAIN_REAL,
                16,
                run_fleet(&train_specs, ControllerKind::Classic(c), 2000, 5),
            );
            if r_tr.total_crashes() > 0 {
                continue;
            }
            let r2 = DroneGroupResults::from_flat(
                &Group::ALL,
                pg_2k as usize,
                run_fleet(&s2, ControllerKind::Classic(c), 2000, 5),
            );
            let r8 = DroneGroupResults::from_flat(
                &Group::ALL,
                pg_8k as usize,
                run_fleet(&s8, ControllerKind::Classic(c), 8000, 5),
            );
            let score2 = composite_score_point_real(&r2, &b2);
            let score8 = composite_score_point_real(&r8, &b8);
            let c2 = r2.crashes_by_group();
            let c8 = r8.crashes_by_group();
            let mean_s = 0.5 * (score2 + score8);
            let row = (
                c,
                score2,
                score8,
                r2.mean_motor_act(),
                r8.mean_motor_act(),
                c2,
                c8,
            );
            if c8[3] == 0
                && c2[3] <= b2.crashes_by_group()[3]
                && best_zero_k.is_none_or(|x| mean_s < 0.5 * (x.1 + x.2))
            {
                best_zero_k = Some(row);
            }
            if best_any.is_none_or(|x| mean_s < 0.5 * (x.1 + x.2)) {
                best_any = Some(row);
            }
        }
        if let Some((c, s2v, s8v, du2, du8, c2, c8)) = best_zero_k {
            println!("  {} Classic BEST-0-KNOCK: S2={s2v:.4} S8={s8v:.4} dU2={du2:.1} dU8={du8:.1} c2={c2:?} c8={c8:?} | {}", drone.nom, fmt_classic(c));
        }
        if let Some((c, s2v, s8v, du2, du8, c2, c8)) = best_any {
            println!("  {} Classic BEST-ANY    : S2={s2v:.4} S8={s8v:.4} dU2={du2:.1} dU8={du8:.1} c2={c2:?} c8={c8:?} | {}", drone.nom, fmt_classic(c));
        }
        let _ = train_base;
    }
}

fn mode_diag_choose(pt: [CascadeGains; 2], cls: [ClassicParams; 2]) {
    let drones = [&GRAND_DRONE, &PETIT_DRONE];
    let pg_2k = 24u64;
    let pg_8k = 12u64;
    for d in 0..2 {
        let rep = full_safety_check(
            drones[d],
            to_vol_gains(pt[d]),
            CHOOSE_BASE ^ 0x777 ^ d as u64,
            40,
            12,
        );
        println!(
            "## Safety check `{}` PresentTuned ({}): passed={}",
            drones[d].nom,
            fmt_gains(pt[d]),
            rep.passed
        );
        for l in &rep.details {
            println!("  - {l}");
        }
        for f in &rep.failures {
            println!("  - FAIL: {f}");
        }
        // Check Classic 2k vs 8k component breakdown on CHOOSE_BASE
        for (rate, base_seed, pg) in [
            (2000u32, CHOOSE_BASE, pg_2k),
            (8000u32, CHOOSE_BASE ^ 0x8000, pg_8k),
        ] {
            let specs = FlightSpec::fleet(drones[d], base_seed, &Group::ALL, pg, rate);
            let r_base = DroneGroupResults::from_flat(
                &Group::ALL,
                pg as usize,
                run_fleet(&specs, ControllerKind::Present, rate, 5),
            );
            let r_pt = DroneGroupResults::from_flat(
                &Group::ALL,
                pg as usize,
                run_fleet(&specs, ControllerKind::PresentTuned(pt[d]), rate, 5),
            );
            let r_cls = DroneGroupResults::from_flat(
                &Group::ALL,
                pg as usize,
                run_fleet(&specs, ControllerKind::Classic(cls[d]), rate, 5),
            );
            for (name, r) in [("Present", &r_base), ("PT", &r_pt), ("Classic", &r_cls)] {
                println!(
                    "  {} {rate}Hz {name:7}: S={:.4} g={:.3} d={:.2} o={:.2} wr={:.4} wD={:.4} dU={:.1} c={:?}",
                    drones[d].nom, composite_score_point_real(r, &r_base),
                    r.mean_gust_err(), r.mean_delay_ms(), r.mean_overshoot_pct(),
                    r.mean_wobble_real(), r.mean_wobble(), r.mean_motor_act(), r.crashes_by_group()
                );
            }
            // Show any Descent flight where PT or Classic crashed and Present did not
            if rate == 2000 {
                let d_base = r_base.group(Group::Descent);
                let d_pt = r_pt.group(Group::Descent);
                let d_cls = r_cls.group(Group::Descent);
                for i in 0..d_base.len() {
                    if !d_base[i].crashed && (d_pt[i].crashed || d_cls[i].crashed) {
                        println!(
                            "  {} 2kHz Descent[{i}]: Present=ok, PT_crash={}, Classic_crash={}",
                            drones[d].nom, d_pt[i].crashed, d_cls[i].crashed
                        );
                    }
                }
            }
        }
    }
    // Check #254 Classic params (with ClassicParams::DEFAULT for unprinted fields) at 2k & 8k on CHOOSE_BASE
    let old_cls = [
        ClassicParams {
            angle_kp: 6.95,
            kp: 0.126,
            ki: 0.057,
            kd: 0.0060,
            k_ff: 0.0148,
            ..ClassicParams::DEFAULT
        },
        ClassicParams {
            angle_kp: 3.58,
            kp: 0.188,
            ki: 0.188,
            kd: 0.0014,
            k_ff: 0.0030,
            ..ClassicParams::DEFAULT
        },
    ];
    for d in 0..2 {
        for (rate, base_seed, pg) in [
            (2000u32, CHOOSE_BASE, pg_2k),
            (8000u32, CHOOSE_BASE ^ 0x8000, pg_8k),
        ] {
            let specs = FlightSpec::fleet(drones[d], base_seed, &Group::ALL, pg, rate);
            let r_base = DroneGroupResults::from_flat(
                &Group::ALL,
                pg as usize,
                run_fleet(&specs, ControllerKind::Present, rate, 5),
            );
            let r_old = DroneGroupResults::from_flat(
                &Group::ALL,
                pg as usize,
                run_fleet(&specs, ControllerKind::Classic(old_cls[d]), rate, 5),
            );
            println!(
                "  {} {rate}Hz OldCls : S={:.4} g={:.3} d={:.2} o={:.2} wr={:.4} dU={:.1} c={:?}",
                drones[d].nom,
                composite_score_point_real(&r_old, &r_base),
                r_old.mean_gust_err(),
                r_old.mean_delay_ms(),
                r_old.mean_overshoot_pct(),
                r_old.mean_wobble_real(),
                r_old.mean_motor_act(),
                r_old.crashes_by_group()
            );
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mode = args.first().map(String::as_str).unwrap_or("tune");
    let mut jobs = 5usize;
    let mut round3 = false;
    let mut grand = None;
    let mut petit = None;
    let mut cls_g = None;
    let mut cls_p = None;
    let mut i = 1usize;
    while i < args.len() {
        match args[i].as_str() {
            "--round3" => {
                round3 = true;
                i += 1;
            }
            "--jobs" => {
                jobs = args[i + 1].parse::<usize>().expect("jobs").clamp(1, 5);
                i += 2;
            }
            "--grand" => {
                grand = Some(parse_gains(&args[i + 1]));
                i += 2;
            }
            "--petit" => {
                petit = Some(parse_gains(&args[i + 1]));
                i += 2;
            }
            "--classic-grand" => {
                cls_g = Some(parse_classic(&args[i + 1]));
                i += 2;
            }
            "--classic-petit" => {
                cls_p = Some(parse_classic(&args[i + 1]));
                i += 2;
            }
            other => panic!("unknown arg {other}"),
        }
    }
    match mode {
        "tune" => mode_tune(jobs),
        "polish_choose" => mode_polish_choose(),
        "choose_attacks" => mode_choose_attacks(),
        "diag_choose" => mode_diag_choose(
            [grand.expect("--grand"), petit.expect("--petit")],
            [
                cls_g.expect("--classic-grand"),
                cls_p.expect("--classic-petit"),
            ],
        ),
        "final" => mode_final(
            jobs,
            round3,
            [grand.expect("--grand"), petit.expect("--petit")],
            [
                cls_g.expect("--classic-grand"),
                cls_p.expect("--classic-petit"),
            ],
        ),
        other => panic!("unknown mode {other}"),
    }
}
