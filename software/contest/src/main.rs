//! Contest CLI entry point implementing the pre-registered protocol in `README.md`.

use contest::{
    classic::ClassicParams,
    fleets::{
        Attack, FlightSpec, Group, ATTACK_BASE, CHOOSE_BASE, FINAL_8K_BASE, FINAL_BASE,
        SHORT_8K_BASE, SHORT_ATK_BASE, SHORT_FINAL_BASE, TRAIN_BASE,
    },
    indi::IndiParams,
    present::CascadeGains,
    sim::{run_fleet, ControllerKind},
    stats::{
        composite_bootstrap, composite_score_point, evaluate_rule, paired_bootstrap,
        DroneAttackResults, DroneGroupResults, PairedCi,
    },
    tune::{
        cascade_from_unit, classic_from_unit, indi_from_unit, tune_shared, tune_single_drone,
        N_QUASI, N_REFINE,
    },
};
use simu::params_generes::{GRAND_DRONE, PETIT_DRONE};
use std::process::Command;

struct Args {
    short: bool,
    dev: bool,
    jobs: usize,
    no_cycles: bool,
}

fn parse_args() -> Args {
    let mut args = Args {
        short: false,
        dev: false,
        jobs: 5,
        no_cycles: false,
    };
    let mut it = std::env::args().skip(1);
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--short" => args.short = true,
            "--dev" => args.dev = true,
            "--no-cycles" => args.no_cycles = true,
            "--jobs" => {
                if let Some(v) = it.next() {
                    if let Ok(n) = v.parse::<usize>() {
                        args.jobs = n.clamp(1, 5);
                    }
                }
            }
            _ => {
                eprintln!("unknown argument: {arg}");
                std::process::exit(2);
            }
        }
    }
    args
}

struct SplitConfig {
    train_per_group: u64,
    choose_per_group: u64,
    final_per_group: u64,
    final_8k_per_group: u64,
    attack_per_type: u64,
    n_quasi: usize,
    n_refine: usize,
}

fn probe_cycles() -> Option<[Option<f64>; 5]> {
    let out = Command::new("python3")
        .args(["-B", "software/contest/probes/cycles.py"])
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let text = String::from_utf8_lossy(&out.stdout);
    let mut vals = [None; 5];
    let mut in_m4f = false;
    for line in text.lines() {
        if line.contains("Cortex-M4F") {
            in_m4f = true;
            continue;
        }
        if line.contains("Cortex-M3") {
            in_m4f = false;
            continue;
        }
        if !in_m4f || !line.starts_with("| ") {
            continue;
        }
        let idx = if line.starts_with("| PredictorGains ") {
            Some(0)
        } else if line.starts_with("| PresentTuned ") {
            Some(1)
        } else if line.starts_with("| Classic ") {
            Some(2)
        } else if line.starts_with("| IndiAdapt ") {
            Some(4)
        } else if line.starts_with("| Indi ") {
            Some(3)
        } else {
            None
        };
        if let Some(i) = idx {
            if let Some(pos) = line.find("mean ") {
                let num: String = line[pos + 5..]
                    .chars()
                    .take_while(|c| c.is_ascii_digit() || *c == '.')
                    .collect();
                if let Ok(v) = num.parse::<f64>() {
                    vals[i] = Some(v);
                }
            }
        }
        // PresentTuned has identical code path to PredictorGains.
        if vals[1].is_none() {
            vals[1] = vals[0];
        }
    }
    Some(vals)
}

fn fmt_ci(ci: &PairedCi) -> String {
    format!("{:+.2}% [{:+.2}%, {:+.2}%]", ci.rel_pct, ci.ci_lo, ci.ci_hi)
}

fn print_group_table(
    title: &str,
    drone_name: &str,
    kinds: &[(&str, &DroneGroupResults)],
    base: &DroneGroupResults,
    ci_seed: u64,
) {
    println!("\n### {title} — `{drone_name}`\n");
    println!(
        "| Controller | S | S 95% CI vs Present | gust (°) | delay (ms) | delay_old (ms) | over (%) | wobble (rad/s) | weak (°) | low_bat (°) | knock (°) | late (°) | dU/ms | crashes (G/S/D/K/L/W/R/DR) |"
    );
    println!("|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|");
    for (i, &(label, res)) in kinds.iter().enumerate() {
        let s = composite_score_point(res, base);
        let ci_str = if i == 0 {
            "baseline".to_string()
        } else {
            fmt_ci(&composite_bootstrap(res, base, ci_seed ^ (i as u64 + 1)))
        };
        let c = res.crashes_by_group();
        println!(
            "| {label} | {s:.4} | {ci_str} | {:.3} | {:.2} | {:.2} | {:.2} | {:.4} | {:.2} | {:.2} | {:.2} | {:.2} | {:.4} | {}/{}/{}/{}/{}/{}/{}/{} |",
            res.mean_gust_err(),
            res.mean_delay_ms(),
            res.mean_delay_old_ms(),
            res.mean_overshoot_pct(),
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

fn print_adapt_diag(drone_name: &str, res: &DroneGroupResults) {
    println!(
        "- `IndiAdapt` ({drone_name}): fell_back {}/{}, mean updates {:.1}, mean g_hat/g0 {:.3}, mean tau_hat {:.4} s",
        res.fallback_count(),
        res.total_flights(),
        res.mean_adapt_updates(),
        res.mean_g_hat_ratio(),
        res.mean_tau_hat_s(),
    );
}

fn print_attack_table(
    drone_name: &str,
    names: &[&str],
    sets: &[&DroneAttackResults],
    base: &DroneAttackResults,
) {
    println!("\n### Attacks (2 kHz) — `{drone_name}`\n");
    print!("| Attack |");
    for name in names {
        print!(" {name} (crashes / err Δ%) |");
    }
    println!();
    print!("|---|");
    for _ in names {
        print!("---|");
    }
    println!();
    for a in Attack::ALL {
        print!("| `{}` |", a.name());
        let be = base.mean_angle_err(a);
        for (i, set) in sets.iter().enumerate() {
            let c = set.crashes(a);
            let e = set.mean_angle_err(a);
            if i == 0 {
                print!(" {c} / {e:.2}° |");
            } else {
                let pct = if be > 1e-9 {
                    100.0 * (e - be) / be
                } else {
                    0.0
                };
                print!(" {c} / {:+.1}% |", pct);
            }
        }
        println!();
    }
}

fn main() {
    let args = parse_args();
    let drones = [&GRAND_DRONE, &PETIT_DRONE];
    let cfg = if args.short {
        SplitConfig {
            train_per_group: 2,
            choose_per_group: 2,
            final_per_group: 2,
            final_8k_per_group: 2,
            attack_per_type: 1,
            n_quasi: 2,
            n_refine: 2,
        }
    } else {
        SplitConfig {
            train_per_group: 12,
            choose_per_group: 16,
            final_per_group: 40,
            final_8k_per_group: 10,
            attack_per_type: 16,
            n_quasi: N_QUASI,
            n_refine: N_REFINE,
        }
    };

    println!(
        "# Contest Run (short={}, dev={}, jobs={})\n",
        args.short, args.dev, args.jobs
    );

    // Build train & choose fleets for both drones (disjoint seeds).
    let train_specs: [Vec<FlightSpec>; 2] = std::array::from_fn(|d| {
        FlightSpec::fleet(
            drones[d],
            TRAIN_BASE,
            &Group::TRAIN,
            cfg.train_per_group,
            2000,
        )
    });
    let choose_specs: [Vec<FlightSpec>; 2] = std::array::from_fn(|d| {
        FlightSpec::fleet(
            drones[d],
            CHOOSE_BASE,
            &Group::ALL,
            cfg.choose_per_group,
            2000,
        )
    });

    // Baseline Present on train & choose.
    let train_base: [DroneGroupResults; 2] = std::array::from_fn(|d| {
        let flat = run_fleet(&train_specs[d], ControllerKind::Present, 2000, args.jobs);
        DroneGroupResults::from_flat(&Group::TRAIN, cfg.train_per_group as usize, flat)
    });
    let choose_base: [DroneGroupResults; 2] = std::array::from_fn(|d| {
        let flat = run_fleet(&choose_specs[d], ControllerKind::Present, 2000, args.jobs);
        DroneGroupResults::from_flat(&Group::ALL, cfg.choose_per_group as usize, flat)
    });

    // Equal-budget tuning: per-drone for PresentTuned & Classic; shared for Indi & IndiAdapt.
    let mut tuned_present: [CascadeGains; 2] = [CascadeGains::PRESENT; 2];
    let mut tuned_classic: [ClassicParams; 2] = [ClassicParams::DEFAULT; 2];
    for d in 0..2 {
        let (gp, sp) = tune_single_drone(
            6,
            cascade_from_unit,
            ControllerKind::PresentTuned,
            &train_specs[d],
            cfg.train_per_group as usize,
            &train_base[d],
            &choose_specs[d],
            cfg.choose_per_group as usize,
            &choose_base[d],
            args.jobs,
            cfg.n_quasi,
            cfg.n_refine,
        );
        tuned_present[d] = gp;
        println!(
            "Tuned PresentTuned ({}, choose S={sp:.4}): {gp:?}",
            drones[d].nom
        );

        let (gc, sc) = tune_single_drone(
            9,
            classic_from_unit,
            ControllerKind::Classic,
            &train_specs[d],
            cfg.train_per_group as usize,
            &train_base[d],
            &choose_specs[d],
            cfg.choose_per_group as usize,
            &choose_base[d],
            args.jobs,
            cfg.n_quasi,
            cfg.n_refine,
        );
        tuned_classic[d] = gc;
        println!(
            "Tuned Classic ({}, choose S={sc:.4}): {gc:?}",
            drones[d].nom
        );
    }

    let train_refs: [&[FlightSpec]; 2] = [&train_specs[0], &train_specs[1]];
    let choose_refs: [&[FlightSpec]; 2] = [&choose_specs[0], &choose_specs[1]];

    let (tuned_indi, si): (IndiParams, [f64; 2]) = tune_shared(
        6,
        |u| indi_from_unit(u, false),
        ControllerKind::Indi,
        &train_refs,
        cfg.train_per_group as usize,
        &train_base,
        &choose_refs,
        cfg.choose_per_group as usize,
        &choose_base,
        args.jobs,
        cfg.n_quasi,
        cfg.n_refine,
    );
    println!(
        "Tuned Indi (shared, choose S={:.4} / {:.4}): {tuned_indi:?}",
        si[0], si[1]
    );

    let (tuned_adapt, sa): (IndiParams, [f64; 2]) = tune_shared(
        8,
        |u| indi_from_unit(u, true),
        ControllerKind::IndiAdapt,
        &train_refs,
        cfg.train_per_group as usize,
        &train_base,
        &choose_refs,
        cfg.choose_per_group as usize,
        &choose_base,
        args.jobs,
        cfg.n_quasi,
        cfg.n_refine,
    );
    println!(
        "Tuned IndiAdapt (shared, choose S={:.4} / {:.4}): {tuned_adapt:?}",
        sa[0], sa[1]
    );

    // Report `choose` tables for all controllers.
    let choose_all: [[DroneGroupResults; 6]; 2] = std::array::from_fn(|d| {
        let kinds = [
            ControllerKind::Present,
            ControllerKind::PredictorGains,
            ControllerKind::PresentTuned(tuned_present[d]),
            ControllerKind::Classic(tuned_classic[d]),
            ControllerKind::Indi(tuned_indi),
            ControllerKind::IndiAdapt(tuned_adapt),
        ];
        std::array::from_fn(|k| {
            if k == 0 {
                choose_base[d].clone()
            } else {
                let flat = run_fleet(&choose_specs[d], kinds[k], 2000, args.jobs);
                DroneGroupResults::from_flat(&Group::ALL, cfg.choose_per_group as usize, flat)
            }
        })
    });
    let labels = [
        "Present",
        "PredictorGains",
        "PresentTuned",
        "Classic",
        "Indi",
        "IndiAdapt",
    ];
    for d in 0..2 {
        let rows: Vec<(&str, &DroneGroupResults)> = labels
            .iter()
            .enumerate()
            .map(|(k, &name)| (name, &choose_all[d][k]))
            .collect();
        print_group_table(
            "Choose (2 kHz)",
            drones[d].nom,
            &rows,
            &choose_all[d][0],
            CHOOSE_BASE ^ (d as u64 + 1),
        );
        print_adapt_diag(drones[d].nom, &choose_all[d][5]);
    }

    if args.dev {
        println!("\n*--dev mode: final (`0x8000_0000`, `0x9000_0000`) and attack (`0xA000_0000`) seeds were NOT touched.*");
        return;
    }

    // --- FINAL EVALUATION (ONCE; --short uses isolated SHORT_*_BASE seeds) ---
    let (final_base, final_8k_base, attack_base) = if args.short {
        (SHORT_FINAL_BASE, SHORT_8K_BASE, SHORT_ATK_BASE)
    } else {
        (FINAL_BASE, FINAL_8K_BASE, ATTACK_BASE)
    };
    let final_2k_specs: [Vec<FlightSpec>; 2] = std::array::from_fn(|d| {
        FlightSpec::fleet(
            drones[d],
            final_base,
            &Group::ALL,
            cfg.final_per_group,
            2000,
        )
    });
    let final_8k_specs: [Vec<FlightSpec>; 2] = std::array::from_fn(|d| {
        FlightSpec::fleet(
            drones[d],
            final_8k_base,
            &Group::ALL,
            cfg.final_8k_per_group,
            8000,
        )
    });
    let attack_specs: [Vec<FlightSpec>; 2] = std::array::from_fn(|d| {
        FlightSpec::attack_fleet(drones[d], attack_base, cfg.attack_per_type, 2000)
    });

    let eval_2k: [[DroneGroupResults; 2]; 6] = std::array::from_fn(|k| {
        std::array::from_fn(|d| {
            let kind = match k {
                0 => ControllerKind::Present,
                1 => ControllerKind::PredictorGains,
                2 => ControllerKind::PresentTuned(tuned_present[d]),
                3 => ControllerKind::Classic(tuned_classic[d]),
                4 => ControllerKind::Indi(tuned_indi),
                _ => ControllerKind::IndiAdapt(tuned_adapt),
            };
            let flat = run_fleet(&final_2k_specs[d], kind, 2000, args.jobs);
            DroneGroupResults::from_flat(&Group::ALL, cfg.final_per_group as usize, flat)
        })
    });
    let eval_8k: [[DroneGroupResults; 2]; 6] = std::array::from_fn(|k| {
        std::array::from_fn(|d| {
            let kind = match k {
                0 => ControllerKind::Present,
                1 => ControllerKind::PredictorGains,
                2 => ControllerKind::PresentTuned(tuned_present[d]),
                3 => ControllerKind::Classic(tuned_classic[d]),
                4 => ControllerKind::Indi(tuned_indi),
                _ => ControllerKind::IndiAdapt(tuned_adapt),
            };
            let flat = run_fleet(&final_8k_specs[d], kind, 8000, args.jobs);
            DroneGroupResults::from_flat(&Group::ALL, cfg.final_8k_per_group as usize, flat)
        })
    });
    let eval_atk: [[DroneAttackResults; 2]; 6] = std::array::from_fn(|k| {
        std::array::from_fn(|d| {
            let kind = match k {
                0 => ControllerKind::Present,
                1 => ControllerKind::PredictorGains,
                2 => ControllerKind::PresentTuned(tuned_present[d]),
                3 => ControllerKind::Classic(tuned_classic[d]),
                4 => ControllerKind::Indi(tuned_indi),
                _ => ControllerKind::IndiAdapt(tuned_adapt),
            };
            let flat = run_fleet(&attack_specs[d], kind, 2000, args.jobs);
            DroneAttackResults::from_flat(cfg.attack_per_type as usize, flat)
        })
    });

    for d in 0..2 {
        let rows_2k: Vec<(&str, &DroneGroupResults)> = labels
            .iter()
            .enumerate()
            .map(|(k, &name)| (name, &eval_2k[k][d]))
            .collect();
        print_group_table(
            "Final (2 kHz)",
            drones[d].nom,
            &rows_2k,
            &eval_2k[0][d],
            final_base ^ (d as u64 + 1),
        );
        print_adapt_diag(drones[d].nom, &eval_2k[5][d]);

        let rows_8k: Vec<(&str, &DroneGroupResults)> = labels
            .iter()
            .enumerate()
            .map(|(k, &name)| (name, &eval_8k[k][d]))
            .collect();
        print_group_table(
            "Final (8 kHz)",
            drones[d].nom,
            &rows_8k,
            &eval_8k[0][d],
            final_8k_base ^ (d as u64 + 1),
        );

        let atk_refs: Vec<&DroneAttackResults> = (0..6).map(|k| &eval_atk[k][d]).collect();
        print_attack_table(drones[d].nom, &labels, &atk_refs, &eval_atk[0][d]);
    }

    // Also print paired gust error CIs for Classic vs Present as diagnostic.
    println!("\n### Diagnostic: Paired `gust_err_deg` 95% CI vs Present (2 kHz)\n");
    for d in 0..2 {
        for k in 1..6 {
            let ci = paired_bootstrap(
                eval_2k[k][d].group(Group::Gust),
                eval_2k[0][d].group(Group::Gust),
                |r| r.gust_err_deg,
                FINAL_BASE ^ 0x99 ^ (d as u64) ^ (k as u64),
            );
            println!(
                "- {} ({}): {} (win {:.1}%)",
                labels[k],
                drones[d].nom,
                fmt_ci(&ci),
                100.0 * ci.win_share
            );
        }
    }

    // Cortex-M4F cycle budget probe.
    let cycles = if args.no_cycles || args.short {
        println!("\n### M4F 8 kHz Cycles\n\n*not measured*");
        [None; 5]
    } else if let Some(c) = probe_cycles() {
        println!("\n### M4F 8 kHz Cycles\n");
        for (i, name) in labels[1..].iter().enumerate() {
            match c[i] {
                Some(v) => println!("- {name}: {v:.0} cycles/tick"),
                None => println!("- {name}: not measured"),
            }
        }
        c
    } else {
        println!("\n### M4F 8 kHz Cycles\n\n*not measured (cycles probe missing or failed)*");
        [None; 5]
    };

    // Pre-registered 5-rule verdict table.
    println!("\n### Pre-Registered Verdict\n");
    println!("| Controller | Kept? | Grand 2 kHz CI | Petit 2 kHz CI | Notes |");
    println!("|---|---|---|---|---|");
    for k in 1..6 {
        let ci_g = composite_bootstrap(
            &eval_2k[k][0],
            &eval_2k[0][0],
            FINAL_BASE ^ 0x101 ^ k as u64,
        );
        let ci_p = composite_bootstrap(
            &eval_2k[k][1],
            &eval_2k[0][1],
            FINAL_BASE ^ 0x202 ^ k as u64,
        );
        let verdict = evaluate_rule(
            [drones[0].nom, drones[1].nom],
            &eval_2k[k],
            &eval_2k[0],
            Some(&eval_2k[3]),
            &eval_8k[k],
            &eval_8k[0],
            &eval_atk[k],
            &eval_atk[0],
            &[ci_g, ci_p],
            cycles[k - 1],
        );
        let notes = if verdict.reasons.is_empty() {
            "all 5 rules passed".to_string()
        } else {
            verdict.reasons.join("; ")
        };
        println!(
            "| {} | {} | {} | {} | {} |",
            labels[k],
            if verdict.kept { "YES" } else { "NO" },
            fmt_ci(&ci_g),
            fmt_ci(&ci_p),
            notes
        );
    }
}
