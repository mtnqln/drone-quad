//! Benchmark campaign runner for real Betaflight SITL vs our kernels (issue 291).
//!
//! Usage:
//!   campaign smoke-cli
//!   campaign tune --drone grand|petit --stage quasi|refine|choose
//!   campaign final-slice --drone grand|petit --kind bf-default|bf-tuned --csv <csv|default>
//!   campaign final-report
//!   campaign attacks --drone grand|petit --csv <csv|default>

use std::fs;
use std::io;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use contest::{
    fleets::{FlightSpec, Group},
    sim::FlightResult,
    stats::{
        composite_bootstrap_real, composite_ratio_bootstrap_real, composite_score_point_real,
        paired_bootstrap, DroneGroupResults, PairedCi,
    },
};
use rival_betaflight::{
    run_controller_flight, run_kernel_flight, sitl_binary_path,
    tune::{
        append_trial, load_trials, quasi_sample, top_distinct, BfParams, TrialRecord, ATTACK_BASE,
        CHOOSE_BASE, DIM, FINAL_BASE, N_QUASI, N_REFINE, TOP_K_CHOOSE, TRAIN_BASE,
    },
    AdapterConfig, KernelKind, SitlSession, DEFAULT_HZ,
};
use simu::params::ParamsDrone;
use simu::params_generes::{GRAND_DRONE, PETIT_DRONE};

const CHOOSE_GROUPS: [Group; 6] = [
    Group::Gust,
    Group::Step,
    Group::DescentReal,
    Group::Knock,
    Group::LowBat,
    Group::WeakMotor,
];

const FINAL_GROUPS: [Group; 7] = [
    Group::Gust,
    Group::Step,
    Group::DescentReal,
    Group::Knock,
    Group::LowBat,
    Group::WeakMotor,
    Group::LateRead,
];

const FINAL_PER_GROUP: usize = 12;

fn ext_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
        .join("..")
        .join("build")
        .join("external")
}

fn drone_tag(drone: &ParamsDrone) -> &'static str {
    if drone.nom == "grand-drone" {
        "grand"
    } else {
        "petit"
    }
}

fn tune_tsv_path(drone: &ParamsDrone) -> PathBuf {
    ext_dir().join(format!("tune_{}.tsv", drone_tag(drone)))
}

fn final_slice_path(drone: &ParamsDrone, kind: &str) -> PathBuf {
    ext_dir().join(format!("final_{}_{}.tsv", drone_tag(drone), kind))
}

fn save_results_tsv(path: &Path, header: &str, results: &[FlightResult]) -> io::Result<()> {
    use std::io::Write;
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    let mut f = fs::File::create(path)?;
    writeln!(f, "# {header}")?;
    for (i, r) in results.iter().enumerate() {
        writeln!(
            f,
            "{i}\t{}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}",
            u8::from(r.crashed),
            r.gust_err_deg,
            r.delay_ms,
            r.overshoot_pct,
            r.wobble_rad_s,
            r.motor_act_du_ms,
            r.angle_err_deg,
        )?;
    }
    f.flush()
}

fn load_results_tsv(path: &Path) -> io::Result<Vec<FlightResult>> {
    let text = fs::read_to_string(path)?;
    let mut out = Vec::new();
    for line in text.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let c: Vec<&str> = line.split('\t').collect();
        if c.len() < 8 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("bad TSV line in {}", path.display()),
            ));
        }
        let p = |i: usize| -> io::Result<f64> {
            c[i].parse()
                .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, format!("{e}")))
        };
        out.push(FlightResult {
            crashed: c[1] == "1",
            gust_err_deg: p(2)?,
            delay_ms: p(3)?,
            overshoot_pct: p(4)?,
            wobble_rad_s: p(5)?,
            motor_act_du_ms: p(6)?,
            angle_err_deg: p(7)?,
            ..FlightResult::default()
        });
    }
    Ok(out)
}

fn train_loss(r: &FlightResult, base: &FlightResult) -> f64 {
    let crash_pen = if r.crashed { 10.0 } else { 0.0 };
    0.35 * (r.angle_err_deg / base.angle_err_deg.max(1e-6))
        + 0.25 * (r.delay_ms / base.delay_ms.max(1e-6))
        + 0.20 * ((r.overshoot_pct + 2.0) / (base.overshoot_pct + 2.0).max(1e-6))
        + 0.20 * (r.motor_act_du_ms / base.motor_act_du_ms.max(1e-6))
        + crash_pen
}

fn eval_bf_fleet(
    bin: &Path,
    label: &str,
    extra_cli: &str,
    specs: &[FlightSpec],
    cfg: AdapterConfig,
) -> io::Result<(Vec<FlightResult>, u64, bool)> {
    let mut session = SitlSession::start(bin, label, extra_cli, cfg)?;
    let mut out = Vec::with_capacity(specs.len());
    let mut total_to = 0u64;
    let mut any_abort = false;
    for (i, spec) in specs.iter().enumerate() {
        let t_f = Instant::now();
        session.prepare_flight(i == 0)?;
        let mut ctrl = session.controller();
        let r = run_controller_flight(spec, cfg.hz, &mut ctrl);
        total_to += ctrl.diag.timeouts;
        any_abort |= ctrl.diag.aborted;
        if (i + 1) % 12 == 0 || t_f.elapsed() > Duration::from_secs(12) {
            eprintln!(
                "  [{label}] flight {}/{} done in {:.1}s (to={}, ab={})",
                i + 1,
                specs.len(),
                t_f.elapsed().as_secs_f64(),
                ctrl.diag.timeouts,
                ctrl.diag.aborted
            );
        }
        out.push(r);
    }
    drop(session);
    Ok((out, total_to, any_abort))
}

fn eval_kernel_fleet(
    specs: &[FlightSpec],
    kind: KernelKind,
    hz: u32,
    extra_delay_ticks: usize,
    drop_rpm: bool,
) -> Vec<FlightResult> {
    specs
        .iter()
        .map(|s| run_kernel_flight(s, kind, hz, extra_delay_ticks, drop_rpm))
        .collect()
}

fn fmt_ci(ci: &PairedCi) -> String {
    format!("{:+.2}% [{:+.2}%, {:+.2}%]", ci.rel_pct, ci.ci_lo, ci.ci_hi)
}

fn parse_arg(args: &[String], flag: &str) -> Option<String> {
    args.windows(2).find(|w| w[0] == flag).map(|w| w[1].clone())
}

fn drone_from_name(name: &str) -> &'static ParamsDrone {
    match name {
        "grand" | "grand-drone" => &GRAND_DRONE,
        "petit" | "petit-drone" => &PETIT_DRONE,
        other => panic!("unknown drone `{other}` (use grand|petit)"),
    }
}

fn cli_from_csv(csv: &str) -> String {
    if csv == "default" {
        String::new()
    } else {
        BfParams::from_csv(csv)
            .expect("valid 11-field csv")
            .to_cli()
    }
}

fn smoke_cli(bin: &Path) -> io::Result<()> {
    let p_lo = BfParams::from_unit(&[0.0; DIM]);
    let p_hi = BfParams::from_unit(&[1.0; DIM]);
    for (label, p) in [("lo", p_lo), ("hi", p_hi)] {
        let s = SitlSession::start(
            bin,
            &format!("smoke-{label}"),
            &p.to_cli(),
            AdapterConfig::default(),
        )?;
        let mut cli = s.process().connect_cli(Duration::from_secs(3))?;
        for (cmd, expected) in [
            ("get simplified_pids_mode", "simplified_pids_mode = OFF"),
            (
                "get angle_p_gain",
                &format!("angle_p_gain = {}", p.angle_p_gain),
            ),
            ("get p_roll", &format!("p_roll = {}", p.p_rp)),
            ("get d_roll", &format!("d_roll = {}", p.d_rp)),
            (
                "get gyro_lpf1_static_hz",
                &format!("gyro_lpf1_static_hz = {}", p.gyro_lpf1_hz),
            ),
            (
                "get dterm_lpf1_static_hz",
                &format!("dterm_lpf1_static_hz = {}", p.dterm_lpf1_hz),
            ),
            (
                "get gyro_notch1_hz",
                &format!("gyro_notch1_hz = {}", p.gyro_notch1_hz),
            ),
        ] {
            let out = cli.command(cmd, Duration::from_millis(500))?;
            if !out.contains(expected) {
                return Err(io::Error::other(format!(
                    "smoke-{label}: `{cmd}` did not contain `{expected}`; got: {out}"
                )));
            }
        }
        drop(s);
        println!("smoke-{label} OK: {}", p.to_csv());
    }
    Ok(())
}

fn run_tune(bin: &Path, drone: &'static ParamsDrone, stage: &str) -> io::Result<()> {
    let tsv = tune_tsv_path(drone);
    let spec = FlightSpec::sample(drone, TRAIN_BASE, Group::Step, 0, DEFAULT_HZ);
    let base_p = run_kernel_flight(&spec, KernelKind::Present, DEFAULT_HZ, 0, false);
    println!(
        "=== TUNE {} stage={stage} (tsv={}) ===\nPresent baseline on TRAIN Step: crash={} err={:.3} delay={:.2}ms ov={:.2}% act={:.2}",
        drone.nom,
        tsv.display(),
        base_p.crashed,
        base_p.angle_err_deg,
        base_p.delay_ms,
        base_p.overshoot_pct,
        base_p.motor_act_du_ms
    );

    let start = Instant::now();
    let max_wall = Duration::from_secs(14 * 60);

    match stage {
        "quasi" => {
            let existing = load_trials(&tsv)?;
            let done_idxs: Vec<usize> = existing
                .iter()
                .filter(|r| r.stage == "quasi")
                .map(|r| r.idx)
                .collect();
            for i in 0..N_QUASI {
                if done_idxs.contains(&i) {
                    continue;
                }
                if start.elapsed() > max_wall {
                    eprintln!("ABORT: approaching 15-min wall limit at quasi idx={i}");
                    break;
                }
                let u = quasi_sample(DIM, i);
                let p = BfParams::from_unit(&u);
                let (res, to, ab) = eval_bf_fleet(
                    bin,
                    &format!("q-{}-{i}", drone.nom),
                    &p.to_cli(),
                    &[spec],
                    AdapterConfig::default(),
                )?;
                let r = res[0];
                let loss = if ab { 99.0 } else { train_loss(&r, &base_p) };
                let rec = TrialRecord {
                    stage: "quasi".to_string(),
                    idx: i,
                    u,
                    loss,
                    crashed: r.crashed || ab,
                    angle_err_deg: r.angle_err_deg,
                    delay_ms: r.delay_ms,
                    overshoot_pct: r.overshoot_pct,
                    motor_act_du_ms: r.motor_act_du_ms,
                };
                append_trial(&tsv, &rec)?;
                println!(
                    "  quasi {i:2}/{N_QUASI}: loss={loss:.4} crash={} err={:.2} del={:.1} ov={:.1}% act={:.1} to={to} csv={}",
                    rec.crashed, r.angle_err_deg, r.delay_ms, r.overshoot_pct, r.motor_act_du_ms, p.to_csv()
                );
            }
        }
        "refine" => {
            let existing = load_trials(&tsv)?;
            let best_q = existing
                .iter()
                .filter(|r| r.stage == "quasi")
                .min_by(|a, b| a.loss.total_cmp(&b.loss))
                .cloned()
                .ok_or_else(|| io::Error::other("run `quasi` stage first"))?;
            let mut best_u = best_q.u.clone();
            let mut best_loss = best_q.loss;
            let mut done_refine: Vec<usize> = Vec::new();
            for r in existing.iter().filter(|r| r.stage == "refine") {
                done_refine.push(r.idx);
                if r.loss < best_loss {
                    best_loss = r.loss;
                    best_u = r.u.clone();
                }
            }
            let rounds = [0.20_f64, 0.10, 0.05];
            for used in 0..N_REFINE {
                let r_idx = (used * rounds.len() / N_REFINE).min(rounds.len() - 1);
                let step = rounds[r_idx];
                let axis = (used / 2) % DIM;
                let sign = if used % 2 == 0 { 1.0 } else { -1.0 };
                if done_refine.contains(&used) {
                    continue;
                }
                if start.elapsed() > max_wall {
                    eprintln!("ABORT: approaching 15-min wall limit at refine idx={used}");
                    break;
                }
                let mut u = best_u.clone();
                u[axis] = (u[axis] + sign * step).clamp(0.0, 1.0);
                let p = BfParams::from_unit(&u);
                let (res, to, ab) = eval_bf_fleet(
                    bin,
                    &format!("r-{}-{used}", drone.nom),
                    &p.to_cli(),
                    &[spec],
                    AdapterConfig::default(),
                )?;
                let r = res[0];
                let loss = if ab { 99.0 } else { train_loss(&r, &base_p) };
                if loss < best_loss {
                    best_loss = loss;
                    best_u = u.clone();
                }
                let rec = TrialRecord {
                    stage: "refine".to_string(),
                    idx: used,
                    u,
                    loss,
                    crashed: r.crashed || ab,
                    angle_err_deg: r.angle_err_deg,
                    delay_ms: r.delay_ms,
                    overshoot_pct: r.overshoot_pct,
                    motor_act_du_ms: r.motor_act_du_ms,
                };
                append_trial(&tsv, &rec)?;
                println!(
                    "  refine {used:2}/{N_REFINE}: ax={axis:2} s={sign:+.0} st={step:.2} loss={loss:.4} best={best_loss:.4} crash={} err={:.2} del={:.1} ov={:.1}% act={:.1} to={to}",
                    rec.crashed, r.angle_err_deg, r.delay_ms, r.overshoot_pct, r.motor_act_du_ms
                );
            }
        }
        "choose" => {
            let trials = load_trials(&tsv)?;
            let top = top_distinct(&trials, TOP_K_CHOOSE);
            let per_group = 2usize;
            let specs = FlightSpec::fleet(
                drone,
                CHOOSE_BASE,
                &CHOOSE_GROUPS,
                per_group as u64,
                DEFAULT_HZ,
            );
            let present_flat = eval_kernel_fleet(&specs, KernelKind::Present, DEFAULT_HZ, 0, false);
            let present_res = DroneGroupResults::from_flat(&CHOOSE_GROUPS, per_group, present_flat);
            println!(
                "CHOOSE_BASE ({} flights/config): Present crashes={}, dU/ms={:.2}, gust={:.2}, step_del={:.1}ms, ov={:.2}%, wob={:.3}",
                specs.len(),
                present_res.total_crashes(),
                present_res.mean_motor_act(),
                present_res.mean_gust_err(),
                present_res.mean_delay_ms(),
                present_res.mean_overshoot_pct(),
                present_res.mean_wobble_real()
            );

            let mut cands: Vec<(String, String)> = vec![("default".to_string(), String::new())];
            for r in &top {
                let p = BfParams::from_unit(&r.u);
                cands.push((p.to_csv(), p.to_cli()));
            }
            let mut best: Option<(usize, f64, String)> = None;
            for (ci, (label, cli)) in cands.iter().enumerate() {
                if start.elapsed() > max_wall {
                    eprintln!("ABORT: approaching 15-min wall limit at choose cand={ci}");
                    break;
                }
                let (flat, to, ab) = eval_bf_fleet(
                    bin,
                    &format!("ch-{}-{ci}", drone.nom),
                    cli,
                    &specs,
                    AdapterConfig::default(),
                )?;
                let res = DroneGroupResults::from_flat(&CHOOSE_GROUPS, per_group, flat);
                let s_real = composite_score_point_real(&res, &present_res);
                let crashes = res.total_crashes();
                println!(
                    "  [{ci}] S_real={s_real:.4} crashes={crashes} act={:.2} gust={:.2} del={:.1}ms ov={:.2}% wob={:.3} to={to} ab={ab} cfg={label}",
                    res.mean_motor_act(),
                    res.mean_gust_err(),
                    res.mean_delay_ms(),
                    res.mean_overshoot_pct(),
                    res.mean_wobble_real(),
                );
                let better = match &best {
                    None => true,
                    Some((bc, bs, _)) => (crashes, s_real) < (*bc, *bs),
                };
                if better && !ab {
                    best = Some((crashes, s_real, label.clone()));
                }
            }
            if let Some((bc, bs, cfg)) = best {
                println!(
                    "\nCHOSEN for {}: S_real={bs:.4}, crashes={bc}, csv={cfg}",
                    drone.nom
                );
            }
        }
        other => panic!("unknown stage `{other}` (use quasi|refine|choose)"),
    }
    println!("Stage `{stage}` done in {:?}", start.elapsed());
    Ok(())
}

fn run_final_slice(
    bin: &Path,
    drone: &'static ParamsDrone,
    kind: &str,
    csv: &str,
) -> io::Result<()> {
    let start = Instant::now();
    let specs = FlightSpec::fleet(
        drone,
        FINAL_BASE,
        &FINAL_GROUPS,
        FINAL_PER_GROUP as u64,
        DEFAULT_HZ,
    );
    let cli = cli_from_csv(csv);
    let path = final_slice_path(drone, kind);
    println!(
        "=== FINAL SLICE {} {kind} (FINAL_BASE=0x{FINAL_BASE:08X}, {} flights, csv={csv}) ===",
        drone.nom,
        specs.len()
    );
    let (flat, to, ab) = eval_bf_fleet(
        bin,
        &format!("fin-{}-{kind}", drone_tag(drone)),
        &cli,
        &specs,
        AdapterConfig::default(),
    )?;
    let header = format!(
        "drone={} kind={} csv={csv} base=0x{FINAL_BASE:08X} hz={DEFAULT_HZ} per_group={FINAL_PER_GROUP} to={to} ab={ab}",
        drone.nom, kind
    );
    save_results_tsv(&path, &header, &flat)?;
    let res = DroneGroupResults::from_flat(&FINAL_GROUPS, FINAL_PER_GROUP, flat);
    println!(
        "Saved {} in {:?}: to={to} ab={ab} crashes={} {:?} dU/ms={:.2} gust={:.2} del={:.1}ms ov={:.2}% wob={:.3}",
        path.display(),
        start.elapsed(),
        res.total_crashes(),
        res.crashes_by_group(),
        res.mean_motor_act(),
        res.mean_gust_err(),
        res.mean_delay_ms(),
        res.mean_overshoot_pct(),
        res.mean_wobble_real(),
    );
    Ok(())
}

fn run_final_report() -> io::Result<()> {
    println!(
        "# FINAL REPORT (FINAL_BASE = 0x{FINAL_BASE:08X}, {FINAL_PER_GROUP}x7 = {} flights/drone, 1000 Hz)\n",
        FINAL_PER_GROUP * FINAL_GROUPS.len()
    );
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        let specs = FlightSpec::fleet(
            drone,
            FINAL_BASE,
            &FINAL_GROUPS,
            FINAL_PER_GROUP as u64,
            DEFAULT_HZ,
        );
        let p_res = DroneGroupResults::from_flat(
            &FINAL_GROUPS,
            FINAL_PER_GROUP,
            eval_kernel_fleet(&specs, KernelKind::Present, DEFAULT_HZ, 0, false),
        );
        let p1_res = DroneGroupResults::from_flat(
            &FINAL_GROUPS,
            FINAL_PER_GROUP,
            eval_kernel_fleet(&specs, KernelKind::Present, DEFAULT_HZ, 1, false),
        );
        let pt_res = DroneGroupResults::from_flat(
            &FINAL_GROUPS,
            FINAL_PER_GROUP,
            eval_kernel_fleet(&specs, KernelKind::PresentTuned, DEFAULT_HZ, 0, false),
        );
        let def_path = final_slice_path(drone, "bf-default");
        let tun_path = final_slice_path(drone, "bf-tuned");
        let bf_def_res = DroneGroupResults::from_flat(
            &FINAL_GROUPS,
            FINAL_PER_GROUP,
            load_results_tsv(&def_path)?,
        );
        let bf_tun_res = DroneGroupResults::from_flat(
            &FINAL_GROUPS,
            FINAL_PER_GROUP,
            load_results_tsv(&tun_path)?,
        );

        println!("## {}", drone.nom);
        let rows: [(&str, &DroneGroupResults); 5] = [
            ("Present", &p_res),
            ("Present +1ms", &p1_res),
            ("PresentTuned (not active)", &pt_res),
            ("BF 2026.12.2 default", &bf_def_res),
            ("BF 2026.12.2 tuned", &bf_tun_res),
        ];
        for (name, res) in rows {
            let s = composite_score_point_real(res, &p_res);
            let ci_p = composite_bootstrap_real(res, &p_res, FINAL_BASE ^ 0x5555);
            let ci_pt = composite_ratio_bootstrap_real(res, &pt_res, &p_res, FINAL_BASE ^ 0x7777);
            println!(
                "  {:26} S={s:.4} vsP={} vsPT={} dU/ms={:5.2} cr={:2} {:?} gust={:.2} del={:.1}ms ov={:.2}% wob={:.3}",
                name,
                fmt_ci(&ci_p),
                fmt_ci(&ci_pt),
                res.mean_motor_act(),
                res.total_crashes(),
                res.crashes_by_group(),
                res.mean_gust_err(),
                res.mean_delay_ms(),
                res.mean_overshoot_pct(),
                res.mean_wobble_real(),
            );
        }
        println!("  Per-group angle error (deg) [G/S/DR/K/L/W/LR]:");
        for g in FINAL_GROUPS {
            let mean_err = |r: &DroneGroupResults| -> f64 {
                r.group(g).iter().map(|x| x.angle_err_deg).sum::<f64>()
                    / r.group(g).len().max(1) as f64
            };
            let cr = |r: &DroneGroupResults| -> usize {
                r.group(g).iter().filter(|x| x.crashed).count()
            };
            let ci_def = paired_bootstrap(
                bf_def_res.group(g),
                p_res.group(g),
                |r| r.angle_err_deg,
                FINAL_BASE ^ (g.index() as u64 + 10),
            );
            let ci_tun = paired_bootstrap(
                bf_tun_res.group(g),
                p_res.group(g),
                |r| r.angle_err_deg,
                FINAL_BASE ^ (g.index() as u64 + 20),
            );
            println!(
                "    {:12} P={:5.2} (cr {}) | PT={:5.2} (cr {}) | BFd={:5.2} (cr {}, {}) | BFt={:5.2} (cr {}, {})",
                g.name(),
                mean_err(&p_res),
                cr(&p_res),
                mean_err(&pt_res),
                cr(&pt_res),
                mean_err(&bf_def_res),
                cr(&bf_def_res),
                fmt_ci(&ci_def),
                mean_err(&bf_tun_res),
                cr(&bf_tun_res),
                fmt_ci(&ci_tun),
            );
        }
        println!();
    }
    Ok(())
}

fn run_attacks(bin: &Path, drone: &'static ParamsDrone, csv: &str) -> io::Result<()> {
    let start = Instant::now();
    let per_group = 4usize;
    let groups = [Group::Gust, Group::Step, Group::DescentReal];
    let tuned_cli = cli_from_csv(csv);
    let specs = FlightSpec::fleet(drone, ATTACK_BASE, &groups, per_group as u64, DEFAULT_HZ);
    let default_bin = ext_dir().join("betaflight_SITL_default.elf");

    println!(
        "# FAIRNESS ATTACKS {} (ATTACK_BASE=0x{ATTACK_BASE:08X}, {per_group}x3={} flights/cond, csv={csv})\n",
        drone.nom,
        specs.len()
    );

    let show_k = |label: &str, r: &DroneGroupResults| {
        println!(
            "    {:22} gust={:.2} del={:.1}ms ov={:.2}% wob={:.3} act={:.2} cr={}",
            label,
            r.mean_gust_err(),
            r.mean_delay_ms(),
            r.mean_overshoot_pct(),
            r.mean_wobble_real(),
            r.mean_motor_act(),
            r.total_crashes()
        );
    };

    // Baseline
    println!("  [0] BASELINE (1 kHz, nominal):");
    for (name, kind) in [
        ("Present", KernelKind::Present),
        ("PresentTuned", KernelKind::PresentTuned),
    ] {
        let r = DroneGroupResults::from_flat(
            &groups,
            per_group,
            eval_kernel_fleet(&specs, kind, DEFAULT_HZ, 0, false),
        );
        show_k(name, &r);
    }
    let (bf_base_flat, bto, bab) = eval_bf_fleet(
        bin,
        &format!("atk0-{}", drone_tag(drone)),
        &tuned_cli,
        &specs,
        AdapterConfig::default(),
    )?;
    let bf_base = DroneGroupResults::from_flat(&groups, per_group, bf_base_flat);
    show_k(&format!("BF(sync) to={bto} ab={bab}"), &bf_base);

    // Attack 1: Delay (+1, +2, +4 ms)
    println!("\n  [1] DELAY ATTACK:");
    for d_ms in [1usize, 2, 4] {
        let r = DroneGroupResults::from_flat(
            &groups,
            per_group,
            eval_kernel_fleet(&specs, KernelKind::Present, DEFAULT_HZ, d_ms, false),
        );
        show_k(&format!("Present +{d_ms}ms"), &r);
    }
    let mut d2_specs = specs.clone();
    for s in &mut d2_specs {
        s.essai.retard = (s.essai.retard + 2).min(255);
    }
    let (bf_d2_flat, dto, dab) = eval_bf_fleet(
        bin,
        &format!("atk1-{}", drone_tag(drone)),
        &tuned_cli,
        &d2_specs,
        AdapterConfig::default(),
    )?;
    show_k(
        &format!("BF +2ms to={dto} ab={dab}"),
        &DroneGroupResults::from_flat(&groups, per_group, bf_d2_flat),
    );

    // Attack 2: Noise level (0x and 4x)
    println!("\n  [2] NOISE ATTACK (0x clean & 4x gyro noise / 2x vib):");
    let mut n0_specs = specs.clone();
    let mut n4_specs = specs.clone();
    for s in &mut n0_specs {
        s.essai.capteurs.bruit_gyro = 0.0;
        s.essai.capteurs.amplitude_gyro = 0.0;
        s.essai.capteurs.bruit_accel = 0.0;
        s.essai.capteurs.amplitude_accel = 0.0;
    }
    for s in &mut n4_specs {
        s.essai.capteurs.bruit_gyro *= 4.0;
        s.essai.capteurs.amplitude_gyro *= 2.0;
    }
    for (tag, svec) in [("0x", &n0_specs), ("4x", &n4_specs)] {
        let pr = DroneGroupResults::from_flat(
            &groups,
            per_group,
            eval_kernel_fleet(svec, KernelKind::Present, DEFAULT_HZ, 0, false),
        );
        show_k(&format!("Present {tag}"), &pr);
        let (bf_flat, to, ab) = eval_bf_fleet(
            bin,
            &format!("atk2-{tag}-{}", drone_tag(drone)),
            &tuned_cli,
            svec,
            AdapterConfig::default(),
        )?;
        show_k(
            &format!("BF {tag} to={to} ab={ab}"),
            &DroneGroupResults::from_flat(&groups, per_group, bf_flat),
        );
    }

    // Attack 3: Gyro / RPM filter parity
    println!("\n  [3] GYRO / RPM FILTER PARITY:");
    for (name, kind) in [
        ("Present (no RPM)", KernelKind::Present),
        ("PresentTuned (no RPM)", KernelKind::PresentTuned),
    ] {
        let r = DroneGroupResults::from_flat(
            &groups,
            per_group,
            eval_kernel_fleet(&specs, kind, DEFAULT_HZ, 0, true),
        );
        show_k(name, &r);
    }
    let notch_hz = drone.filtre_coupe_bande_hz.round() as u16;
    let notch_cut = ((u32::from(notch_hz) * 7) / 10).max(20);
    let bf_notch_cli = format!(
        "{tuned_cli}set gyro_notch1_hz = {notch_hz}\nset gyro_notch1_cutoff = {notch_cut}\n"
    );
    let (bf_n_flat, nto, nab) = eval_bf_fleet(
        bin,
        &format!("atk3-{}", drone_tag(drone)),
        &bf_notch_cli,
        &specs,
        AdapterConfig::default(),
    )?;
    show_k(
        &format!("BF notch={notch_hz}Hz to={nto}"),
        &DroneGroupResults::from_flat(&groups, per_group, bf_n_flat),
    );
    let _ = nab;

    // Attack 4: Sample rate + default-vs-sync binary check
    println!("\n  [4] SAMPLE RATE & DEFAULT-VS-SYNC BINARY CHECK:");
    for hz in [400u32, 1000, 2000, 8000] {
        let s_hz = FlightSpec::fleet(drone, ATTACK_BASE, &groups, per_group as u64, hz);
        let pr = DroneGroupResults::from_flat(
            &groups,
            per_group,
            eval_kernel_fleet(&s_hz, KernelKind::Present, hz, 0, false),
        );
        show_k(&format!("Present @{hz}Hz"), &pr);
    }
    if default_bin.is_file() {
        let (bf_def_bin, dto, dab) = eval_bf_fleet(
            &default_bin,
            &format!("atk4-defbin-{}", drone_tag(drone)),
            &tuned_cli,
            &specs,
            AdapterConfig::default(),
        )?;
        show_k(
            &format!("BF default.elf to={dto} ab={dab}"),
            &DroneGroupResults::from_flat(&groups, per_group, bf_def_bin),
        );
    } else {
        println!("    (betaflight_SITL_default.elf missing; skipped default-vs-sync check)");
    }

    println!("\nAttacks for {} done in {:?}", drone.nom, start.elapsed());
    Ok(())
}

fn main() -> io::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let sub = args.get(1).map(String::as_str).unwrap_or("");
    if sub == "final-report" {
        return run_final_report();
    }
    let Some(bin) = sitl_binary_path() else {
        eprintln!("SKIP: Betaflight SITL binary not found (set BETAFLIGHT_SITL_BIN).");
        return Ok(());
    };
    match sub {
        "smoke-cli" => smoke_cli(&bin),
        "tune" => {
            let drone = drone_from_name(&parse_arg(&args, "--drone").expect("--drone grand|petit"));
            let stage = parse_arg(&args, "--stage").expect("--stage quasi|refine|choose");
            run_tune(&bin, drone, &stage)
        }
        "final-slice" => {
            let drone = drone_from_name(&parse_arg(&args, "--drone").expect("--drone grand|petit"));
            let kind = parse_arg(&args, "--kind").expect("--kind bf-default|bf-tuned");
            let csv = parse_arg(&args, "--csv").expect("--csv <csv|default>");
            run_final_slice(&bin, drone, &kind, &csv)
        }
        "attacks" => {
            let drone = drone_from_name(&parse_arg(&args, "--drone").expect("--drone grand|petit"));
            let csv = parse_arg(&args, "--csv").expect("--csv <csv|default>");
            run_attacks(&bin, drone, &csv)
        }
        _ => {
            eprintln!("Usage: campaign smoke-cli | tune | final-slice | final-report | attacks");
            Ok(())
        }
    }
}
