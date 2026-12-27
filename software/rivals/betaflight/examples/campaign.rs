//! Round 3 benchmark campaign runner for real Betaflight SITL vs our kernels (issue 316,
//! point 3; Round 2 was issue 291). Rule fixed in `README.md` before any flight.
//!
//! Usage:
//!   campaign smoke-cli
//!   campaign tune --drone grand|petit --stage presets|quasi|refine|choose [--max-wall-min N]
//!   campaign final-slice --drone grand|petit --kind bf-default|bf-chosen --spec <preset|csv>
//!   campaign final-group --drone grand|petit --kind K --spec S --group 0..6   (one fresh simulator)
//!   campaign final-report
//!   campaign order-check --drone grand|petit --spec <preset|csv>   (control: same flights, reverse order)

use std::fs;
use std::io::{self, Write};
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
    run_controller_flight_diag, run_kernel_flight_diag, set_sim_diag, sitl_binary_path,
    tune::{
        append_trial, cli_from_spec, load_trials, quasi_sample, top_distinct, BfParams,
        TrialRecord, CHOOSE_BASE, DIM, FINAL_BASE, N_QUASI, N_REFINE, TOP_K_CHOOSE, TRAIN_BASE,
    },
    AdapterConfig, FlightDiag, KernelKind, KnockDetail, SitlSession, DEFAULT_HZ,
};
use simu::alea::Alea;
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

const FINAL_PER_GROUP: usize = 24; // Round 3 rule: at least 24 per group (round 2: 12)
const BOOTSTRAP_RESAMPLES: usize = 4_000;

/// Best round-2 settings, frozen before any round-3 flight: last `CHOSEN` lines of
/// `build/external/r2_grand_choose.txt` and `build/external/r2_petit_choose.txt`.
/// Extra `choose` candidates so Betaflight cannot get worse than round 2 from bad luck.
const R2_CHOSEN_GRAND_CSV: &str = "25,0,120,161,78,191,97,5,171,88,93";
const R2_CHOSEN_PETIT_CSV: &str = "36,14,51,79,63,14,96,24,60,131,66";

fn r2_chosen_csv(drone: &ParamsDrone) -> &'static str {
    if drone.nom == "grand-drone" {
        R2_CHOSEN_GRAND_CSV
    } else {
        R2_CHOSEN_PETIT_CSV
    }
}

fn ext_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
        .join("..")
        .join("build")
        .join("external")
}

fn results_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("results")
}

fn drone_tag(drone: &ParamsDrone) -> &'static str {
    if drone.nom == "grand-drone" {
        "grand"
    } else {
        "petit"
    }
}

fn tune_tsv_path(drone: &ParamsDrone) -> PathBuf {
    ext_dir().join(format!("tune_r3_{}.tsv", drone_tag(drone)))
}

fn final_slice_path(drone: &ParamsDrone, kind: &str) -> PathBuf {
    results_dir().join(format!("final_r3_{}_{kind}.tsv", drone_tag(drone)))
}

fn save_diags_tsv(
    path: &Path,
    header: &str,
    groups: &[Group],
    per_group: usize,
    diags: &[FlightDiag],
) -> io::Result<()> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    let mut f = fs::File::create(path)?;
    writeln!(f, "# {header}")?;
    writeln!(
        f,
        "idx\tgroup\tfell\tstill_shaking\tcrashed\trms_pre\trms_end\tend_tilt_deg\tend_z_m\tangle_err_deg\tdelay_ms\tovershoot_pct\twobble_rad_s\tmotor_act_du_ms\tdelay_old_ms\tsim_timeouts\tsim_aborted"
    )?;
    for (i, d) in diags.iter().enumerate() {
        let g = groups[(i / per_group).min(groups.len() - 1)];
        let k = d.knock;
        let r = d.res;
        writeln!(
            f,
            "{i}\t{}\t{}\t{}\t{}\t{:.5}\t{:.5}\t{:.3}\t{:.3}\t{:.5}\t{:.4}\t{:.4}\t{:.5}\t{:.4}\t{:.4}\t{}\t{}",
            g.name(),
            u8::from(k.fell),
            u8::from(k.still_shaking),
            u8::from(r.crashed),
            k.rms_omega_pre,
            k.rms_omega_end,
            k.end_max_tilt_deg,
            k.end_z_m,
            r.angle_err_deg,
            r.delay_ms,
            r.overshoot_pct,
            r.wobble_rad_s,
            r.motor_act_du_ms,
            r.delay_old_ms,
            d.sim_timeouts,
            u8::from(d.sim_aborted),
        )?;
    }
    f.flush()
}

fn load_diags_tsv(path: &Path) -> io::Result<Vec<FlightDiag>> {
    let text = fs::read_to_string(path)?;
    let mut out = Vec::new();
    for line in text.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') || line.starts_with("idx\t") {
            continue;
        }
        let c: Vec<&str> = line.split('\t').collect();
        if c.len() < 14 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("bad TSV line in {}", path.display()),
            ));
        }
        let p = |i: usize| -> io::Result<f64> {
            c[i].parse()
                .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, format!("{e}")))
        };
        out.push(FlightDiag {
            res: FlightResult {
                crashed: c[4] == "1",
                gust_err_deg: p(9)?,
                angle_err_deg: p(9)?,
                delay_ms: p(10)?,
                delay_old_ms: if c.len() >= 15 { p(14)? } else { 0.0 },
                overshoot_pct: p(11)?,
                wobble_rad_s: p(12)?,
                motor_act_du_ms: p(13)?,
                ..FlightResult::default()
            },
            knock: KnockDetail {
                fell: c[2] == "1",
                still_shaking: c[3] == "1",
                rms_omega_pre: p(5)?,
                rms_omega_end: p(6)?,
                end_max_tilt_deg: p(7)?,
                end_z_m: p(8)?,
                ..KnockDetail::default()
            },
            sim_timeouts: if c.len() >= 16 {
                c[15]
                    .parse()
                    .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, format!("{e}")))?
            } else {
                0
            },
            sim_aborted: c.len() >= 17 && c[16] == "1",
        });
    }
    Ok(out)
}

fn to_group_results(groups: &[Group], per_group: usize, diags: &[FlightDiag]) -> DroneGroupResults {
    DroneGroupResults::from_flat(groups, per_group, diags.iter().map(|d| d.res).collect())
}

fn count_fell_shake(diags: &[FlightDiag]) -> (usize, usize, usize) {
    let fell = diags.iter().filter(|d| d.knock.fell).count();
    let shake = diags.iter().filter(|d| d.knock.still_shaking).count();
    let cr = diags.iter().filter(|d| d.res.crashed).count();
    (fell, shake, cr)
}

/// Exact `PresentTuned` training loss from `software/contest/examples/search_gains.rs`.
fn train_loss_real(cand: &DroneGroupResults, base: &DroneGroupResults) -> f64 {
    let s = composite_score_point_real(cand, base);
    let crashes = cand.total_crashes() as f64;
    let act_ratio = cand.mean_motor_act() / base.mean_motor_act().max(1e-9);
    s + 10.0 * crashes + 5.0 * (act_ratio - 0.98).max(0.0)
}

/// Composite score without the descent shaking (`wobble_real`) term.
fn s_no_shake_point(cand: &DroneGroupResults, base: &DroneGroupResults) -> f64 {
    let g = cand.mean_gust_err() / base.mean_gust_err().max(1e-9);
    let d = cand.mean_delay_ms() / base.mean_delay_ms().max(1e-9);
    let o = (cand.mean_overshoot_pct() + 2.0) / (base.mean_overshoot_pct() + 2.0).max(1e-9);
    (0.35 * g + 0.25 * d + 0.20 * o) / 0.80
}

fn s_no_shake_bootstrap(cand: &DroneGroupResults, base: &DroneGroupResults, seed: u64) -> PairedCi {
    let s_pt = s_no_shake_point(cand, base);
    let gust_c = cand.group(Group::Gust);
    let gust_b = base.group(Group::Gust);
    let step_c = cand.group(Group::Step);
    let step_b = base.group(Group::Step);
    let ng = gust_c.len().min(gust_b.len());
    let ns = step_c.len().min(step_b.len());
    if ng == 0 || ns == 0 {
        return PairedCi::default();
    }
    let mut rng = Alea::new(seed);
    let mut draws = Vec::with_capacity(BOOTSTRAP_RESAMPLES);
    for _ in 0..BOOTSTRAP_RESAMPLES {
        let (mut gc, mut gb) = (0.0, 0.0);
        for _ in 0..ng {
            let j = rng.parmi(ng);
            gc += gust_c[j].gust_err_deg;
            gb += gust_b[j].gust_err_deg;
        }
        let (mut dc, mut db, mut oc, mut ob) = (0.0, 0.0, 0.0, 0.0);
        for _ in 0..ns {
            let j = rng.parmi(ns);
            dc += step_c[j].delay_ms;
            db += step_b[j].delay_ms;
            oc += step_c[j].overshoot_pct;
            ob += step_b[j].overshoot_pct;
        }
        let s = (0.35 * ((gc / ng as f64) / (gb / ng as f64).max(1e-9))
            + 0.25 * ((dc / ns as f64) / (db / ns as f64).max(1e-9))
            + 0.20 * (((oc / ns as f64) + 2.0) / ((ob / ns as f64) + 2.0).max(1e-9)))
            / 0.80;
        draws.push(100.0 * (s - 1.0));
    }
    draws.sort_unstable_by(f64::total_cmp);
    let lo = (0.025 * BOOTSTRAP_RESAMPLES as f64) as usize;
    let hi = ((0.975 * BOOTSTRAP_RESAMPLES as f64) as usize).min(BOOTSTRAP_RESAMPLES - 1);
    PairedCi {
        n: ng + ns,
        mean_base: 1.0,
        mean_cand: s_pt,
        rel_pct: 100.0 * (s_pt - 1.0),
        ci_lo: draws[lo],
        ci_hi: draws[hi],
        win_share: draws.iter().filter(|&&d| d < 0.0).count() as f64 / BOOTSTRAP_RESAMPLES as f64,
    }
}

fn eval_bf_fleet(
    bin: &Path,
    label: &str,
    extra_cli: &str,
    specs: &[FlightSpec],
    cfg: AdapterConfig,
) -> io::Result<(Vec<FlightDiag>, u64, bool)> {
    let mut session = SitlSession::start(bin, label, extra_cli, cfg)?;
    let mut out = Vec::with_capacity(specs.len());
    let mut total_to = 0u64;
    let mut any_abort = false;
    for (i, spec) in specs.iter().enumerate() {
        let t_f = Instant::now();
        session.prepare_flight(i == 0)?;
        let mut ctrl = session.controller();
        let mut d = run_controller_flight_diag(spec, cfg.hz, &mut ctrl);
        // A simulator timeout/abort is counted and shown, never taken as a crash of
        // Betaflight: set_sim_diag clears the crash/fell flags an abort itself caused.
        set_sim_diag(&mut d, ctrl.diag.timeouts, ctrl.diag.aborted);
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
        out.push(d);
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
) -> Vec<FlightDiag> {
    specs
        .iter()
        .map(|s| run_kernel_flight_diag(s, kind, hz, extra_delay_ticks, drop_rpm))
        .collect()
}

fn query_runtime_params(bin: &Path, extra_cli: &str) -> io::Result<BfParams> {
    let s = SitlSession::start(bin, "qry-def", extra_cli, AdapterConfig::default())?;
    let mut cli = s.process().connect_cli(Duration::from_secs(3))?;
    let get_u16 = |cli: &mut rival_betaflight::CliClient, key: &str| -> io::Result<u16> {
        let out = cli.command(&format!("get {key}"), Duration::from_millis(500))?;
        let needle = format!("{key} = ");
        for line in out.lines() {
            if let Some(pos) = line.find(&needle) {
                let num = line[pos + needle.len()..]
                    .split(|c: char| !c.is_ascii_digit())
                    .next()
                    .unwrap_or("0");
                if let Ok(v) = num.parse() {
                    return Ok(v);
                }
            }
        }
        Ok(0)
    };
    let p = BfParams {
        angle_p_gain: get_u16(&mut cli, "angle_p_gain")?,
        angle_feedforward: get_u16(&mut cli, "angle_feedforward")?,
        p_rp: get_u16(&mut cli, "p_roll")?,
        i_rp: get_u16(&mut cli, "i_roll")?,
        d_rp: get_u16(&mut cli, "d_max_roll")?.max(get_u16(&mut cli, "d_roll")?),
        f_rp: get_u16(&mut cli, "f_roll")?,
        p_yaw: get_u16(&mut cli, "p_yaw")?,
        i_yaw: get_u16(&mut cli, "i_yaw")?,
        gyro_lpf1_hz: get_u16(&mut cli, "gyro_lpf1_static_hz")?.clamp(60, 350),
        dterm_lpf1_hz: get_u16(&mut cli, "dterm_lpf1_static_hz")?.clamp(30, 150),
        gyro_notch1_hz: get_u16(&mut cli, "gyro_notch1_hz")?,
    };
    drop(s);
    Ok(p)
}

fn fmt_ci(ci: &PairedCi) -> String {
    // Round-3 rule: "better"/"worse" only when the 95% interval excludes zero,
    // otherwise "no clear difference". Negative = candidate score lower = better.
    let verdict = if ci.ci_hi < 0.0 {
        "better"
    } else if ci.ci_lo > 0.0 {
        "worse"
    } else {
        "no clear difference"
    };
    format!(
        "{:+.2}% [{:+.2}%, {:+.2}%] {verdict}",
        ci.rel_pct, ci.ci_lo, ci.ci_hi
    )
}

/// Simulator-side counts: total timeouts, flights with >=1 timeout, aborted flights.
fn count_sim(diags: &[FlightDiag]) -> (u64, usize, usize) {
    let total_to: u64 = diags.iter().map(|d| d.sim_timeouts).sum();
    let flights_to = diags.iter().filter(|d| d.sim_timeouts > 0).count();
    let aborted = diags.iter().filter(|d| d.sim_aborted).count();
    (total_to, flights_to, aborted)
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
            ("get p_roll", &format!("p_roll = {}", p.p_rp)),
            ("get d_roll", &format!("d_roll = {}", p.d_rp)),
            ("get p_yaw", &format!("p_yaw = {}", p.p_yaw)),
            ("get i_yaw", &format!("i_yaw = {}", p.i_yaw)),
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
    for preset in ["filter_lpf_dyn", "filter_notch_lpf"] {
        let cli_text = cli_from_spec(preset, &PETIT_DRONE);
        let s = SitlSession::start(
            bin,
            &format!("smoke-{preset}"),
            &cli_text,
            AdapterConfig::default(),
        )?;
        let mut cli = s.process().connect_cli(Duration::from_secs(3))?;
        let out = cli.command("get simplified_gyro_filter", Duration::from_millis(500))?;
        if !out.contains("simplified_gyro_filter = OFF") {
            return Err(io::Error::other(format!(
                "{preset}: failed to apply: {out}"
            )));
        }
        drop(s);
        println!("smoke-{preset} OK");
    }
    Ok(())
}

fn run_tune(
    bin: &Path,
    drone: &'static ParamsDrone,
    stage: &str,
    max_wall_min: u64,
) -> io::Result<()> {
    let tsv = tune_tsv_path(drone);
    let train_specs = FlightSpec::fleet(drone, TRAIN_BASE, &Group::TRAIN_REAL, 1, DEFAULT_HZ);
    let base_diags = eval_kernel_fleet(&train_specs, KernelKind::Present, DEFAULT_HZ, 0, false);
    let base_res = to_group_results(&Group::TRAIN_REAL, 1, &base_diags);
    println!(
        "=== ROUND 3 TUNE {} stage={stage} (TRAIN_BASE=0x{TRAIN_BASE:08X}, 4 groups x 1, tsv={}) ===\nPresent baseline: gust={:.2}° del={:.1}ms ov={:.2}% wob={:.3} dU/ms={:.2}",
        drone.nom,
        tsv.display(),
        base_res.mean_gust_err(),
        base_res.mean_delay_ms(),
        base_res.mean_overshoot_pct(),
        base_res.mean_wobble_real(),
        base_res.mean_motor_act(),
    );

    let start = Instant::now();
    let max_wall = Duration::from_secs(max_wall_min.max(1) * 60);

    match stage {
        "presets" => {
            let existing = load_trials(&tsv)?;
            let presets = ["default", "filter_lpf_dyn", "filter_notch_lpf"];
            for (i, pname) in presets.iter().enumerate() {
                if existing.iter().any(|r| r.stage == "preset" && r.idx == i) {
                    continue;
                }
                let cli = cli_from_spec(pname, drone);
                let live_p = query_runtime_params(bin, &cli)?;
                let (diags, to, ab) = eval_bf_fleet(
                    bin,
                    &format!("pr-{}-{i}", drone_tag(drone)),
                    &cli,
                    &train_specs,
                    AdapterConfig::default(),
                )?;
                let res = to_group_results(&Group::TRAIN_REAL, 1, &diags);
                let loss = if ab {
                    99.0
                } else {
                    train_loss_real(&res, &base_res)
                };
                let rec = TrialRecord {
                    stage: "preset".to_string(),
                    idx: i,
                    u: live_p.to_unit(),
                    loss,
                    crashed: res.total_crashes() > 0 || ab,
                    angle_err_deg: res.mean_gust_err(),
                    delay_ms: res.mean_delay_ms(),
                    overshoot_pct: res.mean_overshoot_pct(),
                    motor_act_du_ms: res.mean_motor_act(),
                };
                append_trial(&tsv, &rec)?;
                println!(
                    "  preset {i} ({pname:16}): loss={loss:.4} S={:.4} cr={} gust={:.2} del={:.1} ov={:.1}% wob={:.3} act={:.1} to={to} live={}",
                    composite_score_point_real(&res, &base_res),
                    res.total_crashes(),
                    res.mean_gust_err(),
                    res.mean_delay_ms(),
                    res.mean_overshoot_pct(),
                    res.mean_wobble_real(),
                    res.mean_motor_act(),
                    live_p.to_csv()
                );
            }
        }
        "quasi" => {
            let existing = load_trials(&tsv)?;
            let done: Vec<usize> = existing
                .iter()
                .filter(|r| r.stage == "quasi")
                .map(|r| r.idx)
                .collect();
            for i in 0..N_QUASI {
                if done.contains(&i) {
                    continue;
                }
                if start.elapsed() > max_wall {
                    eprintln!("PAUSE: reached --max-wall-min={max_wall_min} at quasi idx={i}");
                    break;
                }
                let u = quasi_sample(DIM, i);
                let p = BfParams::from_unit(&u);
                let (diags, to, ab) = eval_bf_fleet(
                    bin,
                    &format!("q-{}-{i}", drone_tag(drone)),
                    &p.to_cli(),
                    &train_specs,
                    AdapterConfig::default(),
                )?;
                let res = to_group_results(&Group::TRAIN_REAL, 1, &diags);
                let loss = if ab {
                    99.0
                } else {
                    train_loss_real(&res, &base_res)
                };
                let rec = TrialRecord {
                    stage: "quasi".to_string(),
                    idx: i,
                    u,
                    loss,
                    crashed: res.total_crashes() > 0 || ab,
                    angle_err_deg: res.mean_gust_err(),
                    delay_ms: res.mean_delay_ms(),
                    overshoot_pct: res.mean_overshoot_pct(),
                    motor_act_du_ms: res.mean_motor_act(),
                };
                append_trial(&tsv, &rec)?;
                println!(
                    "  quasi {i:2}/{N_QUASI}: loss={loss:.4} S={:.4} cr={} gust={:.2} del={:.1} ov={:.1}% wob={:.3} act={:.1} to={to} csv={}",
                    composite_score_point_real(&res, &base_res),
                    res.total_crashes(),
                    res.mean_gust_err(),
                    res.mean_delay_ms(),
                    res.mean_overshoot_pct(),
                    res.mean_wobble_real(),
                    res.mean_motor_act(),
                    p.to_csv()
                );
            }
        }
        "refine" => {
            let existing = load_trials(&tsv)?;
            let best_start = existing
                .iter()
                .filter(|r| r.stage == "preset" || r.stage == "quasi")
                .min_by(|a, b| a.loss.total_cmp(&b.loss))
                .cloned()
                .ok_or_else(|| io::Error::other("run `presets` and `quasi` stages first"))?;
            println!(
                "  Refine starting from {} idx={} loss={:.4} csv={}",
                best_start.stage,
                best_start.idx,
                best_start.loss,
                BfParams::from_unit(&best_start.u).to_csv()
            );
            let mut best_u = best_start.u;
            let mut best_loss = best_start.loss;
            let mut done = Vec::new();
            for r in existing.iter().filter(|r| r.stage == "refine") {
                done.push(r.idx);
                if r.loss < best_loss {
                    best_loss = r.loss;
                    best_u = r.u.clone();
                }
            }
            let rounds = [0.20_f64, 0.10, 0.05];
            for used in 0..N_REFINE {
                if done.contains(&used) {
                    continue;
                }
                if start.elapsed() > max_wall {
                    eprintln!("PAUSE: reached --max-wall-min={max_wall_min} at refine idx={used}");
                    break;
                }
                let r_idx = (used * rounds.len() / N_REFINE).min(rounds.len() - 1);
                let step = rounds[r_idx];
                let axis = (used / 2) % DIM;
                let sign = if used % 2 == 0 { 1.0 } else { -1.0 };
                let mut u = best_u.clone();
                u[axis] = (u[axis] + sign * step).clamp(0.0, 1.0);
                let p = BfParams::from_unit(&u);
                let (diags, to, ab) = eval_bf_fleet(
                    bin,
                    &format!("r-{}-{used}", drone_tag(drone)),
                    &p.to_cli(),
                    &train_specs,
                    AdapterConfig::default(),
                )?;
                let res = to_group_results(&Group::TRAIN_REAL, 1, &diags);
                let loss = if ab {
                    99.0
                } else {
                    train_loss_real(&res, &base_res)
                };
                if loss < best_loss {
                    best_loss = loss;
                    best_u = u.clone();
                }
                let rec = TrialRecord {
                    stage: "refine".to_string(),
                    idx: used,
                    u,
                    loss,
                    crashed: res.total_crashes() > 0 || ab,
                    angle_err_deg: res.mean_gust_err(),
                    delay_ms: res.mean_delay_ms(),
                    overshoot_pct: res.mean_overshoot_pct(),
                    motor_act_du_ms: res.mean_motor_act(),
                };
                append_trial(&tsv, &rec)?;
                println!(
                    "  refine {used:2}/{N_REFINE}: ax={axis:2} s={sign:+.0} st={step:.2} loss={loss:.4} best={best_loss:.4} cr={} gust={:.2} del={:.1} ov={:.1}% wob={:.3} act={:.1} to={to}",
                    res.total_crashes(),
                    res.mean_gust_err(),
                    res.mean_delay_ms(),
                    res.mean_overshoot_pct(),
                    res.mean_wobble_real(),
                    res.mean_motor_act(),
                );
            }
        }
        "choose" => {
            let trials: Vec<TrialRecord> = load_trials(&tsv)?
                .into_iter()
                .filter(|r| r.stage == "quasi" || r.stage == "refine")
                .collect();
            let top = top_distinct(&trials, TOP_K_CHOOSE);
            let per_group = 2usize;
            let specs = FlightSpec::fleet(
                drone,
                CHOOSE_BASE,
                &CHOOSE_GROUPS,
                per_group as u64,
                DEFAULT_HZ,
            );
            let present_diags =
                eval_kernel_fleet(&specs, KernelKind::Present, DEFAULT_HZ, 0, false);
            let present_res = to_group_results(&CHOOSE_GROUPS, per_group, &present_diags);
            println!(
                "CHOOSE_BASE=0x{CHOOSE_BASE:08X} ({} flights/cfg): Present cr={}, dU/ms={:.2}, gust={:.2}, del={:.1}ms, ov={:.2}%, wob={:.3}",
                specs.len(),
                present_res.total_crashes(),
                present_res.mean_motor_act(),
                present_res.mean_gust_err(),
                present_res.mean_delay_ms(),
                present_res.mean_overshoot_pct(),
                present_res.mean_wobble_real()
            );

            let mut cands: Vec<(String, String)> = vec![
                ("default".to_string(), cli_from_spec("default", drone)),
                (
                    "filter_lpf_dyn".to_string(),
                    cli_from_spec("filter_lpf_dyn", drone),
                ),
                (
                    "filter_notch_lpf".to_string(),
                    cli_from_spec("filter_notch_lpf", drone),
                ),
            ];
            // Round-3 rule: the best round-2 settings are an extra candidate, so
            // Betaflight cannot get worse than round 2 from bad luck.
            let r2_csv = r2_chosen_csv(drone);
            cands.push((r2_csv.to_string(), cli_from_spec(r2_csv, drone)));
            for r in &top {
                let p = BfParams::from_unit(&r.u);
                cands.push((p.to_csv(), p.to_cli()));
            }
            let mut best_fell: Option<(usize, f64, String)> = None;
            let mut best_cr: Option<(usize, f64, String)> = None;
            for (ci, (label, cli)) in cands.iter().enumerate() {
                let (diags, to, ab) = eval_bf_fleet(
                    bin,
                    &format!("ch-{}-{ci}", drone_tag(drone)),
                    cli,
                    &specs,
                    AdapterConfig::default(),
                )?;
                let (fell, shake, cr) = count_fell_shake(&diags);
                let res = to_group_results(&CHOOSE_GROUPS, per_group, &diags);
                let s_real = composite_score_point_real(&res, &present_res);
                let s_ns = s_no_shake_point(&res, &present_res);
                println!(
                    "  [{ci}] S={s_real:.4} S_ns={s_ns:.4} fell={fell} shake={shake} cr={cr} act={:.2} gust={:.2} del={:.1}ms ov={:.2}% wob={:.3} to={to} ab={ab} cfg={label}",
                    res.mean_motor_act(),
                    res.mean_gust_err(),
                    res.mean_delay_ms(),
                    res.mean_overshoot_pct(),
                    res.mean_wobble_real(),
                );
                if !ab {
                    if best_fell
                        .as_ref()
                        .is_none_or(|(bf, bs, _)| (fell, s_real) < (*bf, *bs))
                    {
                        best_fell = Some((fell, s_real, label.clone()));
                    }
                    if best_cr
                        .as_ref()
                        .is_none_or(|(bc, bs, _)| (cr, s_real) < (*bc, *bs))
                    {
                        best_cr = Some((cr, s_real, label.clone()));
                    }
                }
            }
            if let Some((bf, bs, cfg)) = &best_fell {
                println!(
                    "\nCHOSEN (by fell, S_real) for {}: fell={bf}, S_real={bs:.4}, cfg={cfg}",
                    drone.nom
                );
            }
            if let Some((bc, bs, cfg)) = &best_cr {
                println!(
                    "CHOSEN (by frozen crashed, S_real) for {}: cr={bc}, S_real={bs:.4}, cfg={cfg}",
                    drone.nom
                );
            }
        }
        other => panic!("unknown stage `{other}` (use presets|quasi|refine|choose)"),
    }
    println!("Stage `{stage}` done in {:?}", start.elapsed());
    Ok(())
}

/// One group of the final in one fresh simulator session. The simulator gets slower during a
/// session, so the final is flown group by group. The parts are joined by `final.sh`.
fn run_final_group(
    bin: &Path,
    drone: &'static ParamsDrone,
    kind: &str,
    spec_str: &str,
    group: usize,
) -> io::Result<()> {
    let all = FlightSpec::fleet(
        drone,
        FINAL_BASE,
        &FINAL_GROUPS,
        FINAL_PER_GROUP as u64,
        DEFAULT_HZ,
    );
    let first = group * FINAL_PER_GROUP;
    let specs = &all[first..first + FINAL_PER_GROUP];
    let (diags, to, ab) = eval_bf_fleet(
        bin,
        &format!("fg-{}-{kind}-{group}", drone_tag(drone)),
        &cli_from_spec(spec_str, drone),
        specs,
        AdapterConfig::default(),
    )?;
    let path = ext_dir().join(format!("parts_r3/{}_{kind}_{group}.tsv", drone_tag(drone)));
    let header = format!(
        "drone={} kind={kind} spec={spec_str} base=0x{FINAL_BASE:08X} hz={DEFAULT_HZ} per_group={FINAL_PER_GROUP} group={group} to={to} ab={ab}",
        drone.nom
    );
    save_diags_tsv(
        &path,
        &header,
        &FINAL_GROUPS[group..=group],
        FINAL_PER_GROUP,
        &diags,
    )?;
    println!("Saved {} to={to} ab={ab}", path.display());
    Ok(())
}

fn run_final_slice(
    bin: &Path,
    drone: &'static ParamsDrone,
    kind: &str,
    spec_str: &str,
) -> io::Result<()> {
    let start = Instant::now();
    let specs = FlightSpec::fleet(
        drone,
        FINAL_BASE,
        &FINAL_GROUPS,
        FINAL_PER_GROUP as u64,
        DEFAULT_HZ,
    );
    let cli = cli_from_spec(spec_str, drone);
    let path = final_slice_path(drone, kind);
    println!(
        "=== ROUND 3 FINAL SLICE {} {kind} (FINAL_BASE=0x{FINAL_BASE:08X}, {} flights, spec={spec_str}) ===",
        drone.nom,
        specs.len()
    );
    let (diags, to, ab) = eval_bf_fleet(
        bin,
        &format!("fin-{}-{kind}", drone_tag(drone)),
        &cli,
        &specs,
        AdapterConfig::default(),
    )?;
    let header = format!(
        "drone={} kind={} spec={spec_str} base=0x{FINAL_BASE:08X} hz={DEFAULT_HZ} per_group={FINAL_PER_GROUP} to={to} ab={ab}",
        drone.nom, kind
    );
    save_diags_tsv(&path, &header, &FINAL_GROUPS, FINAL_PER_GROUP, &diags)?;
    let (fell, shake, cr) = count_fell_shake(&diags);
    let res = to_group_results(&FINAL_GROUPS, FINAL_PER_GROUP, &diags);
    println!(
        "Saved {} in {:?}: to={to} ab={ab} fell={fell} shake={shake} cr={cr} {:?} dU/ms={:.2} gust={:.2} del={:.1}ms ov={:.2}% wob={:.3}",
        path.display(),
        start.elapsed(),
        res.crashes_by_group(),
        res.mean_motor_act(),
        res.mean_gust_err(),
        res.mean_delay_ms(),
        res.mean_overshoot_pct(),
        res.mean_wobble_real(),
    );
    Ok(())
}

/// Control run: the same flights in reverse order, in one session.
/// The simulator gets slower with time; this shows whether that changes the results.
/// It never writes in `results/` and never replaces the final.
fn run_order_check(bin: &Path, drone: &'static ParamsDrone, spec_str: &str) -> io::Result<()> {
    let mut specs = FlightSpec::fleet(
        drone,
        FINAL_BASE,
        &FINAL_GROUPS,
        FINAL_PER_GROUP as u64,
        DEFAULT_HZ,
    );
    specs.reverse();
    let (mut diags, to, ab) = eval_bf_fleet(
        bin,
        &format!("order-{}", drone_tag(drone)),
        &cli_from_spec(spec_str, drone),
        &specs,
        AdapterConfig::default(),
    )?;
    diags.reverse();
    let path = ext_dir().join(format!("order_check_{}.tsv", drone_tag(drone)));
    let header = format!(
        "reverse order, drone={} spec={spec_str} to={to} ab={ab}",
        drone.nom
    );
    save_diags_tsv(&path, &header, &FINAL_GROUPS, FINAL_PER_GROUP, &diags)?;
    println!("Saved {} to={to} ab={ab}", path.display());
    Ok(())
}

fn run_final_report() -> io::Result<()> {
    fs::create_dir_all(results_dir())?;
    let sum_path = results_dir().join("final_summary_r3.tsv");
    let mut sum_f = fs::File::create(&sum_path)?;
    writeln!(
        sum_f,
        "drone\tcontroller\tS_real\tS_vs_P\tS_vs_Pnr\tS_no_shake\tSns_vs_P\tSns_vs_Pnr\tloss_frozen\tloss_fell\tfell\tshake\tcrashed\tdU_ms\tgust_deg\tdelay_ms\tdelay_old_ms\tov_pct\twob_rad_s\tweak_deg\tlow_bat_deg\tknock_deg\tlate_deg\tsim_timeouts\tsim_flights_with_timeouts\tsim_aborted"
    )?;

    println!(
        "# ROUND 3 FINAL REPORT (FINAL_BASE = 0x{FINAL_BASE:08X}, {FINAL_PER_GROUP}x7 = {} flights/drone, 1000 Hz)\n",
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
        // Round-3 rule: compared controllers are Betaflight default, Betaflight chosen,
        // our kernel, and our kernel without motor speed. The issue-278 tuned gains
        // (PresentTuned) are not a candidate here.
        let p_diags = eval_kernel_fleet(&specs, KernelKind::Present, DEFAULT_HZ, 0, false);
        let pnr_diags = eval_kernel_fleet(&specs, KernelKind::Present, DEFAULT_HZ, 0, true);
        save_diags_tsv(
            &final_slice_path(drone, "present"),
            &format!("drone={} kind=present base=0x{FINAL_BASE:08X}", drone.nom),
            &FINAL_GROUPS,
            FINAL_PER_GROUP,
            &p_diags,
        )?;
        save_diags_tsv(
            &final_slice_path(drone, "present_no_rpm"),
            &format!(
                "drone={} kind=present_no_rpm base=0x{FINAL_BASE:08X}",
                drone.nom
            ),
            &FINAL_GROUPS,
            FINAL_PER_GROUP,
            &pnr_diags,
        )?;

        let mut rows: Vec<(&str, Vec<FlightDiag>)> = vec![
            ("Present", p_diags.clone()),
            ("Present (no RPM)", pnr_diags.clone()),
            (
                "BF 2026.12.2 default",
                load_diags_tsv(&final_slice_path(drone, "bf-default"))?,
            ),
        ];
        let chosen_path = final_slice_path(drone, "bf-chosen");
        let has_chosen = chosen_path.is_file();
        if has_chosen {
            rows.push(("BF 2026.12.2 chosen", load_diags_tsv(&chosen_path)?));
        }

        let p_res = to_group_results(&FINAL_GROUPS, FINAL_PER_GROUP, &p_diags);
        let pnr_res = to_group_results(&FINAL_GROUPS, FINAL_PER_GROUP, &pnr_diags);

        println!("## {}", drone.nom);
        for (name, diags) in &rows {
            let res = to_group_results(&FINAL_GROUPS, FINAL_PER_GROUP, diags);
            let (fell, shake, cr) = count_fell_shake(diags);
            let (sim_to, sim_flights_to, sim_ab) = count_sim(diags);
            let to_pct = 100.0 * sim_flights_to as f64 / diags.len().max(1) as f64;
            let s_p = composite_score_point_real(&res, &p_res);
            let s_ns = s_no_shake_point(&res, &p_res);
            let ci_p = composite_bootstrap_real(&res, &p_res, FINAL_BASE ^ 0x1111);
            let ci_pnr =
                composite_ratio_bootstrap_real(&res, &pnr_res, &p_res, FINAL_BASE ^ 0x2222);
            let ci_ns_p = s_no_shake_bootstrap(&res, &p_res, FINAL_BASE ^ 0x3333);
            let ci_ns_pnr = s_no_shake_bootstrap(&res, &pnr_res, FINAL_BASE ^ 0x4444);
            let loss_frozen = s_p + 10.0 * cr as f64;
            let loss_fell = s_p + 10.0 * fell as f64;
            println!(
                "  {:25} S={s_p:.3} ({}) | S_ns={s_ns:.3} ({}) | vsPnr={} | lossF={loss_frozen:.1}/lossFell={loss_fell:.1} | fell={fell} shake={shake} cr={cr} | dU={:5.2} g={:.2} d={:.1} d_old={:.1} ov={:.2}% w={:.3} weak={:.2} low={:.2} knock={:.2} late={:.2} | sim_to={sim_to} flights_to={sim_flights_to} ({to_pct:.2}%) sim_ab={sim_ab}",
                name,
                fmt_ci(&ci_p),
                fmt_ci(&ci_ns_p),
                fmt_ci(&ci_pnr),
                res.mean_motor_act(),
                res.mean_gust_err(),
                res.mean_delay_ms(),
                res.mean_delay_old_ms(),
                res.mean_overshoot_pct(),
                res.mean_wobble_real(),
                res.mean_angle_err(Group::WeakMotor),
                res.mean_angle_err(Group::LowBat),
                res.mean_angle_err(Group::Knock),
                res.mean_angle_err(Group::LateRead),
            );
            if to_pct > 1.0 && sim_flights_to > 0 {
                println!(
                    "  WARNING {name}: more than 1% of flights timed out — stop and report (round-3 rule)"
                );
            }
            writeln!(
                sum_f,
                "{}\t{name}\t{s_p:.4}\t{}\t{}\t{s_ns:.4}\t{}\t{}\t{loss_frozen:.2}\t{loss_fell:.2}\t{fell}\t{shake}\t{cr}\t{:.2}\t{:.3}\t{:.2}\t{:.2}\t{:.2}\t{:.4}\t{:.3}\t{:.3}\t{:.3}\t{:.3}\t{sim_to}\t{sim_flights_to}\t{sim_ab}",
                drone.nom,
                fmt_ci(&ci_p),
                fmt_ci(&ci_pnr),
                fmt_ci(&ci_ns_p),
                fmt_ci(&ci_ns_pnr),
                res.mean_motor_act(),
                res.mean_gust_err(),
                res.mean_delay_ms(),
                res.mean_delay_old_ms(),
                res.mean_overshoot_pct(),
                res.mean_wobble_real(),
                res.mean_angle_err(Group::WeakMotor),
                res.mean_angle_err(Group::LowBat),
                res.mean_angle_err(Group::Knock),
                res.mean_angle_err(Group::LateRead),
            )?;
        }

        let bf_cmp_name = if has_chosen {
            "BF 2026.12.2 chosen"
        } else {
            "BF 2026.12.2 default"
        };
        let bf_cmp_res = to_group_results(&FINAL_GROUPS, FINAL_PER_GROUP, &rows.last().unwrap().1);
        let bf_def_res = to_group_results(&FINAL_GROUPS, FINAL_PER_GROUP, &rows[2].1);
        println!("  Per-group angle error (deg) — vs Present & vs Present (no RPM) [95% CI]:");
        for g in FINAL_GROUPS {
            let me = |r: &DroneGroupResults| {
                r.group(g).iter().map(|x| x.angle_err_deg).sum::<f64>()
                    / r.group(g).len().max(1) as f64
            };
            let ci_def_p = paired_bootstrap(
                bf_def_res.group(g),
                p_res.group(g),
                |r| r.angle_err_deg,
                FINAL_BASE ^ (g.index() as u64 + 10),
            );
            let ci_def_nr = paired_bootstrap(
                bf_def_res.group(g),
                pnr_res.group(g),
                |r| r.angle_err_deg,
                FINAL_BASE ^ (g.index() as u64 + 20),
            );
            if has_chosen {
                let ci_c_p = paired_bootstrap(
                    bf_cmp_res.group(g),
                    p_res.group(g),
                    |r| r.angle_err_deg,
                    FINAL_BASE ^ (g.index() as u64 + 30),
                );
                let ci_c_nr = paired_bootstrap(
                    bf_cmp_res.group(g),
                    pnr_res.group(g),
                    |r| r.angle_err_deg,
                    FINAL_BASE ^ (g.index() as u64 + 40),
                );
                println!(
                    "    {:12} P={:5.2} Pnr={:5.2} | BFd={:5.2} (vsP {}, vsPnr {}) | {}={:5.2} (vsP {}, vsPnr {})",
                    g.name(), me(&p_res), me(&pnr_res), me(&bf_def_res), fmt_ci(&ci_def_p), fmt_ci(&ci_def_nr),
                    bf_cmp_name, me(&bf_cmp_res), fmt_ci(&ci_c_p), fmt_ci(&ci_c_nr)
                );
            } else {
                println!(
                    "    {:12} P={:5.2} Pnr={:5.2} | BFd={:5.2} (vsP {}, vsPnr {})",
                    g.name(),
                    me(&p_res),
                    me(&pnr_res),
                    me(&bf_def_res),
                    fmt_ci(&ci_def_p),
                    fmt_ci(&ci_def_nr)
                );
            }
        }
        // Falls per group (round-3 rule), for every compared controller.
        println!("  Falls per group (fell/{FINAL_PER_GROUP}):");
        for (gi, g) in FINAL_GROUPS.iter().enumerate() {
            let fell_of = |diags: &[FlightDiag]| {
                diags
                    .iter()
                    .skip(gi * FINAL_PER_GROUP)
                    .take(FINAL_PER_GROUP)
                    .filter(|d| d.knock.fell)
                    .count()
            };
            print!("    {:12}", g.name());
            for (name, diags) in &rows {
                print!(" {name}={}", fell_of(diags));
            }
            println!();
        }
        println!();
    }
    sum_f.flush()?;
    println!("Saved {}", sum_path.display());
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
            let stage = parse_arg(&args, "--stage").expect("--stage presets|quasi|refine|choose");
            let max_wall = parse_arg(&args, "--max-wall-min")
                .and_then(|s| s.parse().ok())
                .unwrap_or(60);
            run_tune(&bin, drone, &stage, max_wall)
        }
        "final-slice" => {
            let drone = drone_from_name(&parse_arg(&args, "--drone").expect("--drone grand|petit"));
            let kind = parse_arg(&args, "--kind").expect("--kind bf-default|bf-chosen");
            let spec = parse_arg(&args, "--spec").expect("--spec <preset|csv>");
            run_final_slice(&bin, drone, &kind, &spec)
        }
        "final-group" => {
            let drone = drone_from_name(&parse_arg(&args, "--drone").expect("--drone grand|petit"));
            let kind = parse_arg(&args, "--kind").expect("--kind bf-default|bf-chosen");
            let spec = parse_arg(&args, "--spec").expect("--spec <preset|csv>");
            let group = parse_arg(&args, "--group")
                .and_then(|g| g.parse::<usize>().ok())
                .filter(|&g| g < FINAL_GROUPS.len())
                .expect("--group 0..6");
            run_final_group(&bin, drone, &kind, &spec, group)
        }
        "order-check" => {
            let drone = drone_from_name(&parse_arg(&args, "--drone").expect("--drone grand|petit"));
            let spec = parse_arg(&args, "--spec").expect("--spec <preset|csv>");
            run_order_check(&bin, drone, &spec)
        }
        _ => {
            eprintln!(
                "Usage: campaign smoke-cli | tune | final-slice | final-report | order-check"
            );
            Ok(())
        }
    }
}
