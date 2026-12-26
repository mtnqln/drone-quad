//! CLI runner for `software/research`:
//!   `train`  — seeds 1000..1040 (sanity/debug)
//!   `choose` — seeds 2000..2060 (parameter sweep, equal motor activity check)
//!   `final`  — seeds 3000..3120 (LOCKED, run ONCE with frozen parameters)
//!   `cycles` — runs the `#![no_std]` Cortex-M3 ELF probe through `software/m3`
use research::{
    adaptive::AdaptiveConfig,
    anf::AnfConfig,
    bench::{
        parallel_map, run_adaptive_flight, run_anf_flight, run_ftc_flight, AdaptiveController,
        AdaptiveScenario, AnfController, AnfScenario, FlightMetrics, FtcMode,
    },
    ftc::FtcConfig,
    stats::{mean, paired_ci95},
};
use simu::params_generes::{GRAND_DRONE, PETIT_DRONE};

const TRAIN_SEEDS: std::ops::Range<u64> = 1000..1040;
const CHOOSE_SEEDS: std::ops::Range<u64> = 2000..2060;
const FINAL_SEEDS: std::ops::Range<u64> = 3000..3120;

// Frozen parameters (chosen on seeds 2000..2060, locked BEFORE running `final`!).
fn frozen_anf_cfg(init_hz: f32) -> AnfConfig {
    AnfConfig {
        hz: 2000.0,
        min_hz: 38.0,
        max_hz: 260.0,
        init_hz,
        alpha_f: 0.90,
        lambda: 0.990,
        gamma: 0.990,
        r: 0.92,
        hp_hz: 35.0,
        d_min: 1e-4,
    }
}

fn frozen_l1_cfg() -> AdaptiveConfig {
    AdaptiveConfig {
        hz: 2000.0,
        a_s: -20.0,
        omega_c: 6.0,
        tau_m: 0.025,
        u_max: [0.20, 0.20, 0.10],
        lag_aligned: true,
    }
}

fn frozen_ftc_cfg(p: &simu::params::ParamsDrone) -> FtcConfig {
    FtcConfig::default_2khz(p, 0.95)
}

fn summarize_pair(label: &str, base: &[FlightMetrics], cand: &[FlightMetrics]) {
    let b_err: Vec<f64> = base.iter().map(|m| m.tilt_err_deg).collect();
    let c_err: Vec<f64> = cand.iter().map(|m| m.tilt_err_deg).collect();
    let b_gyr: Vec<f64> = base.iter().map(|m| m.gyro_rms).collect();
    let c_gyr: Vec<f64> = cand.iter().map(|m| m.gyro_rms).collect();
    let b_du: Vec<f64> = base.iter().map(|m| m.du_rms).collect();
    let c_du: Vec<f64> = cand.iter().map(|m| m.du_rms).collect();
    let b_imp: Vec<f64> = base.iter().map(|m| m.impact_mps).collect();
    let c_imp: Vec<f64> = cand.iter().map(|m| m.impact_mps).collect();

    let e = paired_ci95(&b_err, &c_err);
    let g = paired_ci95(&b_gyr, &c_gyr);
    let d = paired_ci95(&b_du, &c_du);
    let imp = paired_ci95(&b_imp, &c_imp);

    let bc = base.iter().filter(|m| m.crashed).count();
    let cc = cand.iter().filter(|m| m.crashed).count();
    let bs = base.iter().filter(|m| m.stopped).count();
    let cs = cand.iter().filter(|m| m.stopped).count();
    let rail = cand.iter().filter(|m| m.gyro_rail).count();
    let ft = cand.iter().filter(|m| m.false_trigger).count();
    let det_ms: Vec<f64> = cand.iter().filter_map(|m| m.detected_ms).collect();
    let det_str = if det_ms.is_empty() {
        "-".to_string()
    } else {
        format!("{:.1} ms ({}/{})", mean(&det_ms), det_ms.len(), cand.len())
    };
    let peak_yaw: Vec<f64> = cand.iter().map(|m| m.peak_yaw_rate).collect();

    println!(
        "{label}: n={}\n  tilt_err: {:.3} -> {:.3} deg ({:+.1}%, 95% CI [{:+.1}%, {:+.1}%])\n  gyro_rms: {:.3} -> {:.3} rad/s ({:+.1}%, 95% CI [{:+.1}%, {:+.1}%])\n  du_rms:   {:.5} -> {:.5} ({:+.1}%, 95% CI [{:+.1}%, {:+.1}%])\n  impact:   {:.2} -> {:.2} m/s ({:+.1}%, 95% CI [{:+.1}%, {:+.1}%])\n  crashes:  {bc} -> {cc} | stops: {bs} -> {cs} | gyro_rail: {rail}/{} | peak_yaw: {:.1} rad/s | det: {det_str} | false_trig: {ft}/{}",
        base.len(),
        e.base_mean,
        e.cand_mean,
        e.pct_mean,
        e.pct_ci95_lo,
        e.pct_ci95_hi,
        g.base_mean,
        g.cand_mean,
        g.pct_mean,
        g.pct_ci95_lo,
        g.pct_ci95_hi,
        d.base_mean,
        d.cand_mean,
        d.pct_mean,
        d.pct_ci95_lo,
        d.pct_ci95_hi,
        imp.base_mean,
        imp.cand_mean,
        imp.pct_mean,
        imp.pct_ci95_lo,
        imp.pct_ci95_hi,
        cand.len(),
        mean(&peak_yaw),
        cand.len(),
    );
}

fn run_suite(name: &str, seeds: &[u64]) {
    println!(
        "=== {name} (seeds {}..{}, n={}) ===",
        seeds[0],
        seeds[seeds.len() - 1] + 1,
        seeds.len()
    );
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        println!("\n--- {} ---", drone.nom);
        // P1: Blind ANF
        for (sname, sc) in [
            ("P1-nominal", AnfScenario::Nominal),
            ("P1-shifted", AnfScenario::Shifted),
            ("P1-dual", AnfScenario::DualTone),
        ] {
            let base = parallel_map(seeds, |s| {
                run_anf_flight(drone, s, sc, AnfController::Baseline)
            });
            let cfg = frozen_anf_cfg(drone.filtre_coupe_bande_hz as f32);
            let cand = parallel_map(seeds, |s| {
                run_anf_flight(drone, s, sc, AnfController::Anf(cfg))
            });
            summarize_pair(&format!("{} {sname}", drone.nom), &base, &cand);
        }
        // P2: Lag-aligned 3-DOF L1
        for (sname, sc) in [
            ("P2-nominal", AdaptiveScenario::Nominal),
            ("P2-disturbed", AdaptiveScenario::Disturbed),
        ] {
            let base = parallel_map(seeds, |s| {
                run_adaptive_flight(drone, s, sc, AdaptiveController::Baseline)
            });
            let cfg = frozen_l1_cfg();
            let cand = parallel_map(seeds, |s| {
                run_adaptive_flight(drone, s, sc, AdaptiveController::L1(cfg))
            });
            summarize_pair(&format!("{} {sname}", drone.nom), &base, &cand);
        }
        // P3: Spinning FTC (default simu yaw damping) + healthy false-trigger check
        let fcfg = frozen_ftc_cfg(drone);
        let base_fault = parallel_map(seeds, |s| {
            run_ftc_flight(drone, s, true, FtcMode::Baseline, None)
        });
        let f405_fault = parallel_map(seeds, |s| {
            run_ftc_flight(drone, s, true, FtcMode::F405RpmKf(fcfg), None)
        });
        let f103_fault = parallel_map(seeds, |s| {
            run_ftc_flight(drone, s, true, FtcMode::F103ImuOnly(fcfg), None)
        });
        summarize_pair(
            &format!("{} P3-F405-fault", drone.nom),
            &base_fault,
            &f405_fault,
        );
        summarize_pair(
            &format!("{} P3-F103-fault", drone.nom),
            &base_fault,
            &f103_fault,
        );

        let base_ok = parallel_map(seeds, |s| {
            run_ftc_flight(drone, s, false, FtcMode::Baseline, None)
        });
        let f405_ok = parallel_map(seeds, |s| {
            run_ftc_flight(drone, s, false, FtcMode::F405RpmKf(fcfg), None)
        });
        let f103_ok = parallel_map(seeds, |s| {
            run_ftc_flight(drone, s, false, FtcMode::F103ImuOnly(fcfg), None)
        });
        summarize_pair(
            &format!("{} P3-F405-healthy", drone.nom),
            &base_ok,
            &f405_ok,
        );
        summarize_pair(
            &format!("{} P3-F103-healthy", drone.nom),
            &base_ok,
            &f103_ok,
        );

        // Labeled sensitivity check: Yeom 2024 rotational yaw-drag fins
        let extra_drag = if drone.nom == "grand-drone" {
            0.015
        } else {
            0.006
        };
        let base_drag = parallel_map(seeds, |s| {
            run_ftc_flight(drone, s, true, FtcMode::Baseline, Some(extra_drag))
        });
        let f405_drag = parallel_map(seeds, |s| {
            run_ftc_flight(drone, s, true, FtcMode::F405RpmKf(fcfg), Some(extra_drag))
        });
        summarize_pair(
            &format!("{} P3-SENSITIVITY-drag={extra_drag}", drone.nom),
            &base_drag,
            &f405_drag,
        );
    }
}

fn run_choose() {
    let seeds: Vec<u64> = CHOOSE_SEEDS.collect();
    println!("=== CHOICE SWEEP (seeds 2000..2060, n={}) ===", seeds.len());
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        println!("\n--- {} ---", drone.nom);
        // P1 sweep: pole radius r and gamma
        let base_s = parallel_map(&seeds, |s| {
            run_anf_flight(drone, s, AnfScenario::Shifted, AnfController::Baseline)
        });
        for &(r, gamma) in &[(0.92_f32, 0.990_f32), (0.95, 0.992), (0.97, 0.994)] {
            let mut cfg = AnfConfig::default_2khz(drone.filtre_coupe_bande_hz as f32);
            cfg.r = r;
            cfg.gamma = gamma;
            let cand = parallel_map(&seeds, |s| {
                run_anf_flight(drone, s, AnfScenario::Shifted, AnfController::Anf(cfg))
            });
            summarize_pair(&format!("P1 r={r} g={gamma}"), &base_s, &cand);
        }
        // P2 sweep: omega_c and u_max
        let base_d = parallel_map(&seeds, |s| {
            run_adaptive_flight(
                drone,
                s,
                AdaptiveScenario::Disturbed,
                AdaptiveController::Baseline,
            )
        });
        for &(wc, umax) in &[(3.0_f32, 0.15_f32), (6.0, 0.20), (10.0, 0.25), (15.0, 0.25)] {
            let cfg = AdaptiveConfig::default_2khz(wc, umax);
            let cand = parallel_map(&seeds, |s| {
                run_adaptive_flight(
                    drone,
                    s,
                    AdaptiveScenario::Disturbed,
                    AdaptiveController::L1(cfg),
                )
            });
            summarize_pair(&format!("P2 wc={wc} umax={umax}"), &base_d, &cand);
        }
        // P3 sweep: descent thrust fraction
        let base_f = parallel_map(&seeds, |s| {
            run_ftc_flight(drone, s, true, FtcMode::Baseline, None)
        });
        for &frac in &[0.75_f32, 0.85, 0.95] {
            let cfg = FtcConfig::default_2khz(drone, frac);
            let cand = parallel_map(&seeds, |s| {
                run_ftc_flight(drone, s, true, FtcMode::F405RpmKf(cfg), None)
            });
            summarize_pair(&format!("P3 frac={frac}"), &base_f, &cand);
        }
    }
}

fn run_cycles() {
    let elf_path = std::path::Path::new("software/build/research-m3/probe");
    let bytes = std::fs::read(elf_path).unwrap_or_else(|_| {
        std::fs::read("build/research-m3/probe")
            .expect("build the M3 probe first: sh software/research/probe/build.sh \"$PWD/software/build/research-m3\"")
    });
    let mut mach = m3::Machine::load(&bytes, 8192).expect("load M3 ELF");
    let arg_buf = mach.reserve(64).unwrap();
    mach.call("setup", &[]).expect("setup");

    let n = 2000usize;
    for (name, func) in [
        ("P1 Blind ANF (fixed Q28/Q16)", "step_anf"),
        ("P2 Lag-Aligned 3-DOF L1 (fixed Q24)", "step_adaptive"),
        ("P3 Spinning FTC (fixed Q24)", "step_ftc"),
        ("P3-KF 4-state RPM KF (fixed Q16, 500 Hz)", "step_kf"),
    ] {
        let mut lows = Vec::with_capacity(n);
        let mut highs = Vec::with_capacity(n);
        let mut max_stack = 0u32;
        for k in 0..n {
            let ph = (k as f64) * 2.0 * std::f64::consts::PI * 145.0 / 2000.0;
            let gx = ((0.4 * ph.sin() + 0.05 * (k as f64 * 0.01).sin()) * 65536.0) as i32;
            let gy = ((0.3 * ph.cos()) * 65536.0) as i32;
            let gz = (if func == "step_ftc" { 20.0 } else { 0.5 } * 65536.0) as i32;
            let words: [u32; 8] = [
                gx as u32,
                gy as u32,
                gz as u32,
                (0.05 * 65536.0) as i32 as u32,
                (-0.04 * 65536.0) as i32 as u32,
                (9.81 * 65536.0) as i32 as u32,
                (0.4 * 65536.0) as i32 as u32,
                (k % 4) as u32,
            ];
            mach.write(arg_buf, &words).unwrap();
            let run = mach.call(func, &[arg_buf, 8]).expect(func);
            lows.push(run.cycles.low);
            highs.push(run.cycles.high);
            max_stack = max_stack.max(run.stack);
        }
        lows.sort_unstable();
        highs.sort_unstable();
        let med = (lows[n / 2], highs[n / 2]);
        let p99 = (lows[n * 99 / 100], highs[n * 99 / 100]);
        let worst = (lows[n - 1], highs[n - 1]);
        let pct_2k = 100.0 * worst.1 as f64 / 36_000.0;
        println!(
            "{name}:\n  median: {}..{} | p99: {}..{} | worst: {}..{} cyc ({:.1}% of 2 kHz 36,000) | stack: {} B",
            med.0, med.1, p99.0, p99.1, worst.0, worst.1, pct_2k, max_stack
        );
    }
    mach.call("sizes", &[arg_buf]).expect("sizes");
    let sz = mach.read(arg_buf, 4).expect("read sizes");
    println!(
        "Static state sizes (bytes): ANF={}, Adaptive={}, FTC={}, KF={}",
        sz[0], sz[1], sz[2], sz[3]
    );
}

fn main() {
    let arg = std::env::args().nth(1).unwrap_or_else(|| "train".into());
    match arg.as_str() {
        "train" => run_suite("TRAIN", &TRAIN_SEEDS.collect::<Vec<_>>()),
        "choose" => run_choose(),
        "final" => run_suite("FINAL LOCKED", &FINAL_SEEDS.collect::<Vec<_>>()),
        "cycles" => run_cycles(),
        other => {
            eprintln!("usage: research <train|choose|final|cycles>, got {other}");
            std::process::exit(2);
        }
    }
}
