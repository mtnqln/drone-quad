//! One-at-a-time physical model sensitivity sweep for the Round 3 winning gains.
//!
//! Uses dedicated seeds `SENS_BASE = 0xF000_0000`, measuring `Gust + Step + DescentReal`
//! composite `S_real` and crashes against `Present = CascadeGains::PRESENT` (explicitly
//! passed via `contest::sim::ControllerKind::Present`, independent of `Noyau::new`).
//!
//! Sweeps (one assumption at a time around nominal):
//! - Thrust scale: `[0.4, 0.5, 0.65, 0.8, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0]`
//!   (raises `poussee_max_chassis` so high thrust is not silently clamped at 12 N,
//!   and re-trims `Pilote` to the scaled thrust so hover authority is isolated)
//! - Motor lag `tau_moteur` (nominal 25 ms): `[0.3, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0]x`
//! - Air drag `trainee` (nominal 0.15 N*s/m): `[0.25, 0.5, 1.0, 2.0, 4.0]x`
//! - Loop delay `retard`: `[0, 1, 2, 3, 5, 7.5, 10, 15, 20]` ms
//!
//! Run:
//!   cargo run --offline --release -j 2 --package contest --example sensitivity

use contest::{
    fleets::{FlightSpec, Group},
    present::CascadeGains,
    sim::{run_fleet, ControllerKind},
    stats::{composite_score_point_real, DroneGroupResults},
};
use simu::{
    boucle::RETARD_MAX,
    params::ParamsDrone,
    params_generes::{GRAND_DRONE, GRAVITE_M_S2, PETIT_DRONE},
    study::trim,
};
use std::time::Instant;

const SENS_BASE: u64 = 0xF000_0000;
const GROUPS: [Group; 3] = [Group::Gust, Group::Step, Group::DescentReal];

const GRAND_GAINS: CascadeGains = CascadeGains {
    angle_kp: 3.45,
    kp: 0.16,
    ki: 0.28,
    kd: 0.0019,
    yaw_kp: 0.72,
    yaw_ki: 0.35,
    d_clamp: 0.065,
};

const PETIT_GAINS: CascadeGains = CascadeGains {
    angle_kp: 3.05,
    kp: 0.16,
    ki: 0.28,
    kd: 0.0016,
    yaw_kp: 0.85,
    yaw_ki: 0.35,
    d_clamp: 0.065,
};

fn winning_gains(drone: &ParamsDrone) -> CascadeGains {
    if drone.nom == "grand-drone" {
        GRAND_GAINS
    } else {
        PETIT_GAINS
    }
}

#[derive(Clone, Copy, Debug)]
struct Point {
    val: f64,
    s_real: f64,
    base_crashes: usize,
    cand_crashes: usize,
    gust_base: f64,
    gust_cand: f64,
    delay_base: f64,
    delay_cand: f64,
}

impl Point {
    fn safe(self) -> bool {
        self.s_real < 1.0 && self.cand_crashes <= self.base_crashes
    }
}

fn eval_point(
    base_specs: &[FlightSpec],
    mutate: impl Fn(&mut FlightSpec),
    per_group: usize,
    hz: u32,
    cand: CascadeGains,
    val: f64,
) -> Point {
    let mut specs = base_specs.to_vec();
    for s in &mut specs {
        mutate(s);
    }
    let base_flat = run_fleet(&specs, ControllerKind::Present, hz, 2);
    let cand_flat = run_fleet(&specs, ControllerKind::PresentTuned(cand), hz, 2);
    let base = DroneGroupResults::from_flat(&GROUPS, per_group, base_flat);
    let cand_r = DroneGroupResults::from_flat(&GROUPS, per_group, cand_flat);
    Point {
        val,
        s_real: composite_score_point_real(&cand_r, &base),
        base_crashes: base.total_crashes(),
        cand_crashes: cand_r.total_crashes(),
        gust_base: base.mean_gust_err(),
        gust_cand: cand_r.mean_gust_err(),
        delay_base: base.mean_delay_ms(),
        delay_cand: cand_r.mean_delay_ms(),
    }
}

fn safe_interval(points: &[Point], fmt: impl Fn(f64) -> String) -> String {
    let good: Vec<f64> = points.iter().filter(|p| p.safe()).map(|p| p.val).collect();
    if good.is_empty() {
        return "NONE".to_string();
    }
    // Report the contiguous interval containing nominal if present, plus any non-contiguous note.
    let min_v = good[0];
    let max_v = *good.last().unwrap();
    let all_contiguous = points
        .iter()
        .filter(|p| p.val >= min_v && p.val <= max_v)
        .all(|p| p.safe());
    if all_contiguous {
        format!("[{}, {}]", fmt(min_v), fmt(max_v))
    } else {
        let vals: Vec<String> = good.into_iter().map(fmt).collect();
        format!("{{{}}}", vals.join(", "))
    }
}

#[allow(clippy::too_many_arguments)]
fn run_sweep(
    name: &str,
    unit: &str,
    values: &[f64],
    drone: &'static ParamsDrone,
    hz: u32,
    per_group: u64,
    mutate: impl Fn(&mut FlightSpec, f64),
    fmt: impl Fn(f64) -> String,
) {
    let cand = winning_gains(drone);
    let base_specs = FlightSpec::fleet(drone, SENS_BASE, &GROUPS, per_group, hz);
    let mut points = Vec::with_capacity(values.len());
    for &v in values {
        points.push(eval_point(
            &base_specs,
            |s| mutate(s, v),
            per_group as usize,
            hz,
            cand,
            v,
        ));
    }
    let interval = safe_interval(&points, &fmt);
    println!(
        "\n[{name}] {} @ {hz} Hz ({} flights/point) — safe interval (S_real<1.0 & cand_crashes<=base): {interval} {unit}",
        drone.nom,
        GROUPS.len() as u64 * per_group
    );
    println!(
        "  {:>8} {:>8} {:>11} {:>11} {:>10} {:>6}",
        unit, "S_real", "gust b/c", "delay b/c", "crash b/c", "ok?"
    );
    for p in &points {
        println!(
            "  {:>8} {:>8.4} {:>5.2}/{:<5.2} {:>5.1}/{:<5.1} {:>4}/{:<5} {:>6}",
            fmt(p.val),
            p.s_real,
            p.gust_base,
            p.gust_cand,
            p.delay_base,
            p.delay_cand,
            p.base_crashes,
            p.cand_crashes,
            if p.safe() { "OK" } else { "FAIL" }
        );
    }
}

fn main() {
    let per_group: u64 = std::env::args()
        .skip(1)
        .collect::<Vec<_>>()
        .windows(2)
        .find(|w| w[0] == "--per-group")
        .and_then(|w| w[1].parse().ok())
        .unwrap_or(8); // 8/group * 3 groups = 24 flights/point

    let t0 = Instant::now();
    println!(
        "Sensitivity sweep (SENS_BASE=0x{SENS_BASE:08X}, Gust+Step+DescentReal, {per_group}/group = {} flights/point)",
        GROUPS.len() as u64 * per_group
    );
    println!("Reference: Present = CascadeGains::PRESENT (4.5, 0.12, 0.04, 0.003, 0.25, 0.05)");
    println!("Note: Thrust sweep raises poussee_max_chassis to avoid silent 12 N clamping and re-trims Pilote.");

    let thrust_vals = [0.4, 0.5, 0.65, 0.8, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0];
    let tau_mults = [0.3, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0];
    let drag_mults = [0.25, 0.5, 1.0, 2.0, 4.0];
    let delay_ms = [0.0, 1.0, 2.0, 3.0, 5.0, 7.5, 10.0, 15.0, 20.0];

    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        for hz in [2000u32, 8000] {
            // 1. Thrust scale (around nominal poussee_max_moteur_n)
            run_sweep(
                "thrust",
                "x",
                &thrust_vals,
                drone,
                hz,
                per_group,
                |s, scale| {
                    let f = drone.poussee_max_moteur_n * scale;
                    s.essai.physique.poussee_max_moteur = f;
                    s.essai.physique.poussee_max_chassis =
                        s.essai.physique.poussee_max_chassis.max(f);
                    // Reset to the linear hover fraction for the scaled thrust before re-applying
                    // the motor curve once via `trim` (avoiding double-trimming).
                    s.pilote.equilibre =
                        (s.essai.physique.masse * GRAVITE_M_S2 / (4.0 * f)).clamp(0.05, 0.99);
                    trim(&mut s.pilote, s.essai.power);
                },
                |v| format!("{v:.2}"),
            );

            // 2. Motor lag tau_moteur (nominal 25 ms)
            run_sweep(
                "tau_moteur",
                "ms",
                &tau_mults,
                drone,
                hz,
                per_group,
                |s, mult| {
                    s.essai.physique.tau_moteur = drone.constante_temps_moteur_s * mult;
                },
                |v| format!("{:.1}", v * drone.constante_temps_moteur_s * 1000.0),
            );

            // 3. Air drag trainee (nominal 0.15 N*s/m)
            run_sweep(
                "drag",
                "x",
                &drag_mults,
                drone,
                hz,
                per_group,
                |s, mult| {
                    s.essai.physique.trainee = drone.trainee_lineaire_n_s_m * mult;
                },
                |v| format!("{v:.2}"),
            );

            // 4. Loop delay retard (0..20 ms)
            run_sweep(
                "delay",
                "ms",
                &delay_ms,
                drone,
                hz,
                per_group,
                |s, ms| {
                    let ticks = (ms * f64::from(hz) / 1000.0).round() as usize;
                    assert!(ticks <= RETARD_MAX, "delay {ms} ms exceeds RETARD_MAX");
                    s.essai.retard = ticks;
                },
                |v| format!("{v:.1}"),
            );
        }
    }

    println!("\nCompleted in {:.1} s.", t0.elapsed().as_secs_f64());
}
