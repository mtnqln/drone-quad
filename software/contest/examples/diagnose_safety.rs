//! Diagnostic binary for safety gates that constrain flight controller gains.
//!
//! Covers:
//! 1. `vol/tests/night_review.rs:471` (`battery_and_failsafe_descent_interact_cleanly`)
//! 2. `simu/tests/wild_takeoff.rs` mid-air prop loss (seed 604, motor 0 loss at 2.0 s and 2.5 s)
//! 3. `simu/tests/vols.rs` (`marges_de_stabilite`) and `simu/tests/gains_study.rs`
//!    (`pure_gust_error_is_observer_limited`)

use controle::{
    battery::{BatteryFault, BatteryLevel, BatteryLimits},
    guard::{Mode as VolMode, Request},
    safety::CutReason,
    Gains, Mesures as VolMesures, Profil, Vol,
};
use simu::{
    alea::{melanger, Alea},
    boucle::{simuler, Essai},
    campagne::{graine_du_vol, observer, Bilan},
    controleur::{Consigne, Controleur, Mesures as SimMesures, Mode, Noyau, Sortie},
    effects::{Effects, Gusts, Power},
    faults::{run_fault_with, FaultReport, FaultTrial, PlantFault},
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
    pilote::Pilote,
};

const C8: Gains = Gains {
    angle_kp: 8.0,
    kp: 0.09,
    ki: 0.20,
    kd: 0.0015,
    yaw_kp: 0.25,
    yaw_ki: 0.05,
};

const PRESENT_TUNED_GRAND: Gains = Gains {
    angle_kp: 3.0,
    kp: 0.301,
    ki: 0.077,
    kd: 0.0012,
    yaw_kp: 0.597,
    yaw_ki: 0.154,
};

const PRESENT_TUNED_PETIT: Gains = Gains {
    angle_kp: 3.0,
    kp: 0.169,
    ki: 0.204,
    kd: 0.0029,
    yaw_kp: 0.555,
    yaw_ki: 0.146,
};

// --- Section 1: night_review.rs:471 ---

fn nr_profil() -> Profil {
    Profil {
        gaz_descente: 0.26,
        drag: 0.13,
        angles: [0.; 3],
        frequence: 68.,
        bande: None,
    }
}

fn nr_live_m(t: u64) -> VolMesures {
    VolMesures {
        temps_us: t,
        imu_us: t,
        gyro: [(t % 251) as f32 * 0.0002; 3],
        accel: [0., 0., 9.81],
        rpm: None,
        aide_demandee: false,
    }
}

fn nr_req(enabled: bool, throttle: f32) -> Request {
    Request {
        age_us: 0,
        enabled,
        axes: [0.; 3],
        throttle,
    }
}

fn nr_ripple(base: f32, step: u64) -> f32 {
    base + if step.is_multiple_of(2) { 0.0 } else { 0.005 }
}

#[derive(Clone, Copy, Debug)]
struct NrResult {
    min_motor: f32,
    min_motor_idx: usize,
    min_step: u64,
    min_moteurs: [f32; 4],
    min_angles_deg: [f32; 3],
    min_gyro: [f32; 3],
    min_d: [f32; 3],
    cap_before: f32,
    all_descent: bool,
    recover_ok: bool,
    cut_ok: bool,
    pass_floor: bool,
}

fn run_night_review(gains: Gains) -> NrResult {
    let mut v = Vol::<400>::initialiser(nr_profil())
        .unwrap()
        .with_gains(gains)
        .unwrap();
    v.set_battery(BatteryLimits::GRAND_DRONE).unwrap();
    let dt = 2500u64;
    let mut t = 0u64;

    assert_eq!(
        v.pas_battery(nr_live_m(t), Some(nr_req(true, 0.0)), None, Some(12.2))
            .mode,
        VolMode::Pilot
    );
    for step in 1..=(400 * 10) {
        t += dt;
        v.pas_battery(
            nr_live_m(t),
            Some(nr_req(true, 0.8)),
            None,
            Some(nr_ripple(9.2, step)),
        );
    }
    let cap_before = v.battery().throttle_cap;
    let limited_ok = v.battery().level == BatteryLevel::Limited;

    let mut min_motor = f32::INFINITY;
    let mut min_motor_idx = 0usize;
    let mut min_step = 0u64;
    let mut min_moteurs = [0.0; 4];
    let mut min_angles_deg = [0.0; 3];
    let mut min_gyro = [0.0; 3];
    let mut all_descent = limited_ok;
    for step in 1..=400 {
        t += dt;
        let out = v.pas_battery(nr_live_m(t), None, None, Some(nr_ripple(9.5, step)));
        if out.mode != VolMode::Descent {
            all_descent = false;
        }
        for (idx, &m) in out.moteurs.iter().enumerate() {
            if m < min_motor {
                min_motor = m;
                min_motor_idx = idx;
                min_step = step;
                min_moteurs = out.moteurs;
                min_angles_deg = out.angles.map(f32::to_degrees);
                min_gyro = out.gyro;
            }
        }
    }
    let dx = 0.25 * (-min_moteurs[0] - min_moteurs[1] + min_moteurs[2] + min_moteurs[3]);
    let dy = 0.25 * (min_moteurs[0] - min_moteurs[1] + min_moteurs[2] - min_moteurs[3]);
    let dz = 0.25 * (min_moteurs[0] - min_moteurs[1] - min_moteurs[2] + min_moteurs[3]);

    t += dt;
    let out = v.pas_battery(nr_live_m(t), Some(nr_req(true, 0.5)), None, Some(11.5));
    let recover_ok = out.mode == VolMode::Pilot
        && v.battery().level == BatteryLevel::Limited
        && v.battery().throttle_cap <= cap_before + 1e-6
        && v.battery().fault == BatteryFault::None;

    let mut cut = false;
    for step in 1..=1300 {
        t += dt;
        if v.pas_battery(nr_live_m(t), None, None, Some(nr_ripple(9.5, step)))
            .mode
            == VolMode::Cut
        {
            cut = true;
            break;
        }
    }
    t += dt;
    let idle = v
        .pas_battery(nr_live_m(t), Some(nr_req(false, 0.0)), None, Some(11.8))
        .mode
        == VolMode::Idle;
    let cut_ok = cut
        && idle
        && v.battery().throttle_cap == 1.0
        && v.battery().level != BatteryLevel::Limited;

    NrResult {
        min_motor,
        min_motor_idx,
        min_step,
        min_moteurs,
        min_angles_deg,
        min_gyro,
        min_d: [dx, dy, dz],
        cap_before,
        all_descent,
        recover_ok,
        cut_ok,
        pass_floor: all_descent && min_motor > 0.15,
    }
}

fn find_max_ki(base: Gains) -> f32 {
    let mut lo = 0.0_f32;
    let mut hi = 1.0_f32;
    if !run_night_review(Gains { ki: lo, ..base }).pass_floor {
        return -1.0;
    }
    if run_night_review(Gains { ki: hi, ..base }).pass_floor {
        return hi;
    }
    for _ in 0..24 {
        let mid = 0.5 * (lo + hi);
        if run_night_review(Gains { ki: mid, ..base }).pass_floor {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

fn section_1_night_review() {
    println!("================================================================");
    println!("SECTION 1: night_review.rs:471 (battery_and_failsafe_descent)");
    println!("================================================================");

    let named = [
        ("DEFAULT", Gains::DEFAULT),
        ("c8", C8),
        ("PresentTuned_grand", PRESENT_TUNED_GRAND),
        ("PresentTuned_petit", PRESENT_TUNED_PETIT),
    ];
    for (name, g) in named {
        let r = run_night_review(g);
        println!(
            "{name:<20} | pass={} min_m={:.5} (m{} @step {}) | cap={:.4} | d=[{:+.4},{:+.4},{:+.4}] | m={:.4?} | ang_deg={:.3?} | g_unb={:.4?} | rec={} cut={}",
            if r.all_descent && r.pass_floor { "PASS" } else { "FAIL" },
            r.min_motor,
            r.min_motor_idx,
            r.min_step,
            r.cap_before,
            r.min_d[0],
            r.min_d[1],
            r.min_d[2],
            r.min_moteurs,
            r.min_angles_deg,
            r.min_gyro,
            r.recover_ok,
            r.cut_ok
        );
    }

    println!("\n--- Exact ki_max boundary (min_motor > 0.15) per gain profile ---");
    for (name, g) in named {
        let ki_max = find_max_ki(g);
        let r_at = run_night_review(Gains {
            ki: ki_max.max(0.0),
            ..g
        });
        println!(
            "{name:<20} | angle_kp={:.3} kp={:.3} kd={:.4} yaw_kp={:.3} yaw_ki={:.3} | ki_max={:.5} (min_m={:.5})",
            g.angle_kp, g.kp, g.kd, g.yaw_kp, g.yaw_ki, ki_max, r_at.min_motor
        );
    }

    println!("\n--- Sweep ki (with DEFAULT other gains) ---");
    for ki in [
        0.00, 0.02, 0.04, 0.08, 0.12, 0.14, 0.16, 0.18, 0.20, 0.25, 0.30,
    ] {
        let r = run_night_review(Gains {
            ki,
            ..Gains::DEFAULT
        });
        println!(
            "ki={ki:.2} | {} min_m={:.5} (m{} @s{}) | d=[{:+.4},{:+.4},{:+.4}] | sum|d|={:.4}",
            if r.all_descent && r.pass_floor {
                "PASS"
            } else {
                "FAIL"
            },
            r.min_motor,
            r.min_motor_idx,
            r.min_step,
            r.min_d[0],
            r.min_d[1],
            r.min_d[2],
            r.min_d[0].abs() + r.min_d[1].abs() + r.min_d[2].abs()
        );
    }

    println!("\n--- Sweep kp (with DEFAULT other gains) ---");
    for kp in [0.04, 0.08, 0.12, 0.16, 0.20, 0.25, 0.30, 0.40, 0.50] {
        let r = run_night_review(Gains {
            kp,
            ..Gains::DEFAULT
        });
        println!(
            "kp={kp:.2} | {} min_m={:.5} (m{} @s{}) | d=[{:+.4},{:+.4},{:+.4}]",
            if r.all_descent && r.pass_floor {
                "PASS"
            } else {
                "FAIL"
            },
            r.min_motor,
            r.min_motor_idx,
            r.min_step,
            r.min_d[0],
            r.min_d[1],
            r.min_d[2]
        );
    }

    println!("\n--- Sweep angle_kp (with DEFAULT other gains) ---");
    for angle_kp in [1.0, 2.0, 3.0, 4.5, 6.0, 8.0, 10.5, 12.0] {
        let r = run_night_review(Gains {
            angle_kp,
            ..Gains::DEFAULT
        });
        println!(
            "angle_kp={angle_kp:4.1} | {} min_m={:.5} (m{} @s{}) | d=[{:+.4},{:+.4},{:+.4}]",
            if r.all_descent && r.pass_floor {
                "PASS"
            } else {
                "FAIL"
            },
            r.min_motor,
            r.min_motor_idx,
            r.min_step,
            r.min_d[0],
            r.min_d[1],
            r.min_d[2]
        );
    }

    println!("\n--- Sweep kd (with DEFAULT other gains) ---");
    for kd in [0.0, 0.001, 0.0015, 0.003, 0.006, 0.01, 0.02] {
        let r = run_night_review(Gains {
            kd,
            ..Gains::DEFAULT
        });
        println!(
            "kd={kd:.4} | {} min_m={:.5} (m{} @s{}) | d=[{:+.4},{:+.4},{:+.4}]",
            if r.all_descent && r.pass_floor {
                "PASS"
            } else {
                "FAIL"
            },
            r.min_motor,
            r.min_motor_idx,
            r.min_step,
            r.min_d[0],
            r.min_d[1],
            r.min_d[2]
        );
    }

    println!("\n--- Sweep yaw_kp (with DEFAULT other gains) ---");
    for yaw_kp in [0.10, 0.25, 0.40, 0.60, 0.80, 1.00, 1.50] {
        let r = run_night_review(Gains {
            yaw_kp,
            ..Gains::DEFAULT
        });
        println!(
            "yaw_kp={yaw_kp:.2} | {} min_m={:.5} (m{} @s{}) | d=[{:+.4},{:+.4},{:+.4}]",
            if r.all_descent && r.pass_floor {
                "PASS"
            } else {
                "FAIL"
            },
            r.min_motor,
            r.min_motor_idx,
            r.min_step,
            r.min_d[0],
            r.min_d[1],
            r.min_d[2]
        );
    }

    println!("\n--- Sweep yaw_ki (with DEFAULT other gains) ---");
    for yaw_ki in [0.00, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50] {
        let r = run_night_review(Gains {
            yaw_ki,
            ..Gains::DEFAULT
        });
        println!(
            "yaw_ki={yaw_ki:.2} | {} min_m={:.5} (m{} @s{}) | d=[{:+.4},{:+.4},{:+.4}]",
            if r.all_descent && r.pass_floor {
                "PASS"
            } else {
                "FAIL"
            },
            r.min_motor,
            r.min_motor_idx,
            r.min_step,
            r.min_d[0],
            r.min_d[1],
            r.min_d[2]
        );
    }

    println!("\n--- Sensitivity at high ki=0.20: sweep yaw_ki & yaw_kp ---");
    for (label, g) in [
        (
            "c8 yaw=0",
            Gains {
                yaw_kp: 0.02,
                yaw_ki: 0.0,
                ..C8
            },
        ),
        ("c8", C8),
        (
            "c8 yaw_kp=.6 yaw_ki=.15",
            Gains {
                yaw_kp: 0.6,
                yaw_ki: 0.15,
                ..C8
            },
        ),
        (
            "PT_grand ki=0.20",
            Gains {
                ki: 0.20,
                ..PRESENT_TUNED_GRAND
            },
        ),
        (
            "PT_grand ki=0.04",
            Gains {
                ki: 0.04,
                ..PRESENT_TUNED_GRAND
            },
        ),
        (
            "PT_petit ki=0.15",
            Gains {
                ki: 0.15,
                ..PRESENT_TUNED_PETIT
            },
        ),
        (
            "PT_petit ki=0.10",
            Gains {
                ki: 0.10,
                ..PRESENT_TUNED_PETIT
            },
        ),
        (
            "PT_petit ki=0.04",
            Gains {
                ki: 0.04,
                ..PRESENT_TUNED_PETIT
            },
        ),
        (
            "DEFAULT ki=0.20 yaw_ki=0",
            Gains {
                ki: 0.20,
                yaw_ki: 0.0,
                ..Gains::DEFAULT
            },
        ),
        (
            "DEFAULT ki=0.17",
            Gains {
                ki: 0.17,
                ..Gains::DEFAULT
            },
        ),
    ] {
        let r = run_night_review(g);
        println!(
            "{label:<24} | {} min_m={:.5} (m{} @s{}) | d=[{:+.4},{:+.4},{:+.4}]",
            if r.all_descent && r.pass_floor {
                "PASS"
            } else {
                "FAIL"
            },
            r.min_motor,
            r.min_motor_idx,
            r.min_step,
            r.min_d[0],
            r.min_d[1],
            r.min_d[2]
        );
    }

    // Print step-by-step evolution at start of Descent for DEFAULT and PT_grand to verify why min occurs
    println!("\n--- Descent tick probe for PT_grand (steps 1, 2, 10, 50, 100, 200, 400) ---");
    for (name, g) in [
        ("DEFAULT", Gains::DEFAULT),
        ("c8", C8),
        ("PT_grand", PRESENT_TUNED_GRAND),
        ("PT_petit", PRESENT_TUNED_PETIT),
    ] {
        let mut v = Vol::<400>::initialiser(nr_profil())
            .unwrap()
            .with_gains(g)
            .unwrap();
        v.set_battery(BatteryLimits::GRAND_DRONE).unwrap();
        let dt = 2500u64;
        let mut t = 0u64;
        v.pas_battery(nr_live_m(t), Some(nr_req(true, 0.0)), None, Some(12.2));
        for step in 1..=(400 * 10) {
            t += dt;
            v.pas_battery(
                nr_live_m(t),
                Some(nr_req(true, 0.8)),
                None,
                Some(nr_ripple(9.2, step)),
            );
        }
        for step in 1..=400 {
            t += dt;
            let out = v.pas_battery(nr_live_m(t), None, None, Some(nr_ripple(9.5, step)));
            if matches!(step, 1 | 2 | 40 | 200 | 400) {
                let m = out.moteurs;
                let dx = 0.25 * (-m[0] - m[1] + m[2] + m[3]);
                let dy = 0.25 * (m[0] - m[1] + m[2] - m[3]);
                let dz = 0.25 * (m[0] - m[1] - m[2] + m[3]);
                println!(
                    "  {name:<8} s={step:>3} min={:.4} m={m:.4?} d=[{dx:+.4},{dy:+.4},{dz:+.4}] ang={:.3?}deg g={:.4?}",
                    m.into_iter().fold(f32::INFINITY, f32::min),
                    out.angles.map(f32::to_degrees),
                    out.gyro
                );
            }
        }
    }
}

// --- Section 2: wild_takeoff.rs mid-air prop loss ---

#[derive(Clone, Copy, Debug)]
struct Snap {
    t_us: u64,
    mode: Mode,
    moteurs: [f64; 4],
    angles: [f64; 3],
    gyro: [f64; 3],
    accel: [f64; 3],
    dx: f64,
    dy: f64,
    dz: f64,
    or0: f64,
    or1: f64,
    or2: f64,
    true_tilt_deg: f64,
    true_omega: [f64; 3],
}

struct TraceKernel<K> {
    inner: K,
    last_state: Option<Etat>,
    cut_snap: Option<Snap>,
    prev_snap: Option<Snap>,
    peak_yaw_rate: f64,
    peak_abs_rp_d: f64,
    max_abs_tilt_rad: f64,
}

impl<K: Controleur> TraceKernel<K> {
    fn new(inner: K) -> Self {
        Self {
            inner,
            last_state: None,
            cut_snap: None,
            prev_snap: None,
            peak_yaw_rate: 0.0,
            peak_abs_rp_d: 0.0,
            max_abs_tilt_rad: 0.0,
        }
    }
}

fn opp_rate(drive: f64, gyro: f64) -> f64 {
    if drive > 0.0 {
        (-gyro).max(0.0)
    } else if drive < 0.0 {
        gyro.max(0.0)
    } else {
        0.0
    }
}

impl<K: Controleur> Controleur for TraceKernel<K> {
    fn etat(&mut self, t_us: u64, e: &Etat) {
        self.last_state = Some(*e);
        self.inner.etat(t_us, e);
    }
    fn tension(&mut self, v: Option<f64>) {
        self.inner.tension(v);
    }
    fn cut_reason(&self) -> Option<CutReason> {
        self.inner.cut_reason()
    }
    fn pas(&mut self, m: &SimMesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let s = self.inner.pas(m, radio, aide);
        let mo = s.moteurs;
        let dx = 0.25 * (-mo[0] - mo[1] + mo[2] + mo[3]);
        let dy = 0.25 * (mo[0] - mo[1] + mo[2] - mo[3]);
        let dz = 0.25 * (mo[0] - mo[1] - mo[2] + mo[3]);
        let (true_tilt_deg, true_omega) = match self.last_state {
            Some(e) => (
                e.cos_inclinaison().clamp(-1.0, 1.0).acos().to_degrees(),
                e.omega,
            ),
            None => (0.0, [0.0; 3]),
        };
        let snap = Snap {
            t_us: m.temps_us,
            mode: s.mode,
            moteurs: mo,
            angles: s.angles,
            gyro: m.gyro,
            accel: m.accel,
            dx,
            dy,
            dz,
            or0: opp_rate(dx, m.gyro[0]),
            or1: opp_rate(dy, m.gyro[1]),
            or2: opp_rate(dz, m.gyro[2]),
            true_tilt_deg,
            true_omega,
        };
        if s.mode == Mode::Pilote {
            self.peak_yaw_rate = self.peak_yaw_rate.max(m.gyro[2].abs());
            self.peak_abs_rp_d = self.peak_abs_rp_d.max(dx.abs() + dy.abs());
            self.max_abs_tilt_rad = self
                .max_abs_tilt_rad
                .max(s.angles[0].abs().max(s.angles[1].abs()));
            self.prev_snap = Some(snap);
        } else if matches!(s.mode, Mode::Arret | Mode::Coupure) && self.cut_snap.is_none() {
            self.cut_snap = Some(snap);
        }
        s
    }
}

/// Infer which `Safety::step` branch fired at `cut_snap` using the pre-cut tick `prev_snap`.
fn infer_safety_branch(
    reason: Option<CutReason>,
    prev: Option<Snap>,
    cut: Option<Snap>,
) -> &'static str {
    let Some(reason) = reason else {
        return "none";
    };
    let (Some(p), Some(c)) = (prev, cut) else {
        return "unknown";
    };
    match reason {
        CutReason::UpsideDown => "INVERTED_ACCEL_Z(<-3.5)",
        CutReason::Blocked => "BLOCKED",
        CutReason::WildTakeoff => "WILD_TAKEOFF",
        CutReason::Crash => {
            let max_tilt = p.angles[0].abs().max(p.angles[1].abs());
            if c.accel[2] >= 150.0 {
                "SPIN_HOLD_US+ACCEL_RAIL"
            } else if max_tilt >= 1.25
                && ((p.dx.abs() >= 0.20 && p.or0 >= 2.5) || (p.dy.abs() >= 0.20 && p.or1 >= 2.5))
            {
                "FLIGHT_FLIP_RAD(>=1.25,or>=2.5)"
            } else if max_tilt >= 1.0
                && ((p.dx.abs() >= 0.20 && p.or0 >= 5.0) || (p.dy.abs() >= 0.20 && p.or1 >= 5.0))
            {
                "FLIGHT_OPP_RATE(tilt>=1.0,or>=5.0)"
            } else if p.dz.abs() >= 0.25 && p.or2 >= 6.0 {
                "FLIGHT_YAW_RATE(dz>=0.25,or2>=6.0)"
            } else {
                "CRASH_OTHER(check_trace)"
            }
        }
    }
}

fn run_prop_loss(
    drone: &'static ParamsDrone,
    hz: u32,
    at_us: u64,
    duration_us: u64,
    gains: Gains,
    clip_accel: bool,
) -> (FaultReport, Option<Snap>, Option<Snap>, f64, f64, f64) {
    let loss = PlantFault::MidAirPropLoss { motor: 0, at_us };
    let mut t = FaultTrial::in_flight(drone, loss, 604);
    t.duration_us = duration_us;
    t.clip_accel = clip_accel;
    let angles = t.kernel_angles.unwrap_or_else(|| t.start.angles());
    fn run_const<const F: u32>(
        t: &FaultTrial,
        angles: [f64; 3],
        gains: Gains,
    ) -> (FaultReport, Option<Snap>, Option<Snap>, f64, f64, f64) {
        let k = Noyau::<F>::new(t.drone, angles)
            .unwrap()
            .with_gains(gains)
            .unwrap();
        let mut tk = TraceKernel::new(k);
        let r = run_fault_with(t, F, &mut tk).unwrap();
        (
            r,
            tk.prev_snap,
            tk.cut_snap,
            tk.peak_yaw_rate,
            tk.peak_abs_rp_d,
            tk.max_abs_tilt_rad,
        )
    }
    match hz {
        400 => run_const::<400>(&t, angles, gains),
        8000 => run_const::<8000>(&t, angles, gains),
        _ => panic!("unsupported hz {hz}"),
    }
}

fn print_prop_loss_row(
    label: &str,
    drone: &'static ParamsDrone,
    hz: u32,
    at_us: u64,
    dur_us: u64,
    gains: Gains,
) {
    let (r, prev, cut, pyaw, prpd, ptilt) = run_prop_loss(drone, hz, at_us, dur_us, gains, false);
    let end_tilt = r.end.cos_inclinaison().clamp(-1.0, 1.0).acos().to_degrees();
    let branch = infer_safety_branch(r.cut_reason, prev, cut);
    println!(
        "{label:<18} {:<11} {:>4} Hz @{:.1}s | mode={:?} reason={:?} cut_us={:?} tilt_cut={:?} end_z={:.2}m end_tilt={:.1}deg max_w={:.2} | pk_yaw={:.2} pk_rpd={:.2} pk_t={:.2}rad | {branch}",
        drone.nom,
        hz,
        at_us as f64 * 1e-6,
        r.final_mode,
        r.cut_reason,
        r.cut_us,
        r.tilt_at_cut_deg.map(|v| (v * 10.0).round() / 10.0),
        r.end.position[2],
        end_tilt,
        r.max_omega_before_cut,
        pyaw,
        prpd,
        ptilt,
    );
    if let (Some(p), Some(c)) = (prev, cut) {
        println!(
            "    pre-cut t={}us: m={:.3?} d=[{:+.3},{:+.3},{:+.3}] ang=[{:+.2},{:+.2}]rad g=[{:+.2},{:+.2},{:+.2}] or=[{:.2},{:.2},{:.2}] a_cut={:.2?}",
            p.t_us,
            p.moteurs,
            p.dx,
            p.dy,
            p.dz,
            p.angles[0],
            p.angles[1],
            p.gyro[0],
            p.gyro[1],
            p.gyro[2],
            p.or0,
            p.or1,
            p.or2,
            c.accel,
        );
        let _ = (p.true_tilt_deg, p.true_omega, c.mode, c.t_us);
    }
}

fn section_2_prop_loss() {
    println!("\n================================================================");
    println!("SECTION 2: wild_takeoff.rs mid-air prop loss (seed 604, motor 0)");
    println!("================================================================");

    let cases = [
        ("DEFAULT", Gains::DEFAULT),
        ("c8", C8),
        ("PT_grand", PRESENT_TUNED_GRAND),
        ("PT_petit", PRESENT_TUNED_PETIT),
    ];

    for (at_us, dur_us) in [(2_000_000, 3_500_000), (2_500_000, 4_000_000)] {
        println!(
            "\n--- Prop loss at {:.1} s (dur {:.1} s), clip_accel=false ---",
            at_us as f64 * 1e-6,
            dur_us as f64 * 1e-6
        );
        for drone in TOUS {
            for hz in [400, 8000] {
                for (label, g) in cases {
                    print_prop_loss_row(label, drone, hz, at_us, dur_us, g);
                }
            }
        }
    }

    println!("\n--- grand-drone single-gain sweeps (at 2.0 s / dur 3.5 s and at 2.5 s / dur 4.0 s, 400 Hz) ---");
    let grand = ParamsDrone::par_nom("grand-drone").unwrap();
    for (at_us, dur_us) in [(2_000_000, 3_500_000), (2_500_000, 4_000_000)] {
        println!(
            "\n  [grand 400 Hz @ {:.1}s] Sweep ki (DEFAULT others):",
            at_us as f64 * 1e-6
        );
        for ki in [
            0.00, 0.02, 0.04, 0.06, 0.08, 0.10, 0.12, 0.15, 0.20, 0.25, 0.30,
        ] {
            let g = Gains {
                ki,
                ..Gains::DEFAULT
            };
            let (r, prev, cut, py, pr, pt) = run_prop_loss(grand, 400, at_us, dur_us, g, false);
            let branch = infer_safety_branch(r.cut_reason, prev, cut);
            let end_t = r.end.cos_inclinaison().clamp(-1.0, 1.0).acos().to_degrees();
            println!(
                "    ki={ki:.2} | {:?} cut={:?} end_z={:.2}m end_tilt={:.1}deg pk_w={:.2} pk_yaw={:.2} pk_rpd={:.2} pk_t={:.2} | {branch}",
                r.cut_reason, r.cut_us, r.end.position[2], end_t, r.max_omega_before_cut, py, pr, pt
            );
        }

        println!(
            "  [grand 400 Hz @ {:.1}s] Sweep kp (DEFAULT others):",
            at_us as f64 * 1e-6
        );
        for kp in [0.06, 0.09, 0.12, 0.16, 0.20, 0.25, 0.30, 0.40] {
            let g = Gains {
                kp,
                ..Gains::DEFAULT
            };
            let (r, prev, cut, py, pr, pt) = run_prop_loss(grand, 400, at_us, dur_us, g, false);
            let branch = infer_safety_branch(r.cut_reason, prev, cut);
            let end_t = r.end.cos_inclinaison().clamp(-1.0, 1.0).acos().to_degrees();
            println!(
                "    kp={kp:.2} | {:?} cut={:?} end_z={:.2}m end_tilt={:.1}deg pk_w={:.2} pk_yaw={:.2} pk_rpd={:.2} pk_t={:.2} | {branch}",
                r.cut_reason, r.cut_us, r.end.position[2], end_t, r.max_omega_before_cut, py, pr, pt
            );
        }

        println!(
            "  [grand 400 Hz @ {:.1}s] Sweep angle_kp (DEFAULT others):",
            at_us as f64 * 1e-6
        );
        for angle_kp in [2.0, 3.0, 4.5, 6.0, 8.0, 10.5] {
            let g = Gains {
                angle_kp,
                ..Gains::DEFAULT
            };
            let (r, prev, cut, py, pr, pt) = run_prop_loss(grand, 400, at_us, dur_us, g, false);
            let branch = infer_safety_branch(r.cut_reason, prev, cut);
            let end_t = r.end.cos_inclinaison().clamp(-1.0, 1.0).acos().to_degrees();
            println!(
                "    angle_kp={angle_kp:4.1} | {:?} cut={:?} end_z={:.2}m end_tilt={:.1}deg pk_w={:.2} pk_yaw={:.2} pk_rpd={:.2} pk_t={:.2} | {branch}",
                r.cut_reason, r.cut_us, r.end.position[2], end_t, r.max_omega_before_cut, py, pr, pt
            );
        }

        println!(
            "  [grand 400 Hz @ {:.1}s] Sweep kd (DEFAULT others):",
            at_us as f64 * 1e-6
        );
        for kd in [0.0, 0.001, 0.0015, 0.003, 0.006] {
            let g = Gains {
                kd,
                ..Gains::DEFAULT
            };
            let (r, prev, cut, py, pr, pt) = run_prop_loss(grand, 400, at_us, dur_us, g, false);
            let branch = infer_safety_branch(r.cut_reason, prev, cut);
            let end_t = r.end.cos_inclinaison().clamp(-1.0, 1.0).acos().to_degrees();
            println!(
                "    kd={kd:.4} | {:?} cut={:?} end_z={:.2}m end_tilt={:.1}deg pk_w={:.2} pk_yaw={:.2} pk_rpd={:.2} pk_t={:.2} | {branch}",
                r.cut_reason, r.cut_us, r.end.position[2], end_t, r.max_omega_before_cut, py, pr, pt
            );
        }

        println!(
            "  [grand 400 Hz @ {:.1}s] Sweep yaw_kp (DEFAULT others):",
            at_us as f64 * 1e-6
        );
        for yaw_kp in [0.10, 0.25, 0.40, 0.60, 0.80] {
            let g = Gains {
                yaw_kp,
                ..Gains::DEFAULT
            };
            let (r, prev, cut, py, pr, pt) = run_prop_loss(grand, 400, at_us, dur_us, g, false);
            let branch = infer_safety_branch(r.cut_reason, prev, cut);
            let end_t = r.end.cos_inclinaison().clamp(-1.0, 1.0).acos().to_degrees();
            println!(
                "    yaw_kp={yaw_kp:.2} | {:?} cut={:?} end_z={:.2}m end_tilt={:.1}deg pk_w={:.2} pk_yaw={:.2} pk_rpd={:.2} pk_t={:.2} | {branch}",
                r.cut_reason, r.cut_us, r.end.position[2], end_t, r.max_omega_before_cut, py, pr, pt
            );
        }

        println!(
            "  [grand 400 Hz @ {:.1}s] Sweep yaw_ki (DEFAULT others):",
            at_us as f64 * 1e-6
        );
        for yaw_ki in [0.00, 0.05, 0.15, 0.25] {
            let g = Gains {
                yaw_ki,
                ..Gains::DEFAULT
            };
            let (r, prev, cut, py, pr, pt) = run_prop_loss(grand, 400, at_us, dur_us, g, false);
            let branch = infer_safety_branch(r.cut_reason, prev, cut);
            let end_t = r.end.cos_inclinaison().clamp(-1.0, 1.0).acos().to_degrees();
            println!(
                "    yaw_ki={yaw_ki:.2} | {:?} cut={:?} end_z={:.2}m end_tilt={:.1}deg pk_w={:.2} pk_yaw={:.2} pk_rpd={:.2} pk_t={:.2} | {branch}",
                r.cut_reason, r.cut_us, r.end.position[2], end_t, r.max_omega_before_cut, py, pr, pt
            );
        }
    }

    println!("\n--- grand-drone c8 ablation (400 Hz @ 2.5s, dur 4.0s) ---");
    for (label, g) in [
        ("c8_full", C8),
        (
            "c8_only_akp=8.0",
            Gains {
                angle_kp: 8.0,
                ..Gains::DEFAULT
            },
        ),
        (
            "c8_only_kp=0.09",
            Gains {
                kp: 0.09,
                ..Gains::DEFAULT
            },
        ),
        (
            "c8_only_ki=0.20",
            Gains {
                ki: 0.20,
                ..Gains::DEFAULT
            },
        ),
        (
            "c8_only_kd=0.0015",
            Gains {
                kd: 0.0015,
                ..Gains::DEFAULT
            },
        ),
        ("c8_no_ki(0.04)", Gains { ki: 0.04, ..C8 }),
        ("c8_ki=0.08", Gains { ki: 0.08, ..C8 }),
        ("c8_ki=0.12", Gains { ki: 0.12, ..C8 }),
        (
            "PTg_no_ki(0.04)",
            Gains {
                ki: 0.04,
                ..PRESENT_TUNED_GRAND
            },
        ),
        (
            "PTg_no_akp(4.5)",
            Gains {
                angle_kp: 4.5,
                ..PRESENT_TUNED_GRAND
            },
        ),
        (
            "PTg_no_kp(0.12)",
            Gains {
                kp: 0.12,
                ..PRESENT_TUNED_GRAND
            },
        ),
        (
            "PTg_no_yaw(def)",
            Gains {
                yaw_kp: 0.25,
                yaw_ki: 0.05,
                ..PRESENT_TUNED_GRAND
            },
        ),
        (
            "PTg_no_kd(0.003)",
            Gains {
                kd: 0.003,
                ..PRESENT_TUNED_GRAND
            },
        ),
    ] {
        print_prop_loss_row(label, grand, 400, 2_500_000, 4_000_000, g);
    }

    println!("\n--- grand-drone free-air prop loss (z=20m, no ground hit) ---");
    for (at_us, dur_us) in [(2_000_000, 3_500_000), (2_500_000, 4_000_000)] {
        for hz in [400, 8000] {
            for (label, g) in cases {
                let loss = PlantFault::MidAirPropLoss { motor: 0, at_us };
                let mut t = FaultTrial::in_flight(grand, loss, 604);
                t.start = Etat::stationnaire(grand, 20.0, [0.0; 3]);
                t.duration_us = dur_us;
                let angles = t.kernel_angles.unwrap_or_else(|| t.start.angles());
                let (r, prev, cut, py, pr, pt) = match hz {
                    400 => {
                        let mut tk = TraceKernel::new(
                            Noyau::<400>::new(grand, angles)
                                .unwrap()
                                .with_gains(g)
                                .unwrap(),
                        );
                        let r = run_fault_with(&t, 400, &mut tk).unwrap();
                        (
                            r,
                            tk.prev_snap,
                            tk.cut_snap,
                            tk.peak_yaw_rate,
                            tk.peak_abs_rp_d,
                            tk.max_abs_tilt_rad,
                        )
                    }
                    8000 => {
                        let mut tk = TraceKernel::new(
                            Noyau::<8000>::new(grand, angles)
                                .unwrap()
                                .with_gains(g)
                                .unwrap(),
                        );
                        let r = run_fault_with(&t, 8000, &mut tk).unwrap();
                        (
                            r,
                            tk.prev_snap,
                            tk.cut_snap,
                            tk.peak_yaw_rate,
                            tk.peak_abs_rp_d,
                            tk.max_abs_tilt_rad,
                        )
                    }
                    _ => unreachable!(),
                };
                let end_t = r.end.cos_inclinaison().clamp(-1.0, 1.0).acos().to_degrees();
                let branch = infer_safety_branch(r.cut_reason, prev, cut);
                println!(
                    "  {label:<10} {hz:>4} Hz @{:.1}s z=20 | {:?} reason={:?} cut={:?} end_z={:.2}m end_tilt={:.1}deg pk_w={:.2} pk_yaw={:.2} pk_rpd={:.2} pk_t={:.2} | {branch}",
                    at_us as f64 * 1e-6, r.final_mode, r.cut_reason, r.cut_us, r.end.position[2], end_t, r.max_omega_before_cut, py, pr, pt
                );
            }
        }
    }

    println!("\n--- grand-drone angle_kp=2.0 trace & fine kp flip boundary (400 Hz @ 2.5s) ---");
    print_prop_loss_row(
        "akp=2.0",
        grand,
        400,
        2_500_000,
        4_000_000,
        Gains {
            angle_kp: 2.0,
            ..Gains::DEFAULT
        },
    );
    for kp in [0.090, 0.095, 0.100, 0.105, 0.110, 0.115, 0.120] {
        let g = Gains {
            kp,
            ..Gains::DEFAULT
        };
        let (r, prev, cut, py, pr, pt) = run_prop_loss(grand, 400, 2_500_000, 4_000_000, g, false);
        let branch = infer_safety_branch(r.cut_reason, prev, cut);
        println!(
            "  kp={kp:.3} | {:?} cut={:?} tilt_cut={:?} pk_yaw={:.2} pk_rpd={:.2} pk_t={:.2} | {branch}",
            r.cut_reason, r.cut_us, r.tilt_at_cut_deg.map(|v| (v * 10.0).round() / 10.0), py, pr, pt
        );
    }

    println!("\n--- grand-drone clip_accel=true check (2.0s / 3.5s, 400 & 8000 Hz) ---");
    for hz in [400, 8000] {
        for (label, g) in [
            ("DEFAULT", Gains::DEFAULT),
            ("c8", C8),
            ("PT_grand", PRESENT_TUNED_GRAND),
        ] {
            let (r, prev, cut, py, pr, pt) =
                run_prop_loss(grand, hz, 2_000_000, 3_500_000, g, true);
            let branch = infer_safety_branch(r.cut_reason, prev, cut);
            println!(
                "  {label:<10} {hz:>4} Hz clip=true | {:?} cut_us={:?} hard={:.2}m/s zero_out={} pk_yaw={:.2} pk_rpd={:.2} pk_t={:.2} | {branch}",
                r.cut_reason, r.cut_us, r.hardest_landing_m_s, r.zero_output, py, pr, pt
            );
        }
    }
}

// --- Section 3: vols.rs stability margins & gains_study.rs pure gust ---

fn calme(p: &'static ParamsDrone, duree_us: u64, angles: [f64; 3]) -> Essai {
    let mut e = Essai::new(p, Etat::stationnaire(p, 2.0, angles), duree_us, 1);
    e.capteurs.amplitude_gyro = 0.0;
    e.capteurs.amplitude_accel = 0.0;
    e.capteurs.bruit_gyro = 1e-5;
    e.capteurs.bruit_accel = 0.0;
    e
}

fn observer_with_gains(e: &Essai, hz: u32, p: &Pilote, gains: Gains) -> Bilan {
    match hz {
        400 => {
            let mut k = Noyau::<400>::new(e.drone, e.depart.angles())
                .unwrap()
                .with_gains(gains)
                .unwrap();
            observer(e, 400, &mut k, p, None).unwrap()
        }
        8000 => {
            let mut k = Noyau::<8000>::new(e.drone, e.depart.angles())
                .unwrap()
                .with_gains(gains)
                .unwrap();
            observer(e, 8000, &mut k, p, None).unwrap()
        }
        _ => panic!("unsupported hz {hz}"),
    }
}

fn section_3_margins_and_gusts() {
    println!("\n================================================================");
    println!("SECTION 3: vols.rs marges_de_stabilite & gains_study.rs pure gust");
    println!("================================================================");

    let grand = ParamsDrone::par_nom("grand-drone").unwrap();
    let petit = ParamsDrone::par_nom("petit-drone").unwrap();
    let specs = [
        (
            grand,
            12_500u32,
            4.0_f64,
            &[
                ("DEFAULT", Gains::DEFAULT),
                ("c8", C8),
                ("PT_grand", PRESENT_TUNED_GRAND),
            ][..],
        ),
        (
            petit,
            2_500u32,
            1.8_f64,
            &[
                ("DEFAULT", Gains::DEFAULT),
                ("c8", C8),
                ("PT_petit", PRESENT_TUNED_PETIT),
            ][..],
        ),
    ];

    for (p, req_delay_us, req_gain, profiles) in specs {
        for hz in [400u32, 8000u32] {
            let tick_us = 1_000_000 / hz;
            for &(name, g) in profiles {
                let essayer = |retard_us: u32, gain: f64| {
                    let mut e = calme(p, 8_000_000, [0.15, -0.12, 0.0]);
                    e.retard = (retard_us / tick_us) as usize;
                    e.physique.inertie = e.physique.inertie.map(|i| i / gain);
                    observer_with_gains(&e, hz, &Pilote::new(p, Some(2.0)), g)
                };
                let stable = |b: Bilan| b.impact.is_none() && b.agitation < 0.05;

                let nom = essayer(0, 1.0);
                let nom_ok = stable(nom) && nom.agitation < 0.005;
                let req_d = essayer(req_delay_us, 1.0);
                let req_g = essayer(0, req_gain);
                let d_ok = stable(req_d);
                let g_ok = stable(req_g);
                let inst_ok = !stable(essayer(30_000, 1.0));

                let limite = |mut haut: u32, is_gain: bool| {
                    let mut bas = 0u32;
                    while haut - bas > 1 {
                        let m = (bas + haut) / 2;
                        let ok = stable(if is_gain {
                            essayer(0, 1.0 + f64::from(m) / 10.0)
                        } else {
                            essayer(m * tick_us, 1.0)
                        });
                        if ok {
                            bas = m;
                        } else {
                            haut = m;
                        }
                    }
                    bas
                };
                let delay_lim_us = limite(hz / 30, false) * tick_us;
                let gain_lim = 1.0 + f64::from(limite(70, true)) / 10.0;

                println!(
                    "{:<11} {:>4} Hz {:<10} | nom={:.5} ({}) | req_d={}us ({}, ag={:.4}) | req_g={:.1}x ({}, ag={:.4}) | inst={} | MAX_DELAY={:>5}us ({:.2}ms) MAX_GAIN={:.1}x",
                    p.nom,
                    hz,
                    name,
                    nom.agitation,
                    if nom_ok { "PASS" } else { "FAIL" },
                    req_delay_us,
                    if d_ok { "PASS" } else { "FAIL" },
                    req_d.agitation,
                    req_gain,
                    if g_ok { "PASS" } else { "FAIL" },
                    req_g.agitation,
                    if inst_ok { "PASS" } else { "FAIL" },
                    delay_lim_us,
                    delay_lim_us as f64 * 1e-3,
                    gain_lim
                );
            }
        }
    }

    // gains_study.rs: pure_gust_error_is_observer_limited
    println!("\n--- gains_study.rs: pure_gust_error_is_observer_limited (400 Hz, 8 seeds) ---");
    const BASE_FINAL: u64 = 0x5000_0000;
    for (p, profiles) in [
        (
            grand,
            &[
                ("DEFAULT", Gains::DEFAULT),
                ("c8", C8),
                ("PT_grand", PRESENT_TUNED_GRAND),
            ][..],
        ),
        (
            petit,
            &[
                ("DEFAULT", Gains::DEFAULT),
                ("c8", C8),
                ("PT_petit", PRESENT_TUNED_PETIT),
            ][..],
        ),
    ] {
        for &(name, g) in profiles {
            let (mut tilt_sum, mut ctrl_sum, mut est_sum) = (0.0, 0.0, 0.0);
            let n = 8usize;
            let mut failed = false;
            for i in 0..n {
                let seed = graine_du_vol(BASE_FINAL ^ 0x9e37, i as u64);
                let a = &mut Alea::new(melanger(seed ^ 0x517c_c1b7_2722_0a95));
                let start = Etat::stationnaire(p, 4.0, [0.0; 3]);
                let mut e = Essai::new(p, start, 8_000_000, melanger(seed));
                e.physique.masse *= a.entre(0.95, 1.05);
                e.physique.inertie = e.physique.inertie.map(|v| v * a.entre(0.9, 1.1));
                e.physique.tau_moteur *= a.entre(0.9, 1.1);
                e.physique.effects = Effects::ALL;
                e.physique.vent = [a.entre(-4.0, 4.0), a.entre(-4.0, 4.0), 0.0];
                let vib = a.entre(0.5, 1.5);
                e.capteurs.amplitude_gyro *= vib;
                e.capteurs.amplitude_accel *= vib;
                let noise = a.entre(0.8, 1.5);
                e.capteurs.bruit_gyro *= noise;
                e.capteurs.bruit_accel *= noise;
                e.capteurs.biais_gyro = e.capteurs.biais_gyro.map(|_| a.entre(-0.01, 0.01));
                e.imu_hz = 400;
                e.gusts = Some(Gusts::STRONG.scaled(a.entre(0.8, 1.4)));
                let pw = Power::severe(a.entre(0.25, 1.0));
                e.power = Some(pw);
                let mut pilote = Pilote::new(p, Some(4.0));
                pilote.equilibre = pw.command_for(pilote.equilibre);

                let mut k = Noyau::<400>::new(e.drone, e.depart.angles())
                    .unwrap()
                    .with_gains(g)
                    .unwrap();
                let (mut err_sq, mut ctrl_sq, mut est_sq) = (0.0, 0.0, 0.0);
                let mut cnt = 0u64;
                let mut final_mode = Mode::Repos;
                let mut impact = false;
                let res = simuler(&e, 400, &mut k, &pilote, None, |t| {
                    let s = t.sortie;
                    final_mode = s.mode;
                    if !t.avant.au_sol && t.apres.au_sol {
                        impact = true;
                    }
                    if s.mode == Mode::Pilote && !t.avant.au_sol && t.t_us >= 500_000 {
                        let true_a = t.avant.angles();
                        let (er, ep) = (true_a[0] - t.radio.axes[0], true_a[1] - t.radio.axes[1]);
                        let (cr, cp) =
                            (s.angles[0] - t.radio.axes[0], s.angles[1] - t.radio.axes[1]);
                        let (or, op) = (true_a[0] - s.angles[0], true_a[1] - s.angles[1]);
                        err_sq += er * er + ep * ep;
                        ctrl_sq += cr * cr + cp * cp;
                        est_sq += or * or + op * op;
                        cnt += 1;
                    }
                });
                if res.is_err() || final_mode != Mode::Pilote || impact || cnt == 0 {
                    failed = true;
                } else {
                    tilt_sum += (err_sq / cnt as f64).sqrt().to_degrees();
                    ctrl_sum += (ctrl_sq / cnt as f64).sqrt().to_degrees();
                    est_sum += (est_sq / cnt as f64).sqrt().to_degrees();
                }
            }
            let (tilt, ctrl, est) = (tilt_sum / n as f64, ctrl_sum / n as f64, est_sum / n as f64);
            let frac = (tilt - est) / tilt;
            let pass = !failed && ctrl < 0.35 && est > 1.0 && frac < 0.05;
            println!(
                "{:<11} {:<10} | {} | tilt={:.3}deg ctrl={:.3}deg est={:.3}deg (tilt-est)/tilt={:.4}",
                p.nom,
                name,
                if pass { "PASS" } else { "FAIL" },
                tilt,
                ctrl,
                est,
                frac
            );
        }
    }
}

fn main() {
    section_1_night_review();
    section_2_prop_loss();
    section_3_margins_and_gusts();
}
