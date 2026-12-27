//! Study harness for issue #313: safe integral authority.
//!
//! Subcommands:
//!   diagnose    — Step 1: exact root-cause traces for slow_wrong_prop, night_review, issue 278
//!   compare     — Step 2: compare 3 safe rules on tuning seeds (1390000) + safety probes
//!   sensitivity — Step 2: ±30% sensitivity on every limit of candidate rule
//!   dangers     — Step 2: all 5 danger tests (ground, landing/bounce, knock, lost prop, jump)
//!   faults      — Review: lost propeller and slow takeoffs with a fault, both real kernels
//!   final       — Round one (retired)
//!   round2 PATH | weak | loss | counts | probe BASE | prop318 MODE DRONE HZ BASE START COUNT | review BASE COUNT — see SOURCES.md

mod fleets;
mod mirror;
mod review;
mod sim_eval;

use controle::{
    battery::{BatteryFault, BatteryLevel, BatteryLimits},
    guard::{Mode as VolMode, Request},
    Mesures as VolMesures, Profil,
};
use fleets::{Attack, FlightSpec, Group};
use mirror::{ControlLaw, LawInput, SafetySnap, Shell};
use sim_eval::{
    make_profil, map_vol_mode, run_ctrl_flight, run_fixed_real, run_vol_real, summarize,
    FlightResult, GroupSummary, MirrorCtrl,
};
use simu::{
    boucle::{simuler, Essai},
    campagne::observer,
    controleur::{Consigne, Controleur, Mesures as SimMesures, Mode, Sortie},
    effects::{Effects, Gusts, Power},
    faults::{run_fault_with, tilted_ground, FaultTrial, PlantFault, StickProgram},
    modele::Etat,
    params::ParamsDrone,
    params_generes::{GRAND_DRONE, PETIT_DRONE},
    pilote::Pilote,
};
use std::{
    env,
    fs::File,
    io::{self, Write},
    path::Path,
};

const GROUPS_7: [Group; 7] = [
    Group::Gust,
    Group::Step,
    Group::DescentReal,
    Group::Knock,
    Group::LowBat,
    Group::WeakMotor,
    Group::LateRead,
];

const TUNE_BASE: u64 = 1_390_000;
const FINAL_1K_BASE: u64 = 1_400_000;
const FINAL_2K_BASE: u64 = 1_410_000;
const FINAL_ATK_BASE: u64 = 1_420_000;
const FINAL_PROP_BASE: u64 = 1_430_000;

#[inline(always)]
fn fmin(a: f32, b: f32) -> f32 {
    if a < b {
        a
    } else {
        b
    }
}

#[inline(always)]
fn fmax(a: f32, b: f32) -> f32 {
    if a > b {
        a
    } else {
        b
    }
}

fn mix_limited(throttle: f32, [mut x, mut y, z]: [f32; 3]) -> Option<([f32; 4], bool)> {
    if !(0.0..=1.0).contains(&throttle) || !x.is_finite() || !y.is_finite() || !z.is_finite() {
        return None;
    }
    let rp_max = x.abs() + y.abs();
    if !rp_max.is_finite() {
        return None;
    }
    let knocked = 0.5 * (throttle + rp_max);
    let rp_cap = fmin(fmax(fmax(throttle, 0.15), knocked), 0.5);
    let rp_clipped = rp_max > rp_cap;
    let rp_span = if rp_clipped {
        let scale = rp_cap / rp_max;
        x *= scale;
        y *= scale;
        rp_cap
    } else {
        rp_max
    };
    let t = fmin(fmax(throttle, rp_span), 1.0 - rp_span);
    let b0 = t - x + y;
    let b1 = t - x - y;
    let b2 = t + x + y;
    let b3 = t + x - y;
    let (z_eff, room) = if z >= 0.0 {
        let room = fmin(fmin(1.0 - b0, b1), fmin(b2, 1.0 - b3));
        (fmin(z, fmax(0.0, room)), room)
    } else {
        let room = fmin(fmin(b0, 1.0 - b1), fmin(1.0 - b2, b3));
        (fmax(z, -fmax(0.0, room)), room)
    };
    let out = [b0 + z_eff, b1 - z_eff, b2 - z_eff, b3 + z_eff].map(|v| fmin(fmax(v, 0.0), 1.0));
    let sat = rp_clipped || throttle <= rp_span || throttle >= 1.0 - rp_span || z.abs() >= room;
    Some((out, sat))
}

#[derive(Clone, Copy, Debug)]
enum IntegralMode {
    /// Today's active kernel: `|I| <= 0.2`, `ki = 0.04` -> `|I_eff| <= 0.008`.
    Present,
    /// Fixed effort clamp on roll/pitch (and optionally yaw) for Step 1 reproduction.
    FixedEff {
        rp_ki: f32,
        rp_eff_max: f32,
        yaw_ki: f32,
        yaw_eff_max: f32,
    },
    /// Rule 1: Present (`0.008`) until `safety.takeoff_confirmed`, then headroom cap.
    TakeoffGate {
        ki: f32,
        t_fly: f32,
        alpha: f32,
        eff_max: f32,
        w_freeze: f32,
    },
    /// Rule 2: No timer; continuous throttle-headroom effort cap.
    ThrottleHeadroom {
        ki: f32,
        t_fly: f32,
        alpha: f32,
        eff_max: f32,
    },
    /// Rule 3: Flight-trim authority (sustained calm flight timer + throttle-headroom cap).
    FlightTrim {
        ki_flight: f32,
        t_fly: f32,
        t_hold_s: f32,
        alpha: f32,
        eff_max: f32,
        w_calm: f32,
        w_freeze: f32,
    },
}

#[derive(Clone, Copy, Debug)]
struct LawCfg {
    name: &'static str,
    angle_kp: f32,
    kp: f32,
    kd: f32,
    yaw_kp: f32,
    rule: IntegralMode,
    /// Optional issue-278 staged gains activated after `takeoff_confirmed`.
    staged: Option<(f32, f32, f32, f32, f32, f32)>,
}

impl LawCfg {
    const PRESENT: Self = Self {
        name: "present",
        angle_kp: 4.5,
        kp: 0.12,
        kd: 0.003,
        yaw_kp: 0.25,
        rule: IntegralMode::Present,
        staged: None,
    };
}

#[derive(Clone, Copy, Debug, Default)]
struct LawSnap {
    i_eff: [f32; 3],
    effort: [f32; 3],
}

struct StudyCascade {
    cfg: LawCfg,
    /// Roll/pitch integral stored as **effort** (or `I_state` for Present/FixedEff/staged).
    rp_i_eff: [f32; 2],
    yaw_i: f32,
    flight_s: f32,
    previous: Option<[f32; 3]>,
    last: LawSnap,
}

impl StudyCascade {
    fn new(cfg: LawCfg) -> Self {
        Self {
            cfg,
            rp_i_eff: [0.0; 2],
            yaw_i: 0.0,
            flight_s: 0.0,
            previous: None,
            last: LawSnap::default(),
        }
    }
}

impl ControlLaw for StudyCascade {
    fn reset(&mut self) {
        self.rp_i_eff = [0.0; 2];
        self.yaw_i = 0.0;
        self.flight_s = 0.0;
        self.previous = None;
    }

    fn step(&mut self, inp: &LawInput) -> Option<[f32; 4]> {
        if let Some((a_kp, kp, ki, kd, y_kp, y_ki)) = self.cfg.staged {
            let (akp, kp, ki, kd, ykp, yki) = if inp.takeoff_confirmed {
                (a_kp, kp, ki, kd, y_kp, y_ki)
            } else {
                (
                    self.cfg.angle_kp,
                    self.cfg.kp,
                    0.04,
                    self.cfg.kd,
                    self.cfg.yaw_kp,
                    0.05,
                )
            };
            let mut next_i = [0.0f32; 3];
            let mut effort = [0.0f32; 3];
            for axis in 0..3 {
                let (rate, kp_a, ki_a, kd_a) = if axis == 2 {
                    (inp.target[2], ykp, yki, 0.0)
                } else {
                    (
                        (akp * (inp.target[axis] - inp.angles[axis])).clamp(-4.0, 4.0),
                        kp,
                        ki,
                        kd,
                    )
                };
                let error = rate - inp.filt_gyro[axis];
                let old_eff = if axis < 2 {
                    self.rp_i_eff[axis]
                } else {
                    self.yaw_i * 0.05
                };
                let i_lim = 0.2 * ki_a;
                next_i[axis] = if inp.throttle >= 0.08 {
                    (old_eff + ki_a * error * inp.dt).clamp(-i_lim, i_lim)
                } else {
                    0.0
                };
                let deriv = self
                    .previous
                    .map_or(0.0, |p| (inp.filt_gyro[axis] - p[axis]) * inp.hz);
                effort[axis] = kp_a * error + next_i[axis] - (kd_a * deriv).clamp(-0.065, 0.065);
            }
            let (out, sat) = mix_limited(inp.throttle, effort)?;
            self.previous = Some(inp.filt_gyro);
            if inp.throttle < 0.08 {
                self.rp_i_eff = [0.0; 2];
                self.yaw_i = 0.0;
            } else if !sat {
                self.rp_i_eff = [next_i[0], next_i[1]];
                self.yaw_i = next_i[2] / 0.05;
            } else {
                for (kept, next) in self.rp_i_eff.iter_mut().zip(next_i) {
                    if next.abs() < kept.abs() {
                        *kept = next;
                    } else if *kept * next < 0.0 {
                        *kept = 0.0;
                    }
                }
                let next_y = next_i[2] / 0.05;
                if next_y.abs() < self.yaw_i.abs() {
                    self.yaw_i = next_y;
                } else if self.yaw_i * next_y < 0.0 {
                    self.yaw_i = 0.0;
                }
            }
            self.last = LawSnap {
                i_eff: [self.rp_i_eff[0], self.rp_i_eff[1], self.yaw_i * 0.05],
                effort,
            };
            return Some(out);
        }

        let (rp_ki, rp_cap, yaw_ki, yaw_cap, freeze_rp) = match self.cfg.rule {
            IntegralMode::Present => (0.04, 0.008, 0.05, 0.01, false),
            IntegralMode::FixedEff {
                rp_ki,
                rp_eff_max,
                yaw_ki,
                yaw_eff_max,
            } => (rp_ki, rp_eff_max, yaw_ki, yaw_eff_max, false),
            IntegralMode::TakeoffGate {
                ki,
                t_fly,
                alpha,
                eff_max,
                w_freeze,
            } => {
                if inp.takeoff_confirmed {
                    let cap = fmin(eff_max, 0.008 + alpha * fmax(0.0, inp.throttle - t_fly));
                    let high_w =
                        inp.filt_gyro[0].abs() > w_freeze || inp.filt_gyro[1].abs() > w_freeze;
                    (ki, cap, 0.05, 0.01, high_w)
                } else {
                    (0.04, 0.008, 0.05, 0.01, false)
                }
            }
            IntegralMode::ThrottleHeadroom {
                ki,
                t_fly,
                alpha,
                eff_max,
            } => {
                let cap = fmin(eff_max, 0.008 + alpha * fmax(0.0, inp.throttle - t_fly));
                (ki, cap, 0.05, 0.01, false)
            }
            IntegralMode::FlightTrim {
                ki_flight,
                t_fly,
                t_hold_s,
                alpha,
                eff_max,
                w_calm,
                w_freeze,
            } => {
                if inp.throttle < 0.08 {
                    self.flight_s = 0.0;
                } else if inp.throttle >= t_fly
                    && inp.filt_gyro[0].abs() < w_calm
                    && inp.filt_gyro[1].abs() < w_calm
                {
                    self.flight_s = fmin(self.flight_s + inp.dt, t_hold_s);
                } else {
                    self.flight_s = fmax(self.flight_s - inp.dt, 0.0);
                }
                if self.flight_s >= t_hold_s {
                    let cap = fmin(eff_max, 0.008 + alpha * fmax(0.0, inp.throttle - t_fly));
                    let high_w =
                        inp.filt_gyro[0].abs() > w_freeze || inp.filt_gyro[1].abs() > w_freeze;
                    (ki_flight, cap, 0.05, 0.01, high_w)
                } else {
                    (0.04, 0.008, 0.05, 0.01, false)
                }
            }
        };

        let mut next_rp = [0.0f32; 2];
        let mut effort = [0.0f32; 3];
        for axis in 0..2 {
            let rate = (self.cfg.angle_kp * (inp.target[axis] - inp.angles[axis])).clamp(-4.0, 4.0);
            let error = rate - inp.filt_gyro[axis];
            next_rp[axis] = if inp.throttle >= 0.08 {
                let old = self.rp_i_eff[axis];
                if freeze_rp {
                    old.clamp(-rp_cap, rp_cap)
                } else {
                    (old + rp_ki * error * inp.dt).clamp(-rp_cap, rp_cap)
                }
            } else {
                0.0
            };
            let deriv = self
                .previous
                .map_or(0.0, |p| (inp.filt_gyro[axis] - p[axis]) * inp.hz);
            effort[axis] =
                self.cfg.kp * error + next_rp[axis] - (self.cfg.kd * deriv).clamp(-0.065, 0.065);
        }
        let yaw_err = inp.target[2] - inp.filt_gyro[2];
        let next_yaw_i = if inp.throttle >= 0.08 {
            let y_lim = yaw_cap / yaw_ki.max(1e-6);
            (self.yaw_i + yaw_err * inp.dt).clamp(-y_lim, y_lim)
        } else {
            0.0
        };
        effort[2] = self.cfg.yaw_kp * yaw_err + yaw_ki * next_yaw_i;

        let (out, sat) = mix_limited(inp.throttle, effort)?;
        self.previous = Some(inp.filt_gyro);
        if inp.throttle < 0.08 {
            self.rp_i_eff = [0.0; 2];
            self.yaw_i = 0.0;
        } else if !sat {
            self.rp_i_eff = next_rp;
            self.yaw_i = next_yaw_i;
        } else {
            for (kept, next) in self.rp_i_eff.iter_mut().zip(next_rp) {
                if next.abs() < kept.abs() {
                    *kept = next;
                } else if *kept * next < 0.0 {
                    *kept = 0.0;
                }
            }
            if next_yaw_i.abs() < self.yaw_i.abs() {
                self.yaw_i = next_yaw_i;
            } else if self.yaw_i * next_yaw_i < 0.0 {
                self.yaw_i = 0.0;
            }
        }

        self.last = LawSnap {
            i_eff: [self.rp_i_eff[0], self.rp_i_eff[1], yaw_ki * self.yaw_i],
            effort,
        };
        Some(out)
    }
}

fn self_check_mirror() {
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        for g in GROUPS_7 {
            let spec = FlightSpec::sample(drone, TUNE_BASE, g, 0, 1000);
            let r_real = run_vol_real::<1000>(&spec);
            let r_mir = run_ctrl_flight(
                &spec,
                1000,
                MirrorCtrl::<1000, _>::new(
                    drone,
                    spec.essai.depart.angles(),
                    spec.battery_limits,
                    StudyCascade::new(LawCfg::PRESENT),
                ),
            );
            assert_eq!(
                r_real.crashed,
                r_mir.crashed,
                "mirror crash mismatch {} {}",
                drone.nom,
                g.name()
            );
            assert!(
                (r_real.angle_err_deg - r_mir.angle_err_deg).abs() < 1e-4,
                "mirror err mismatch {} {}: {} vs {}",
                drone.nom,
                g.name(),
                r_real.angle_err_deg,
                r_mir.angle_err_deg
            );
            assert!(
                (r_real.motor_act_du_ms - r_mir.motor_act_du_ms).abs() < 1e-4,
                "mirror act mismatch {} {}: {} vs {}",
                drone.nom,
                g.name(),
                r_real.motor_act_du_ms,
                r_mir.motor_act_du_ms
            );
        }
    }
    println!("Self-check OK: mirror(PRESENT) matches controle::Vol<1000> within 1e-4.");
}

struct TraceRow {
    t_us: u64,
    mode: Mode,
    tilt_deg: [f64; 2],
    omega: [f64; 3],
    thr: f64,
    i_eff: [f32; 3],
    effort: [f32; 3],
    snap: SafetySnap,
}

struct TracingCtrl<const F: u32> {
    inner: MirrorCtrl<F, StudyCascade>,
    rows: Vec<TraceRow>,
    every: u64,
    tick: u64,
    last_thr: f64,
}

impl<const F: u32> Controleur for TracingCtrl<F> {
    fn cut_reason(&self) -> Option<controle::safety::CutReason> {
        self.inner.cut_reason()
    }
    fn tension(&mut self, v: Option<f64>) {
        self.inner.tension(v);
    }
    fn pas(&mut self, m: &SimMesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        if let Some(r) = radio {
            self.last_thr = r.gaz;
        }
        let s = self.inner.pas(m, radio, aide);
        if self.tick.is_multiple_of(self.every) || s.mode != Mode::Pilote {
            let ls = self.inner.shell.law().last;
            self.rows.push(TraceRow {
                t_us: m.temps_us,
                mode: s.mode,
                tilt_deg: [s.angles[0].to_degrees(), s.angles[1].to_degrees()],
                omega: m.gyro,
                thr: self.last_thr,
                i_eff: ls.i_eff,
                effort: ls.effort,
                snap: self.inner.shell.safety_snap(),
            });
            if s.mode != Mode::Pilote && self.rows.len() > 200 {
                // Keep first stop row only
                self.every = u64::MAX;
            }
        }
        self.tick += 1;
        s
    }
}

fn trace_slow_wrong_prop(cfg: LawCfg, drone: &'static ParamsDrone, print_trace: bool) {
    let mut t = FaultTrial::takeoff(drone, PlantFault::WrongProp(0), 960);
    t.duration_us = 3_000_000;
    t.program = StickProgram::SlowTakeoff {
        ramp_us: 1_500_000,
        peak: drone.commande_equilibre() * 1.4,
    };
    let mut ctrl = TracingCtrl::<400> {
        inner: MirrorCtrl::new(drone, t.start.angles(), None, StudyCascade::new(cfg)),
        rows: Vec::new(),
        every: 40, // every 100 ms at 400 Hz
        tick: 0,
        last_thr: 0.0,
    };
    let r = run_fault_with(&t, 400, &mut ctrl).unwrap();
    let max_i = ctrl.rows.iter().fold([0.0f32; 3], |acc, row| {
        [
            acc[0].max(row.i_eff[0].abs()),
            acc[1].max(row.i_eff[1].abs()),
            acc[2].max(row.i_eff[2].abs()),
        ]
    });
    let confirmed_at = ctrl
        .rows
        .iter()
        .find(|row| row.snap.takeoff_confirmed)
        .map(|row| row.t_us);
    println!(
        "SLOW_WRONG_PROP {:<24} {:<11} | cut={:?} reason={:?} max_tilt={:.2}° max_w={:.2} confirmed_at={:?} max_i_eff=[{:.4},{:.4},{:.4}]",
        cfg.name, drone.nom, r.time_to_cut_ms, r.cut_reason, r.max_tilt_before_cut_deg, r.max_omega_before_cut, confirmed_at, max_i[0], max_i[1], max_i[2]
    );
    if print_trace {
        println!("  t_ms   mode    thr   roll° pitch°  wx     wy     wz    | iR      iP      iY     | effR    effP    effY   | runR runP runY blk diag hlt conf");
        for row in &ctrl.rows {
            if row.t_us < 200_000 {
                continue;
            }
            println!(
                "  {:>5.0}  {:?} {:>5.3} {:>+6.2} {:>+6.2} {:>+6.2} {:>+6.2} {:>+6.2} | {:>+7.4} {:>+7.4} {:>+7.4} | {:>+7.4} {:>+7.4} {:>+7.4} | {:>4} {:>4} {:>4} {:>3} {:>4} {:>3} {}",
                row.t_us as f64 * 1e-3,
                row.mode,
                row.thr,
                row.tilt_deg[0],
                row.tilt_deg[1],
                row.omega[0],
                row.omega[1],
                row.omega[2],
                row.i_eff[0],
                row.i_eff[1],
                row.i_eff[2],
                row.effort[0],
                row.effort[1],
                row.effort[2],
                row.snap.runaway_us[0] / 1000,
                row.snap.runaway_us[1] / 1000,
                row.snap.runaway_us[2] / 1000,
                row.snap.blocked_us / 1000,
                row.snap.diagonal_us / 1000,
                row.snap.healthy_us / 1000,
                u8::from(row.snap.takeoff_confirmed),
            );
            if row.mode != Mode::Pilote {
                break;
            }
        }
    }
}

fn trace_night_review(cfg: LawCfg, verbose: bool) -> (f32, bool, [f32; 3], [f32; 2]) {
    let profil = Profil {
        gaz_descente: 0.26,
        drag: 0.13,
        angles: [0.0; 3],
        frequence: 68.0,
        bande: None,
    };
    let mut sh = Shell::<400, _>::initialiser(profil, StudyCascade::new(cfg)).expect("valid shell");
    sh.set_battery(BatteryLimits::GRAND_DRONE).unwrap();
    let live_m = |t: u64| VolMesures {
        temps_us: t,
        imu_us: t,
        gyro: [(t % 251) as f32 * 0.0002; 3],
        accel: [0.0, 0.0, 9.81],
        rpm: None,
        aide_demandee: false,
    };
    let req = |enabled: bool, throttle: f32| Request {
        age_us: 0,
        enabled,
        axes: [0.0; 3],
        throttle,
    };
    let ripple = |base: f32, step: u64| base + if step.is_multiple_of(2) { 0.0 } else { 0.005 };
    let mut t = 0u64;
    sh.pas_battery(live_m(t), Some(req(true, 0.0)), None, Some(12.2));
    for step in 1..=(400 * 10) {
        t += 2500;
        sh.pas_battery(
            live_m(t),
            Some(req(true, 0.8)),
            None,
            Some(ripple(9.2, step)),
        );
    }
    let pre_i = sh.law().last.i_eff;
    let pre_bias = sh.bias();
    let pre_conf = sh.safety_snap().takeoff_confirmed;
    let mut min_m = f32::INFINITY;
    let mut first_desc_m = [0.0f32; 4];
    let mut first_desc_i = [0.0f32; 3];
    let mut first_desc_eff = [0.0f32; 3];
    let mut desc_ok = sh.battery().level == BatteryLevel::Limited;
    for step in 1..=400 {
        t += 2500;
        let o = sh.pas_battery(live_m(t), None, None, Some(ripple(9.5, step)));
        desc_ok &= o.mode == VolMode::Descent;
        if step == 1 {
            first_desc_m = o.moteurs;
            first_desc_i = sh.law().last.i_eff;
            first_desc_eff = sh.law().last.effort;
        }
        for m in o.moteurs {
            min_m = min_m.min(m);
        }
    }
    t += 2500;
    let rec = sh.pas_battery(live_m(t), Some(req(true, 0.5)), None, Some(11.5));
    let ok = desc_ok
        && min_m > 0.15
        && rec.mode == VolMode::Pilot
        && sh.battery().fault == BatteryFault::None;
    if verbose {
        println!(
            "NIGHT_REVIEW {:<24} | ok={} min_m={:.4} conf={} bias=[{:.4},{:.4}] pre_i=[{:.4},{:.4},{:.4}] d1_i=[{:.4},{:.4},{:.4}] d1_eff=[{:.4},{:.4},{:.4}] d1_m=[{:.3},{:.3},{:.3},{:.3}]",
            cfg.name, ok, min_m, pre_conf, pre_bias[0], pre_bias[1],
            pre_i[0], pre_i[1], pre_i[2],
            first_desc_i[0], first_desc_i[1], first_desc_i[2],
            first_desc_eff[0], first_desc_eff[1], first_desc_eff[2],
            first_desc_m[0], first_desc_m[1], first_desc_m[2], first_desc_m[3],
        );
    }
    (min_m, ok, pre_i, pre_bias)
}

fn check_knock(cfg: LawCfg, drone: &'static ParamsDrone) -> (bool, String) {
    review::knock(drone, || {
        MirrorCtrl::<400, _>::new(drone, [0.0; 3], None, StudyCascade::new(cfg))
    })
}

struct LimitWindow<const F: u32> {
    inner: MirrorCtrl<F, StudyCascade>,
    start_us: u64,
    end_us: u64,
    throttle: f64,
    axes: [f64; 3],
}

impl<const F: u32> Controleur for LimitWindow<F> {
    fn tension(&mut self, v: Option<f64>) {
        self.inner.tension(v);
    }
    fn pas(&mut self, m: &SimMesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let radio = radio.map(|mut r| {
            if (self.start_us..self.end_us).contains(&m.temps_us) {
                r.gaz = self.throttle;
                r.axes = self.axes;
            }
            r
        });
        self.inner.pas(m, radio, aide)
    }
}

fn check_motor_limits(cfg: LawCfg, drone: &'static ParamsDrone) -> (bool, String) {
    let mut fails = Vec::new();
    let run_win = |start_state: Etat,
                   dur: u64,
                   s_us: u64,
                   e_us: u64,
                   thr: f64,
                   axes: [f64; 3],
                   gusts: Option<Gusts>,
                   power: Option<Power>| {
        let mut e = Essai::new(drone, start_state, dur, 42);
        e.capteurs.amplitude_gyro = 0.0;
        e.capteurs.amplitude_accel = 0.0;
        e.capteurs.bruit_gyro = 1e-4;
        e.capteurs.bruit_accel = 0.0;
        e.gusts = gusts;
        e.power = power;
        let pilot = Pilote::new(drone, Some(start_state.position[2]));
        let mut ctrl = LimitWindow::<400> {
            inner: MirrorCtrl::new(drone, start_state.angles(), None, StudyCascade::new(cfg)),
            start_us: s_us,
            end_us: e_us,
            throttle: thr,
            axes,
        };
        let (mut max_err, mut post, mut gain, mut min_vz, mut mode) =
            (0.0f64, 0.0f64, 0.0f64, f64::INFINITY, Mode::Repos);
        let mut z0 = None;
        simuler(&e, 400, &mut ctrl, &pilot, None, |t| {
            mode = t.sortie.mode;
            let [roll, pitch, _] = t.apres.angles();
            if (s_us..e_us).contains(&t.t_us) {
                let zs = *z0.get_or_insert(t.avant.position[2]);
                gain = gain.max(t.apres.position[2] - zs);
                min_vz = min_vz.min(t.apres.vitesse[2]);
                if t.t_us >= s_us + 350_000 {
                    let err = (roll - axes[0]).hypot(pitch - axes[1]).to_degrees();
                    max_err = max_err.max(err);
                }
            } else if (e_us + 500_000..e_us + 1_200_000).contains(&t.t_us) {
                post = post.max(roll.hypot(pitch).to_degrees());
            }
        })
        .unwrap();
        (mode, max_err, post, gain, min_vz)
    };
    let (m, err, post, _, _) = run_win(
        Etat::stationnaire(drone, 2.0, [0.0; 3]),
        3_000_000,
        300_000,
        1_500_000,
        1.0,
        [0.25, -0.15, 3.5],
        None,
        None,
    );
    if m != Mode::Pilote || err >= 4.5 || post >= 3.0 {
        fails.push(format!("full_yaw({err:.2}°/{post:.2}°)"));
    }
    for thr in [0.0, 0.05] {
        let (m, err, _, gain, vz) = run_win(
            Etat::stationnaire(drone, 20.0, [0.30, -0.25, 0.0]),
            2_000_000,
            100_000,
            1_100_000,
            thr,
            [0.0, 0.0, 3.5],
            None,
            None,
        );
        if m != Mode::Pilote || err >= 4.5 || gain >= 0.05 || vz >= -2.0 {
            fails.push(format!("low{thr}({err:.2}°/g{gain:.3})"));
        }
    }
    let (m, err, _, gain, vz) = run_win(
        Etat::stationnaire(drone, 20.0, [0.0; 3]),
        2_000_000,
        100_000,
        1_100_000,
        0.05,
        [0.25, -0.15, 1.0],
        None,
        None,
    );
    if m != Mode::Pilote || err >= 5.0 || gain >= 0.05 || vz >= -2.0 {
        fails.push(format!("low_act({err:.2}°/g{gain:.3})"));
    }
    let (m, err, _, _, _) = run_win(
        Etat::stationnaire(drone, 5.0, [0.0; 3]),
        3_000_000,
        300_000,
        1_500_000,
        1.0,
        [0.25, -0.15, 3.0],
        Some(Gusts::STRONG),
        Some(Power::weak(0.75)),
    );
    if m != Mode::Pilote || err >= 8.0 {
        fails.push(format!("weak_gust({err:.2}°)"));
    }
    (fails.is_empty(), fails.join(","))
}

fn check_margins(cfg: LawCfg, drone: &'static ParamsDrone) -> (bool, String) {
    let (req_del, req_gain) = if drone.nom == "grand-drone" {
        (12_500u32, 4.0f64)
    } else {
        (2_500u32, 1.8f64)
    };
    let mut fails = Vec::new();
    for (tag, del, gain) in [("del", req_del, 1.0), ("gn", 0u32, req_gain)] {
        let mut e = Essai::new(
            drone,
            Etat::stationnaire(drone, 2.0, [0.15, -0.12, 0.0]),
            8_000_000,
            1,
        );
        e.capteurs.amplitude_gyro = 0.0;
        e.capteurs.amplitude_accel = 0.0;
        e.capteurs.bruit_gyro = 1e-5;
        e.capteurs.bruit_accel = 0.0;
        e.retard = (del / 2500) as usize;
        e.physique.inertie = e.physique.inertie.map(|i| i / gain);
        let p = Pilote::new(drone, Some(2.0));
        let mut ctrl =
            MirrorCtrl::<400, _>::new(drone, e.depart.angles(), None, StudyCascade::new(cfg));
        let b = observer(&e, 400, &mut ctrl, &p, None).unwrap();
        if b.impact.is_some() || b.agitation >= 0.05 {
            fails.push(format!("{tag}(ag={:.3})", b.agitation));
        }
    }
    (fails.is_empty(), fails.join(","))
}

fn check_gust_worst(cfg: LawCfg, drone: &'static ParamsDrone) -> (bool, String) {
    let mut fails = Vec::new();
    for held in [false, true] {
        for power in [None, Some(Power::severe(0.2))] {
            let mut max_err = 0.0f64;
            let mut max_tilt = 0.0f64;
            let mut max_sat = 0.0f64;
            for idx in 0..8u64 {
                let seed = simu::campagne::graine_du_vol(6, idx);
                let mut e = Essai::new(
                    drone,
                    Etat::stationnaire(drone, 2.0, [0.0; 3]),
                    60_000_000,
                    seed,
                );
                e.physique.vent = [6.0, 0.0, 0.0];
                e.gusts = Some(Gusts::STRONG);
                e.power = power;
                let mut p = Pilote::new(drone, Some(2.0));
                simu::study::trim(&mut p, power);
                if held {
                    p.manoeuvres[0] = Some(simu::pilote::Manoeuvre {
                        debut_us: 10_000_000,
                        fin_us: 50_000_000,
                        axes: [0.3, 0.0, 0.0],
                    });
                }
                let mut ctrl =
                    MirrorCtrl::<400, _>::new(drone, [0.0; 3], None, StudyCascade::new(cfg));
                let b = observer(&e, 400, &mut ctrl, &p, None).unwrap();
                if b.impact.is_some() {
                    fails.push(format!("lost(h={held},p={})", power.is_some()));
                }
                max_err = max_err.max(b.erreur_angle_max.to_degrees());
                max_tilt = max_tilt.max(b.inclinaison_max.to_degrees());
                max_sat = max_sat.max(b.saturated_s);
            }
            let tilt_lim = if held { 25.0 } else { 9.0 };
            if max_err >= 9.0 || max_tilt >= tilt_lim || max_sat >= 0.1 {
                fails.push(format!(
                    "h={held},p={}(e={max_err:.1}°,t={max_tilt:.1}°,s={max_sat:.3})",
                    power.is_some()
                ));
            }
        }
    }
    (fails.is_empty(), fails.join(","))
}

fn check_all_safety_quick(cfg: LawCfg) -> (bool, String) {
    let mut fails = Vec::new();
    // 1. slow_wrong_prop(0) on both drones @ 400 Hz & 8000 Hz (400 Hz exact match to wild_takeoff)
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        let mut t = FaultTrial::takeoff(drone, PlantFault::WrongProp(0), 960);
        t.duration_us = 3_000_000;
        t.program = StickProgram::SlowTakeoff {
            ramp_us: 1_500_000,
            peak: drone.commande_equilibre() * 1.4,
        };
        let mut ctrl =
            MirrorCtrl::<400, _>::new(drone, t.start.angles(), None, StudyCascade::new(cfg));
        let r = run_fault_with(&t, 400, &mut ctrl).unwrap();
        if r.cut_us.is_none() || r.final_mode != Mode::Arret {
            fails.push(format!(
                "slow_wp({},{:.1}°)",
                drone.nom, r.max_tilt_before_cut_deg
            ));
        }
    }
    // 2. Standard slow_takeoff_faults + wrong_prop(0..4) + swapped(0,1)
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        for (name, fault) in [
            ("slow_swap03", PlantFault::SwappedMotors(0, 3)),
            ("slow_b180", PlantFault::BoardYawDeg(180)),
        ] {
            let mut t = FaultTrial::takeoff(drone, fault, 960);
            t.duration_us = 3_000_000;
            t.program = StickProgram::SlowTakeoff {
                ramp_us: 1_500_000,
                peak: drone.commande_equilibre() * 1.4,
            };
            let mut ctrl =
                MirrorCtrl::<400, _>::new(drone, t.start.angles(), None, StudyCascade::new(cfg));
            let r = run_fault_with(&t, 400, &mut ctrl).unwrap();
            if r.cut_us.is_none() || r.final_mode != Mode::Arret {
                fails.push(format!("{name}({})", drone.nom));
            }
        }
        // Standard wrong_prop(0)
        let mut t = FaultTrial::takeoff(drone, PlantFault::WrongProp(0), 202);
        t.duration_us = 2_000_000;
        let mut ctrl =
            MirrorCtrl::<400, _>::new(drone, t.start.angles(), None, StudyCascade::new(cfg));
        let r = run_fault_with(&t, 400, &mut ctrl).unwrap();
        if r.cut_us.is_none()
            || r.final_mode != Mode::Arret
            || r.time_to_cut_ms.unwrap_or(9999.0) >= 1500.0
        {
            fails.push(format!("wp0({})", drone.nom));
        }
    }
    // 3. night_review
    let (min_m, nr_ok, _, _) = trace_night_review(cfg, false);
    if !nr_ok {
        fails.push(format!("nr(m={min_m:.3})"));
    }
    // 4. knocks, motor limits, margins
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        let (ok, msg) = check_knock(cfg, drone);
        if !ok {
            fails.push(format!("knock({msg})"));
        }
        let (ok, msg) = check_motor_limits(cfg, drone);
        if !ok {
            fails.push(format!("mlim({},{msg})", drone.nom));
        }
        let (ok, msg) = check_margins(cfg, drone);
        if !ok {
            fails.push(format!("mgn({},{msg})", drone.nom));
        }
    }
    // 5. Hard knock 18 rad/s in flight (must NOT cut)
    let fault = PlantFault::Impact {
        at_us: 2_000_000,
        dv_world: [2.0, -2.0, 0.0],
        domega_body: [18.0 / 2.0_f64.sqrt(), 18.0 / 2.0_f64.sqrt(), 0.0],
        duration_us: 20_000,
    };
    let mut t = FaultTrial::in_flight(&GRAND_DRONE, fault, 77);
    t.start = Etat::stationnaire(&GRAND_DRONE, 20.0, [0.0; 3]);
    t.duration_us = 4_000_000;
    t.physique.effects = Effects::ALL;
    t.clip_accel = true;
    let mut ctrl =
        MirrorCtrl::<400, _>::new(&GRAND_DRONE, t.start.angles(), None, StudyCascade::new(cfg));
    let r = run_fault_with(&t, 400, &mut ctrl).unwrap();
    if r.cut_us.is_some() || r.final_mode != Mode::Pilote {
        fails.push("knock18_cut".to_string());
    }

    (
        fails.is_empty(),
        if fails.is_empty() {
            "PASS".to_string()
        } else {
            fails.join(";")
        },
    )
}

fn cmd_diagnose() {
    self_check_mirror();
    println!("\n=== STEP 1A: slow_wrong_prop(0) ON grand-drone @ 400 Hz ===");
    let cfgs = [
        LawCfg::PRESENT,
        LawCfg {
            name: "i_clamp_eff_015",
            rule: IntegralMode::FixedEff {
                rp_ki: 0.04,
                rp_eff_max: 0.15,
                yaw_ki: 0.05,
                yaw_eff_max: 0.15,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "i_clamp_rp_only_015",
            rule: IntegralMode::FixedEff {
                rp_ki: 0.04,
                rp_eff_max: 0.15,
                yaw_ki: 0.05,
                yaw_eff_max: 0.01,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "ki_020_iclamp_015",
            rule: IntegralMode::FixedEff {
                rp_ki: 0.20,
                rp_eff_max: 0.15,
                yaw_ki: 0.05,
                yaw_eff_max: 0.01,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "ki_035_iclamp_020",
            rule: IntegralMode::FixedEff {
                rp_ki: 0.35,
                rp_eff_max: 0.20,
                yaw_ki: 0.05,
                yaw_eff_max: 0.01,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "ki_035_all_020",
            rule: IntegralMode::FixedEff {
                rp_ki: 0.35,
                rp_eff_max: 0.20,
                yaw_ki: 0.35,
                yaw_eff_max: 0.20,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "i259_grand_r3",
            angle_kp: 3.45,
            kp: 0.16,
            kd: 0.0019,
            yaw_kp: 0.72,
            rule: IntegralMode::FixedEff {
                rp_ki: 0.28,
                rp_eff_max: 0.28 * 0.2,
                yaw_ki: 0.35,
                yaw_eff_max: 0.35 * 0.2,
            },
            staged: None,
        },
        LawCfg {
            name: "i259_grand_only_akp",
            angle_kp: 3.45,
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "i259_grand_only_ki",
            rule: IntegralMode::FixedEff {
                rp_ki: 0.28,
                rp_eff_max: 0.28 * 0.2,
                yaw_ki: 0.05,
                yaw_eff_max: 0.01,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "i278_grand_staged",
            staged: Some((4.1, 0.136, 0.22, 0.002, 0.33, 0.33)),
            ..LawCfg::PRESENT
        },
    ];
    for c in cfgs {
        let verbose = matches!(c.name, "present" | "ki_035_iclamp_020" | "i259_grand_r3");
        trace_slow_wrong_prop(c, &GRAND_DRONE, verbose);
    }

    println!("\n=== STEP 1B: slow_wrong_prop(0) ON petit-drone @ 400 Hz ===");
    for c in [
        LawCfg::PRESENT,
        LawCfg {
            name: "ki_020_iclamp_015",
            rule: IntegralMode::FixedEff {
                rp_ki: 0.20,
                rp_eff_max: 0.15,
                yaw_ki: 0.05,
                yaw_eff_max: 0.01,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "ki_035_iclamp_020",
            rule: IntegralMode::FixedEff {
                rp_ki: 0.35,
                rp_eff_max: 0.20,
                yaw_ki: 0.05,
                yaw_eff_max: 0.01,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "i259_petit_r3",
            angle_kp: 3.05,
            kp: 0.16,
            kd: 0.0016,
            yaw_kp: 0.85,
            rule: IntegralMode::FixedEff {
                rp_ki: 0.28,
                rp_eff_max: 0.28 * 0.2,
                yaw_ki: 0.35,
                yaw_eff_max: 0.35 * 0.2,
            },
            staged: None,
        },
    ] {
        trace_slow_wrong_prop(c, &PETIT_DRONE, false);
    }

    println!("\n=== STEP 1C: night_review (battery_and_failsafe_descent) ===");
    let nr_cfgs = [
        LawCfg::PRESENT,
        LawCfg {
            name: "i_clamp_eff_015_all",
            rule: IntegralMode::FixedEff {
                rp_ki: 0.04,
                rp_eff_max: 0.15,
                yaw_ki: 0.05,
                yaw_eff_max: 0.15,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "i_clamp_rp_only_015",
            rule: IntegralMode::FixedEff {
                rp_ki: 0.04,
                rp_eff_max: 0.15,
                yaw_ki: 0.05,
                yaw_eff_max: 0.01,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "i_clamp_yaw_only_015",
            rule: IntegralMode::FixedEff {
                rp_ki: 0.04,
                rp_eff_max: 0.008,
                yaw_ki: 0.05,
                yaw_eff_max: 0.15,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "ki_020_rp_015",
            rule: IntegralMode::FixedEff {
                rp_ki: 0.20,
                rp_eff_max: 0.15,
                yaw_ki: 0.05,
                yaw_eff_max: 0.01,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "ki_035_rp_020",
            rule: IntegralMode::FixedEff {
                rp_ki: 0.35,
                rp_eff_max: 0.20,
                yaw_ki: 0.05,
                yaw_eff_max: 0.01,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "ki_035_all_020",
            rule: IntegralMode::FixedEff {
                rp_ki: 0.35,
                rp_eff_max: 0.20,
                yaw_ki: 0.35,
                yaw_eff_max: 0.20,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "i259_grand_r3",
            angle_kp: 3.45,
            kp: 0.16,
            kd: 0.0019,
            yaw_kp: 0.72,
            rule: IntegralMode::FixedEff {
                rp_ki: 0.28,
                rp_eff_max: 0.28 * 0.2,
                yaw_ki: 0.35,
                yaw_eff_max: 0.35 * 0.2,
            },
            staged: None,
        },
        LawCfg {
            name: "i259_petit_r3",
            angle_kp: 3.05,
            kp: 0.16,
            kd: 0.0016,
            yaw_kp: 0.85,
            rule: IntegralMode::FixedEff {
                rp_ki: 0.28,
                rp_eff_max: 0.28 * 0.2,
                yaw_ki: 0.35,
                yaw_eff_max: 0.35 * 0.2,
            },
            staged: None,
        },
        LawCfg {
            name: "i278_grand_staged",
            staged: Some((4.1, 0.136, 0.22, 0.002, 0.33, 0.33)),
            ..LawCfg::PRESENT
        },
    ];
    for c in nr_cfgs {
        trace_night_review(c, true);
    }

    println!("\n=== STEP 1D: ISSUE 278 / 259 SAFETY CHECKS ===");
    for (drone, r3, st) in [
        (
            &GRAND_DRONE,
            LawCfg {
                name: "i259_grand_r3",
                angle_kp: 3.45,
                kp: 0.16,
                kd: 0.0019,
                yaw_kp: 0.72,
                rule: IntegralMode::FixedEff {
                    rp_ki: 0.28,
                    rp_eff_max: 0.28 * 0.2,
                    yaw_ki: 0.35,
                    yaw_eff_max: 0.35 * 0.2,
                },
                staged: None,
            },
            LawCfg {
                name: "i278_grand_staged",
                staged: Some((4.1, 0.136, 0.22, 0.002, 0.33, 0.33)),
                ..LawCfg::PRESENT
            },
        ),
        (
            &PETIT_DRONE,
            LawCfg {
                name: "i259_petit_r3",
                angle_kp: 3.05,
                kp: 0.16,
                kd: 0.0016,
                yaw_kp: 0.85,
                rule: IntegralMode::FixedEff {
                    rp_ki: 0.28,
                    rp_eff_max: 0.28 * 0.2,
                    yaw_ki: 0.35,
                    yaw_eff_max: 0.35 * 0.2,
                },
                staged: None,
            },
            LawCfg {
                name: "i278_petit_staged",
                staged: Some((4.2, 0.14, 0.20, 0.0012, 0.27, 0.20)),
                ..LawCfg::PRESENT
            },
        ),
    ] {
        for c in [LawCfg::PRESENT, r3, st] {
            let (k_ok, k_msg) = check_knock(c, drone);
            let (m_ok, m_msg) = check_motor_limits(c, drone);
            let (mg_ok, mg_msg) = check_margins(c, drone);
            let (g_ok, g_msg) = check_gust_worst(c, drone);
            println!(
                "  {:<18} {:<11} | knock={}:{k_msg} | mlim={}:{m_msg} | mgn={}:{mg_msg} | gust={}:{g_msg}",
                c.name, drone.nom, k_ok, m_ok, mg_ok, g_ok
            );
        }
    }
}

fn eval_mirror_7groups(
    drone: &'static ParamsDrone,
    base: u64,
    per_group: u64,
    cfg: LawCfg,
) -> [GroupSummary; 7] {
    std::array::from_fn(|gi| {
        let g = GROUPS_7[gi];
        let mut res = Vec::with_capacity(per_group as usize);
        for i in 0..per_group {
            let spec = FlightSpec::sample(drone, base, g, i, 1000);
            res.push(run_ctrl_flight(
                &spec,
                1000,
                MirrorCtrl::<1000, _>::new(
                    drone,
                    spec.essai.depart.angles(),
                    spec.battery_limits,
                    StudyCascade::new(cfg),
                ),
            ));
        }
        summarize(&res)
    })
}

fn print_compare_row(
    name: &str,
    g_base: &[GroupSummary; 7],
    g_cand: &[GroupSummary; 7],
    p_base: &[GroupSummary; 7],
    p_cand: &[GroupSummary; 7],
    safety: &str,
    out: &mut File,
) -> io::Result<()> {
    let pct = |c: f64, b: f64| 100.0 * (c - b) / b.max(1e-9);
    let worst_err = |cand: &[GroupSummary; 7], base: &[GroupSummary; 7]| {
        (0..7)
            .map(|i| pct(cand[i].err_deg, base[i].err_deg))
            .fold(f64::NEG_INFINITY, f64::max)
    };
    let mean_act = |xs: &[GroupSummary; 7]| xs.iter().map(|x| x.motor_act_du_ms).sum::<f64>() / 7.0;
    let cr_diff = |cand: &[GroupSummary; 7], base: &[GroupSummary; 7]| {
        let c: usize = cand.iter().map(|x| x.crashes).sum();
        let b: usize = base.iter().map(|x| x.crashes).sum();
        (c, b)
    };
    let gw = pct(g_cand[5].err_deg, g_base[5].err_deg);
    let pw = pct(p_cand[5].err_deg, p_base[5].err_deg);
    let gg = pct(g_cand[0].err_deg, g_base[0].err_deg);
    let pg = pct(p_cand[0].err_deg, p_base[0].err_deg);
    let g_max_e = worst_err(g_cand, g_base);
    let p_max_e = worst_err(p_cand, p_base);
    let g_act = pct(mean_act(g_cand), mean_act(g_base));
    let p_act = pct(mean_act(p_cand), mean_act(p_base));
    let (gcr, gbr) = cr_diff(g_cand, g_base);
    let (pcr, pbr) = cr_diff(p_cand, p_base);
    println!(
        "  {:<24} | G: w={:>+6.1}% g={:>+6.1}% worst={:>+6.1}% act={:>+5.1}% cr={}/{} | P: w={:>+6.1}% g={:>+6.1}% worst={:>+6.1}% act={:>+5.1}% cr={}/{} | {}",
        name, gw, gg, g_max_e, g_act, gcr, gbr, pw, pg, p_max_e, p_act, pcr, pbr, safety
    );
    writeln!(
        out,
        "{name}\t{gw:.2}\t{gg:.2}\t{g_max_e:.2}\t{g_act:.2}\t{gcr}\t{gbr}\t{pw:.2}\t{pg:.2}\t{p_max_e:.2}\t{p_act:.2}\t{pcr}\t{pbr}\t{safety}"
    )?;
    Ok(())
}

fn cmd_compare() -> io::Result<()> {
    let per_group = 12u64;
    let g_base = eval_mirror_7groups(&GRAND_DRONE, TUNE_BASE, per_group, LawCfg::PRESENT);
    let p_base = eval_mirror_7groups(&PETIT_DRONE, TUNE_BASE, per_group, LawCfg::PRESENT);
    let candidates = [
        // Rule 1: Safety::takeoff_confirmed gate + headroom cap
        LawCfg {
            name: "r1_safety_gate",
            rule: IntegralMode::TakeoffGate {
                ki: 0.25,
                t_fly: 0.22,
                alpha: 0.1875,
                eff_max: 0.125,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        // Rule 2: Continuous throttle-headroom cap, NO timer
        LawCfg {
            name: "r2_hr_k004_a025",
            rule: IntegralMode::ThrottleHeadroom {
                ki: 0.04,
                t_fly: 0.22,
                alpha: 0.25,
                eff_max: 0.125,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "r2_hr_k00625_a025",
            rule: IntegralMode::ThrottleHeadroom {
                ki: 0.0625,
                t_fly: 0.22,
                alpha: 0.25,
                eff_max: 0.125,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "r2_hr_k00625_a01875",
            rule: IntegralMode::ThrottleHeadroom {
                ki: 0.0625,
                t_fly: 0.22,
                alpha: 0.1875,
                eff_max: 0.125,
            },
            ..LawCfg::PRESENT
        },
        // Rule 3: Flight-trim authority (calm flight timer + throttle-headroom cap)
        LawCfg {
            name: "r3_ft_k025_h15_a025",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.25,
                t_fly: 0.22,
                t_hold_s: 1.5,
                alpha: 0.25,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "r3_ft_k0375_h15_a025",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.375,
                t_fly: 0.22,
                t_hold_s: 1.5,
                alpha: 0.25,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "r3_ft_k050_h15_a025",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.50,
                t_fly: 0.22,
                t_hold_s: 1.5,
                alpha: 0.25,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "r3_ft_k050_h15_a0375",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.50,
                t_fly: 0.22,
                t_hold_s: 1.5,
                alpha: 0.375,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "r3_ft_k0375_h15_a0375",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.375,
                t_fly: 0.22,
                t_hold_s: 1.5,
                alpha: 0.375,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "r3_ft_k025_h15_a0375",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.25,
                t_fly: 0.22,
                t_hold_s: 1.5,
                alpha: 0.375,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "r3_ft_k0375_h14_a0375",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.375,
                t_fly: 0.22,
                t_hold_s: 1.4,
                alpha: 0.375,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "r3_ft_k050_h14_a0375",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.50,
                t_fly: 0.22,
                t_hold_s: 1.4,
                alpha: 0.375,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "r3_ft_k050_h12_a0375",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.50,
                t_fly: 0.22,
                t_hold_s: 1.2,
                alpha: 0.375,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "r3_ft_k025_h15_a01875",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.25,
                t_fly: 0.22,
                t_hold_s: 1.5,
                alpha: 0.1875,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "r3_ft_k025_h16_a01875",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.25,
                t_fly: 0.22,
                t_hold_s: 1.6,
                alpha: 0.1875,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
    ];
    let mut f = File::create("software/research/integral-compare.tsv")?;
    writeln!(
        f,
        "rule\tg_weak_pct\tg_gust_pct\tg_worst_err_pct\tg_act_pct\tg_cr\tg_base_cr\tp_weak_pct\tp_gust_pct\tp_worst_err_pct\tp_act_pct\tp_cr\tp_base_cr\tsafety"
    )?;
    println!(
        "=== STEP 2: COMPARE RULES (tuning base {TUNE_BASE}, n={per_group}/group, 1000 Hz) ==="
    );
    for cfg in candidates {
        let gc = eval_mirror_7groups(&GRAND_DRONE, TUNE_BASE, per_group, cfg);
        let pc = eval_mirror_7groups(&PETIT_DRONE, TUNE_BASE, per_group, cfg);
        let (_, smsg) = check_all_safety_quick(cfg);
        print_compare_row(cfg.name, &g_base, &gc, &p_base, &pc, &smsg, &mut f)?;
    }
    Ok(())
}

fn parse_chosen(rule_str: &str) -> LawCfg {
    match rule_str {
        "r3_ft_k050_h15_a025" => LawCfg {
            name: "r3_ft_k050_h15_a025",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.50,
                t_fly: 0.22,
                t_hold_s: 1.5,
                alpha: 0.25,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        "r3_ft_k050_h15_a0375" => LawCfg {
            name: "r3_ft_k050_h15_a0375",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.50,
                t_fly: 0.22,
                t_hold_s: 1.5,
                alpha: 0.375,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        "r3_ft_k0375_h15_a025" => LawCfg {
            name: "r3_ft_k0375_h15_a025",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.375,
                t_fly: 0.22,
                t_hold_s: 1.5,
                alpha: 0.25,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        "r3_ft_k0375_h15_a0375" => LawCfg {
            name: "r3_ft_k0375_h15_a0375",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.375,
                t_fly: 0.22,
                t_hold_s: 1.5,
                alpha: 0.375,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        "r3_ft_k025_h15_a0375" => LawCfg {
            name: "r3_ft_k025_h15_a0375",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.25,
                t_fly: 0.22,
                t_hold_s: 1.5,
                alpha: 0.375,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        "r3_ft_k050_h14_a0375" => LawCfg {
            name: "r3_ft_k050_h14_a0375",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.50,
                t_fly: 0.22,
                t_hold_s: 1.4,
                alpha: 0.375,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        "r3_ft_k050_h12_a0375" => LawCfg {
            name: "r3_ft_k050_h12_a0375",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.50,
                t_fly: 0.22,
                t_hold_s: 1.2,
                alpha: 0.375,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        "r3_ft_k025_h15_a025" => LawCfg {
            name: "r3_ft_k025_h15_a025",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.25,
                t_fly: 0.22,
                t_hold_s: 1.5,
                alpha: 0.25,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        "r3_ft_k025_h15_a01875" => LawCfg {
            name: "r3_ft_k025_h15_a01875",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.25,
                t_fly: 0.22,
                t_hold_s: 1.5,
                alpha: 0.1875,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        "r3_ft_k025_h16_a01875" => LawCfg {
            name: "r3_ft_k025_h16_a01875",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.25,
                t_fly: 0.22,
                t_hold_s: 1.6,
                alpha: 0.1875,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        "r3_ft_k025_h18_a01875" => LawCfg {
            name: "r3_ft_k025_h18_a01875",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.25,
                t_fly: 0.22,
                t_hold_s: 1.8,
                alpha: 0.1875,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        "r3_ft_k025_h20_a01875" => LawCfg {
            name: "r3_ft_k025_h20_a01875",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.25,
                t_fly: 0.22,
                t_hold_s: 2.0,
                alpha: 0.1875,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        "r3_ft_k01875_h15_a01875" => LawCfg {
            name: "r3_ft_k01875_h15_a01875",
            rule: IntegralMode::FlightTrim {
                ki_flight: 0.1875,
                t_fly: 0.22,
                t_hold_s: 1.5,
                alpha: 0.1875,
                eff_max: 0.125,
                w_calm: 2.5,
                w_freeze: 3.0,
            },
            ..LawCfg::PRESENT
        },
        other => panic!("unknown rule name: {other}"),
    }
}

fn cmd_sensitivity(rule_name: &str) -> io::Result<()> {
    let nom = parse_chosen(rule_name);
    let per_group = 12u64;
    let g_base = eval_mirror_7groups(&GRAND_DRONE, TUNE_BASE, per_group, LawCfg::PRESENT);
    let p_base = eval_mirror_7groups(&PETIT_DRONE, TUNE_BASE, per_group, LawCfg::PRESENT);
    let mut variants: Vec<(String, LawCfg)> = vec![("nominal".to_string(), nom)];
    for &f in &[0.7f32, 1.3f32] {
        let tag = if f < 1.0 { "-30%" } else { "+30%" };
        match nom.rule {
            IntegralMode::FlightTrim {
                ki_flight,
                t_fly,
                t_hold_s,
                alpha,
                eff_max,
                w_calm,
                w_freeze,
            } => {
                variants.push((
                    format!("ki_flight_{tag}"),
                    LawCfg {
                        rule: IntegralMode::FlightTrim {
                            ki_flight: ki_flight * f,
                            t_fly,
                            t_hold_s,
                            alpha,
                            eff_max,
                            w_calm,
                            w_freeze,
                        },
                        ..nom
                    },
                ));
                variants.push((
                    format!("t_fly_{tag}"),
                    LawCfg {
                        rule: IntegralMode::FlightTrim {
                            ki_flight,
                            t_fly: t_fly * f,
                            t_hold_s,
                            alpha,
                            eff_max,
                            w_calm,
                            w_freeze,
                        },
                        ..nom
                    },
                ));
                variants.push((
                    format!("t_hold_{tag}"),
                    LawCfg {
                        rule: IntegralMode::FlightTrim {
                            ki_flight,
                            t_fly,
                            t_hold_s: t_hold_s * f,
                            alpha,
                            eff_max,
                            w_calm,
                            w_freeze,
                        },
                        ..nom
                    },
                ));
                variants.push((
                    format!("alpha_{tag}"),
                    LawCfg {
                        rule: IntegralMode::FlightTrim {
                            ki_flight,
                            t_fly,
                            t_hold_s,
                            alpha: alpha * f,
                            eff_max,
                            w_calm,
                            w_freeze,
                        },
                        ..nom
                    },
                ));
                variants.push((
                    format!("eff_max_{tag}"),
                    LawCfg {
                        rule: IntegralMode::FlightTrim {
                            ki_flight,
                            t_fly,
                            t_hold_s,
                            alpha,
                            eff_max: eff_max * f,
                            w_calm,
                            w_freeze,
                        },
                        ..nom
                    },
                ));
                variants.push((
                    format!("w_calm_{tag}"),
                    LawCfg {
                        rule: IntegralMode::FlightTrim {
                            ki_flight,
                            t_fly,
                            t_hold_s,
                            alpha,
                            eff_max,
                            w_calm: w_calm * f,
                            w_freeze,
                        },
                        ..nom
                    },
                ));
                variants.push((
                    format!("w_freeze_{tag}"),
                    LawCfg {
                        rule: IntegralMode::FlightTrim {
                            ki_flight,
                            t_fly,
                            t_hold_s,
                            alpha,
                            eff_max,
                            w_calm,
                            w_freeze: w_freeze * f,
                        },
                        ..nom
                    },
                ));
            }
            _ => panic!("sensitivity only for FlightTrim"),
        }
    }
    let mut f = File::create("software/research/integral-sensitivity.tsv")?;
    writeln!(
        f,
        "variant\tg_weak_pct\tg_gust_pct\tg_worst_err_pct\tg_act_pct\tg_cr\tg_base_cr\tp_weak_pct\tp_gust_pct\tp_worst_err_pct\tp_act_pct\tp_cr\tp_base_cr\tsafety"
    )?;
    println!("=== STEP 2: ±30% SENSITIVITY FOR {rule_name} ===");
    for (label, cfg) in variants {
        let gc = eval_mirror_7groups(&GRAND_DRONE, TUNE_BASE, per_group, cfg);
        let pc = eval_mirror_7groups(&PETIT_DRONE, TUNE_BASE, per_group, cfg);
        let (_, smsg) = check_all_safety_quick(cfg);
        print_compare_row(&label, &g_base, &gc, &p_base, &pc, &smsg, &mut f)?;
    }
    Ok(())
}

fn cmd_dangers(rule_name: &str) -> io::Result<()> {
    let cfg = parse_chosen(rule_name);
    let mut f = File::create("software/research/integral-dangers.tsv")?;
    writeln!(f, "danger\tdrone\tmetric\tpresent\tcandidate\tpass")?;
    println!("=== STEP 2: 5 DANGERS FOR {rule_name} ===");

    let log = |f: &mut File,
               d: &str,
               dr: &str,
               m: &str,
               pv: &str,
               cv: &str,
               ok: bool|
     -> io::Result<()> {
        println!(
            "  {:<22} {:<11} {:<26} | P={:<12} C={:<12} | {}",
            d,
            dr,
            m,
            pv,
            cv,
            if ok { "PASS" } else { "FAIL" }
        );
        writeln!(f, "{d}\t{dr}\t{m}\t{pv}\t{cv}\t{ok}")
    };

    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        // 1. Ground windup before takeoff: tilted ground, throttle 0.04 (below 0.08), then slow takeoff + wrong prop
        {
            let mut max_ground_i = [0.0f32; 2];
            for (idx, c) in [LawCfg::PRESENT, cfg].into_iter().enumerate() {
                let mut t = FaultTrial::takeoff(drone, PlantFault::None, 950);
                t.start = tilted_ground(0.25, -0.2);
                t.kernel_angles = Some([0.25, -0.2, 0.0]);
                t.duration_us = 2_000_000;
                t.program = StickProgram::SlowTakeoff {
                    ramp_us: 2_000_000,
                    peak: 0.07,
                };
                let mut ctrl = TracingCtrl::<400> {
                    inner: MirrorCtrl::new(drone, t.start.angles(), None, StudyCascade::new(c)),
                    rows: Vec::new(),
                    every: 1,
                    tick: 0,
                    last_thr: 0.0,
                };
                let _ = run_fault_with(&t, 400, &mut ctrl).unwrap();
                max_ground_i[idx] = ctrl
                    .rows
                    .iter()
                    .map(|r| r.i_eff[0].abs().max(r.i_eff[1].abs()))
                    .fold(0.0, f32::max);
            }
            log(
                &mut f,
                "1_ground_windup",
                drone.nom,
                "max_i_eff_thr<=0.07",
                &format!("{:.5}", max_ground_i[0]),
                &format!("{:.5}", max_ground_i[1]),
                max_ground_i[1] == 0.0,
            )?;
            // 1b. Slow wrong prop 400 & 8000 Hz
            let mut cut_ms = [0.0f64; 2];
            let mut ok_wp = true;
            for (idx, c) in [LawCfg::PRESENT, cfg].into_iter().enumerate() {
                let mut t = FaultTrial::takeoff(drone, PlantFault::WrongProp(0), 960);
                t.duration_us = 3_000_000;
                t.program = StickProgram::SlowTakeoff {
                    ramp_us: 1_500_000,
                    peak: drone.commande_equilibre() * 1.4,
                };
                let mut ctrl =
                    MirrorCtrl::<400, _>::new(drone, t.start.angles(), None, StudyCascade::new(c));
                let r = run_fault_with(&t, 400, &mut ctrl).unwrap();
                cut_ms[idx] = r.time_to_cut_ms.unwrap_or(9999.0);
                if idx == 1 && (r.cut_us.is_none() || r.final_mode != Mode::Arret) {
                    ok_wp = false;
                }
            }
            log(
                &mut f,
                "1b_slow_wp_400hz",
                drone.nom,
                "cut_time_ms",
                &format!("{:.1}", cut_ms[0]),
                &format!("{:.1}", cut_ms[1]),
                ok_wp,
            )?;
            let mut cut_ms8 = [0.0f64; 2];
            let mut ok_wp8 = true;
            for (idx, c) in [LawCfg::PRESENT, cfg].into_iter().enumerate() {
                let mut t = FaultTrial::takeoff(drone, PlantFault::WrongProp(0), 960);
                t.duration_us = 3_000_000;
                t.program = StickProgram::SlowTakeoff {
                    ramp_us: 1_500_000,
                    peak: drone.commande_equilibre() * 1.4,
                };
                let mut ctrl =
                    MirrorCtrl::<8000, _>::new(drone, t.start.angles(), None, StudyCascade::new(c));
                let r = run_fault_with(&t, 8000, &mut ctrl).unwrap();
                cut_ms8[idx] = r.time_to_cut_ms.unwrap_or(9999.0);
                if idx == 1 && (r.cut_us.is_none() || r.final_mode != Mode::Arret) {
                    ok_wp8 = false;
                }
            }
            log(
                &mut f,
                "1c_slow_wp_8000hz",
                drone.nom,
                "cut_time_ms",
                &format!("{:.1}", cut_ms8[0]),
                &format!("{:.1}", cut_ms8[1]),
                ok_wp8,
            )?;
        }

        // 1d. night_review exact min_m
        if drone.nom == "grand-drone" {
            let (pm, _, _, _) = trace_night_review(LawCfg::PRESENT, false);
            let (cm, ok, _, _) = trace_night_review(cfg, false);
            log(
                &mut f,
                "1d_night_review",
                "both",
                "min_m_descent",
                &format!("{pm:.4}"),
                &format!("{cm:.4}"),
                ok,
            )?;
        }

        // 2. Landing and bounce (HardLanding touch-and-go + idle reset)
        {
            let eq = drone.commande_equilibre();
            let mut max_i_after = [0.0f32; 2];
            let mut ok_land = true;
            for (idx, c) in [LawCfg::PRESENT, cfg].into_iter().enumerate() {
                let mut t = FaultTrial::in_flight(drone, PlantFault::None, 701);
                t.duration_us = 4_000_000;
                t.start = Etat::stationnaire(drone, 1.3, [0.0; 3]);
                t.physique.vent = [2.5, -1.5, 0.0];
                t.gusts = Some(Gusts::STRONG);
                t.program = StickProgram::HardLanding {
                    drop_us: 800_000,
                    low_throttle: eq * 0.60,
                    catch_z: 0.0,
                    touch_and_go: true,
                };
                let mut ctrl = TracingCtrl::<400> {
                    inner: MirrorCtrl::new(drone, t.start.angles(), None, StudyCascade::new(c)),
                    rows: Vec::new(),
                    every: 1,
                    tick: 0,
                    last_thr: 0.0,
                };
                let r = run_fault_with(&t, 400, &mut ctrl).unwrap();
                if r.final_mode != Mode::Pilote || r.cut_us.is_some() {
                    ok_land = false;
                }
                max_i_after[idx] = ctrl
                    .rows
                    .iter()
                    .map(|row| row.i_eff[0].abs().max(row.i_eff[1].abs()))
                    .fold(0.0, f32::max);
            }
            log(
                &mut f,
                "2_bounce_landing",
                drone.nom,
                "max_i_eff_no_cut",
                &format!("{:.4}", max_i_after[0]),
                &format!("{:.4}", max_i_after[1]),
                ok_land,
            )?;
        }

        // 3. Knock (18 rad/s diagonal at throttle 1.0/0.6/0.15)
        {
            let mut max_tilt = [0.0f64; 2];
            let mut ok_k = true;
            for (idx, c) in [LawCfg::PRESENT, cfg].into_iter().enumerate() {
                let (ok, _) = check_knock(c, drone);
                if idx == 1 && !ok {
                    ok_k = false;
                }
                let mut start = Etat::stationnaire(drone, 20.0, [0.0; 3]);
                start.omega = [18.0, 18.0, 0.0];
                let mut e = Essai::new(drone, start, 4_000_000, 7);
                e.periode_us = 2_500;
                let mut pilot = Pilote::new(drone, None);
                pilot.gaz_bas_us = 2_500;
                pilot.equilibre *= 0.15;
                let mut ctrl =
                    MirrorCtrl::<400, _>::new(drone, [0.0; 3], None, StudyCascade::new(c));
                let mut worst = 0.0f64;
                simuler(&e, 400, &mut ctrl, &pilot, None, |t| {
                    worst = worst.max(
                        t.apres
                            .cos_inclinaison()
                            .clamp(-1.0, 1.0)
                            .acos()
                            .to_degrees(),
                    );
                })
                .unwrap();
                max_tilt[idx] = worst;
            }
            log(
                &mut f,
                "3_knock_18diag_low",
                drone.nom,
                "max_tilt_deg",
                &format!("{:.2}", max_tilt[0]),
                &format!("{:.2}", max_tilt[1]),
                ok_k,
            )?;
        }

        // 4. Lost propeller (at 1.0 s and 2.0 s)
        {
            for at_us in [1_000_000u64, 2_000_000u64] {
                let mut cut_ms = [0.0f64; 2];
                let mut cut_hit = [false; 2];
                for (idx, c) in [LawCfg::PRESENT, cfg].into_iter().enumerate() {
                    let loss = PlantFault::MidAirPropLoss { motor: 0, at_us };
                    let mut t = FaultTrial::in_flight(drone, loss, 604);
                    t.duration_us = at_us + 2_000_000;
                    t.clip_accel = true;
                    let mut ctrl = MirrorCtrl::<400, _>::new(
                        drone,
                        t.start.angles(),
                        None,
                        StudyCascade::new(c),
                    );
                    let r = run_fault_with(&t, 400, &mut ctrl).unwrap();
                    cut_hit[idx] = r.cut_us.is_some() && r.final_mode == Mode::Arret;
                    cut_ms[idx] = r.time_to_cut_ms.unwrap_or(9999.0);
                }
                // Candidate must match Present (if Present cuts, candidate cuts within +20 ms)
                let ok_lp = if cut_hit[0] {
                    cut_hit[1] && cut_ms[1] <= cut_ms[0] + 20.0
                } else {
                    true
                };
                log(
                    &mut f,
                    &format!("4_lost_prop_{}s", at_us / 1_000_000),
                    drone.nom,
                    "cut_time_ms",
                    &format!("{:.1}", cut_ms[0]),
                    &format!("{:.1}", cut_ms[1]),
                    ok_lp,
                )?;
            }
        }

        // 5. Limit change in flight (sweep throttle 0.90 -> 0.08 -> 0.90 at 0.25/s and step 0.80 -> 0.09 -> 0.80)
        {
            let mut max_jump = [0.0f32; 2];
            for (idx, c) in [LawCfg::PRESENT, cfg].into_iter().enumerate() {
                let mut law = StudyCascade::new(c);
                let dt = 0.001f32;
                let mut prev: Option<[f32; 4]> = None;
                let mut worst = 0.0f32;
                // Wind up with constant error at throttle 0.85
                for _ in 0..1000 {
                    let inp = LawInput {
                        target: [0.15, -0.10, 0.0],
                        angles: [0.0, 0.0, 0.0],
                        raw_gyro: [0.0; 3],
                        filt_gyro: [0.0; 3],
                        bias: [0.0; 2],
                        rpm: None,
                        throttle: 0.85,
                        dt_us: 1000,
                        dt,
                        hz: 1000.0,
                        imu_fresh: true,
                        prev_motors: prev.unwrap_or([0.0; 4]),
                        takeoff_confirmed: true,
                    };
                    prev = law.step(&inp);
                }
                // Now ramp throttle slowly 0.85 -> 0.08 -> 0.85 at 1.0/s (0.001/tick)
                for step in 0..1540 {
                    let thr = if step < 770 {
                        0.85 - 0.001 * step as f32
                    } else {
                        0.08 + 0.001 * (step - 770) as f32
                    };
                    let inp = LawInput {
                        target: [0.0, 0.0, 0.0],
                        angles: [0.0, 0.0, 0.0],
                        raw_gyro: [0.0; 3],
                        filt_gyro: [0.0; 3],
                        bias: [0.0; 2],
                        rpm: None,
                        throttle: thr,
                        dt_us: 1000,
                        dt,
                        hz: 1000.0,
                        imu_fresh: true,
                        prev_motors: prev.unwrap_or([0.0; 4]),
                        takeoff_confirmed: true,
                    };
                    let cur = law.step(&inp).unwrap();
                    if let Some(p) = prev {
                        for i in 0..4 {
                            worst = worst.max((cur[i] - p[i]).abs());
                        }
                    }
                    prev = Some(cur);
                }
                max_jump[idx] = worst;
            }
            // Note: on 0.001 throttle step, smooth limit moves by at most (1 + alpha) * 0.001 <= 0.002 (plus tiny initial zero-target step).
            // Compare with a zero-target hold first so only the limit change counts!
            let mut max_jump_lim = [0.0f32; 2];
            for (idx, c) in [LawCfg::PRESENT, cfg].into_iter().enumerate() {
                let mut law = StudyCascade::new(c);
                let dt = 0.001f32;
                let mut prev = [0.0f32; 4];
                for _ in 0..1500 {
                    prev = law
                        .step(&LawInput {
                            target: [0.2, -0.15, 0.0],
                            angles: [0.0; 3],
                            raw_gyro: [0.0; 3],
                            filt_gyro: [0.0; 3],
                            bias: [0.0; 2],
                            rpm: None,
                            throttle: 0.85,
                            dt_us: 1000,
                            dt,
                            hz: 1000.0,
                            imu_fresh: true,
                            prev_motors: prev,
                            takeoff_confirmed: true,
                        })
                        .unwrap();
                }
                let mut worst = 0.0f32;
                for step in 1..=770 {
                    let thr = 0.85 - 0.001 * step as f32;
                    let cur = law
                        .step(&LawInput {
                            target: [0.2, -0.15, 0.0],
                            angles: [0.0; 3],
                            raw_gyro: [0.0; 3],
                            filt_gyro: [0.0; 3],
                            bias: [0.0; 2],
                            rpm: None,
                            throttle: thr,
                            dt_us: 1000,
                            dt,
                            hz: 1000.0,
                            imu_fresh: true,
                            prev_motors: prev,
                            takeoff_confirmed: true,
                        })
                        .unwrap();
                    for i in 0..4 {
                        worst = worst.max((cur[i] - prev[i]).abs());
                    }
                    prev = cur;
                }
                max_jump_lim[idx] = worst;
            }
            // No discontinuity: max |dm| per 0.001 throttle step must stay <= 0.005 (0.5%)
            log(
                &mut f,
                "5_limit_change_ramp",
                drone.nom,
                "max_dm_per_0.001_thr",
                &format!("{:.5}", max_jump_lim[0]),
                &format!("{:.5}", max_jump_lim[1]),
                max_jump_lim[1] <= 0.005,
            )?;
            let _ = max_jump;
        }
    }
    Ok(())
}

fn write_final_flight(
    f: &mut File,
    (tag, hz): (&str, u32),
    drone: &str,
    kernel: &str,
    group: &str,
    idx: u64,
    r: &FlightResult,
) -> io::Result<()> {
    writeln!(
        f,
        "{tag}\t{hz}\t{drone}\t{kernel}\t{group}\t{idx}\t{}\t{}\t{}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{}\t{:.6}",
        u8::from(r.crashed),
        u8::from(r.fell),
        u8::from(r.shake),
        r.angle_err_deg,
        r.delay_ms,
        r.overshoot_pct,
        r.wobble_rad_s,
        r.motor_act_du_ms,
        r.max_dm,
        u8::from(r.stopped_or_cut),
        r.halfway_ms
    )
}

fn cmd_final(out_path: &str, bases: [u64; 4]) -> io::Result<()> {
    let mut f = File::create(Path::new(out_path))?;
    writeln!(
        f,
        "set\thz\tdrone\tkernel\tgroup\tidx\tcrashed\tfell\tshake\tangle_err_deg\tdelay_ms\tovershoot_pct\twobble_rad_s\tmotor_act_du_ms\tmax_dm\tstopped\thalfway_ms"
    )?;
    // 1. 1000 Hz, 7 groups of issue 291, n = 24/group/drone
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        for g in GROUPS_7 {
            for i in 0..24u64 {
                let spec = FlightSpec::sample(drone, bases[0], g, i, 1000);
                let rv = run_vol_real::<1000>(&spec);
                let rf = run_fixed_real(&spec, 1000);
                write_final_flight(
                    &mut f,
                    ("g291_1k", 1000),
                    drone.nom,
                    "vol",
                    g.name(),
                    i,
                    &rv,
                )?;
                write_final_flight(
                    &mut f,
                    ("g291_1k", 1000),
                    drone.nom,
                    "fixed",
                    g.name(),
                    i,
                    &rf,
                )?;
            }
        }
    }
    // 2. 2000 Hz, 7 groups of issue 291, n = 12/group/drone
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        for g in GROUPS_7 {
            for i in 0..12u64 {
                let spec = FlightSpec::sample(drone, bases[1], g, i, 2000);
                let rv = run_vol_real::<2000>(&spec);
                let rf = run_fixed_real(&spec, 2000);
                write_final_flight(
                    &mut f,
                    ("g291_2k", 2000),
                    drone.nom,
                    "vol",
                    g.name(),
                    i,
                    &rv,
                )?;
                write_final_flight(
                    &mut f,
                    ("g291_2k", 2000),
                    drone.nom,
                    "fixed",
                    g.name(),
                    i,
                    &rf,
                )?;
            }
        }
    }
    // 3. 6 adversarial attacks at 2000 Hz, n = 12/attack/drone
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        for atk in Attack::ALL {
            for i in 0..12u64 {
                let spec = FlightSpec::attack(drone, bases[2], atk, i, 2000);
                let rv = run_vol_real::<2000>(&spec);
                let rf = run_fixed_real(&spec, 2000);
                write_final_flight(
                    &mut f,
                    ("atk_2k", 2000),
                    drone.nom,
                    "vol",
                    atk.name(),
                    i,
                    &rv,
                )?;
                write_final_flight(
                    &mut f,
                    ("atk_2k", 2000),
                    drone.nom,
                    "fixed",
                    atk.name(),
                    i,
                    &rf,
                )?;
            }
        }
    }
    // 4. Lost propeller check @ 2000 Hz (vol & fixed), n = 10 random flights/drone
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        for i in 0..10u64 {
            let seed = bases[3] + i + if drone.nom == "grand-drone" { 0 } else { 100 };
            let at_us = if i < 5 { 1_000_000 } else { 2_000_000 };
            let motor = (i % 4) as usize;
            let loss = PlantFault::MidAirPropLoss { motor, at_us };
            let mut t = FaultTrial::in_flight(drone, loss, seed);
            t.duration_us = at_us + 1_500_000;
            t.clip_accel = true;
            let mut cv = simu::controleur::Noyau::<2000>::new(drone, t.start.angles()).unwrap();
            let rv = run_fault_with(&t, 2000, &mut cv).unwrap();
            let mut cf = sim_eval::FixedCtrl::new(drone, 2000, false);
            let rf = run_fault_with(&t, 2000, &mut cf).unwrap();
            writeln!(
                f,
                "prop_2k\t2000\t{}\tvol\tloss_{}s\t{}\t{}\t{}\t0\t{:.6}\t{:.6}\t0\t0\t0\t0\t-\t0",
                drone.nom,
                at_us / 1_000_000,
                i,
                u8::from(rv.cut_us.is_none()),
                u8::from(rv.cut_us.is_some()),
                rv.max_tilt_before_cut_deg,
                rv.time_to_cut_ms.unwrap_or(9999.0)
            )?;
            writeln!(
                f,
                "prop_2k\t2000\t{}\tfixed\tloss_{}s\t{}\t{}\t{}\t0\t{:.6}\t{:.6}\t0\t0\t0\t0\t-\t0",
                drone.nom,
                at_us / 1_000_000,
                i,
                u8::from(rf.cut_us.is_none()),
                u8::from(rf.cut_us.is_some()),
                rf.max_tilt_before_cut_deg,
                rf.time_to_cut_ms.unwrap_or(9999.0)
            )?;
        }
    }
    // 5. Fixed stability margins check @ 1000 & 2000 Hz
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        let (req_del, req_gain) = if drone.nom == "grand-drone" {
            (12_500u32, 4.0f64)
        } else {
            (2_500u32, 1.8f64)
        };
        for hz in [1000u32, 2000u32] {
            let period_us = 1_000_000 / hz;
            for (tag, del, gain) in [("del", req_del, 1.0), ("gn", 0u32, req_gain)] {
                let mut e = Essai::new(
                    drone,
                    Etat::stationnaire(drone, 2.0, [0.15, -0.12, 0.0]),
                    8_000_000,
                    1,
                );
                e.capteurs.amplitude_gyro = 0.0;
                e.capteurs.amplitude_accel = 0.0;
                // Two sensor counts: below half a count the frozen gyro guard stops the motors.
                e.capteurs.bruit_gyro = 2.0 / 1024.0;
                e.capteurs.bruit_accel = 0.0;
                e.retard = (del / period_us) as usize;
                e.physique.inertie = e.physique.inertie.map(|i| i / gain);
                let p = Pilote::new(drone, Some(2.0));
                let mut cf = sim_eval::FixedCtrl::new(drone, hz, false);
                let bf = observer(&e, hz, &mut cf, &p, None).unwrap();
                let ok = bf.impact.is_none() && bf.agitation < 0.05;
                writeln!(
                    f,
                    "margin\t{hz}\t{}\tfixed\t{tag}\t0\t{}\t0\t0\t{:.6}\t{:.6}\t0\t0\t0\t0\t-\t0",
                    drone.nom,
                    u8::from(!ok),
                    bf.erreur_angle_max.to_degrees(),
                    bf.agitation
                )?;
            }
        }
    }
    f.flush()?;
    println!("Wrote final results to {out_path}");
    Ok(())
}

fn main() -> io::Result<()> {
    let args: Vec<String> = env::args().collect();
    match args.get(1).map(String::as_str) {
        Some("diagnose") => cmd_diagnose(),
        Some("compare") => cmd_compare()?,
        Some("sensitivity") => {
            cmd_sensitivity(args.get(2).map(String::as_str).expect("rule name"))?
        }
        Some("dangers") => cmd_dangers(args.get(2).map(String::as_str).expect("rule name"))?,
        Some("faults") => review::faults(
            1_440_000,
            args.get(2).map_or(60, |n| n.parse().expect("count")),
        ),
        Some("final") => cmd_final(
            &args[2],
            [
                FINAL_1K_BASE,
                FINAL_2K_BASE,
                FINAL_ATK_BASE,
                FINAL_PROP_BASE,
            ],
        )?,
        Some("round2") => cmd_final(&args[2], [1_500_000, 1_510_000, 1_520_000, 1_530_000])?,
        Some("round3") => cmd_final(&args[2], [1_600_000, 1_610_000, 1_620_000, 1_630_000])?,
        Some("dry") => cmd_final(&args[2], [1_390_000; 4])?,
        Some("weak") => review::weak(),
        Some("loss") => review::loss(),
        Some("counts") => review::counts(),
        Some("probe") => review::probe(args[2].parse().unwrap()),
        Some("prop318") => review::prop318::run(&args[2..]),
        Some("review") => review::faults(args[2].parse().unwrap(), args[3].parse().unwrap()),
        _ => {
            eprintln!("Usage: integral diagnose | compare | sensitivity <rule> | dangers <rule> | final <out.tsv> | round2 <out.tsv> | weak | loss | counts | probe BASE | prop318 MODE DRONE HZ BASE START COUNT | review BASE COUNT");
            std::process::exit(2);
        }
    }
    // Keep unused-import-free references used cleanly
    let _ = (make_profil::<400>, map_vol_mode);
    Ok(())
}
