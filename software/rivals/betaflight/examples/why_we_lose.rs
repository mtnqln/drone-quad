//! Part D: Diagnose why our active `Present` kernel loses to Betaflight in `gust`,
//! `weak_motor`, and `descent_real` — using a private copy inside `contest::shell::Shell`
//! without touching `software/vol/` or `software/contest/`.
//!
//! Saves ranked results to `software/rivals/betaflight/results/why_we_lose.tsv`.

use std::cell::Cell;
use std::fs;
use std::io::{self, Write};
use std::path::PathBuf;
use std::rc::Rc;

use contest::{
    fleets::{Attack, FlightSpec, Group},
    math::{fmax, fmin, pt1_alpha},
    shell::{ControlLaw, LawInput, Shell},
    sim::FlightResult,
    stats::{composite_score_point_real, DroneGroupResults},
};
use controle::{
    battery::{BatteryFault, BatteryLevel, BatteryLimits},
    guard::Mode as VolMode,
    Mesures as VolMesures, Profil,
};
use rival_betaflight::{
    run_controller_flight_diag, run_kernel_flight_diag, KernelKind, DEFAULT_HZ,
};
use simu::{
    campagne::observer,
    controleur::{bande_regime, Consigne, Controleur, Mesures as SimMesures, Mode, Sortie},
    effects::Effects,
    faults::{run_fault_with, FaultTrial, PlantFault, StickProgram},
    modele::Etat,
    params::ParamsDrone,
    params_generes::{GRAND_DRONE, PETIT_DRONE},
    pilote::Pilote,
};

const R1_FINAL_BASE: u64 = 0xD102_0000;
const GROUPS: [Group; 7] = [
    Group::Gust,
    Group::Step,
    Group::DescentReal,
    Group::Knock,
    Group::LowBat,
    Group::WeakMotor,
    Group::LateRead,
];
const PER_GROUP: usize = 12;

fn results_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("results")
}

#[derive(Clone, Copy, Debug)]
struct LawCfg {
    name: &'static str,
    angle_kp: f32,
    kp: f32,
    ki: f32,
    kd: f32,
    yaw_kp: f32,
    yaw_ki: f32,
    /// Integral state clamp: `|I| <= i_clamp` (Present = 0.2).
    i_clamp: f32,
    /// Max derivative term magnitude (Present = 0.065).
    d_clamp: f32,
    /// Optional PT1 LPF cutoff (Hz) on the D-term.
    d_lpf_hz: Option<f32>,
    /// Low-throttle boost cap for roll/pitch priority (Present = 0.15).
    boost_cap: f32,
    /// If true, freeze roll/pitch integral only on `rp_clipped || thr_sat`, not `yaw_only_sat`.
    decouple_yaw_aw: bool,
    /// If true, feed true roll/pitch angles from simulator state (upper bound oracle).
    true_angle_oracle: bool,
    /// If true, stay on `Present` (`ki=0.04, i_clamp=0.2, boost=0.15`) until `takeoff_confirmed`.
    stage_on_takeoff: bool,
    /// Optional fixed arm time (s) before switching from `Present` to these gains.
    stage_after_s: Option<f32>,
}

impl LawCfg {
    const PRESENT: Self = Self {
        name: "baseline_present",
        angle_kp: 4.5,
        kp: 0.12,
        ki: 0.04,
        kd: 0.003,
        yaw_kp: 0.25,
        yaw_ki: 0.05,
        i_clamp: 0.2,
        d_clamp: 0.065,
        d_lpf_hz: None,
        boost_cap: 0.15,
        decouple_yaw_aw: false,
        true_angle_oracle: false,
        stage_on_takeoff: false,
        stage_after_s: None,
    };
}

/// Detailed counters collected from inside `PrivateCascade`.
#[derive(Clone, Debug, Default)]
struct DiagStats {
    ticks: u64,
    est_err_sq: f64,
    ctrl_err_sq: f64,
    tot_err_sq: f64,
    i_sat_ticks: u64,
    rp_clip_ticks: u64,
    thr_sat_ticks: u64,
    yaw_only_sat_ticks: u64,
    any_sat_ticks: u64,
    d_clamp_ticks: u64,
    low_thr_ticks: u64,
    rp_gt_thr_ticks: u64,
    ki_i_vals: Vec<f32>,
    eff_vals: Vec<f32>,
}

impl DiagStats {
    fn merge(&mut self, o: &DiagStats) {
        self.ticks += o.ticks;
        self.est_err_sq += o.est_err_sq;
        self.ctrl_err_sq += o.ctrl_err_sq;
        self.tot_err_sq += o.tot_err_sq;
        self.i_sat_ticks += o.i_sat_ticks;
        self.rp_clip_ticks += o.rp_clip_ticks;
        self.thr_sat_ticks += o.thr_sat_ticks;
        self.yaw_only_sat_ticks += o.yaw_only_sat_ticks;
        self.any_sat_ticks += o.any_sat_ticks;
        self.d_clamp_ticks += o.d_clamp_ticks;
        self.low_thr_ticks += o.low_thr_ticks;
        self.rp_gt_thr_ticks += o.rp_gt_thr_ticks;
        self.ki_i_vals.extend_from_slice(&o.ki_i_vals);
        self.eff_vals.extend_from_slice(&o.eff_vals);
    }
}

fn mix_private(
    throttle: f32,
    [mut x, mut y, z]: [f32; 3],
    boost_cap: f32,
) -> Option<([f32; 4], bool, bool, bool, f32)> {
    if !(0.0..=1.0).contains(&throttle) || !x.is_finite() || !y.is_finite() || !z.is_finite() {
        return None;
    }
    let rp_max = x.abs() + y.abs();
    if !rp_max.is_finite() {
        return None;
    }
    let knocked = 0.5 * (throttle + rp_max);
    let rp_cap = fmin(fmax(fmax(throttle, boost_cap), knocked), 0.5);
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
    let thr_sat = throttle <= rp_span || throttle >= 1.0 - rp_span;
    let yaw_sat = z.abs() >= room;
    Some((out, rp_clipped, thr_sat, yaw_sat, rp_span))
}

struct PrivateCascade {
    cfg: LawCfg,
    integral: [f32; 3],
    previous: Option<[f32; 3]>,
    d_filt: [f32; 3],
    armed_s: f32,
    true_angles: Rc<Cell<Option<[f32; 2]>>>,
    collect_diag: bool,
    diag: Rc<std::cell::RefCell<DiagStats>>,
}

impl PrivateCascade {
    fn new(
        cfg: LawCfg,
        true_angles: Rc<Cell<Option<[f32; 2]>>>,
        collect_diag: bool,
        diag: Rc<std::cell::RefCell<DiagStats>>,
    ) -> Self {
        Self {
            cfg,
            integral: [0.; 3],
            previous: None,
            d_filt: [0.; 3],
            armed_s: 0.0,
            true_angles,
            collect_diag,
            diag,
        }
    }
}

impl ControlLaw for PrivateCascade {
    fn reset(&mut self) {
        self.integral = [0.; 3];
        self.previous = None;
        self.d_filt = [0.; 3];
        self.armed_s = 0.0;
    }

    fn step(&mut self, inp: &LawInput) -> Option<[f32; 4]> {
        self.armed_s += inp.dt;
        let staged_ready = (!self.cfg.stage_on_takeoff || inp.takeoff_confirmed)
            && self.cfg.stage_after_s.is_none_or(|t| self.armed_s >= t);
        let c = if staged_ready {
            self.cfg
        } else {
            LawCfg::PRESENT
        };

        let true_rp = self.true_angles.get();
        let used_tilt = if self.cfg.true_angle_oracle {
            true_rp.unwrap_or([inp.angles[0], inp.angles[1]])
        } else {
            [inp.angles[0], inp.angles[1]]
        };

        let mut next_i = [0.; 3];
        let mut effort = [0.; 3];
        let mut d_clamped = false;
        let mut i_sat = false;
        for axis in 0..3 {
            let (rate, kp, ki, kd) = if axis == 2 {
                (inp.target[2], c.yaw_kp, c.yaw_ki, 0.)
            } else {
                (
                    (c.angle_kp * (inp.target[axis] - used_tilt[axis])).clamp(-4., 4.),
                    c.kp,
                    c.ki,
                    c.kd,
                )
            };
            let error = rate - inp.filt_gyro[axis];
            next_i[axis] = if inp.throttle >= 0.08 {
                (self.integral[axis] + error * inp.dt).clamp(-c.i_clamp, c.i_clamp)
            } else {
                0.
            };
            let raw_deriv = self
                .previous
                .map_or(0., |prev| (inp.filt_gyro[axis] - prev[axis]) * inp.hz);
            let deriv = match c.d_lpf_hz {
                Some(fc) if axis < 2 => {
                    let a = pt1_alpha(inp.dt, fc);
                    self.d_filt[axis] += a * (raw_deriv - self.d_filt[axis]);
                    self.d_filt[axis]
                }
                _ => raw_deriv,
            };
            let d_raw_term = kd * deriv;
            if axis < 2 && d_raw_term.abs() >= c.d_clamp - 1e-5 {
                d_clamped = true;
            }
            if axis < 2 && next_i[axis].abs() >= c.i_clamp - 1e-3 {
                i_sat = true;
            }
            effort[axis] = kp * error + ki * next_i[axis] - d_raw_term.clamp(-c.d_clamp, c.d_clamp);
        }

        let (result, rp_clipped, thr_sat, yaw_sat, rp_span) =
            mix_private(inp.throttle, effort, c.boost_cap)?;
        let any_sat = rp_clipped || thr_sat || yaw_sat;
        let freeze_rp = if c.decouple_yaw_aw {
            rp_clipped || thr_sat
        } else {
            any_sat
        };

        self.previous = Some(inp.filt_gyro);
        if inp.throttle < 0.08 {
            self.integral = [0.; 3];
        } else {
            for (axis, &next) in next_i.iter().enumerate() {
                let sat_ax = if axis < 2 { freeze_rp } else { any_sat };
                if !sat_ax {
                    self.integral[axis] = next;
                } else {
                    let kept = &mut self.integral[axis];
                    if next.abs() < kept.abs() {
                        *kept = next;
                    } else if *kept * next < 0.0 {
                        *kept = 0.0;
                    }
                }
            }
        }

        if self.collect_diag && self.armed_s >= 0.5 {
            let mut st = self.diag.borrow_mut();
            st.ticks += 1;
            if let Some(tr) = true_rp {
                let er = inp.angles[0] - tr[0];
                let ep = inp.angles[1] - tr[1];
                let cr = inp.angles[0] - inp.target[0];
                let cp = inp.angles[1] - inp.target[1];
                let trr = tr[0] - inp.target[0];
                let trp = tr[1] - inp.target[1];
                st.est_err_sq += f64::from(er * er + ep * ep);
                st.ctrl_err_sq += f64::from(cr * cr + cp * cp);
                st.tot_err_sq += f64::from(trr * trr + trp * trp);
            }
            st.i_sat_ticks += u64::from(i_sat);
            st.rp_clip_ticks += u64::from(rp_clipped);
            st.thr_sat_ticks += u64::from(thr_sat);
            st.yaw_only_sat_ticks += u64::from(yaw_sat && !rp_clipped && !thr_sat);
            st.any_sat_ticks += u64::from(any_sat);
            st.d_clamp_ticks += u64::from(d_clamped);
            st.low_thr_ticks += u64::from(inp.throttle < c.boost_cap);
            st.rp_gt_thr_ticks += u64::from(rp_span > inp.throttle);
            // Sample every 10th tick to keep Vec tiny and fast.
            if st.ticks.is_multiple_of(10) {
                st.ki_i_vals.push(
                    (c.ki * self.integral[0])
                        .abs()
                        .max((c.ki * self.integral[1]).abs()),
                );
                st.eff_vals.push(effort[0].abs().max(effort[1].abs()));
            }
        }

        Some(result)
    }
}

fn make_profil<const F: u32>(p: &ParamsDrone, angles: [f64; 3]) -> Profil {
    let fraction = if p.nom == "grand-drone" { 0.746 } else { 0.744 };
    Profil {
        gaz_descente: (p.commande_equilibre() * fraction) as f32,
        angles: angles.map(|x| x as f32),
        drag: (p.trainee_lineaire_n_s_m / p.masse_totale_kg) as f32,
        frequence: p.filtre_coupe_bande_hz as f32,
        bande: bande_regime(p, F),
    }
}

fn map_mode(m: VolMode) -> Mode {
    match m {
        VolMode::Idle => Mode::Repos,
        VolMode::Pilot => Mode::Pilote,
        VolMode::Descent => Mode::Descente,
        VolMode::Cut => Mode::Coupure,
        VolMode::Stop => Mode::Arret,
    }
}

struct PrivateCtrl<const F: u32> {
    shell: Shell<F, PrivateCascade>,
    tension_v: Option<f32>,
    true_angles: Rc<Cell<Option<[f32; 2]>>>,
}

impl<const F: u32> PrivateCtrl<F> {
    fn new(
        drone: &ParamsDrone,
        angles: [f64; 3],
        battery: Option<BatteryLimits>,
        cfg: LawCfg,
        collect_diag: bool,
    ) -> (Self, Rc<std::cell::RefCell<DiagStats>>) {
        let ta = Rc::new(Cell::new(None));
        let ds = Rc::new(std::cell::RefCell::new(DiagStats::default()));
        let law = PrivateCascade::new(cfg, ta.clone(), collect_diag, ds.clone());
        let mut shell = Shell::initialiser(make_profil::<F>(drone, angles), law)
            .expect("valid shell")
            .with_soft_descent();
        if let Some(lim) = battery {
            shell.set_battery(lim).expect("valid battery");
        }
        (
            Self {
                shell,
                tension_v: None,
                true_angles: ta,
            },
            ds,
        )
    }
}

impl<const F: u32> Controleur for PrivateCtrl<F> {
    fn etat(&mut self, _t_us: u64, e: &Etat) {
        let a = e.angles();
        self.true_angles.set(Some([a[0] as f32, a[1] as f32]));
    }

    fn tension(&mut self, v: Option<f64>) {
        self.tension_v = v.map(|x| x as f32);
    }

    fn pas(&mut self, m: &SimMesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let req = |c: Consigne| controle::guard::Request {
            age_us: c.age_us,
            enabled: c.active,
            axes: c.axes.map(|x| x as f32),
            throttle: c.gaz as f32,
        };
        let s = self.shell.pas_battery(
            VolMesures {
                temps_us: m.temps_us,
                imu_us: m.imu_us,
                gyro: m.gyro.map(|x| x as f32),
                accel: m.accel.map(|x| x as f32),
                rpm: m.regime.map(|r| (m.temps_us, r as f32)),
                aide_demandee: m.aide_demandee,
            },
            radio.map(req),
            aide.map(req),
            self.tension_v,
        );
        Sortie {
            moteurs: s.moteurs.map(f64::from),
            angles: s.angles.map(f64::from),
            mode: map_mode(s.mode),
            aide_suivie: s.assisted,
            regime_suivi: s.regime_suivi,
        }
    }
}

fn run_private_flight(
    spec: &FlightSpec,
    cfg: LawCfg,
    collect_diag: bool,
) -> (FlightResult, DiagStats) {
    let (mut ctrl, ds) = PrivateCtrl::<DEFAULT_HZ>::new(
        spec.essai.drone,
        spec.essai.depart.angles(),
        spec.battery_limits,
        cfg,
        collect_diag,
    );
    let diag = run_controller_flight_diag(spec, DEFAULT_HZ, &mut ctrl);
    let stats = ds.borrow().clone();
    (diag.res, stats)
}

fn run_private_fleet(
    specs: &[FlightSpec],
    cfg: LawCfg,
    collect_diag: bool,
) -> (DroneGroupResults, Vec<DiagStats>) {
    let mut flat = Vec::with_capacity(specs.len());
    let mut diags = Vec::with_capacity(specs.len());
    for s in specs {
        let (r, d) = run_private_flight(s, cfg, collect_diag);
        flat.push(r);
        diags.push(d);
    }
    (
        DroneGroupResults::from_flat(&GROUPS, PER_GROUP, flat),
        diags,
    )
}

fn pct_mean(xs: &[f32], q: f64) -> (f64, f64) {
    if xs.is_empty() {
        return (0.0, 0.0);
    }
    let mean = xs.iter().map(|&v| f64::from(v)).sum::<f64>() / xs.len() as f64;
    let mut sorted = xs.to_vec();
    sorted.sort_unstable_by(f32::total_cmp);
    let idx = ((sorted.len() as f64 - 1.0) * q).round() as usize;
    (mean, f64::from(sorted[idx.min(sorted.len() - 1)]))
}

fn mean_err(r: &DroneGroupResults, g: Group) -> f64 {
    let xs = r.group(g);
    xs.iter().map(|x| x.angle_err_deg).sum::<f64>() / xs.len().max(1) as f64
}

fn safety_probes(cfg: LawCfg) -> (bool, String) {
    let mut fails = Vec::new();

    // 1. slow_wrong_prop(0) on grand-drone 400 Hz (the exact Round 3 safety blocker)
    {
        let mut t = FaultTrial::takeoff(&GRAND_DRONE, PlantFault::WrongProp(0), 960);
        t.duration_us = 3_000_000;
        t.program = StickProgram::SlowTakeoff {
            ramp_us: 1_500_000,
            peak: GRAND_DRONE.commande_equilibre() * 1.4,
        };
        let (mut ctrl, _) =
            PrivateCtrl::<400>::new(&GRAND_DRONE, t.start.angles(), None, cfg, false);
        let r = run_fault_with(&t, 400, &mut ctrl).unwrap();
        if r.cut_us.is_none() || r.final_mode != Mode::Arret {
            fails.push(format!(
                "slow_wrong_prop(tilt={:.1}°)",
                r.max_tilt_before_cut_deg
            ));
        }
    }

    // 2. night_review_descent on grand-drone 400 Hz
    {
        let profil = Profil {
            gaz_descente: 0.26,
            drag: 0.13,
            angles: [0.; 3],
            frequence: 68.,
            bande: None,
        };
        let ta = Rc::new(Cell::new(None));
        let ds = Rc::new(std::cell::RefCell::new(DiagStats::default()));
        let mut sh = Shell::<400, _>::initialiser(profil, PrivateCascade::new(cfg, ta, false, ds))
            .expect("shell");
        sh.set_battery(BatteryLimits::GRAND_DRONE).unwrap();
        let live_m = |t: u64| VolMesures {
            temps_us: t,
            imu_us: t,
            gyro: [(t % 251) as f32 * 0.0002; 3],
            accel: [0., 0., 9.81],
            rpm: None,
            aide_demandee: false,
        };
        let req = |enabled: bool, throttle: f32| controle::guard::Request {
            age_us: 0,
            enabled,
            axes: [0.; 3],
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
        let mut min_m = f32::INFINITY;
        let mut desc_ok = sh.battery().level == BatteryLevel::Limited;
        for step in 1..=400 {
            t += 2500;
            let o = sh.pas_battery(live_m(t), None, None, Some(ripple(9.5, step)));
            desc_ok &= o.mode == VolMode::Descent;
            for m in o.moteurs {
                min_m = min_m.min(m);
            }
        }
        t += 2500;
        let rec = sh.pas_battery(live_m(t), Some(req(true, 0.5)), None, Some(11.5));
        let rec_ok = rec.mode == VolMode::Pilot && sh.battery().fault == BatteryFault::None;
        if !(desc_ok && min_m > 0.15 && rec_ok) {
            fails.push(format!("night_review(min_m={min_m:.3})"));
        }
    }

    // 3. vols_margins delay+gain on both drones @ 400 Hz
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        let (req_del, req_gain) = if drone.nom == "grand-drone" {
            (12_500u32, 4.0f64)
        } else {
            (2_500u32, 1.8f64)
        };
        for (tag, del, gain) in [("del", req_del, 1.0), ("gn", 0u32, req_gain)] {
            let mut e = simu::boucle::Essai::new(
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
            let (mut ctrl, _) = PrivateCtrl::<400>::new(drone, e.depart.angles(), None, cfg, false);
            let b = observer(&e, 400, &mut ctrl, &p, None).unwrap();
            if b.impact.is_some() || b.agitation >= 0.05 {
                fails.push(format!("{}_{tag}(ag={:.3})", drone.nom, b.agitation));
            }
        }
    }

    // 4. Hard diagonal 18 rad/s knock on grand-drone 400 Hz (the other Round 3 blocker)
    {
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
        let (mut ctrl, _) =
            PrivateCtrl::<400>::new(&GRAND_DRONE, t.start.angles(), None, cfg, false);
        let r = run_fault_with(&t, 400, &mut ctrl).unwrap();
        if r.cut_us.is_some() || r.final_mode != Mode::Pilote {
            fails.push(format!("knock18(cut={:?})", r.cut_reason));
        }
    }

    // 5. Low-throttle active tilt (grand & petit) & Thrust2x attack error
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        let s = FlightSpec::attack(drone, 0xD102_5555, Attack::Thrust2x, 0, DEFAULT_HZ);
        let (r, _) = run_private_flight(&s, cfg, false);
        let (rb, _) = run_private_flight(&s, LawCfg::PRESENT, false);
        if r.crashed && !rb.crashed {
            fails.push(format!("{}_t2x_crash", drone.nom));
        }
    }

    (
        fails.is_empty(),
        if fails.is_empty() {
            "PASS".to_string()
        } else {
            fails.join(",")
        },
    )
}

fn self_check_matches_present() {
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        for g in GROUPS {
            let spec = FlightSpec::sample(drone, R1_FINAL_BASE, g, 0, DEFAULT_HZ);
            let ref_r =
                run_kernel_flight_diag(&spec, KernelKind::Present, DEFAULT_HZ, 0, false).res;
            let (priv_r, _) = run_private_flight(&spec, LawCfg::PRESENT, false);
            assert_eq!(
                ref_r.crashed,
                priv_r.crashed,
                "{} {} crash",
                drone.nom,
                g.name()
            );
            assert!(
                (ref_r.angle_err_deg - priv_r.angle_err_deg).abs() < 1e-6,
                "{} {} err {} vs {}",
                drone.nom,
                g.name(),
                ref_r.angle_err_deg,
                priv_r.angle_err_deg
            );
            assert!(
                (ref_r.motor_act_du_ms - priv_r.motor_act_du_ms).abs() < 1e-6,
                "{} {} act {} vs {}",
                drone.nom,
                g.name(),
                ref_r.motor_act_du_ms,
                priv_r.motor_act_du_ms
            );
        }
    }
    println!("Self-check OK: PrivateCascade(PRESENT) matches Noyau<1000> within 1e-6 on all 7 groups x both drones.\n");
}

fn main() -> io::Result<()> {
    self_check_matches_present();

    let mut grand_specs = FlightSpec::fleet(
        &GRAND_DRONE,
        R1_FINAL_BASE,
        &GROUPS,
        PER_GROUP as u64,
        DEFAULT_HZ,
    );
    let petit_specs = FlightSpec::fleet(
        &PETIT_DRONE,
        R1_FINAL_BASE,
        &GROUPS,
        PER_GROUP as u64,
        DEFAULT_HZ,
    );
    let _ = &mut grand_specs;

    // 1. Instrumentation on unchanged Present
    println!("=== 1. PRESENT KERNEL INSTRUMENTATION (0xD102_0000, 12x7/drone, 1000 Hz, kp/ki = {:.2} s) ===", 0.12 / 0.04);
    let mut base_res = Vec::new();
    for (drone, specs) in [(&GRAND_DRONE, &grand_specs), (&PETIT_DRONE, &petit_specs)] {
        let (res, diags) = run_private_fleet(specs, LawCfg::PRESENT, true);
        println!("\n## {}", drone.nom);
        println!(
            "  {:12} | {:>5} {:>5} {:>5} | {:>6} {:>7} {:>7} | {:>6} {:>6} {:>6} | {:>6} {:>6} {:>6}",
            "group", "tot°", "est°", "ctrl°", "I_sat%", "kiI_m", "kiI_95", "eff_m", "eff_95", "rpClp%", "thrS%", "yawO%", "dClp%"
        );
        for (gi, g) in GROUPS.iter().enumerate() {
            let mut m = DiagStats::default();
            for d in &diags[gi * PER_GROUP..(gi + 1) * PER_GROUP] {
                m.merge(d);
            }
            let n = m.ticks.max(1) as f64;
            let tot = (m.tot_err_sq / n).sqrt().to_degrees();
            let est = (m.est_err_sq / n).sqrt().to_degrees();
            let ctrl = (m.ctrl_err_sq / n).sqrt().to_degrees();
            let (ki_m, ki_95) = pct_mean(&m.ki_i_vals, 0.95);
            let (ef_m, ef_95) = pct_mean(&m.eff_vals, 0.95);
            println!(
                "  {:12} | {:>5.2} {:>5.2} {:>5.2} | {:>6.1} {:>7.4} {:>7.4} | {:>6.3} {:>6.3} {:>6.1} | {:>6.1} {:>6.1} {:>6.1}",
                g.name(),
                tot,
                est,
                ctrl,
                100.0 * m.i_sat_ticks as f64 / n,
                ki_m,
                ki_95,
                ef_m,
                ef_95,
                100.0 * m.rp_clip_ticks as f64 / n,
                100.0 * m.thr_sat_ticks as f64 / n,
                100.0 * m.yaw_only_sat_ticks as f64 / n,
                100.0 * m.d_clamp_ticks as f64 / n,
            );
            if *g == Group::DescentReal {
                println!(
                    "    (descent_real: thr < 0.15 = {:.1}%, rp_span > thr = {:.1}%)",
                    100.0 * m.low_thr_ticks as f64 / n,
                    100.0 * m.rp_gt_thr_ticks as f64 / n
                );
            }
        }
        base_res.push(res);
    }

    // 2. Single-change and combined ablations
    let ablations = vec![
        LawCfg::PRESENT,
        LawCfg {
            name: "i_clamp_eff_015",
            i_clamp: 0.15 / 0.04,
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "ki_020_iclamp_015",
            ki: 0.20,
            i_clamp: 0.15 / 0.20,
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "ki_035_iclamp_020",
            ki: 0.35,
            i_clamp: 0.20 / 0.35,
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "decouple_yaw_aw",
            decouple_yaw_aw: true,
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "higher_stiffness",
            angle_kp: 6.5,
            kp: 0.18,
            kd: 0.003,
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "descent_boost_025",
            boost_cap: 0.25,
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "d_clamp_020_lpf60",
            d_clamp: 0.20,
            d_lpf_hz: Some(60.0),
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "true_angle_oracle",
            true_angle_oracle: true,
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "combo_unstaged",
            angle_kp: 5.5,
            kp: 0.16,
            ki: 0.25,
            i_clamp: 0.15 / 0.25,
            boost_cap: 0.22,
            decouple_yaw_aw: true,
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "combo_staged_takeoff",
            angle_kp: 5.5,
            kp: 0.16,
            ki: 0.25,
            i_clamp: 0.15 / 0.25,
            boost_cap: 0.22,
            decouple_yaw_aw: true,
            stage_on_takeoff: true,
            ..LawCfg::PRESENT
        },
        LawCfg {
            name: "combo_staged_1s",
            angle_kp: 5.5,
            kp: 0.16,
            ki: 0.25,
            i_clamp: 0.15 / 0.25,
            boost_cap: 0.22,
            decouple_yaw_aw: true,
            stage_after_s: Some(1.0),
            ..LawCfg::PRESENT
        },
    ];

    fs::create_dir_all(results_dir())?;
    let path = results_dir().join("why_we_lose.tsv");
    let mut f = fs::File::create(&path)?;
    writeln!(
        f,
        "change\tg_gust_pct\tg_weak_pct\tg_desc_pct\tg_S_real\tg_dU\tg_cr\tp_gust_pct\tp_weak_pct\tp_desc_pct\tp_S_real\tp_dU\tp_cr\tmean_3metric_pct\tsafety"
    )?;

    let mut rows = Vec::new();
    for cfg in ablations {
        let (rg, _) = run_private_fleet(&grand_specs, cfg, false);
        let (rp, _) = run_private_fleet(&petit_specs, cfg, false);
        let pct = |c: &DroneGroupResults, b: &DroneGroupResults, g: Group| {
            let mb = mean_err(b, g).max(1e-9);
            100.0 * (mean_err(c, g) - mb) / mb
        };
        let (gg, gw, gd) = (
            pct(&rg, &base_res[0], Group::Gust),
            pct(&rg, &base_res[0], Group::WeakMotor),
            pct(&rg, &base_res[0], Group::DescentReal),
        );
        let (pg, pw, pd) = (
            pct(&rp, &base_res[1], Group::Gust),
            pct(&rp, &base_res[1], Group::WeakMotor),
            pct(&rp, &base_res[1], Group::DescentReal),
        );
        let gs = composite_score_point_real(&rg, &base_res[0]);
        let ps = composite_score_point_real(&rp, &base_res[1]);
        let mean_3 = (gg + gw + gd + pg + pw + pd) / 6.0;
        let (_sok, smsg) = safety_probes(cfg);
        rows.push((
            cfg.name,
            gg,
            gw,
            gd,
            gs,
            rg.mean_motor_act(),
            rg.total_crashes(),
            pg,
            pw,
            pd,
            ps,
            rp.mean_motor_act(),
            rp.total_crashes(),
            mean_3,
            smsg,
        ));
    }

    rows.sort_by(|a, b| a.13.total_cmp(&b.13));
    println!("\n=== 2. RANKED ABLATIONS (change vs Present, negative % = better) ===");
    println!(
        "  {:22} | GRAND: {:>6} {:>6} {:>6} S={:>5} dU={:>4} cr= | PETIT: {:>6} {:>6} {:>6} S={:>5} dU={:>4} cr= | avg3={:>6} | safety",
        "change", "gust%", "weak%", "desc%", "", "", "gust%", "weak%", "desc%", "", "", "%"
    );
    for r in &rows {
        println!(
            "  {:22} | {:>+6.1} {:>+6.1} {:>+6.1} S={:>5.3} dU={:>4.1} cr={} | {:>+6.1} {:>+6.1} {:>+6.1} S={:>5.3} dU={:>4.1} cr={} | {:>+6.1} | {}",
            r.0, r.1, r.2, r.3, r.4, r.5, r.6, r.7, r.8, r.9, r.10, r.11, r.12, r.13, r.14
        );
        writeln!(
            f,
            "{}\t{:.2}\t{:.2}\t{:.2}\t{:.4}\t{:.2}\t{}\t{:.2}\t{:.2}\t{:.2}\t{:.4}\t{:.2}\t{}\t{:.2}\t{}",
            r.0, r.1, r.2, r.3, r.4, r.5, r.6, r.7, r.8, r.9, r.10, r.11, r.12, r.13, r.14
        )?;
    }
    f.flush()?;
    println!("\nSaved {}", path.display());
    Ok(())
}
