//! Fast descent crash diagnostic for `grand-drone` and `petit-drone` on retired #254 seeds
//! (`FINAL_BASE = 0x8000_0000` at 2 kHz and `FINAL_8K_BASE = 0x9000_0000` at 8 kHz).
//!
//! Run:
//!   cargo run --offline --release --manifest-path software/Cargo.toml -p contest --example diagnose_descent

use contest::{
    classic::{ClassicLaw, ClassicParams},
    fleets::{FlightSpec, Group, FINAL_8K_BASE, FINAL_BASE},
    indi::{IndiLaw, IndiParams},
    present::{CascadeGains, TunedCascadeLaw},
    shell::{ControlLaw, Shell},
    sim::drone_prior,
};
use controle::{guard, safety::CutReason, Mesures as VolMesures, Profil};
use simu::{
    alea::Alea,
    boucle::{simuler, RETARD_MAX},
    controleur::{bande_regime, Consigne, Controleur, Mesures as SimMesures, Mode, Sortie},
    effects::{Battery, Effects, Gusts, Power, Wind, FULL_VOLTAGE_V},
    modele::{Etat, ParamsPhysique},
    params::ParamsDrone,
    params_generes::{GRAND_DRONE, GRAVITE_M_S2 as G, PETIT_DRONE},
    pilote::Pilote,
    study::trim,
};

// Gains from software/contest/README.md (selected on `choose` in #254).
const PRESENT_TUNED_GRAND: CascadeGains = CascadeGains {
    angle_kp: 3.0,
    kp: 0.301,
    ki: 0.077,
    kd: 0.0012,
    yaw_kp: 0.597,
    yaw_ki: 0.154,
    d_clamp: 0.065,
};

const PRESENT_TUNED_PETIT: CascadeGains = CascadeGains {
    angle_kp: 3.0,
    kp: 0.169,
    ki: 0.204,
    kd: 0.0029,
    yaw_kp: 0.555,
    yaw_ki: 0.146,
    d_clamp: 0.065,
};

// `d_lpf_hz`, `gyro_lpf_hz`, `yaw_kp`, `yaw_ki` were not printed in README.md; using `ClassicParams::DEFAULT`.
const CLASSIC_GRAND: ClassicParams = ClassicParams {
    angle_kp: 6.95,
    kp: 0.126,
    ki: 0.057,
    kd: 0.0060,
    k_ff: 0.0148,
    d_lpf_hz: ClassicParams::DEFAULT.d_lpf_hz,
    gyro_lpf_hz: ClassicParams::DEFAULT.gyro_lpf_hz,
    yaw_kp: ClassicParams::DEFAULT.yaw_kp,
    yaw_ki: ClassicParams::DEFAULT.yaw_ki,
};

const CLASSIC_PETIT: ClassicParams = ClassicParams {
    angle_kp: 3.58,
    kp: 0.188,
    ki: 0.188,
    kd: 0.0014,
    k_ff: 0.0030,
    d_lpf_hz: ClassicParams::DEFAULT.d_lpf_hz,
    gyro_lpf_hz: ClassicParams::DEFAULT.gyro_lpf_hz,
    yaw_kp: ClassicParams::DEFAULT.yaw_kp,
    yaw_ki: ClassicParams::DEFAULT.yaw_ki,
};

const INDI_SHARED: IndiParams = IndiParams {
    angle_kp: 3.0,
    k_rate: 15.0,
    k_ff: 0.80,
    fc_hz: 40.3,
    lambda: 0.982,
    k_rate_z: 27.7,
    mu_g: 0.0,
    mu_tau: 0.0,
};

#[derive(Clone, Copy, Debug)]
struct TracePoint {
    t_s: f64,
    z: f64,
    vz: f64,
    tilt_deg: f64,
    pilot_thr: f64,
    motors: [f64; 4],
    thrust_n: f64,
    weight_n: f64,
    avail_075_n: f64,
    avail_100_n: f64,
    wash_gain: f64,
    vbat_v: f64,
    mode: Mode,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CrashCause {
    None,
    Impact,
    Tilt70,
    Cut(Option<CutReason>),
    Stop(Option<CutReason>),
}

impl CrashCause {
    fn short(self) -> &'static str {
        match self {
            CrashCause::None => "OK",
            CrashCause::Impact => "IMPACT",
            CrashCause::Tilt70 => "TILT>70",
            CrashCause::Cut(Some(r)) => match r {
                CutReason::Crash => "CUT:Crash",
                CutReason::WildTakeoff => "CUT:Wild",
                CutReason::UpsideDown => "CUT:Flip",
                CutReason::Blocked => "CUT:Block",
            },
            CrashCause::Cut(None) => "CUT:None",
            CrashCause::Stop(Some(r)) => match r {
                CutReason::Crash => "STOP:Crash",
                CutReason::WildTakeoff => "STOP:Wild",
                CutReason::UpsideDown => "STOP:Flip",
                CutReason::Blocked => "STOP:Block",
            },
            CrashCause::Stop(None) => "STOP:None",
        }
    }
}

#[derive(Clone, Debug)]
#[allow(dead_code)]
struct DiagResult {
    crashed: bool,
    impacted: bool,
    tilt_exceeded: bool,
    cut_or_stop: bool,
    first_cause: CrashCause,
    cut_reason: Option<CutReason>,
    crash_t_s: Option<f64>,
    min_z: f64,
    max_down_vz: f64,
    max_tilt_deg: f64,
    end_z: f64,
    end_vbat: f64,
    wash_at_min_z: f64,
    wobble_n: u64,
    wobble_rad_s: f64,
    trace: Vec<TracePoint>,
}

fn lift_gain(effects: Effects, z: f64, wind_z: f64, vz: f64, arm: f64) -> (f64, f64) {
    let mut ground = 1.0;
    if effects.ground {
        ground += 0.15 * (1.0 - z / (2.0 * arm)).clamp(0.0, 1.0);
    }
    let wash = if effects.wash {
        1.0 - 0.25 * (((wind_z - vz) - 2.0) / 3.0).clamp(0.0, 1.0)
    } else {
        1.0
    };
    (ground * wash, wash)
}

fn thrust_factor_u(power: Option<Power>, u: f64, v_frac: f64) -> f64 {
    match power {
        None => u,
        Some(p) => ((1.0 - p.curve) * u + p.curve * u * u) * v_frac * v_frac,
    }
}

fn flight_physics_summary(spec: &FlightSpec) -> (f64, f64, f64, f64, f64, f64, f64, f64) {
    let p = &spec.essai.physique;
    let weight_n = p.masse * G;
    let max_m = p.poussee_max_moteur.min(p.poussee_max_chassis);
    let eff_max_n: f64 = p
        .facteurs
        .iter()
        .map(|&f| (max_m * f).clamp(0.0, p.poussee_max_chassis))
        .sum();
    let (charge, curve, v0_frac) = match spec.essai.power {
        Some(pw) => (pw.charge, pw.curve, 1.0 - pw.empty_drop * (1.0 - pw.charge)),
        None => (1.0, 0.0, 1.0),
    };
    let f075 = thrust_factor_u(spec.essai.power, 0.75, v0_frac);
    let f100 = thrust_factor_u(spec.essai.power, 1.00, v0_frac);
    let tw_075_ocv = eff_max_n * f075 / weight_n;
    let tw_100_ocv = eff_max_n * f100 / weight_n;
    // Also compute equilibrium T/W including load sag at thrust = weight_n (or 0.75/1.00 load).
    let (tw_075_sag, tw_100_sag) = match spec.essai.power {
        None => (tw_075_ocv, tw_100_ocv),
        Some(pw) => {
            let solve_tw = |u: f64| {
                let u_eff = (1.0 - pw.curve) * u + pw.curve * u * u;
                let mut load = 0.5_f64;
                let full_t = 4.0 * max_m;
                for _ in 0..12 {
                    let cur = load.clamp(0.0, 1.0).powf(1.5);
                    let v = (1.0 - pw.empty_drop * (1.0 - pw.charge) - pw.load_drop * cur).max(0.0);
                    load = (eff_max_n / full_t) * u_eff * v * v;
                }
                load * full_t / weight_n
            };
            (solve_tw(0.75), solve_tw(1.00))
        }
    };
    (
        p.masse, eff_max_n, charge, curve, tw_075_ocv, tw_100_ocv, tw_075_sag, tw_100_sag,
    )
}

#[derive(Clone, Copy, Debug)]
enum OracleMode {
    /// Zero-tilt 1D oracle following `Pilote::trame`'s exact throttle `[0.10, 0.75]`.
    Pilot075,
    /// Zero-tilt 1D oracle commanding `0.75` immediately after `gaz_bas_us` (0.02 s).
    Max075,
    /// Zero-tilt 1D oracle commanding `0.10` while `z > z_brake`, else `0.75`.
    BrakeAt075(f64),
    /// Zero-tilt 1D oracle following `Pilote::trame` logic but capped at `[0.10, 1.00]`.
    Pilot100,
    /// Zero-tilt 1D oracle commanding `1.00` immediately after `gaz_bas_us` (0.02 s).
    Max100,
}

#[derive(Clone, Copy, Debug)]
#[allow(dead_code)]
struct OracleResult {
    impacted: bool,
    impact_t_s: Option<f64>,
    min_z: f64,
    max_down_vz: f64,
    wash_at_min_z: f64,
    end_z: f64,
    end_vbat: f64,
    wobble_samples_vz2: u64,
}

/// Exact zero-tilt 1D vertical physics oracle matching `simu::modele::Dynamique`, `Effects`,
/// `Battery`, `Wind`, motor `tau_moteur`, `slow_brake`, `facteurs`, and `retard`.
fn run_oracle(spec: &FlightSpec, hz: u32, mode: OracleMode) -> OracleResult {
    let essai = &spec.essai;
    let p = essai.physique;
    let dt = 1.0 / f64::from(hz);
    let periode = u64::from(1_000_000 / hz);
    let max_m = p.poussee_max_moteur.min(p.poussee_max_chassis);
    let full_thrust = 4.0 * max_m;
    let inv_m = 1.0 / p.masse;

    let response = |s: f64, braking: bool| {
        if p.tau_moteur == 0.0 {
            1.0
        } else {
            let tau = if braking && p.effects.slow_brake {
                2.0 * p.tau_moteur
            } else {
                p.tau_moteur
            };
            1.0 - (-s / tau).exp()
        }
    };
    let resp = [response(0.5 * dt, false), response(dt, false)];
    let brake = [response(0.5 * dt, true), response(dt, true)];

    let mut wind = essai
        .gusts
        .map(|g| Wind::new(g, essai.graine).expect("valid gusts"));
    let mut battery = essai.power.map(|pw| Battery::new(pw).expect("valid power"));
    let mut wind_z = p.vent[2];

    let mut z = essai.depart.position[2];
    let mut vz = essai.depart.vitesse[2];
    let mut f = essai.depart.poussees;
    let mut au_sol = essai.depart.au_sol;

    let radio_periode = essai.periode_us.max(periode);
    let mut next_radio_us = 0u64;
    let mut trame = spec.pilote.trame(0, &essai.depart);
    let mut attente = [[0.0_f64; 4]; RETARD_MAX + 1];

    let mut impacted = false;
    let mut impact_t_s = None;
    let mut min_z = z;
    let mut max_down_vz = vz;
    let mut wash_at_min_z = 1.0;
    let mut wobble_samples_vz2 = 0u64;

    for k in 0..essai.duree_us / periode {
        let t_us = k * periode;
        if t_us == next_radio_us {
            next_radio_us += radio_periode;
            let mut st = Etat::default();
            st.position[2] = z;
            st.vitesse[2] = vz;
            st.au_sol = au_sol;
            trame = spec.pilote.trame(t_us, &st);
        }

        let u = if t_us < spec.pilote.gaz_bas_us {
            0.02
        } else {
            match mode {
                OracleMode::Pilot075 => trame.gaz,
                OracleMode::Max075 => 0.75,
                OracleMode::BrakeAt075(zb) => {
                    if z > zb {
                        0.10
                    } else {
                        0.75
                    }
                }
                OracleMode::Pilot100 => match spec.pilote.altitude {
                    Some(zt) => {
                        let corr = 0.25 * (zt - z) - 0.15 * vz;
                        (spec.pilote.equilibre + corr).clamp(0.10, 1.00)
                    }
                    None => spec.pilote.equilibre,
                },
                OracleMode::Max100 => 1.00,
            }
        };

        let i = k as usize % (RETARD_MAX + 1);
        attente[i] = [u; 4];
        let mut effet = attente[(i + RETARD_MAX + 1 - essai.retard) % (RETARD_MAX + 1)];

        if let Some(w) = &mut wind {
            wind_z = p.vent[2] + w.at(t_us)[2];
        }
        let thrust_sum = f[0] + f[1] + f[2] + f[3];
        if let Some(b) = &mut battery {
            effet = b.step(effet, thrust_sum / full_thrust, dt);
        }

        let cible = [
            (effet[0] * max_m * p.facteurs[0]).clamp(0.0, p.poussee_max_chassis),
            (effet[1] * max_m * p.facteurs[1]).clamp(0.0, p.poussee_max_chassis),
            (effet[2] * max_m * p.facteurs[2]).clamp(0.0, p.poussee_max_chassis),
            (effet[3] * max_m * p.facteurs[3]).clamp(0.0, p.poussee_max_chassis),
        ];
        let f0 = if p.tau_moteur == 0.0 { cible } else { f };
        let thrust_stage = |stage: usize| {
            std::array::from_fn::<f64, 4, _>(|m| {
                let r = if p.effects.slow_brake && cible[m] < f0[m] {
                    brake[stage]
                } else {
                    resp[stage]
                };
                f0[m] + r * (cible[m] - f0[m])
            })
        };
        let f_mid = thrust_stage(0);
        let f_fin = thrust_stage(1);
        f = f_fin;

        let (gain, wash) = lift_gain(p.effects, z, wind_z, vz, p.bras);
        let t0 = gain * (f0[0] + f0[1] + f0[2] + f0[3]);
        let t_mid = gain * (f_mid[0] + f_mid[1] + f_mid[2] + f_mid[3]);
        let t_fin = gain * (f_fin[0] + f_fin[1] + f_fin[2] + f_fin[3]);

        if au_sol && z <= 0.0 && vz <= 0.0 && t_fin <= p.masse * G {
            z = 0.0;
            vz = 0.0;
        } else {
            let accel = |vv: f64, tt: f64| (tt - p.trainee * (vv - wind_z)) * inv_m - G;
            let k1_v = accel(vz, t0);
            let k1_z = vz;
            let vz1 = vz + 0.5 * dt * k1_v;
            let k2_v = accel(vz1, t_mid);
            let k2_z = vz1;
            let vz2 = vz + 0.5 * dt * k2_v;
            let k3_v = accel(vz2, t_mid);
            let k3_z = vz2;
            let vz3 = vz + dt * k3_v;
            let k4_v = accel(vz3, t_fin);
            let k4_z = vz3;
            let s = dt / 6.0;
            z += s * (k1_z + 2.0 * k2_z + 2.0 * k3_z + k4_z);
            vz += s * (k1_v + 2.0 * k2_v + 2.0 * k3_v + k4_v);
            if z <= 0.0 {
                if !au_sol && !impacted {
                    impacted = true;
                    impact_t_s = Some(t_us as f64 * 1e-6);
                }
                z = 0.0;
                vz = 0.0;
                au_sol = true;
            } else {
                au_sol = false;
            }
        }

        if z < min_z {
            min_z = z;
            wash_at_min_z = wash;
        }
        if vz < max_down_vz {
            max_down_vz = vz;
        }
        if t_us >= 500_000 && !au_sol && vz < -2.0 {
            wobble_samples_vz2 += 1;
        }
    }

    OracleResult {
        impacted,
        impact_t_s,
        min_z,
        max_down_vz,
        wash_at_min_z,
        end_z: z,
        end_vbat: battery.map_or(FULL_VOLTAGE_V, |b| b.voltage_v()),
        wobble_samples_vz2,
    }
}

/// Cross-check our 1D oracle against `simu::modele::Dynamique` on a symmetric flight.
fn verify_oracle_matches_dynamique() {
    let drone = &GRAND_DRONE;
    let mut spec = FlightSpec::sample(drone, FINAL_BASE, Group::Descent, 0, 2000);
    spec.essai.physique.facteurs = [1.0; 4];
    spec.essai.physique.couple_parasite = [0.0; 3];
    let o = run_oracle(&spec, 2000, OracleMode::Pilot075);

    struct ZeroTiltCtrl;
    impl Controleur for ZeroTiltCtrl {
        fn pas(
            &mut self,
            _m: &SimMesures,
            radio: Option<Consigne>,
            _aide: Option<Consigne>,
        ) -> Sortie {
            let u = radio.map_or(0.0, |r| r.gaz);
            Sortie {
                moteurs: [u; 4],
                angles: [0.0; 3],
                mode: Mode::Pilote,
                aide_suivie: false,
                regime_suivi: false,
            }
        }
    }
    let mut ctrl = ZeroTiltCtrl;
    let mut min_z = 20.0_f64;
    let mut max_down_vz = 0.0_f64;
    let mut impacted = false;
    simuler(&spec.essai, 2000, &mut ctrl, &spec.pilote, None, |tour| {
        if tour.apres.position[2] < min_z {
            min_z = tour.apres.position[2];
        }
        if tour.apres.vitesse[2] < max_down_vz {
            max_down_vz = tour.apres.vitesse[2];
        }
        if !tour.avant.au_sol && tour.apres.au_sol {
            impacted = true;
        }
    })
    .expect("simuler ok");

    println!(
        "Oracle vs Dynamique check (grand idx=0, symmetric): oracle min_z={:.6} max_dvz={:.6} imp={} | dyn min_z={:.6} max_dvz={:.6} imp={}",
        o.min_z, o.max_down_vz, o.impacted, min_z, max_down_vz, impacted
    );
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

fn map_mode(m: guard::Mode) -> Mode {
    match m {
        guard::Mode::Idle => Mode::Repos,
        guard::Mode::Pilot => Mode::Pilote,
        guard::Mode::Descent => Mode::Descente,
        guard::Mode::Cut => Mode::Coupure,
        guard::Mode::Stop => Mode::Arret,
    }
}

struct DiagShellCtrl<const F: u32, C: ControlLaw> {
    shell: Shell<F, C>,
    tension_v: Option<f32>,
}

impl<const F: u32, C: ControlLaw> DiagShellCtrl<F, C> {
    fn new(spec: &FlightSpec, law: C) -> Self {
        let shell = Shell::initialiser(
            make_profil::<F>(spec.essai.drone, spec.essai.depart.angles()),
            law,
        )
        .expect("shell init")
        .with_soft_descent();
        Self {
            shell,
            tension_v: None,
        }
    }
}

impl<const F: u32, C: ControlLaw> Controleur for DiagShellCtrl<F, C> {
    fn tension(&mut self, v: Option<f64>) {
        self.tension_v = v.map(|x| x as f32);
    }

    fn pas(&mut self, m: &SimMesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let req = |c: Consigne| guard::Request {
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

fn run_ctrl_diag<const F: u32, C: ControlLaw>(
    spec: &FlightSpec,
    law: C,
    record_trace: bool,
) -> DiagResult {
    let mut ctrl = DiagShellCtrl::<F, C>::new(spec, law);
    let p = spec.essai.physique;
    let weight_n = p.masse * G;
    let max_m = p.poussee_max_moteur.min(p.poussee_max_chassis);
    let eff_max_n: f64 = p
        .facteurs
        .iter()
        .map(|&f| (max_m * f).clamp(0.0, p.poussee_max_chassis))
        .sum();
    let mut wind = spec
        .essai
        .gusts
        .map(|g| Wind::new(g, spec.essai.graine).expect("valid gusts"));
    let mut wind_z = p.vent[2];
    let mut last_vbat = spec.essai.power.map_or(FULL_VOLTAGE_V, |pw| {
        FULL_VOLTAGE_V * (1.0 - pw.empty_drop * (1.0 - pw.charge))
    });
    let mut bat_shadow = spec
        .essai
        .power
        .map(|pw| Battery::new(pw).expect("valid power"));
    let dt = 1.0 / f64::from(F);
    let full_thrust = 4.0 * max_m;

    let mut crashed = false;
    let mut impacted = false;
    let mut tilt_exceeded = false;
    let mut cut_or_stop = false;
    let mut first_cause = CrashCause::None;
    let mut crash_t_s = None;
    let mut min_z = spec.essai.depart.position[2];
    let mut max_down_vz = spec.essai.depart.vitesse[2];
    let mut max_tilt_deg = 0.0_f64;
    let mut end_z = min_z;
    let mut wash_at_min_z = 1.0_f64;
    let mut wobble_n = 0u64;
    let mut wobble_sq = 0.0_f64;
    let mut trace = Vec::new();
    let mut pending_cut: Option<Mode> = None;

    simuler(&spec.essai, F, &mut ctrl, &spec.pilote, None, |tour| {
        if let Some(w) = &mut wind {
            wind_z = p.vent[2] + w.at(tour.t_us)[2];
        }
        let thrust_sum = tour.avant.poussees.iter().sum::<f64>();
        if let Some(b) = &mut bat_shadow {
            // Read voltage BEFORE stepping so it matches what the controller saw this tick, then step.
            last_vbat = b.voltage_v();
            let _ = b.step(tour.sortie.moteurs, thrust_sum / full_thrust, dt);
        }
        let (gain, wash) = lift_gain(
            p.effects,
            tour.avant.position[2],
            wind_z,
            tour.avant.vitesse[2],
            p.bras,
        );
        let v_frac = last_vbat / FULL_VOLTAGE_V;
        let avail_075_n = eff_max_n * thrust_factor_u(spec.essai.power, 0.75, v_frac) * gain;
        let avail_100_n = eff_max_n * thrust_factor_u(spec.essai.power, 1.00, v_frac) * gain;

        let t_s = tour.t_us as f64 * 1e-6;
        let angles = tour.avant.angles();
        let tilt_deg = angles[0].abs().max(angles[1].abs()).to_degrees();
        if tilt_deg > max_tilt_deg {
            max_tilt_deg = tilt_deg;
        }
        if tour.apres.position[2] < min_z {
            min_z = tour.apres.position[2];
            wash_at_min_z = wash;
        }
        if tour.apres.vitesse[2] < max_down_vz {
            max_down_vz = tour.apres.vitesse[2];
        }
        end_z = tour.apres.position[2];

        if matches!(tour.sortie.mode, Mode::Coupure | Mode::Arret) {
            if !cut_or_stop {
                cut_or_stop = true;
                pending_cut = Some(tour.sortie.mode);
            }
            crashed = true;
            if first_cause == CrashCause::None {
                crash_t_s = Some(t_s);
                first_cause = if tour.sortie.mode == Mode::Coupure {
                    CrashCause::Cut(None)
                } else {
                    CrashCause::Stop(None)
                };
            }
        }
        if !tour.avant.au_sol && tour.apres.au_sol {
            impacted = true;
            crashed = true;
            if first_cause == CrashCause::None {
                crash_t_s = Some(t_s);
                first_cause = CrashCause::Impact;
            }
        }
        if tilt_deg > 70.0 {
            tilt_exceeded = true;
            crashed = true;
            if first_cause == CrashCause::None {
                crash_t_s = Some(t_s);
                first_cause = CrashCause::Tilt70;
            }
        }
        if tour.t_us >= 500_000 && !tour.avant.au_sol && tour.avant.vitesse[2] < -1.5 {
            let [wx, wy, wz] = tour.avant.omega;
            wobble_sq += (wx * wx + wy * wy + wz * wz) / 3.0;
            wobble_n += 1;
        }

        if record_trace {
            let every_us = 10_000; // 0.01 s raw, filtered at print time
            if tour.t_us % every_us == 0
                || tour.t_us == 0
                || matches!(tour.sortie.mode, Mode::Coupure | Mode::Arret)
                    && trace
                        .last()
                        .is_none_or(|x: &TracePoint| x.mode != tour.sortie.mode)
            {
                trace.push(TracePoint {
                    t_s,
                    z: tour.avant.position[2],
                    vz: tour.avant.vitesse[2],
                    tilt_deg,
                    pilot_thr: tour.radio.gaz,
                    motors: tour.sortie.moteurs,
                    thrust_n: thrust_sum * gain,
                    weight_n,
                    avail_075_n,
                    avail_100_n,
                    wash_gain: wash,
                    vbat_v: last_vbat,
                    mode: tour.sortie.mode,
                });
            }
        }
    })
    .expect("simuler ok");

    let cut_reason = ctrl.shell.cut_reason();
    if let Some(m) = pending_cut {
        match first_cause {
            CrashCause::Cut(_) => first_cause = CrashCause::Cut(cut_reason),
            CrashCause::Stop(_) => first_cause = CrashCause::Stop(cut_reason),
            _ if m == Mode::Coupure => {}
            _ => {}
        }
    }

    DiagResult {
        crashed,
        impacted,
        tilt_exceeded,
        cut_or_stop,
        first_cause,
        cut_reason,
        crash_t_s,
        min_z,
        max_down_vz,
        max_tilt_deg,
        end_z,
        end_vbat: last_vbat,
        wash_at_min_z,
        wobble_n,
        wobble_rad_s: if wobble_n > 0 {
            (wobble_sq / wobble_n as f64).sqrt()
        } else {
            0.0
        },
        trace,
    }
}

#[derive(Clone, Copy)]
enum CtrlId {
    Present,
    PresentTuned,
    Classic,
    Indi,
}

fn run_one<const F: u32>(
    spec: &FlightSpec,
    id: CtrlId,
    is_grand: bool,
    record_trace: bool,
) -> DiagResult {
    match id {
        CtrlId::Present => run_ctrl_diag::<F, _>(
            spec,
            TunedCascadeLaw::new(CascadeGains::PRESENT),
            record_trace,
        ),
        CtrlId::PresentTuned => {
            let g = if is_grand {
                PRESENT_TUNED_GRAND
            } else {
                PRESENT_TUNED_PETIT
            };
            run_ctrl_diag::<F, _>(spec, TunedCascadeLaw::new(g), record_trace)
        }
        CtrlId::Classic => {
            let p = if is_grand {
                CLASSIC_GRAND
            } else {
                CLASSIC_PETIT
            };
            run_ctrl_diag::<F, _>(spec, ClassicLaw::new(p), record_trace)
        }
        CtrlId::Indi => {
            let prior = drone_prior(spec.essai.drone, F);
            run_ctrl_diag::<F, _>(spec, IndiLaw::new(prior, INDI_SHARED), record_trace)
        }
    }
}

fn print_trace(title: &str, res: &DiagResult, focus_t: Option<f64>) {
    println!("\n--- TRACE: {title} (cause={}, crash_t={:?}, min_z={:.3}, max_dvz={:.2}, max_tilt={:.1} deg, end_z={:.3}, end_vbat={:.2} V) ---",
        res.first_cause.short(), res.crash_t_s.map(|t| (t*1000.0).round()/1000.0), res.min_z, res.max_down_vz, res.max_tilt_deg, res.end_z, res.end_vbat);
    println!("  t_s |    z_m |   vz_ms | tilt_d | p_thr | m1    m2    m3    m4    | thr_N | wt_N  | a075N | a100N | wash  | vbat_V | mode");
    let mut last_printed = -1.0_f64;
    for pt in &res.trace {
        let near_focus = focus_t.is_some_and(|ft| (pt.t_s - ft).abs() <= 0.35);
        let step = if near_focus { 0.05 } else { 0.20 };
        let force_mode = res
            .trace
            .iter()
            .position(|x| x.t_s == pt.t_s)
            .is_some_and(|i| i > 0 && res.trace[i - 1].mode != pt.mode);
        if force_mode || pt.t_s + 1e-6 >= last_printed + step || (pt.t_s - 4.49).abs() < 0.02 {
            last_printed = pt.t_s;
            let mode_s = match pt.mode {
                Mode::Repos => "Repos",
                Mode::Pilote => "Pilote",
                Mode::Descente => "Desc",
                Mode::Coupure => "Cut",
                Mode::Arret => "Stop",
            };
            println!(
                "{:5.2} | {:6.2} | {:7.2} | {:6.1} | {:5.2} | {:5.2} {:5.2} {:5.2} {:5.2} | {:5.2} | {:5.2} | {:5.2} | {:5.2} | {:5.3} | {:6.2} | {}",
                pt.t_s,
                pt.z,
                pt.vz,
                pt.tilt_deg,
                pt.pilot_thr,
                pt.motors[0], pt.motors[1], pt.motors[2], pt.motors[3],
                pt.thrust_n,
                pt.weight_n,
                pt.avail_075_n,
                pt.avail_100_n,
                pt.wash_gain,
                pt.vbat_v,
                mode_s
            );
        }
    }
}

fn analyze_split<const F: u32>(
    label: &str,
    drone: &'static ParamsDrone,
    base: u64,
    n: u64,
    is_grand: bool,
    print_per_flight: bool,
) -> (Vec<usize>, Vec<usize>) {
    println!("\n======================================================================");
    println!(
        "SPLIT: {label} (drone={}, hz={F}, base=0x{base:X}, n={n})",
        drone.nom
    );
    println!("======================================================================");

    let mut o075_fail = 0;
    let mut omax075_fail = 0;
    let mut omax100_fail = 0;
    let mut opilot100_fail = 0;
    let mut obrake = [0usize; 5]; // 10, 12, 14, 16, 18 m
    let brake_zs = [10.0, 12.0, 14.0, 16.0, 18.0];

    let mut ctrl_fail = [0usize; 4]; // Present, PresentTuned, Classic, Indi
    let mut ctrl_imp = [0usize; 4];
    let mut ctrl_tilt = [0usize; 4];
    let mut ctrl_cut = [0usize; 4];
    let mut ctrl_first_imp = [0usize; 4];
    let mut ctrl_first_tilt = [0usize; 4];
    let mut ctrl_first_cut = [0usize; 4];

    let mut all_crash_idxs = Vec::new();
    let mut diff_pt_vs_p_idxs = Vec::new();

    if print_per_flight {
        println!("idx | mass  | effN  | chg  | crv  | tw75o | tw75s | tw100o | tw100s | O075 | OM75 | OP100 | OM100 | Present     (minz,dvz,tlt,v) | PresTuned   (minz,dvz,tlt,v) | Classic     | Indi");
    }

    for i in 0..n {
        let spec = FlightSpec::sample(drone, base, Group::Descent, i, F);
        let (mass, eff_n, chg, crv, tw75o, tw100o, tw75s, tw100s) = flight_physics_summary(&spec);

        let o075 = run_oracle(&spec, F, OracleMode::Pilot075);
        let om75 = run_oracle(&spec, F, OracleMode::Max075);
        let op100 = run_oracle(&spec, F, OracleMode::Pilot100);
        let om100 = run_oracle(&spec, F, OracleMode::Max100);
        if o075.impacted {
            o075_fail += 1;
        }
        if om75.impacted {
            omax075_fail += 1;
        }
        if op100.impacted {
            opilot100_fail += 1;
        }
        if om100.impacted {
            omax100_fail += 1;
        }
        for (bi, &zb) in brake_zs.iter().enumerate() {
            if run_oracle(&spec, F, OracleMode::BrakeAt075(zb)).impacted {
                obrake[bi] += 1;
            }
        }

        let res = [
            run_one::<F>(&spec, CtrlId::Present, is_grand, false),
            run_one::<F>(&spec, CtrlId::PresentTuned, is_grand, false),
            run_one::<F>(&spec, CtrlId::Classic, is_grand, false),
            run_one::<F>(&spec, CtrlId::Indi, is_grand, false),
        ];
        for (ci, r) in res.iter().enumerate() {
            if r.crashed {
                ctrl_fail[ci] += 1;
            }
            if r.impacted {
                ctrl_imp[ci] += 1;
            }
            if r.tilt_exceeded {
                ctrl_tilt[ci] += 1;
            }
            if r.cut_or_stop {
                ctrl_cut[ci] += 1;
            }
            match r.first_cause {
                CrashCause::Impact => ctrl_first_imp[ci] += 1,
                CrashCause::Tilt70 => ctrl_first_tilt[ci] += 1,
                CrashCause::Cut(_) | CrashCause::Stop(_) => ctrl_first_cut[ci] += 1,
                CrashCause::None => {}
            }
        }
        if res.iter().all(|r| r.crashed) {
            all_crash_idxs.push(i as usize);
        }
        if res[0].crashed != res[1].crashed {
            diff_pt_vs_p_idxs.push(i as usize);
        }

        if print_per_flight && (o075.impacted || res.iter().any(|r| r.crashed)) {
            let fmt_o = |o: OracleResult| {
                if o.impacted {
                    format!("I{:3.1}", o.impact_t_s.unwrap_or(0.0))
                } else {
                    format!("{:4.1}", o.min_z)
                }
            };
            println!(
                "{:3} | {:5.3} | {:5.2} | {:4.2} | {:4.2} | {:5.2} | {:5.2} | {:6.2} | {:6.2} | {} | {} | {:5} | {:5} | {:10} ({:4.2},{:5.2},{:4.1},{:4.1}) | {:10} ({:4.2},{:5.2},{:4.1},{:4.1}) | {:10} | {:10}",
                i, mass, eff_n, chg, crv, tw75o, tw75s, tw100o, tw100s,
                fmt_o(o075), fmt_o(om75), fmt_o(op100), fmt_o(om100),
                res[0].first_cause.short(), res[0].min_z, res[0].max_down_vz, res[0].max_tilt_deg, res[0].end_vbat,
                res[1].first_cause.short(), res[1].min_z, res[1].max_down_vz, res[1].max_tilt_deg, res[1].end_vbat,
                res[2].first_cause.short(),
                res[3].first_cause.short(),
            );
        }
    }

    println!("\nSUMMARY {label} (n={n}):");
    println!("  Oracle-075 (Pilote [0.10,0.75]):  {o075_fail:2}/{n}");
    println!("  Oracle-Max075 (0.75 at 0.02 s):   {omax075_fail:2}/{n}");
    println!("  Oracle-BrakeAt075 (10/12/14/16/18): {:?}", obrake);
    println!("  Oracle-Pilot100 ([0.10,1.00]):    {opilot100_fail:2}/{n}");
    println!("  Oracle-Max100 (1.00 at 0.02 s):   {omax100_fail:2}/{n}");
    let names = ["Present", "PresentTuned", "Classic", "Indi"];
    for ci in 0..4 {
        println!(
            "  {:12}: fail={:2}/{n} | ever(imp={:2}, tilt>70={:2}, cut/stop={:2}) | first(imp={:2}, tilt>70={:2}, cut/stop={:2})",
            names[ci],
            ctrl_fail[ci],
            ctrl_imp[ci],
            ctrl_tilt[ci],
            ctrl_cut[ci],
            ctrl_first_imp[ci],
            ctrl_first_tilt[ci],
            ctrl_first_cut[ci],
        );
    }
    println!("  All-4-crash idxs: {:?}", all_crash_idxs);
    println!("  Present != PresentTuned idxs: {:?}", diff_pt_vs_p_idxs);

    // Extra check: which flights fail Present/PresentTuned while Oracle-075 survived?
    let mut ctrl_only = Vec::new();
    let mut oracle_only = Vec::new();
    for i in 0..n {
        let spec = FlightSpec::sample(drone, base, Group::Descent, i, F);
        let o075 = run_oracle(&spec, F, OracleMode::Pilot075);
        let r0 = run_one::<F>(&spec, CtrlId::Present, is_grand, false);
        let r1 = run_one::<F>(&spec, CtrlId::PresentTuned, is_grand, false);
        if !o075.impacted && (r0.crashed || r1.crashed) {
            ctrl_only.push((
                i,
                r0.first_cause.short(),
                r1.first_cause.short(),
                o075.min_z,
                o075.max_down_vz,
            ));
        }
        if o075.impacted && !(r0.crashed && r1.crashed) {
            oracle_only.push((
                i,
                o075.impact_t_s,
                r0.first_cause.short(),
                r1.first_cause.short(),
            ));
        }
    }
    if !ctrl_only.is_empty() {
        println!(
            "  Oracle-075 OK but Present/PresentTuned crashed: {:?}",
            ctrl_only
        );
    }
    if !oracle_only.is_empty() {
        println!(
            "  Oracle-075 impacted but Present/PresentTuned survived: {:?}",
            oracle_only
        );
    }

    (all_crash_idxs, diff_pt_vs_p_idxs)
}

#[derive(Clone, Copy)]
struct DescentCandidate {
    name: &'static str,
    start_alt: f64,
    target_alt: f64,
    charge_min: f64,
    curve_max: f64,
    max_mass_ratio: f64,
    min_thrust_ratio: f64,
    pilot_cap: f64,
    duration_us: u64,
}

fn run_ablation_idx6() {
    println!("\n======================================================================");
    println!(
        "ABLATION: Why Present survives grand 8kHz idx=6 while PresentTuned & Oracle-075 crash"
    );
    println!("======================================================================");
    let base_spec = FlightSpec::sample(&GRAND_DRONE, FINAL_8K_BASE, Group::Descent, 6, 8000);
    let cases: [(&str, bool, bool, bool); 5] = [
        (
            "original (slow_brake=T, curve=.09, noise=on)",
            true,
            false,
            false,
        ),
        ("no slow_brake (slow_brake=F)", false, false, false),
        ("linear motor curve (curve=0.0)", true, true, false),
        ("no gyro/accel noise+vib (clean IMU)", true, false, true),
        (
            "no slow_brake + linear curve + clean IMU",
            false,
            true,
            true,
        ),
    ];
    for (label, slow_brake, linear_curve, clean_imu) in cases {
        let mut spec = base_spec;
        spec.essai.physique.effects.slow_brake = slow_brake;
        if linear_curve {
            if let Some(pw) = &mut spec.essai.power {
                pw.curve = 0.0;
            }
        }
        if clean_imu {
            spec.essai.capteurs.bruit_gyro = 0.0;
            spec.essai.capteurs.bruit_accel = 0.0;
            spec.essai.capteurs.amplitude_gyro = 0.0;
            spec.essai.capteurs.amplitude_accel = 0.0;
        }
        let o075 = run_oracle(&spec, 8000, OracleMode::Pilot075);
        println!("\nCase: {label}");
        println!(
            "  Oracle-075: imp={} (t={:?}) min_z={:.4} max_dvz={:.3}",
            o075.impacted, o075.impact_t_s, o075.min_z, o075.max_down_vz
        );
        for (cname, id) in [
            ("Present", CtrlId::Present),
            ("PresentTuned", CtrlId::PresentTuned),
            ("Classic", CtrlId::Classic),
            ("Indi", CtrlId::Indi),
        ] {
            // Compute exact motor statistics during braking window t in [1.60, 3.30] s.
            let mut sum_u = 0.0_f64;
            let mut sum_u2 = 0.0_f64;
            let mut sum_abs_du = 0.0_f64;
            let mut sum_thr = 0.0_f64;
            let mut sum_pos_diff = 0.0_f64; // mean(max(0, u - u_prev_mean)) proxy
            let mut sum_cible_n = 0.0_f64;
            let mut n_win = 0u64;
            let mut prev_u = [0.0_f64; 4];
            let mut has_prev = false;
            let mut min_z = 20.0_f64;
            let mut imp = false;
            let mut imp_t = None;
            let mut max_tilt = 0.0_f64;
            let p = spec.essai.physique;
            let max_m = p.poussee_max_moteur.min(p.poussee_max_chassis);
            let mut bat = spec.essai.power.map(|pw| Battery::new(pw).unwrap());
            let mut last_v = 12.6_f64;
            let dt = 1.0 / 8000.0;
            let full_t = 4.0 * max_m;
            let mut measure = |tour: &simu::boucle::Tour| {
                let ts = tour.avant.poussees.iter().sum::<f64>();
                if let Some(b) = &mut bat {
                    last_v = b.voltage_v();
                    let _ = b.step(tour.sortie.moteurs, ts / full_t, dt);
                }
                if tour.apres.position[2] < min_z {
                    min_z = tour.apres.position[2];
                }
                if !tour.avant.au_sol && tour.apres.au_sol && !imp {
                    imp = true;
                    imp_t = Some(tour.t_us as f64 * 1e-6);
                }
                let ang = tour.avant.angles();
                max_tilt = max_tilt.max(ang[0].abs().max(ang[1].abs()).to_degrees());
                if (1_600_000..3_300_000).contains(&tour.t_us) {
                    let m = tour.sortie.moteurs;
                    let mean_m = 0.25 * (m[0] + m[1] + m[2] + m[3]);
                    sum_u += mean_m;
                    sum_u2 += 0.25 * (m[0] * m[0] + m[1] * m[1] + m[2] * m[2] + m[3] * m[3]);
                    sum_thr += ts; // raw motor thrust sum BEFORE wash/ground
                    let vf = last_v / FULL_VOLTAGE_V;
                    let mut csum = 0.0;
                    for (j, &mj) in m.iter().enumerate() {
                        let c = thrust_factor_u(spec.essai.power, mj, vf);
                        csum += (c * max_m * p.facteurs[j]).clamp(0.0, p.poussee_max_chassis);
                    }
                    sum_cible_n += csum;
                    if has_prev {
                        let mut dabs = 0.0;
                        for j in 0..4 {
                            dabs += (m[j] - prev_u[j]).abs();
                            sum_pos_diff += (m[j] - 0.75).max(0.0);
                        }
                        sum_abs_du += 0.25 * dabs;
                    }
                    prev_u = m;
                    has_prev = true;
                    n_win += 1;
                }
            };
            match id {
                CtrlId::Present => {
                    let mut c = DiagShellCtrl::<8000, _>::new(
                        &spec,
                        TunedCascadeLaw::new(CascadeGains::PRESENT),
                    );
                    simuler(&spec.essai, 8000, &mut c, &spec.pilote, None, &mut measure).unwrap();
                }
                CtrlId::PresentTuned => {
                    let mut c = DiagShellCtrl::<8000, _>::new(
                        &spec,
                        TunedCascadeLaw::new(PRESENT_TUNED_GRAND),
                    );
                    simuler(&spec.essai, 8000, &mut c, &spec.pilote, None, &mut measure).unwrap();
                }
                CtrlId::Classic => {
                    let mut c =
                        DiagShellCtrl::<8000, _>::new(&spec, ClassicLaw::new(CLASSIC_GRAND));
                    simuler(&spec.essai, 8000, &mut c, &spec.pilote, None, &mut measure).unwrap();
                }
                CtrlId::Indi => {
                    let prior = drone_prior(spec.essai.drone, 8000);
                    let mut c =
                        DiagShellCtrl::<8000, _>::new(&spec, IndiLaw::new(prior, INDI_SHARED));
                    simuler(&spec.essai, 8000, &mut c, &spec.pilote, None, &mut measure).unwrap();
                }
            }
            let nf = n_win as f64;
            let mean_u = sum_u / nf;
            let var_u = (sum_u2 / nf - mean_u * mean_u).max(0.0);
            let mean_thr = sum_thr / nf;
            let mean_cible = sum_cible_n / nf;
            let mean_step = sum_abs_du / nf;
            let _ = sum_pos_diff;
            println!(
                "  {:12}: imp={:5} ({:?}) min_z={:.4} tilt={:.2}d | [1.6..3.3s] mean_u={:.4} std_u={:.4} mean_|du|={:.4} raw_thr={:.3}N cible={:.3}N rect_diff={:+.3}N",
                cname, imp, imp_t, min_z, max_tilt, mean_u, var_u.sqrt(), mean_step, mean_thr, mean_cible, mean_thr - mean_cible
            );
        }
    }
}

fn eval_descent_real_candidate(cand: DescentCandidate, n_seeds: u64) {
    let base = 0x4000_0000_u64; // Disjoint from 0x8000..0xE000 and 0x1000..0x3700
    let drone = &GRAND_DRONE;
    let hz = 2000u32;
    let mut o_fail = 0usize;
    let mut o_max_fail = 0usize;
    let mut p_fail = 0usize;
    let mut pt_fail = 0usize;
    let mut vz2_hits = 0usize;
    let mut vz15_hits = 0usize;
    let mut total_wobble2 = 0u64;
    let mut min_z_overall = f64::INFINITY;
    let mut max_dvz_overall = 0.0_f64;
    let mut min_wash_overall = 1.0_f64;
    let mut max_end_z_err = 0.0_f64;
    let mut mean_tw_cap_sag = 0.0_f64;
    let mut min_tw_cap_sag = f64::INFINITY;

    for i in 0..n_seeds {
        let seed = simu::alea::melanger(base ^ simu::alea::melanger(i) ^ 0xD35C_E471);
        let mut a = Alea::new(seed);
        let depart = Etat::stationnaire(drone, cand.start_alt, [0.0; 3]);
        let mut essai = simu::boucle::Essai::new(drone, depart, cand.duration_us, seed);

        let mut p = ParamsPhysique::nominal(drone);
        let mass_ratio = a.entre(0.85, cand.max_mass_ratio);
        p.masse *= mass_ratio;
        p.inertie = [
            p.inertie[0] * mass_ratio * a.entre(0.85, 1.15),
            p.inertie[1] * mass_ratio * a.entre(0.85, 1.15),
            p.inertie[2] * mass_ratio * a.entre(0.85, 1.15),
        ];
        p.poussee_max_moteur *= a.entre(cand.min_thrust_ratio, 1.25);
        p.facteurs = [
            a.entre(0.93, 1.00),
            a.entre(0.93, 1.00),
            a.entre(0.93, 1.00),
            a.entre(0.93, 1.00),
        ];
        p.tau_moteur *= a.entre(0.6, 1.8);
        p.effects = Effects {
            ground: true,
            wash: true,
            slow_brake: true,
            landing: false,
        };
        let f_max = p.poussee_max_moteur.min(p.poussee_max_chassis);
        let max_rp = 2.0 * p.bras * f_max;
        let max_yaw = 2.0 * p.ratio_couple * f_max;
        p.vent = [a.entre(-3.0, 3.0), a.entre(-3.0, 3.0), 0.0];
        p.couple_parasite = [
            a.entre(-0.04, 0.04) * max_rp,
            a.entre(-0.04, 0.04) * max_rp,
            a.entre(-0.03, 0.03) * max_yaw,
        ];
        let mut c = simu::capteurs::ConfigCapteurs::nominale(drone);
        c.frequence_vibration_hz *= a.entre(0.75, 1.25);
        c.amplitude_gyro *= a.entre(0.5, 2.2);
        c.amplitude_accel *= a.entre(0.5, 2.2);
        c.part_rotor = a.entre(0.2, 1.0);
        c.bruit_gyro *= a.entre(0.5, 2.5);
        c.bruit_accel *= a.entre(0.5, 2.5);
        c.biais_gyro = [
            a.entre(-0.01, 0.01),
            a.entre(-0.01, 0.01),
            a.entre(-0.01, 0.01),
        ];
        c.biais_accel = [
            a.entre(-0.15, 0.15),
            a.entre(-0.15, 0.15),
            a.entre(-0.15, 0.15),
        ];
        let [r_lo, r_hi] = drone.rotation_stationnaire_hz;
        essai.rotor_hz = a.entre(r_lo, r_hi);
        essai.retard = a.parmi(4);
        essai.imu_hz = [1000u32, 2000][a.parmi(2)];
        essai.gusts = Some(Gusts::STRONG.scaled(a.entre(0.5, 1.3)));
        let charge = a.entre(cand.charge_min, 1.0);
        let mut power = Power::severe(charge);
        power.curve = a.entre(0.0, cand.curve_max);
        essai.power = Some(power);
        essai.physique = p;
        essai.capteurs = c;

        let mut pilote = Pilote::new(drone, Some(cand.target_alt));
        pilote.gaz_bas_us = 20_000;
        trim(&mut pilote, essai.power);

        // Compute sagged T/W at pilot_cap
        let weight_n = p.masse * G;
        let max_m = p.poussee_max_moteur.min(p.poussee_max_chassis);
        let eff_max_n: f64 = p
            .facteurs
            .iter()
            .map(|&f| (max_m * f).clamp(0.0, p.poussee_max_chassis))
            .sum();
        let u_eff =
            (1.0 - power.curve) * cand.pilot_cap + power.curve * cand.pilot_cap * cand.pilot_cap;
        let full_t = 4.0 * max_m;
        let mut load = 0.5_f64;
        for _ in 0..12 {
            let cur = load.clamp(0.0, 1.0).powf(1.5);
            let v =
                (1.0 - power.empty_drop * (1.0 - power.charge) - power.load_drop * cur).max(0.0);
            load = (eff_max_n / full_t) * u_eff * v * v;
        }
        let tw_sag = load * full_t / weight_n;
        mean_tw_cap_sag += tw_sag;
        if tw_sag < min_tw_cap_sag {
            min_tw_cap_sag = tw_sag;
        }

        let spec = FlightSpec {
            group: Some(Group::Descent),
            attack: None,
            essai,
            pilote,
            step_edges: [Default::default(); 4],
            descent_window: Some((500_000, 3_500_000)),
            knock: None,
            late: None,
            battery_limits: None,
            warm: false,
        };

        // Run custom-cap oracle
        let run_cap_oracle = |always_max: bool| -> OracleResult {
            let dt = 1.0 / f64::from(hz);
            let periode = u64::from(1_000_000 / hz);
            let inv_m = 1.0 / p.masse;
            let response = |s: f64, braking: bool| {
                if p.tau_moteur == 0.0 {
                    1.0
                } else {
                    let tau = if braking && p.effects.slow_brake {
                        2.0 * p.tau_moteur
                    } else {
                        p.tau_moteur
                    };
                    1.0 - (-s / tau).exp()
                }
            };
            let resp = [response(0.5 * dt, false), response(dt, false)];
            let brake = [response(0.5 * dt, true), response(dt, true)];
            let mut wind = essai.gusts.map(|g| Wind::new(g, essai.graine).unwrap());
            let mut battery = essai.power.map(|pw| Battery::new(pw).unwrap());
            let mut wind_z = p.vent[2];
            let mut z = cand.start_alt;
            let mut vz = 0.0;
            let mut f = essai.depart.poussees;
            let mut au_sol = false;
            let mut attente = [[0.0_f64; 4]; RETARD_MAX + 1];
            let mut next_radio_us = 0u64;
            let mut gaz = 0.02;
            let mut impacted = false;
            let mut impact_t_s = None;
            let mut min_z = z;
            let mut max_down_vz = 0.0;
            let mut wash_min = 1.0;
            let mut w2 = 0u64;
            for k in 0..essai.duree_us / periode {
                let t_us = k * periode;
                if t_us == next_radio_us {
                    next_radio_us += essai.periode_us.max(periode);
                    gaz = if t_us < 20_000 {
                        0.02
                    } else if always_max {
                        cand.pilot_cap
                    } else {
                        let corr = 0.25 * (cand.target_alt - z) - 0.15 * vz;
                        (pilote.equilibre + corr).clamp(0.10, cand.pilot_cap)
                    };
                }
                let i = k as usize % (RETARD_MAX + 1);
                attente[i] = [gaz; 4];
                let mut effet = attente[(i + RETARD_MAX + 1 - essai.retard) % (RETARD_MAX + 1)];
                if let Some(w) = &mut wind {
                    wind_z = p.vent[2] + w.at(t_us)[2];
                }
                let tsum = f[0] + f[1] + f[2] + f[3];
                if let Some(b) = &mut battery {
                    effet = b.step(effet, tsum / full_t, dt);
                }
                let cible = [0, 1, 2, 3]
                    .map(|m| (effet[m] * max_m * p.facteurs[m]).clamp(0.0, p.poussee_max_chassis));
                let f0 = if p.tau_moteur == 0.0 { cible } else { f };
                let f_mid = [0, 1, 2, 3].map(|m| {
                    f0[m]
                        + if p.effects.slow_brake && cible[m] < f0[m] {
                            brake[0]
                        } else {
                            resp[0]
                        } * (cible[m] - f0[m])
                });
                let f_fin = [0, 1, 2, 3].map(|m| {
                    f0[m]
                        + if p.effects.slow_brake && cible[m] < f0[m] {
                            brake[1]
                        } else {
                            resp[1]
                        } * (cible[m] - f0[m])
                });
                f = f_fin;
                let (gain, wash) = lift_gain(p.effects, z, wind_z, vz, p.bras);
                let t0 = gain * (f0[0] + f0[1] + f0[2] + f0[3]);
                let tm = gain * (f_mid[0] + f_mid[1] + f_mid[2] + f_mid[3]);
                let tf = gain * (f_fin[0] + f_fin[1] + f_fin[2] + f_fin[3]);
                let accel = |vv: f64, tt: f64| (tt - p.trainee * (vv - wind_z)) * inv_m - G;
                let k1v = accel(vz, t0);
                let vz1 = vz + 0.5 * dt * k1v;
                let k2v = accel(vz1, tm);
                let vz2 = vz + 0.5 * dt * k2v;
                let k3v = accel(vz2, tm);
                let vz3 = vz + dt * k3v;
                let k4v = accel(vz3, tf);
                let s = dt / 6.0;
                z += s * (vz + 2.0 * vz1 + 2.0 * vz2 + vz3);
                vz += s * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
                if z <= 0.0 {
                    if !au_sol && !impacted {
                        impacted = true;
                        impact_t_s = Some(t_us as f64 * 1e-6);
                    }
                    z = 0.0;
                    vz = 0.0;
                    au_sol = true;
                }
                if z < min_z {
                    min_z = z;
                }
                if wash < wash_min {
                    wash_min = wash;
                }
                if vz < max_down_vz {
                    max_down_vz = vz;
                }
                if t_us >= 500_000 && !au_sol && vz < -2.0 {
                    w2 += 1;
                }
            }
            OracleResult {
                impacted,
                impact_t_s,
                min_z,
                max_down_vz,
                wash_at_min_z: wash_min,
                end_z: z,
                end_vbat: 0.0,
                wobble_samples_vz2: w2,
            }
        };

        let o = run_cap_oracle(false);
        let om = run_cap_oracle(true);
        if o.impacted {
            o_fail += 1;
        }
        if om.impacted {
            o_max_fail += 1;
        }
        if o.max_down_vz < -2.0 {
            vz2_hits += 1;
        }
        if o.max_down_vz < -1.5 {
            vz15_hits += 1;
        }
        total_wobble2 += o.wobble_samples_vz2;
        if o.min_z < min_z_overall {
            min_z_overall = o.min_z;
        }
        if o.max_down_vz < max_dvz_overall {
            max_dvz_overall = o.max_down_vz;
        }
        if o.wash_at_min_z < min_wash_overall {
            min_wash_overall = o.wash_at_min_z;
        }
        max_end_z_err = max_end_z_err.max((o.end_z - cand.target_alt).abs());

        // Only run closed-loop controllers on first 40 seeds when pilot_cap == 0.75 or cap == 1.00 (no custom pilot struct needed if cap == 0.75)
        if i < 40 && (cand.pilot_cap - 0.75).abs() < 1e-6 {
            if run_one::<2000>(&spec, CtrlId::Present, true, false).crashed {
                p_fail += 1;
            }
            if run_one::<2000>(&spec, CtrlId::PresentTuned, true, false).crashed {
                pt_fail += 1;
            }
        }
    }

    let closed_str = if (cand.pilot_cap - 0.75).abs() < 1e-6 {
        format!("P={p_fail}/40 PT={pt_fail}/40")
    } else {
        "n/a (custom cap)".to_string()
    };
    println!(
        "{:28} | O={:3}/{n_seeds} OM={:3}/{n_seeds} | vz<-2.0: {:3}/{n_seeds} (<-1.5: {:3}) | mean_w2={:5.0} | min_z={:5.2} max_dvz={:6.2} min_wash={:5.3} | tw_sag(min/mean)={:.2}/{:.2} | end_err={:.2} | {}",
        cand.name, o_fail, o_max_fail, vz2_hits, vz15_hits,
        total_wobble2 as f64 / n_seeds as f64,
        min_z_overall, max_dvz_overall, min_wash_overall,
        min_tw_cap_sag, mean_tw_cap_sag / n_seeds as f64,
        max_end_z_err, closed_str
    );
}

fn main() {
    verify_oracle_matches_dynamique();

    let (g2_all, _) = analyze_split::<2000>("grand 2kHz", &GRAND_DRONE, FINAL_BASE, 40, true, true);
    let (_g8_all, g8_diff) =
        analyze_split::<8000>("grand 8kHz", &GRAND_DRONE, FINAL_8K_BASE, 10, true, true);
    let _ = analyze_split::<2000>("petit 2kHz", &PETIT_DRONE, FINAL_BASE, 40, false, false);
    let _ = analyze_split::<8000>("petit 8kHz", &PETIT_DRONE, FINAL_8K_BASE, 10, false, false);

    println!("\n======================================================================");
    println!("DETAILED TRACES: 2 grand-drone 2 kHz flights where ALL 4 crash");
    println!("======================================================================");
    for &idx in g2_all.iter().take(2) {
        let spec = FlightSpec::sample(&GRAND_DRONE, FINAL_BASE, Group::Descent, idx as u64, 2000);
        let (mass, eff_n, chg, crv, tw75o, tw100o, tw75s, tw100s) = flight_physics_summary(&spec);
        let o075 = run_oracle(&spec, 2000, OracleMode::Pilot075);
        let om75 = run_oracle(&spec, 2000, OracleMode::Max075);
        let om100 = run_oracle(&spec, 2000, OracleMode::Max100);
        println!(
            "\n>>> grand 2kHz idx={idx}: mass={mass:.3}kg wt={:.2}N eff_max={eff_n:.2}N chg={chg:.2} crv={crv:.2} | tw75_ocv={tw75o:.2} tw75_sag={tw75s:.2} tw100_ocv={tw100o:.2} tw100_sag={tw100s:.2}",
            mass * G
        );
        println!(
            "    facteurs={:?} tau_m={:.4}s retard={} wind_z={:.2} | O075(imp={}, t={:?}, minz={:.2}, dvz={:.2}) OM75(imp={}, t={:?}, minz={:.2}) OM100(imp={}, t={:?}, minz={:.2})",
            spec.essai.physique.facteurs, spec.essai.physique.tau_moteur, spec.essai.retard, spec.essai.physique.vent[2],
            o075.impacted, o075.impact_t_s, o075.min_z, o075.max_down_vz,
            om75.impacted, om75.impact_t_s, om75.min_z,
            om100.impacted, om100.impact_t_s, om100.min_z,
        );
        let r_p = run_one::<2000>(&spec, CtrlId::Present, true, true);
        let r_pt = run_one::<2000>(&spec, CtrlId::PresentTuned, true, true);
        print_trace(
            &format!("grand 2kHz idx={idx} Present"),
            &r_p,
            r_p.crash_t_s,
        );
        print_trace(
            &format!("grand 2kHz idx={idx} PresentTuned"),
            &r_pt,
            r_pt.crash_t_s,
        );
    }

    println!("\n======================================================================");
    println!("DETAILED TRACES: grand-drone 8 kHz diff flight(s) PresentTuned vs Present");
    println!("======================================================================");
    for &idx in &g8_diff {
        let spec = FlightSpec::sample(
            &GRAND_DRONE,
            FINAL_8K_BASE,
            Group::Descent,
            idx as u64,
            8000,
        );
        let (mass, eff_n, chg, crv, tw75o, tw100o, tw75s, tw100s) = flight_physics_summary(&spec);
        let o075 = run_oracle(&spec, 8000, OracleMode::Pilot075);
        let om75 = run_oracle(&spec, 8000, OracleMode::Max075);
        let om100 = run_oracle(&spec, 8000, OracleMode::Max100);
        println!(
            "\n>>> grand 8kHz idx={idx}: mass={mass:.3}kg wt={:.2}N eff_max={eff_n:.2}N chg={chg:.2} crv={crv:.2} | tw75_ocv={tw75o:.2} tw75_sag={tw75s:.2} tw100_ocv={tw100o:.2} tw100_sag={tw100s:.2}",
            mass * G
        );
        println!(
            "    facteurs={:?} tau_m={:.4}s retard={} imu_hz={} | O075(imp={}, t={:?}, minz={:.2}, dvz={:.2}, wash={:.3}) OM75(imp={}, minz={:.2}) OM100(imp={}, minz={:.2})",
            spec.essai.physique.facteurs, spec.essai.physique.tau_moteur, spec.essai.retard, spec.essai.imu_hz,
            o075.impacted, o075.impact_t_s, o075.min_z, o075.max_down_vz, o075.wash_at_min_z,
            om75.impacted, om75.min_z, om100.impacted, om100.min_z,
        );
        let r_p = run_one::<8000>(&spec, CtrlId::Present, true, true);
        let r_pt = run_one::<8000>(&spec, CtrlId::PresentTuned, true, true);
        print_trace(
            &format!("grand 8kHz idx={idx} Present"),
            &r_p,
            r_p.crash_t_s.or(r_pt.crash_t_s),
        );
        print_trace(
            &format!("grand 8kHz idx={idx} PresentTuned"),
            &r_pt,
            r_pt.crash_t_s.or(r_p.crash_t_s),
        );
    }

    println!("\n======================================================================");
    println!("DESCENT_REAL CANDIDATE SWEEP (grand-drone, 200 seeds @ 0x4000_0000, 2 kHz)");
    println!("======================================================================");
    let cands = [
        DescentCandidate {
            name: "baseline(20->8,c=.75)",
            start_alt: 20.0,
            target_alt: 8.0,
            charge_min: 0.45,
            curve_max: 0.60,
            max_mass_ratio: 1.18,
            min_thrust_ratio: 0.82,
            pilot_cap: 0.75,
            duration_us: 4_500_000,
        },
        DescentCandidate {
            name: "cap075(30->20,chg>=.75)",
            start_alt: 30.0,
            target_alt: 20.0,
            charge_min: 0.75,
            curve_max: 0.20,
            max_mass_ratio: 1.08,
            min_thrust_ratio: 0.92,
            pilot_cap: 0.75,
            duration_us: 4_500_000,
        },
        DescentCandidate {
            name: "cap075(30->20,chg>=.70)",
            start_alt: 30.0,
            target_alt: 20.0,
            charge_min: 0.70,
            curve_max: 0.30,
            max_mass_ratio: 1.10,
            min_thrust_ratio: 0.90,
            pilot_cap: 0.75,
            duration_us: 4_500_000,
        },
        DescentCandidate {
            name: "cap075(30->22,chg>=.65)",
            start_alt: 30.0,
            target_alt: 22.0,
            charge_min: 0.65,
            curve_max: 0.40,
            max_mass_ratio: 1.12,
            min_thrust_ratio: 0.88,
            pilot_cap: 0.75,
            duration_us: 4_500_000,
        },
        DescentCandidate {
            name: "cap075(35->25,chg>=.60)",
            start_alt: 35.0,
            target_alt: 25.0,
            charge_min: 0.60,
            curve_max: 0.50,
            max_mass_ratio: 1.14,
            min_thrust_ratio: 0.86,
            pilot_cap: 0.75,
            duration_us: 4_500_000,
        },
        DescentCandidate {
            name: "cap075(40->30,chg>=.45)",
            start_alt: 40.0,
            target_alt: 30.0,
            charge_min: 0.45,
            curve_max: 0.60,
            max_mass_ratio: 1.18,
            min_thrust_ratio: 0.82,
            pilot_cap: 0.75,
            duration_us: 4_500_000,
        },
        DescentCandidate {
            name: "cap075(35->28,chg>=.45)",
            start_alt: 35.0,
            target_alt: 28.0,
            charge_min: 0.45,
            curve_max: 0.60,
            max_mass_ratio: 1.18,
            min_thrust_ratio: 0.82,
            pilot_cap: 0.75,
            duration_us: 4_500_000,
        },
        DescentCandidate {
            name: "cap075(25->15,chg>=.75)",
            start_alt: 25.0,
            target_alt: 15.0,
            charge_min: 0.75,
            curve_max: 0.25,
            max_mass_ratio: 1.08,
            min_thrust_ratio: 0.92,
            pilot_cap: 0.75,
            duration_us: 4_500_000,
        },
        DescentCandidate {
            name: "cap075(25->18,chg>=.70)",
            start_alt: 25.0,
            target_alt: 18.0,
            charge_min: 0.70,
            curve_max: 0.30,
            max_mass_ratio: 1.10,
            min_thrust_ratio: 0.90,
            pilot_cap: 0.75,
            duration_us: 4_500_000,
        },
        DescentCandidate {
            name: "cap075(25->18,chg>=.45)",
            start_alt: 25.0,
            target_alt: 18.0,
            charge_min: 0.45,
            curve_max: 0.60,
            max_mass_ratio: 1.18,
            min_thrust_ratio: 0.82,
            pilot_cap: 0.75,
            duration_us: 4_500_000,
        },
        DescentCandidate {
            name: "cap075(30->24,chg>=.45)",
            start_alt: 30.0,
            target_alt: 24.0,
            charge_min: 0.45,
            curve_max: 0.60,
            max_mass_ratio: 1.18,
            min_thrust_ratio: 0.82,
            pilot_cap: 0.75,
            duration_us: 4_500_000,
        },
        DescentCandidate {
            name: "cap075(25->19,chg>=.45)",
            start_alt: 25.0,
            target_alt: 19.0,
            charge_min: 0.45,
            curve_max: 0.60,
            max_mass_ratio: 1.18,
            min_thrust_ratio: 0.82,
            pilot_cap: 0.75,
            duration_us: 4_500_000,
        },
        DescentCandidate {
            name: "cap075(30->23,chg>=.45)",
            start_alt: 30.0,
            target_alt: 23.0,
            charge_min: 0.45,
            curve_max: 0.60,
            max_mass_ratio: 1.18,
            min_thrust_ratio: 0.82,
            pilot_cap: 0.75,
            duration_us: 4_500_000,
        },
        DescentCandidate {
            name: "cap095(20->10,chg>=.70)",
            start_alt: 20.0,
            target_alt: 10.0,
            charge_min: 0.70,
            curve_max: 0.30,
            max_mass_ratio: 1.10,
            min_thrust_ratio: 0.90,
            pilot_cap: 0.95,
            duration_us: 4_500_000,
        },
        DescentCandidate {
            name: "cap100(20->10,chg>=.70)",
            start_alt: 20.0,
            target_alt: 10.0,
            charge_min: 0.70,
            curve_max: 0.30,
            max_mass_ratio: 1.10,
            min_thrust_ratio: 0.90,
            pilot_cap: 1.00,
            duration_us: 4_500_000,
        },
        DescentCandidate {
            name: "cap095(25->12,chg>=.70)",
            start_alt: 25.0,
            target_alt: 12.0,
            charge_min: 0.70,
            curve_max: 0.30,
            max_mass_ratio: 1.10,
            min_thrust_ratio: 0.90,
            pilot_cap: 0.95,
            duration_us: 4_500_000,
        },
    ];
    for c in cands {
        eval_descent_real_candidate(c, 200);
    }

    run_ablation_idx6();
}
