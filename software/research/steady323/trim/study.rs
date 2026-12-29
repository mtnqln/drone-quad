//! Simulator-only radio trim study over the original scored flight.
use super::*;
use simu::alea::melanger;
use simu::controleur::Noyau;

#[path = "ground.rs"]
mod ground;
#[path = "pilot.rs"]
mod pilot;

use ground::Warm;
use pilot::{Model, Pilot, Sight, FAST, NOMINAL, SLOW};

const PRACTICE_US: u64 = 12_000_000;
const PRACTICE_DOMAIN: u64 = 0x5452_494d_5052_4143;

struct InFlight<C> {
    inner: C,
    pilot: Pilot,
    deliberate_descent: bool,
    sight: Option<Sight>,
    mode: Mode,
    first_stop_us: Option<u64>,
}

impl<C: Controleur> Controleur for InFlight<C> {
    fn etat(&mut self, time: u64, state: &Etat) {
        // Only quantized horizontal visual position and heading, plus visible ground contact.
        self.sight = (!state.au_sol).then(|| Sight {
            position: [state.position[0], state.position[1]].map(|x| (x / 0.02).round() * 0.02),
            heading: (state.angles()[2].to_degrees() / 10.0).round() * 10_f64.to_radians(),
        });
        self.inner.etat(time, state);
    }

    fn tension(&mut self, volts: Option<f64>) {
        self.inner.tension(volts);
    }

    fn cut_reason(&self) -> Option<controle::safety::CutReason> {
        self.inner.cut_reason()
    }

    fn pas(&mut self, imu: &SimMesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let eligible =
            self.mode == Mode::Pilote && imu.temps_us >= 500_000 && !self.deliberate_descent;
        let corrected = self.pilot.radio(imu.temps_us, radio, self.sight, eligible);
        let output = self.inner.pas(imu, corrected, aide);
        self.mode = output.mode;
        if matches!(self.mode, Mode::Arret | Mode::Coupure) {
            self.first_stop_us.get_or_insert(imu.temps_us);
        }
        output
    }
}

fn wrapped<C: Controleur>(inner: C, spec: &FlightSpec, hz: u32, pilot: Pilot) -> InFlight<Warm<C>> {
    InFlight {
        inner: Warm::new(inner, spec.essai, hz, true),
        pilot,
        deliberate_descent: spec.descent_window.is_some(),
        sight: None,
        mode: Mode::Repos,
        first_stop_us: None,
    }
}

fn practice_flight(spec: &FlightSpec, hz: u32) -> FlightSpec {
    let mut practice = *spec;
    let e = &mut practice.essai;
    let drone = e.drone;
    if spec.group == Some(Group::WeakMotor) {
        // Recreate the pre-fault draw from the original sampler, including ordinary mismatch.
        let (_, base, _) = fleets::base_essai(drone, e.graine, 3.0, hz);
        e.physique.facteurs = base.physique.facteurs;
    }
    e.depart = Etat::stationnaire(drone, 3.0, [0.0; 3]);
    e.duree_us = PRACTICE_US;
    e.graine = melanger(e.graine ^ PRACTICE_DOMAIN);
    e.physique.vent = [0.0; 3];
    e.gusts = None;
    e.power = None;
    e.regime_perdu = None;
    e.radio_muette = None;
    e.injecteur = Default::default();
    practice.pilote = Pilote::new(drone, Some(3.0));
    practice.pilote.gaz_bas_us = spec.pilote.gaz_bas_us;
    practice.step_edges = Default::default();
    practice.group = None;
    practice.knock = None;
    practice.late = None;
    practice.descent_window = None;
    practice.battery_limits = None;
    practice
}

#[derive(Default)]
struct Practice {
    flags: u8,
    seed: u64,
    clicks: u64,
    blocked: u64,
    roll: i16,
    pitch: i16,
}

const fn mask(flags: [bool; 5]) -> u8 {
    let [crashed, fell, stopped, impacted, shake] = flags;
    (crashed as u8)
        | (fell as u8) << 1
        | (stopped as u8) << 2
        | (impacted as u8) << 3
        | (shake as u8) << 4
}

macro_rules! metrics {
    ($r:expr) => {{
        let r = &$r;
        (
            [
                r.angle_err_deg,
                r.delay_ms,
                r.halfway_ms,
                r.overshoot_pct,
                r.wobble_rad_s,
                r.motor_act_du_ms,
                r.max_dm,
            ],
            [r.crashed, r.fell, r.stopped_or_cut, r.impacted, r.shake],
        )
    }};
}

fn evaluate<C: Controleur>(
    spec: &FlightSpec,
    hz: u32,
    model: Option<Model>,
    pretrim: bool,
    construct: impl Fn(&FlightSpec) -> C,
) -> (FlightResult, u64, Pilot, Practice, Option<u64>) {
    let mut practice = Practice::default();
    let mut initial = [0; 2];
    if pretrim {
        let calm = practice_flight(spec, hz);
        let ctrl = wrapped(construct(&calm), &calm, hz, Pilot::new(model, [0; 2]));
        let (r, _, ctrl) = sim_eval::run_ctrl_scored(&calm, hz, ctrl);
        practice = Practice {
            flags: mask(metrics!(r).1),
            seed: calm.essai.graine,
            clicks: ctrl.pilot.clicks,
            blocked: ctrl.pilot.blocked,
            roll: ctrl.pilot.trim[0],
            pitch: ctrl.pilot.trim[1],
        };
        if !r.crashed {
            initial = ctrl.pilot.trim;
        }
    }

    let ctrl = wrapped(
        construct(spec),
        spec,
        hz,
        Pilot::new(if pretrim { None } else { model }, initial),
    );
    let (result, samples, ctrl) = sim_eval::run_ctrl_scored(spec, hz, ctrl);
    (result, samples, ctrl.pilot, practice, ctrl.first_stop_us)
}

fn float<const HZ: u32>(spec: &FlightSpec) -> Noyau<HZ> {
    let p = spec.essai.drone;
    let a = spec.essai.depart.angles();
    match spec.battery_limits {
        Some(limits) => Noyau::<HZ>::with_battery(p, a, limits),
        None => Noyau::<HZ>::new(p, a),
    }
    .expect("valid kernel profile")
}

fn evaluate_original(spec: &FlightSpec, hz: u32, kernel: &str) -> original_eval::FlightResult {
    fn run<C: Controleur>(spec: &FlightSpec, hz: u32, ctrl: C) -> original_eval::FlightResult {
        original_eval::run_ctrl_flight(spec, hz, Warm::new(ctrl, spec.essai, hz, true))
    }
    match (kernel, hz) {
        ("fixed", _) => run(
            spec,
            hz,
            original_eval::FixedCtrl::new(spec.essai.drone, hz, spec.battery_limits.is_some()),
        ),
        (_, 1000) => run(spec, hz, float::<1000>(spec)),
        _ => run(spec, hz, float::<2000>(spec)),
    }
}

pub fn run(args: &[String]) {
    let cell: usize = args[0].parse().unwrap();
    let drone = [&GRAND_DRONE, &PETIT_DRONE][cell / 2];
    let hz = [1000, 2000][cell % 2];
    let base = args[1].parse().unwrap();
    let count = args[2].parse().unwrap();
    let stdout = std::io::stdout();
    let mut out = std::io::BufWriter::new(stdout.lock());
    for group in GROUPS_7 {
        for index in 0..count {
            let sampled = FlightSpec::sample(drone, base, group, index, hz);
            for kernel in ["vol", "fixed"] {
                let key = format!(
                    "{}\t{hz}\t{kernel}\t{}\t{index}\t{}",
                    drone.nom,
                    group.name(),
                    sampled.essai.graine
                );
                for calibrated in [false, true] {
                    let mut spec = sampled;
                    if calibrated {
                        spec.essai.capteurs.biais_accel = [0.0; 3];
                    }
                    for (suffix, model, pretrim) in [
                        ("", None, false),
                        ("live_slow", Some(SLOW), false),
                        ("live_nominal", Some(NOMINAL), false),
                        ("live_fast", Some(FAST), false),
                        ("frozen_slow", Some(SLOW), true),
                        ("frozen_nominal", Some(NOMINAL), true),
                        ("frozen_fast", Some(FAST), true),
                    ] {
                        let mode = match (model.is_some(), calibrated) {
                            (false, false) => "B".to_owned(),
                            (false, true) => "A".to_owned(),
                            (true, false) => format!("T_{suffix}"),
                            (true, true) => format!("AT_{suffix}"),
                        };
                        let (result, samples, p, practice, stop) = match (kernel, hz) {
                            ("fixed", _) => evaluate(&spec, hz, model, pretrim, |s| {
                                sim_eval::FixedCtrl::new(drone, hz, s.battery_limits.is_some())
                            }),
                            (_, 1000) => evaluate(&spec, hz, model, pretrim, float::<1000>),
                            _ => evaluate(&spec, hz, model, pretrim, float::<2000>),
                        };
                        if mode == "B" {
                            let original = evaluate_original(&spec, hz, kernel);
                            assert_eq!(format!("{result:?}"), format!("{original:?}"), "{key}");
                            // Sample count and first-stop time are extra instrumented diagnostics.
                            emit(
                                &mut out,
                                &key,
                                "original",
                                metrics!(original),
                                samples,
                                &p,
                                &practice,
                                stop,
                            );
                        }
                        emit(
                            &mut out,
                            &key,
                            &mode,
                            metrics!(result),
                            samples,
                            &p,
                            &practice,
                            stop,
                        );
                    }
                }
            }
        }
    }
    out.flush().unwrap();
}

#[allow(clippy::too_many_arguments)]
fn emit(
    out: &mut impl Write,
    key: &str,
    mode: &str,
    (floats, flags): ([f64; 7], [bool; 5]),
    samples: u64,
    p: &Pilot,
    practice: &Practice,
    stop: Option<u64>,
) {
    write!(out, "{key}\t{mode}").unwrap();
    for x in floats {
        write!(out, "\t{x}").unwrap();
    }
    write!(out, "\t{samples}").unwrap();
    for x in flags {
        write!(out, "\t{}", u8::from(x)).unwrap();
    }
    let stop = stop.map_or(-1, |us| us as i64);
    writeln!(
        out,
        "\t{stop}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}",
        p.clicks,
        p.blocked,
        p.trim[0],
        p.trim[1],
        u8::from(p.saturated),
        p.changed_frames,
        practice.flags,
        practice.seed,
        practice.clicks,
        practice.blocked,
        practice.roll,
        practice.pitch,
    )
    .unwrap();
}
