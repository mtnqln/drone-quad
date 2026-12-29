//! Powered motors on the ground, one row per flight (issue 363). `research/ground363.py` runs it
//! once per kernel version (`KERNELS`) on the same seeds.
//! `ground hard N FIRST`: hard healthy flights, stops noted then ignored (`takeoff::fly`).
//! `ground backs N FIRST`: thrown on its back near the ground, stops active.
//! `ground faults N FIRST`: ground takeoffs with a wiring fault, stops active. `GROUND_S`: seconds, 7.
use research::takeoff::{fly, Change, Pins, HZ, REST_US};
use simu::{
    alea::Alea,
    controleur::{Consigne, Controleur, Mesures, Sortie},
    effects::Gusts,
    faults::{run_fault_with, FaultTrial, PlantFault, StickProgram},
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
};

const MS: f64 = 1000. / HZ as f64;

fn batch(first: u64, n: u64, f: impl Fn(u64) -> String + Sync) {
    let threads = 6;
    let f = &f;
    let size = n.div_ceil(threads).max(1);
    let rows: Vec<String> = std::thread::scope(|s| {
        let parts: Vec<_> = (0..n.div_ceil(size))
            .map(|p| {
                s.spawn(move || {
                    (first + p * size..first + n.min((p + 1) * size))
                        .map(f)
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        parts.into_iter().flat_map(|p| p.join().unwrap()).collect()
    });
    for row in rows {
        println!("{row}");
    }
}

/// Columns: reason, stop s, touching at stop, first over s, powered ms over before the stop,
/// same up to 16 s, motor-seconds over before the stop, ended over, guard s, end of the flight s,
/// recovers without the stop.
fn hard(drone: &'static ParamsDrone, int: bool, seed: u64) -> String {
    let mut over = Vec::new();
    let mut end = 0.;
    let f = fly(drone, seed, int, &Change::NONE, |s, o| {
        end = s.t;
        if s.body.touching && s.body.tilt_deg() > 60. && !o.off {
            over.push((s.t, o.motors.iter().sum::<f64>() / 4.));
        }
    });
    let stop = f.stop.map_or(f64::INFINITY, |s| s.t);
    let effort: f64 = over
        .iter()
        .take_while(|x| x.0 < stop)
        .map(|x| x.1 * MS / 1000.)
        .sum();
    format!(
        "{}\t{:.4}\t{}\t{:.4}\t{:.1}\t{:.1}\t{:.5}\t{}\t{:.4}\t{:.4}\t{}",
        f.stop.map_or("-", |s| s.reason),
        f.stop.map_or(-1., |s| s.t),
        f.stop.is_some_and(|s| s.touching) as u8,
        f.wreck.unwrap_or(-1.),
        f64::from(f.powered_ticks) * MS,
        f.at_horizon_ms,
        effort,
        f.ended_over as u8,
        f.guard.unwrap_or(-1.),
        end,
        f.stop.and_then(|s| s.recovers).map_or(-1, i32::from),
    )
}

/// Time with motors on while touching the ground, tilted over 60 degrees.
struct Ground {
    pins: Pins,
    over: bool,
    ms: f64,
}

impl Controleur for Ground {
    fn etat(&mut self, t: u64, e: &Etat) {
        self.over = e.au_sol && e.cos_inclinaison() < 0.5;
        self.pins.etat(t, e);
    }
    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, other: Option<Consigne>) -> Sortie {
        let out = self.pins.pas(m, radio, other);
        if self.over && out.moteurs.iter().any(|x| *x > 0.) {
            self.ms += MS;
        }
        out
    }
}

/// Columns: powered ms over 60 degrees, longest powered ms on its back, cut ms after `from`,
/// reason, highest altitude m.
fn run(t: &FaultTrial, int: bool, zero: f64, from: Option<u64>) -> String {
    let mut g = Ground {
        pins: Pins::new(t.drone, int),
        over: false,
        ms: 0.,
    };
    g.pins.zero = zero;
    let r = run_fault_with(t, HZ, &mut g).unwrap();
    let from = from.unwrap_or(g.pins.raised_us.unwrap_or(REST_US));
    format!(
        "{:.1}\t{:.1}\t{:.1}\t{}\t{:.2}",
        g.ms,
        g.pins.on_back * 1000.,
        r.cut_us
            .map_or(-1., |us| us.saturating_sub(from) as f64 / 1000.),
        g.pins.why().unwrap_or("-"),
        r.max_altitude_m,
    )
}

/// As `takeoff backs`.
fn back(drone: &'static ParamsDrone, int: bool, seed: u64) -> String {
    let mut a = Alea::new(seed ^ 0x6261_636b);
    let turn = |a: &mut Alea| a.entre(12., 31.) * [-1., 1.][a.parmi(2)];
    let mut rate = [0.; 3];
    rate[a.parmi(2)] = turn(&mut a);
    let fault = PlantFault::Impact {
        at_us: 2_500_000,
        duration_us: a.entre(5e3, 40e3) as u64,
        dv_world: [a.entre(-3., 3.), a.entre(-3., 3.), a.entre(-4., 1.)],
        domega_body: rate,
    };
    let mut t = FaultTrial::in_flight(drone, fault, seed);
    t.start.position[2] = a.entre(0.3, 1.5);
    t.duration_us = 6_000_000;
    t.clip_accel = true;
    t.physique.effects.landing = a.parmi(2) == 0;
    let shake = a.entre(0., 3.);
    t.capteurs.amplitude_gyro *= shake;
    t.capteurs.amplitude_accel *= shake;
    run(&t, int, 0., Some(2_500_000))
}

const FAULTS: usize = 9;
const NAMES: [&str; FAULTS] = [
    "yaw reversed",
    "yaw gyro inverted",
    "roll or pitch gyro inverted",
    "two motors swapped",
    "wrong propeller",
    "reversed motor",
    "missing propeller",
    "snagged arm",
    "board turned",
];

/// As `takeoff faults`.
fn takeoff(drone: &'static ParamsDrone, int: bool, which: usize, seed: u64) -> String {
    let m = seed as usize % 4;
    let fault = match which {
        0 => PlantFault::AllYawReversed,
        1 => PlantFault::GyroInverted(2),
        2 => PlantFault::GyroInverted(m % 2),
        3 => PlantFault::SwappedMotors(m, (m + 1) % 4),
        4 => PlantFault::WrongProp(m),
        5 => PlantFault::ReversedMotor(m),
        6 => PlantFault::MissingProp(m),
        7 => PlantFault::BlockedGround { arm: Some(m) },
        _ => PlantFault::BoardYawDeg([90, 180, 270, 90][m]),
    };
    let mut a = Alea::new(seed ^ 0x0074_616b_656f_6666);
    let mut t = FaultTrial::takeoff(drone, fault, seed);
    let s = std::env::var("GROUND_S").map_or(7, |v| v.parse().unwrap());
    t.duration_us = s * 1_000_000;
    let spread = 10_f64.powf(a.entre(-4., -1.3));
    t.physique.facteurs = [(); 4].map(|_| 1. - a.entre(0., spread));
    if a.unite() < 0.3 {
        t.physique.facteurs[a.parmi(4)] *= a.entre(0.65, 1.);
    }
    let shake = a.entre(0., 2.);
    t.capteurs.amplitude_gyro *= shake;
    t.capteurs.amplitude_accel *= shake;
    let gust = a.entre(0., 1.);
    if a.unite() < 0.5 {
        t.gusts = Some(Gusts::STRONG.scaled(gust));
    }
    if a.unite() < 0.5 {
        t.program = StickProgram::SlowTakeoff {
            ramp_us: a.entre(20e3, 3e6) as u64,
            peak: drone.commande_equilibre() * a.entre(1.05, 1.6),
        };
    }
    run(&t, int, a.entre(-0.02, 0.02), None)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [study, n, first] = &args[..] else {
        panic!("usage: ground hard|backs|faults COUNT FIRST_SEED");
    };
    let n: u64 = n.parse().unwrap();
    let first: u64 = first.parse().unwrap();
    assert!(n > 0, "positive flight count required");
    for drone in TOUS {
        for int in [false, true] {
            let cell = format!("{}\t{}", drone.nom, if int { "int" } else { "float" });
            match study.as_str() {
                "hard" => batch(first, n, |s| {
                    format!("{cell}\thealthy\t{s}\t{}", hard(drone, int, s))
                }),
                "backs" => batch(first, n, |s| {
                    format!("{cell}\tthrown\t{s}\t{}", back(drone, int, s))
                }),
                "faults" => {
                    for (i, name) in NAMES.into_iter().enumerate() {
                        batch(first + n * i as u64, n, |s| {
                            format!("{cell}\t{name}\t{s}\t{}", takeoff(drone, int, i, s))
                        });
                    }
                }
                _ => panic!("unknown study"),
            }
        }
    }
}
