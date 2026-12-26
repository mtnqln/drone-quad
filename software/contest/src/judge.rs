//! What the searches of issue 278 share: the hard flights as one number, the tuner, the threads.
use crate::{
    fleets::{FlightSpec, Group},
    hard::{checks, clipped_impact, limit_checks, lost_propeller, stable_enough, Check, Setup},
    sim::ControllerKind,
};
use simu::{alea::Alea, params::ParamsDrone};
use std::sync::atomic::{AtomicUsize, Ordering};

pub const TODAY: ControllerKind = ControllerKind::Kernel(Setup::TODAY);

/// Largest value / limit of the hard flights, in two ways:
/// - the motor limits with the flight gains from the first tick: exactly the present tests;
/// - all of them after the takeoff check. Today's gains do not give the same values there as in
///   the present test at 400 Hz. The limit moves by the same amount, never down.
pub struct Judge {
    drone: &'static ParamsDrone,
    more: [Vec<f64>; 2],
}

const HARD_HZ: [u32; 2] = [400, 8000];

impl Judge {
    pub fn new(drone: &'static ParamsDrone) -> Self {
        let test = checks(drone, &TODAY, 400, false, 0);
        Self {
            drone,
            more: HARD_HZ.map(|hz| {
                checks(drone, &TODAY, hz, true, 0)
                    .iter()
                    .map(|c| {
                        let same = test.iter().find(|t| t.name == c.name);
                        (c.value - same.expect("same flight").value).max(0.0)
                    })
                    .collect()
            }),
        }
    }
    pub fn hard(&self, kind: ControllerKind, gusts: u64, rates: usize) -> (f64, String) {
        let mut worst = (0.0, String::new());
        let mut bad = Vec::new();
        let mut add = |c: &Check, limit: f64, how: String| {
            let part = c.value / limit;
            if part >= 1.0 {
                bad.push(format!("{how} {} {part:.2}", c.name));
            }
            if part > worst.0 {
                worst = (part, format!("{how} {}", c.name));
            }
        };
        let first = match kind {
            ControllerKind::Kernel(Setup {
                flight: Some(g), ..
            }) => ControllerKind::Kernel(Setup::from_start(g)),
            ControllerKind::Lab(p, _) => ControllerKind::Lab(p, false),
            other => other,
        };
        for (hz, more) in HARD_HZ.into_iter().zip(&self.more).take(rates) {
            for c in limit_checks(self.drone, &first, hz) {
                add(&c, c.limit, format!("test {hz}"));
            }
            let gusts = if hz == 400 { gusts } else { 0 };
            let now = checks(self.drone, &kind, hz, true, gusts);
            for (i, c) in now.iter().enumerate() {
                add(c, c.limit + more.get(i).unwrap_or(&0.0), format!("{hz}"));
            }
        }
        if (0..4).any(|m| {
            lost_propeller(self.drone, &kind, 400, m, 2_500_000, 604)
                .0
                .is_some()
        }) {
            worst.0 = worst.0.max(2.0);
            bad.push("lost propeller stops".into());
        }
        for hz in &HARD_HZ[..rates] {
            if !stable_enough(self.drone, &kind, *hz) {
                worst.0 = worst.0.max(1.5);
                bad.push(format!("{hz} stability margins"));
            }
            if self.drone.nom == "grand-drone" {
                // The present test wants a fall faster than 4 m/s and a stop.
                let r = clipped_impact(&kind, *hz);
                let part = r
                    .filter(|r| r.zero_output)
                    .map_or(2.0, |r| 4.0 / -r.hardest_landing_m_s);
                if part >= 1.0 {
                    bad.push(format!("{hz} clipped impact {part:.2}"));
                }
                worst.0 = worst.0.max(part);
            }
        }
        if !bad.is_empty() {
            worst.1 = bad.join(", ");
        }
        worst
    }
}

/// Flights after a calm start, with the second stage of gains active.
pub fn fleet(
    drone: &'static ParamsDrone,
    base: u64,
    groups: &[Group],
    n: u64,
    hz: u32,
) -> Vec<FlightSpec> {
    let mut all = FlightSpec::fleet(drone, base, groups, n, hz);
    all.iter_mut().for_each(|s| s.warm = true);
    all
}

/// Loss, score and point.
pub type Tried<const N: usize> = (f64, f64, [f64; N]);

/// Random points, then around the best ones, closer and closer. Gives them in order.
pub fn tune<const N: usize>(
    name: &str,
    budget: usize,
    known: &[[f64; N]],
    loss: impl Fn([f64; N]) -> Tried<N> + Sync,
) -> Vec<Tried<N>> {
    let mut rng = Alea::new(278);
    let mut all: Vec<Tried<N>> = Vec::new();
    while all.len() < budget {
        let share = all.len() as f64 / budget as f64;
        let us: Vec<[f64; N]> = (0..40)
            .map(|i| {
                if share == 0.0 && i < known.len() {
                    known[i]
                } else if share < 0.35 {
                    std::array::from_fn(|_| rng.unite())
                } else {
                    let width = 0.25 * (1.05 - share);
                    let from = all[i % 8].2;
                    std::array::from_fn(|k| {
                        (from[k] + width * rng.entre(-1.0, 1.0)).clamp(0.0, 1.0)
                    })
                }
            })
            .collect();
        all.extend(parallel(&us, |u| loss(*u)));
        all.sort_by(|a, b| a.0.total_cmp(&b.0));
        eprintln!("{name} {} points, best {:.4}", all.len(), all[0].0);
    }
    all
}

/// On 5 threads, in the same order.
pub fn parallel<T: Sync, R: Send>(items: &[T], f: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let next = AtomicUsize::new(0);
    let mut out: Vec<(usize, R)> = std::thread::scope(|s| {
        let run: Vec<_> = (0..5)
            .map(|_| {
                s.spawn(|| {
                    let mut mine = Vec::new();
                    loop {
                        let i = next.fetch_add(1, Ordering::Relaxed);
                        let Some(x) = items.get(i) else { return mine };
                        mine.push((i, f(x)));
                    }
                })
            })
            .collect();
        run.into_iter().flat_map(|t| t.join().unwrap()).collect()
    });
    out.sort_by_key(|(i, _)| *i);
    out.into_iter().map(|(_, r)| r).collect()
}

/// Wrong motor assumptions: name, change of the flight.
pub type Wrong = (&'static str, fn(&mut FlightSpec, u32));
pub const WRONG: [Wrong; 10] = [
    ("thrust 0.5", |s, _| {
        s.essai.physique.poussee_max_moteur *= 0.5
    }),
    ("thrust 0.7", |s, _| {
        s.essai.physique.poussee_max_moteur *= 0.7
    }),
    ("thrust 1.4", |s, _| strong(s, 1.4)),
    ("thrust 2", |s, _| strong(s, 2.0)),
    ("motor lag 0.5", |s, _| s.essai.physique.tau_moteur *= 0.5),
    ("motor lag 1.5", |s, _| s.essai.physique.tau_moteur *= 1.5),
    ("motor lag 2", |s, _| s.essai.physique.tau_moteur *= 2.0),
    ("loop delay +1 ms", |s, hz| {
        s.essai.retard += hz as usize / 1000
    }),
    ("loop delay +2 ms", |s, hz| {
        s.essai.retard += hz as usize / 500
    }),
    ("loop delay +4 ms", |s, hz| {
        s.essai.retard += hz as usize / 250
    }),
];

/// Also lifts the limit of the chassis, or the simulator hides the stronger motor.
fn strong(s: &mut FlightSpec, k: f64) {
    s.essai.physique.poussee_max_moteur *= k;
    s.essai.physique.poussee_max_chassis *= k;
}
