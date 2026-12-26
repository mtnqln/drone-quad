//! Commands of the honest lost propeller study (issue 264), see `research/README.md`.
use controle::safety::CutReason;
use research::bench::parallel_map;
use research::lostprop::{
    board::{SpinSet, WatchSet},
    flight::{fly, fly_traced, Case, Luck, Outcome, Policy, Without, PHASES},
    healthy::healthy,
    plant::{Body, Fault},
    settings::spin_set,
};
use simu::{
    alea::Alea,
    controleur::{Consigne, Controleur, Mesures, Mode, Noyau, Sortie},
    effects::{Gusts, Power},
    faults::{run_fault_with, FaultTrial, PlantFault},
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
};

/// The present kernel, and what the drone did when it stopped the motors.
struct Watched<const F: u32> {
    kernel: Noyau<F>,
    now: Etat,
    at_us: u64,
    stop: Option<(u64, Etat)>,
    /// 1.5 s after the loss, when the test of issue 223 stopped.
    early: Option<Etat>,
    loss_us: u64,
}

impl<const F: u32> Controleur for Watched<F> {
    fn etat(&mut self, t_us: u64, e: &Etat) {
        (self.now, self.at_us) = (*e, t_us);
        if t_us >= self.loss_us + 1_500_000 {
            self.early.get_or_insert(*e);
        }
    }
    fn tension(&mut self, v: Option<f64>) {
        self.kernel.tension(v);
    }
    fn pas(&mut self, m: &Mesures, r: Option<Consigne>, a: Option<Consigne>) -> Sortie {
        let s = self.kernel.pas(m, r, a);
        if s.mode == Mode::Arret && self.stop.is_none() {
            self.stop = Some((self.at_us, self.now));
        }
        s
    }
    fn cut_reason(&self) -> Option<CutReason> {
        self.kernel.cut_reason()
    }
}

fn replay_one<const F: u32>(drone: &'static ParamsDrone, height: f64, at_us: u64, hard: bool) {
    for motor in [0, 1] {
        let fault = PlantFault::MidAirPropLoss { motor, at_us };
        let mut t = FaultTrial::in_flight(drone, fault, 604);
        t.start = Etat::stationnaire(drone, height, [0.; 3]);
        t.duration_us = 8_000_000;
        if hard {
            t.gusts = Some(Gusts::STRONG);
            t.power = Some(Power::severe(0.6));
        }
        let mut k = Watched::<F> {
            kernel: Noyau::new(drone, [0.; 3]).unwrap(),
            now: t.start,
            at_us: 0,
            stop: None,
            early: None,
            loss_us: at_us,
        };
        let r = run_fault_with(&t, F, &mut k).unwrap();
        let end = match k.stop {
            None => format!("flies to the end, z {:.1} m", r.end.position[2]),
            Some((us, e)) => format!(
                "{} after {:.0} ms at z {:.1} m, spin {:.0} rad/s",
                r.cut_reason
                    .map_or("gyro limit".into(), |c| format!("{c:?}")),
                (us - at_us) as f64 * 1e-3,
                e.position[2],
                e.omega[2].abs(),
            ),
        };
        let early = k.early.unwrap();
        println!(
            "{:<11} {F:>4} Hz {height:>3} m, loss {:.1} s, {}, M{}: {end}; at 1.5 s: z {:.2} m, {:.1} m/s, tilt {:.1} deg",
            drone.nom,
            at_us as f64 * 1e-6,
            if hard { "gusts" } else { "calm " },
            motor + 1,
            early.position[2],
            early.vitesse[2],
            early.cos_inclinaison().clamp(-1., 1.).acos().to_degrees(),
        );
    }
}

/// Why the present kernel cuts, or not, after a lost propeller.
fn replay() {
    for drone in TOUS {
        for at_us in [1_000_000, 2_500_000] {
            for height in [2.5, 4., 20.] {
                for hard in [false, true] {
                    replay_one::<400>(drone, height, at_us, hard);
                    replay_one::<2000>(drone, height, at_us, hard);
                    replay_one::<8000>(drone, height, at_us, hard);
                }
            }
        }
    }
}

const START: SpinSet = SpinSet {
    tilt: 0.3,
    turn: 0.0005,
    brake_from: 10.,
    brake_full: 25.,
    brake: 0.4,
    sink: 0.05,
    sink_more: 0.005,
    hold: 2.,
    memory_s: 1.5,
    extra: 0.5,
    fade_s: 2.,
    longest_s: 15.,
};

fn trace(args: &[String]) {
    let n = |i: usize, d: f64| args.get(i).and_then(|a| a.parse().ok()).unwrap_or(d);
    let drone = TOUS[n(0, 0.) as usize];
    let seed = n(1, 1.) as u64;
    let policy = [
        Policy::Kernel,
        Policy::Cut,
        Policy::First,
        Policy::New(spin_set(drone)),
    ][n(2, 3.) as usize];
    let case = Case {
        drone,
        height: n(3, 4.),
        phase: PHASES[n(4, 0.) as usize],
        fault: if n(5, 0.) == 1. {
            Fault::Stops(0.3)
        } else {
            Fault::Propeller
        },
        policy,
        watch: WatchSet::CHOSEN,
        speeds: true,
        without: Without::Nothing,
    };
    let mut next = -0.05;
    let out = fly_traced::<2000>(&case, seed, |t, b, w| {
        if t >= next {
            next += if t < 0.3 { 0.01 } else { 0.1 };
            println!(
                "{t:.3} z {:.2} v {:.2} tilt {:.0} w {:.1} {:.1} {:.1} s {:.2?} k {:.2?} found {:?} climb {:.2}",
                b.position[2], b.speed[2], b.tilt_deg(), b.omega[0], b.omega[1], b.omega[2],
                b.spin2, w.watch.effectiveness(), w.found(), w.climb
            );
        }
    });
    println!("{:#?}", Luck::draw(drone, seed).top_spin);
    println!("{out:#?}");
}

fn mean(v: &[f64]) -> f64 {
    v.iter().sum::<f64>() / v.len().max(1) as f64
}

/// Mean, and the value that 95 % of the flights do not pass.
fn spread(v: impl Iterator<Item = f64>) -> String {
    let mut v: Vec<f64> = v.collect();
    v.sort_by(f64::total_cmp);
    let high = v.get((v.len() * 95 / 100).min(v.len().max(1) - 1));
    format!("{:5.1}/{:5.1}", mean(&v), high.copied().unwrap_or(f64::NAN))
}

fn line(name: &str, o: &[Outcome]) {
    let down: Vec<&Outcome> = o.iter().filter(|x| x.landed).collect();
    let count = |f: &dyn Fn(&Outcome) -> bool| o.iter().filter(|x| f(x)).count();
    println!(
        "{name:<34} n {:>4} no landing {:>2} | J {} | down {} along {} | tilt {} | drift {} | s {} | props {} low {} after {} | spin {} clip {:>3} | found {:>4} right {:>4} ms {} | kernel stop {}",
        o.len(),
        count(&|x| !x.landed),
        spread(down.iter().map(|x| x.energy + x.turning_j)),
        spread(down.iter().map(|x| x.down)),
        spread(down.iter().map(|x| x.along)),
        spread(down.iter().map(|x| x.tilt)),
        spread(o.iter().map(|x| x.drift)),
        spread(down.iter().map(|x| x.time)),
        spread(down.iter().map(|x| x.blades * 100.)),
        spread(down.iter().map(|x| x.low_s)),
        spread(down.iter().map(|x| x.after_s)),
        spread(o.iter().map(|x| x.top_spin)),
        count(&|x| x.clipped),
        count(&|x| x.found_ms.is_some()),
        count(&|x| x.right),
        spread(o.iter().filter_map(|x| x.found_ms)),
        count(&|x| x.kernel_stop),
    );
}

fn ablate(args: &[String]) {
    let n: u64 = args.first().and_then(|a| a.parse().ok()).unwrap_or(200);
    let seeds: Vec<u64> = (30_000..30_000 + n).collect();
    use Without::*;
    for drone in TOUS {
        for without in [
            Nothing,
            Air,
            Battery,
            ModelError,
            LinkError,
            SensorPlace,
            SensorZero,
            Vibration,
            FastSpin,
            UnevenMotors,
        ] {
            let o = parallel_map(&seeds, |s| {
                let case = Case {
                    drone,
                    height: 8.,
                    phase: PHASES[(s % 4) as usize],
                    fault: Fault::Propeller,
                    policy: Policy::New(spin_set(drone)),
                    watch: WatchSet::CHOSEN,
                    speeds: true,
                    without,
                };
                fly::<2000>(&case, s)
            });
            line(&format!("{} no {without:?}", &drone.nom[..5]), &o);
            for (s, x) in seeds.iter().zip(&o) {
                let bad = x.energy > 0.7 * drone.poids_n() * 8.;
                if without == Nothing && (bad || x.found_ms.is_none()) {
                    println!(
                        "  hard: seed {s} {:?} {:?} {:?} {:.0} J tilt {:.0}, stopped before contact {:?}",
                        PHASES[(s % 4) as usize],
                        x.why,
                        x.found_ms,
                        x.energy,
                        x.tilt,
                        x.blades < 0.1,
                    );
                }
            }
        }
    }
}

fn quiet(args: &[String]) {
    let n = |i: usize, d: u64| args.get(i).and_then(|a| a.parse().ok()).unwrap_or(d);
    let (count, first, speeds) = (n(0, 1000), n(1, 40_000), n(2, 1) == 1);
    let detector = if n(3, 0) == 1 {
        Policy::First
    } else {
        Policy::Kernel
    };
    let seeds: Vec<u64> = (first..first + count).collect();
    for drone in TOUS {
        let o = parallel_map(&seeds, |s| {
            healthy::<2000>(drone, s, WatchSet::CHOSEN, speeds, detector)
        });
        let alarms: Vec<_> = seeds
            .iter()
            .zip(&o)
            .filter_map(|(s, h)| h.alarm.map(|a| (s, a)))
            .collect();
        let mut low: Vec<f64> = o.iter().map(|h| h.lowest).collect();
        low.sort_by(f64::total_cmp);
        let mut long: Vec<f64> = o.iter().map(|h| h.longest).collect();
        long.sort_by(f64::total_cmp);
        println!(
            "{}: {} flights, {:.1} h, kernel stops {}, false alarms {}, lowest thrust learned: 1 % {:.2}, half {:.2}; longest suspicion ms: 90 % {:.0} 99 % {:.0}",
            drone.nom,
            o.len(),
            o.iter().map(|h| h.seconds).sum::<f64>() / 3600.,
            o.iter().filter(|h| h.kernel_stop.is_some()).count(),
            alarms.len(),
            low[low.len() / 100],
            low[low.len() / 2],
            long[long.len() * 9 / 10] * 1e3,
            long[long.len() * 99 / 100] * 1e3,
        );
        let mut why = std::collections::BTreeMap::new();
        for stop in o.iter().filter_map(|h| h.kernel_stop) {
            *why.entry(format!("{stop:?}")).or_insert(0) += 1;
        }
        println!("  {why:?}");
        for a in alarms.iter().take(12) {
            println!("  {a:?}");
        }
    }
}

/// False alarms against the speed and the use of the detection, for several settings.
fn sweep(args: &[String]) {
    let n = |i: usize, d: u64| args.get(i).and_then(|a| a.parse().ok()).unwrap_or(d);
    let quiet: Vec<u64> = (50_000..50_000 + n(0, 1000)).collect();
    let falls: Vec<u64> = (60_000..60_000 + n(1, 200)).collect();
    let c = WatchSet::CHOSEN;
    let mut sets = vec![c];
    for (confirm_s, falling) in [(0.05, 3.), (0.06, 3.), (0.05, 4.)] {
        sets.push(WatchSet {
            confirm_s,
            falling,
            ..c
        });
    }
    for set in sets {
        print!(
            "confirm {:.3} lost {:.2} rest {:.2} smooth {:.3} stop {:.2} {:.3} falling {:.1}",
            set.confirm_s,
            set.lost,
            set.rest,
            set.smooth_s,
            set.stopped,
            set.stopped_s,
            set.falling
        );
        for drone in TOUS {
            let h = parallel_map(&quiet, |s| {
                healthy::<2000>(drone, s, set, true, Policy::Kernel)
            });
            print!(
                " | {} false {:>3}",
                &drone.nom[..5],
                h.iter().filter(|h| h.alarm.is_some()).count()
            );
            for fault in [Fault::Propeller, Fault::Broken(0.35), Fault::Stops(0.3)] {
                let o = parallel_map(&falls, |s| {
                    let case = Case {
                        drone,
                        height: 4.,
                        phase: PHASES[(s % 4) as usize],
                        fault,
                        policy: Policy::New(spin_set(drone)),
                        watch: set,
                        speeds: true,
                        without: Without::Nothing,
                    };
                    fly::<2000>(&case, s)
                });
                let mut ms: Vec<f64> = o.iter().filter_map(|x| x.found_ms).collect();
                ms.sort_by(f64::total_cmp);
                let j: Vec<f64> = o.iter().map(|x| x.energy + x.turning_j).collect();
                print!(
                    "; {} J {:.1} found {} {:.0} ms",
                    match fault {
                        Fault::Propeller => "lost",
                        Fault::Broken(_) => "broken",
                        _ => "stops",
                    },
                    mean(&j),
                    ms.len(),
                    ms.get(ms.len() / 2).copied().unwrap_or(0.)
                );
            }
        }
        println!();
    }
}

fn policies(p: &ParamsDrone) -> [(&'static str, Policy); 4] {
    [
        ("kernel", Policy::Kernel),
        ("cut", Policy::Cut),
        ("first", Policy::First),
        ("new", Policy::New(spin_set(p))),
    ]
}

fn look(args: &[String]) {
    let n: u64 = args.first().and_then(|a| a.parse().ok()).unwrap_or(40);
    let seeds: Vec<u64> = (10_000..10_000 + n).collect();
    for drone in TOUS {
        for fault in [
            Fault::Propeller,
            Fault::Broken(0.35),
            Fault::Stops(0.01),
            Fault::Stops(0.3),
            Fault::Reset,
        ] {
            for height in [1., 2., 4., 8., 15.] {
                for (name, policy) in policies(drone) {
                    let o = parallel_map(&seeds, |s| {
                        let case = Case {
                            drone,
                            height,
                            phase: PHASES[(s % 4) as usize],
                            fault,
                            policy,
                            watch: WatchSet::CHOSEN,
                            speeds: true,
                            without: Without::Nothing,
                        };
                        fly::<2000>(&case, s)
                    });
                    line(
                        &format!("{} {fault:?} {height} {name}", &drone.nom[..5]),
                        &o,
                    );
                }
            }
        }
    }
}

/// One number to compare settings: energy at impact compared with a free fall from the same
/// height, and a heavy price for a flight that goes far or does not land.
fn price(p: &ParamsDrone, height: f64, o: &Outcome) -> f64 {
    let fall = p.masse_totale_kg * 9.81 * height;
    let energy = (o.energy + o.turning_j) / fall;
    energy.min(3.) + (o.drift / 40.) + if o.landed { 0. } else { 5. }
}

fn tune(args: &[String]) {
    let n = |i: usize, d: u64| args.get(i).and_then(|a| a.parse().ok()).unwrap_or(d);
    let drone = TOUS[n(0, 0) as usize];
    let rounds = n(1, 100);
    let seeds: Vec<u64> = (20_000..20_000 + n(2, 60)).collect();
    let score = |set: SpinSet| {
        let v = parallel_map(&seeds, |s| {
            let height = [2., 4., 8., 15.][(s / 4 % 4) as usize];
            let case = Case {
                drone,
                height,
                phase: PHASES[(s % 4) as usize],
                fault: Fault::Propeller,
                policy: Policy::New(set),
                watch: WatchSet::CHOSEN,
                speeds: true,
                without: Without::Nothing,
            };
            price(drone, height, &fly::<2000>(&case, s))
        });
        mean(&v)
    };
    let mut best = (score(START), START);
    println!("{:.4} {:?}", best.0, best.1);
    let mut a = Alea::new(n(3, 7));
    for round in 0..rounds {
        let mut t = best.1;
        let wide = if round < rounds / 2 { 0.6 } else { 0.25 };
        let mut turn = |x: &mut f32| {
            if a.unite() < 0.4 {
                *x *= a.entre(-wide, wide).exp() as f32;
            }
        };
        for x in [
            &mut t.tilt,
            &mut t.turn,
            &mut t.brake_from,
            &mut t.brake_full,
            &mut t.brake,
            &mut t.sink,
            &mut t.hold,
            &mut t.memory_s,
            &mut t.extra,
            &mut t.fade_s,
        ] {
            turn(x);
        }
        t.brake = t.brake.min(0.5);
        t.brake_full = t.brake_full.max(t.brake_from + 2.);
        let v = score(t);
        if v < best.0 {
            best = (v, t);
            println!("{round} {:.4} {:?}", best.0, best.1);
        }
    }
}

/// Does the descent climb away? Many flights.
fn high(args: &[String]) {
    let n: u64 = args.first().and_then(|a| a.parse().ok()).unwrap_or(1000);
    let seeds: Vec<u64> = (110_000..110_000 + n).collect();
    for drone in TOUS {
        let set = spin_set(drone);
        print!("{}", &drone.nom[..5]);
        for (fault, height) in [
            (Fault::Propeller, 4.),
            (Fault::Propeller, 15.),
            (Fault::Stops(0.3), 15.),
        ] {
            let o = parallel_map(&seeds, |s| {
                let case = Case {
                    drone,
                    height,
                    phase: PHASES[(s % 4) as usize],
                    fault,
                    policy: Policy::New(set),
                    watch: WatchSet::CHOSEN,
                    speeds: true,
                    without: Without::Nothing,
                };
                let mut top = 0_f64;
                let o = fly_traced::<2000>(&case, s, |t, b, _| {
                    if t > 0. {
                        top = top.max(b.position[2] - height);
                    }
                });
                (o.energy + o.turning_j, top)
            });
            let mut tops: Vec<f64> = o.iter().map(|x| x.1).collect();
            tops.sort_by(f64::total_cmp);
            print!(
                " | J {} over 3 m {} over 10 m {} most {:.1}",
                spread(o.iter().map(|x| x.0)),
                tops.iter().filter(|t| **t > 3.).count(),
                tops.iter().filter(|t| **t > 10.).count(),
                tops[tops.len() - 1]
            );
        }
        println!();
    }
}

/// Mean of `a / b` over flights with the same seed, with its 95 % interval (1000 resamplings).
fn ratio(a: &[f64], b: &[f64]) -> [f64; 3] {
    let mut r = Alea::new(1);
    let mut all: Vec<f64> = (0..1000)
        .map(|_| {
            let (mut x, mut y) = (0., 0.);
            for _ in 0..a.len() {
                let i = r.parmi(a.len());
                x += a[i];
                y += b[i];
            }
            x / y
        })
        .collect();
    all.sort_by(f64::total_cmp);
    [mean(a) / mean(b), all[25], all[974]]
}

/// The final flights: fixed settings, seeds used once. The rule is in `research/README.md`.
fn last(args: &[String]) {
    let n = |i: usize, d: u64| args.get(i).and_then(|a| a.parse().ok()).unwrap_or(d);
    let (first, count, quiet_first, quiet_count) =
        (n(0, 920_000), n(1, 300), n(2, 930_000), n(3, 10_000));
    let seeds: Vec<u64> = (first..first + count).collect();
    let fly_all = |drone, height, fault, policy, fast: bool| {
        parallel_map(&seeds, |s| {
            let case = Case {
                drone,
                height,
                phase: PHASES[(s % 4) as usize],
                fault,
                policy,
                watch: WatchSet::CHOSEN,
                speeds: true,
                without: Without::Nothing,
            };
            let mut top = 0_f64;
            let mut seen = |t: f64, b: &Body| {
                if t > 0. && !b.touching {
                    top = top.max(b.position[2] - height);
                }
            };
            let o = if fast {
                fly_traced::<8000>(&case, s, |t, b, _| seen(t, b))
            } else {
                fly_traced::<2000>(&case, s, |t, b, _| seen(t, b))
            };
            (o, top)
        })
    };
    let joules = |o: &[(Outcome, f64)]| -> Vec<f64> {
        o.iter().map(|(x, _)| x.energy + x.turning_j).collect()
    };
    println!("| Drone | Fault | Height m | Policy | Energy J, mean / 95 % | Over 15 J | Down m/s | Drift m, mean / 95 % | Propellers at contact | Low and turning s | Top spin | Found, right | ms, half / 95 % |");
    println!("|---|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|");
    let row = |drone: &ParamsDrone, fault: &str, height: f64, name: &str, o: &[(Outcome, f64)]| {
        let j = joules(o);
        let col =
            |f: &dyn Fn(&Outcome) -> f64| mean(&o.iter().map(|(x, _)| f(x)).collect::<Vec<_>>());
        let mut ms: Vec<f64> = o.iter().filter_map(|(x, _)| x.found_ms).collect();
        ms.sort_by(f64::total_cmp);
        let at = |k: usize| ms.get(ms.len() * k / 100).copied().unwrap_or(f64::NAN);
        println!(
            "| {} | {fault} | {height} | {name} | {} | {:.0} % | {:.1} | {} | {:.0} % | {:.1} | {:.0} | {}, {} | {:.0} / {:.0} |",
            &drone.nom[..5],
            spread(j.iter().copied()).replace('/', " / "),
            100. * j.iter().filter(|j| **j > 15.).count() as f64 / j.len() as f64,
            col(&|x| x.down),
            spread(o.iter().map(|(x, _)| x.drift)).replace('/', " / "),
            100. * col(&|x| x.blades),
            col(&|x| x.low_s),
            o.iter().map(|(x, _)| x.top_spin).fold(0., f64::max),
            ms.len(),
            o.iter().filter(|(x, _)| x.right).count(),
            at(50),
            at(95),
        );
        if o.iter().any(|(x, _)| !x.landed) {
            println!(
                "did not land: {}",
                o.iter().filter(|(x, _)| !x.landed).count()
            );
        }
    };
    let mut notes = vec![];
    for drone in TOUS {
        for (what, fault) in [
            ("lost propeller", Fault::Propeller),
            ("35 % of a propeller left", Fault::Broken(0.35)),
            ("stops at once", Fault::Stops(0.01)),
            ("stops in 0.3 s", Fault::Stops(0.3)),
            ("ESC resets 0.3 s", Fault::Reset),
        ] {
            for height in [1., 2., 4., 8., 15.] {
                let mut all = vec![];
                for (name, policy) in policies(drone) {
                    let o = fly_all(drone, height, fault, policy, false);
                    row(drone, what, height, name, &o);
                    all.push(o);
                }
                let [kernel, cut, _, new] = [0, 1, 2, 3].map(|i| joules(&all[i]));
                let (c, k) = (ratio(&new, &cut), ratio(&new, &kernel));
                let count =
                    |f: &dyn Fn(&(Outcome, f64)) -> bool| all[3].iter().filter(|x| f(x)).count();
                notes.push(format!(
                    "{} {what} {height} m: new/cut {:.2} [{:.2}, {:.2}], new/kernel {:.2} [{:.2}, {:.2}], not landed {}, over the ordinary fall energy {}, higher than 3 m above the start {}, than 10 m {} (most {:.1} m), kernel stopped first {}",
                    &drone.nom[..5], c[0], c[1], c[2], k[0], k[1], k[2],
                    count(&|x| !x.0.landed),
                    new.iter().filter(|j| **j > drone.poids_n() * height * 1.1).count(),
                    count(&|x| x.1 > 3.),
                    count(&|x| x.1 > 10.),
                    all[3].iter().map(|x| x.1).fold(0., f64::max),
                    count(&|x| x.0.kernel_stop),
                ));
            }
        }
        for (name, policy) in policies(drone) {
            let o = fly_all(drone, 8., Fault::TwoOpposite, policy, false);
            row(drone, "two opposite motors", 8., name, &o);
        }
        for (name, policy) in policies(drone) {
            let o = fly_all(drone, 4., Fault::Propeller, policy, true);
            row(drone, "lost propeller, 8 kHz", 4., name, &o);
        }
    }
    println!();
    for n in notes {
        println!("{n}");
    }
    for (name, count, first_study) in [
        ("new detector", quiet_count, "0"),
        ("first study", 1000.min(quiet_count), "1"),
    ] {
        println!("Healthy flights, {name}");
        quiet(&[
            count.to_string(),
            quiet_first.to_string(),
            "1".into(),
            first_study.into(),
        ]);
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(2).collect();
    match std::env::args().nth(1).as_deref() {
        Some("replay") => replay(),
        Some("look") => look(&args),
        Some("tune") => tune(&args),
        Some("ablate") => ablate(&args),
        Some("quiet") => quiet(&args),
        Some("sweep") => sweep(&args),
        Some("trace") => trace(&args),
        Some("high") => high(&args),
        Some("final") => last(&args),
        _ => eprintln!("usage: lostprop replay|look|tune|ablate|quiet|sweep|trace|high|final"),
    }
}
