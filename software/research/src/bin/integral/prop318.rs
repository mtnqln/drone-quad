//! Issue 318. Observe #313 trials without changing any input to the controller.
use super::*;

fn energy(d: &ParamsDrone, e: Etat) -> f64 {
    0.5 * (0..3)
        .map(|i| d.masse_totale_kg * e.vitesse[i].powi(2) + d.inertie_kg_m2[i] * e.omega[i].powi(2))
        .sum::<f64>()
}

struct Recorder<C> {
    inner: C,
    at: u64,
    now: Etat,
    contact: Option<(u64, Etat)>,
    trace: bool,
}

impl<C: Controleur> Controleur for Recorder<C> {
    fn etat(&mut self, us: u64, e: &Etat) {
        if e.au_sol && !self.now.au_sol {
            self.contact.get_or_insert((us - self.at, self.now));
        }
        self.now = *e;
        self.inner.etat(us, e);
    }
    fn tension(&mut self, v: Option<f64>) {
        self.inner.tension(v);
    }
    fn pas(&mut self, m: &SimMesures, r: Option<Consigne>, a: Option<Consigne>) -> Sortie {
        let s = self.inner.pas(m, r, a);
        if self.trace && m.temps_us >= self.at {
            let us = m.temps_us - self.at;
            let e = self.now;
            let tilt = e.cos_inclinaison().clamp(-1., 1.).acos().to_degrees();
            eprintln!(
                "{us} {:.3} {:.3} {tilt:.2} {:.3?} {:.3?} {:.3?} {:.2} {:?}",
                e.position[2], e.vitesse[2], s.angles, m.gyro, s.moteurs, m.accel[2], s.mode
            );
        }
        s
    }
}

// Stop scoring ends at the original 1.5 s. Keep simulating for impact only.
fn loss(t: &FaultTrial, hz: u32, ctrl: impl Controleur, name: &str, trace: bool) {
    let PlantFault::MidAirPropLoss { at_us, motor } = t.fault else {
        unreachable!()
    };
    let mut c = Recorder {
        inner: ctrl,
        at: at_us,
        now: t.start,
        contact: None,
        trace,
    };
    let mut extended = *t;
    extended.duration_us = at_us + 10_000_000;
    let r = run_fault_with(&extended, hz, &mut c).unwrap();
    assert!(!r.motors_after_cut && r.stayed_cut_while_on);
    let cut = r
        .cut_us
        .map_or(-1, |us| us.checked_sub(at_us).unwrap() as i64);
    let scored = if cut < 1_500_000 { cut } else { -1 };
    let (ground, e) = c.contact.unwrap_or((0, r.end));
    let joules = if ground == 0 { -1. } else { energy(t.drone, e) };
    let case = if t.start.position[2] == 1. {
        "low_loss"
    } else {
        "lost_prop"
    };
    println!(
        "{hz} {} {case} 0 {name} {} {scored} {} {ground} {cut} {at_us} {motor} {:.3} {:.3} {:.3}",
        t.drone.nom,
        t.seed,
        joules,
        e.vitesse[2],
        e.omega[2],
        e.cos_inclinaison().clamp(-1., 1.).acos().to_degrees()
    );
}

fn batch<const H: u32>(d: &'static ParamsDrone, mode: &str, base: u64, start: u64, n: u64) {
    for i in start..start + n {
        let seed = base.checked_add(i).unwrap();
        match mode {
            "loss" | "low" | "trace" => {
                let (mut t, _) = trial(d, Case::Loss, seed);
                if mode == "low" {
                    t.start.position[2] = 1.;
                }
                loss(
                    &t,
                    H,
                    simu::controleur::Noyau::<H>::new(d, t.start.angles()).unwrap(),
                    "vol",
                    mode == "trace",
                );
                loss(
                    &t,
                    H,
                    sim_eval::FixedCtrl::new(d, H, false),
                    "fixed",
                    mode == "trace",
                );
            }
            "short" | "healthy" | "ramps" => {
                let mut cases = Vec::new();
                if mode == "short" {
                    cases.push(("lost_prop", Case::Loss));
                } else if mode == "healthy" {
                    cases.push(("healthy", Case::Healthy));
                } else {
                    for ramp in [1_500_000, 3_000_000, 5_000_000] {
                        for (name, f) in [
                            ("wrong_prop", PlantFault::WrongProp(0)),
                            ("missing_prop", PlantFault::MissingProp(0)),
                            ("healthy", PlantFault::None),
                        ] {
                            cases.push((name, Case::Slow(f, ramp)));
                        }
                    }
                }
                for (name, case) in cases {
                    let (t, ramp) = trial(d, case, seed);
                    for (k, r) in ["vol", "fixed"].into_iter().zip(both::<H>(&t)) {
                        assert!(!r.motors_after_cut && r.stayed_cut_while_on);
                        let time = r
                            .time_to_cut_ms
                            .map_or(-1, |ms| (ms * 1000.).round() as i64);
                        println!("{H} {} {name} {} {k} {seed} {time}", d.nom, ramp / 1000);
                    }
                }
            }
            "impact" => {
                // Same draws as wild_takeoff::a_knock_in_flight_is_never_cut,
                // nominal effects, unclipped. Keep going after the first failure.
                let mut rng = simu::alea::Alea::new(77 + seed);
                let scale = rng.entre(0.1, 1.);
                let fault = PlantFault::Impact {
                    at_us: 2_000_000,
                    dv_world: [4., 4., 2.].map(|v| rng.entre(-v, v) * scale),
                    domega_body: [22., 22., 8.].map(|v| rng.entre(-v, v) * scale),
                    duration_us: rng.entre(10e3, 50e3) as u64,
                };
                let mut t = FaultTrial::in_flight(d, fault, seed);
                t.start = Etat::stationnaire(d, 20., [0.; 3]);
                t.duration_us = 3_500_000;
                for (k, r) in ["vol", "fixed"].into_iter().zip(both::<H>(&t)) {
                    let time = r.cut_us.map_or(-1, |us| us as i64);
                    println!("{H} {} impact 0 {k} {seed} {time}", d.nom);
                }
            }
            "fleet" => {
                let groups = GROUPS_7.map(|g| (g.name(), FlightSpec::sample(d, base, g, i, H)));
                let attacks = Attack::ALL.map(|a| (a.name(), FlightSpec::attack(d, base, a, i, H)));
                for (name, spec) in groups.into_iter().chain(attacks) {
                    for (k, r) in [
                        ("vol", run_vol_real::<H>(&spec)),
                        ("fixed", run_fixed_real(&spec, H)),
                    ] {
                        let stop = if r.stopped_or_cut { 1 } else { -1 };
                        println!("{H} {} {name} 0 {k} {i} {stop}", d.nom);
                    }
                }
            }
            _ => panic!("expected short, loss, low, trace, healthy, ramps, impact or fleet"),
        }
    }
}

pub(crate) fn run(args: &[String]) {
    assert_eq!(args.len(), 6, "MODE grand|petit HZ BASE START COUNT");
    let d = match args[1].as_str() {
        "grand" => &GRAND_DRONE,
        "petit" => &PETIT_DRONE,
        _ => panic!("unknown drone"),
    };
    let [base, start, n] = [3, 4, 5].map(|i| args[i].parse::<u64>().unwrap());
    assert!(n > 0);
    match args[2].as_str() {
        "1000" => batch::<1000>(d, &args[0], base, start, n),
        "2000" => batch::<2000>(d, &args[0], base, start, n),
        _ => panic!("expected 1000 or 2000 Hz"),
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn kinetic_includes_drift_and_rotation() {
        let d = &PETIT_DRONE;
        let mut e = Etat::stationnaire(d, 1., [0.; 3]);
        e.vitesse = [3., 0., -4.];
        e.omega = [0., 2., 0.];
        assert!((energy(d, e) - 12.5 * d.masse_totale_kg - 2. * d.inertie_kg_m2[1]).abs() < 1e-10);
    }
}
