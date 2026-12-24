//! Weak-battery flights in gusts for both drones at 400 and 8000 Hz.
//! Compares BEFORE (no battery monitor) and AFTER (warning + gradual throttle limit).
use controle::battery::{BatteryFault, BatteryLevel, BatteryLimits};
use simu::{
    boucle::{simuler, Essai},
    campagne::{observer, Bilan},
    controleur::{Consigne, Controleur, Mesures, Mode, Noyau, Sortie},
    effects::{Gusts, Power},
    modele::Etat,
    params::ParamsDrone,
    params_generes::{GRAND_DRONE, PETIT_DRONE, TOUS},
    pilote::Pilote,
    study::trim,
};

const RATES: &[u32] = if cfg!(debug_assertions) {
    &[400]
} else {
    &[400, 8000]
};

fn limits_for(drone: &ParamsDrone) -> BatteryLimits {
    if drone.nom == "grand-drone" {
        BatteryLimits::GRAND_DRONE
    } else {
        BatteryLimits::PETIT_DRONE
    }
}

/// Aggressive / climbing pilot that wants to climb to 10 m, unless it sees a battery warning
/// (or feels the throttle limit), in which case it descends smoothly at 0.5 m/s and lands.
struct MissionPilot<const F: u32> {
    kernel: Noyau<F>,
    react_to_warning: bool,
    landing: bool,
    target_z: f64,
    z: f64,
    vz: f64,
    on_ground: bool,
    trim: f64,
    saw_warning: bool,
    saw_limit: bool,
    min_cap: f32,
}

impl<const F: u32> MissionPilot<F> {
    fn new(drone: &'static ParamsDrone, with_battery: bool, react_to_warning: bool) -> Self {
        let kernel = if with_battery {
            Noyau::<F>::with_battery(drone, [0.0; 3], limits_for(drone)).unwrap()
        } else {
            Noyau::<F>::new(drone, [0.0; 3]).unwrap()
        };
        Self {
            kernel,
            react_to_warning,
            landing: false,
            target_z: 10.0,
            z: 2.0,
            vz: 0.0,
            on_ground: false,
            trim: Power::weak(0.8).command_for(drone.commande_equilibre()),
            saw_warning: false,
            saw_limit: false,
            min_cap: 1.0,
        }
    }
}

impl<const F: u32> Controleur for MissionPilot<F> {
    fn etat(&mut self, _t_us: u64, e: &Etat) {
        self.z = e.position[2];
        self.vz = e.vitesse[2];
        self.on_ground = e.au_sol;
    }

    fn tension(&mut self, v: Option<f64>) {
        self.kernel.tension(v);
    }

    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let st = self.kernel.battery();
        if st.level == BatteryLevel::Warning {
            self.saw_warning = true;
        }
        if st.level == BatteryLevel::Limited {
            self.saw_limit = true;
        }
        self.min_cap = self.min_cap.min(st.throttle_cap);

        if self.react_to_warning
            && matches!(st.level, BatteryLevel::Warning | BatteryLevel::Limited)
        {
            self.landing = true;
        }

        let dt = 1.0 / f64::from(F);
        let radio = radio.map(|mut r| {
            if m.temps_us < 20_000 {
                r.gaz = 0.02;
                return r;
            }
            if self.landing {
                // Smooth pilot-controlled descent at 0.5 m/s until touchdown, then disarm.
                if self.on_ground {
                    r.active = false;
                    r.gaz = 0.0;
                } else {
                    self.target_z = (self.target_z.min(self.z) - 0.5 * dt).max(0.0);
                    let err_v = -0.5 - self.vz;
                    self.trim = (self.trim + 0.15 * err_v * dt).clamp(0.20, 0.80);
                    let corr = 0.30 * (self.target_z - self.z) + 0.35 * err_v;
                    r.gaz = (self.trim + corr).clamp(0.10, 0.90);
                }
            } else {
                // Demanding climb/mission: pushes high throttle up to 0.95 to hold 10 m.
                let err_z = self.target_z - self.z;
                self.trim = (self.trim + 0.05 * err_z.clamp(-1.0, 1.0) * dt).clamp(0.20, 0.85);
                let corr = 0.45 * err_z - 0.20 * self.vz;
                r.gaz = (self.trim + corr).clamp(0.10, 0.95);
            }
            r
        });
        self.kernel.pas(m, radio, aide)
    }
}

fn weak_trial(
    drone: &'static ParamsDrone,
    seed: u64,
    charge: f64,
    duration_s: u64,
) -> (Essai, Pilote) {
    let start = Etat::stationnaire(drone, 2.0, [0.0; 3]);
    let mut e = Essai::new(drone, start, duration_s * 1_000_000, seed);
    e.physique.vent = [3.0, 0.0, 0.0];
    e.gusts = Some(Gusts::STRONG);
    e.power = Some(Power::weak(charge));
    let mut pilot = Pilote::new(drone, Some(2.0));
    trim(&mut pilot, e.power);
    (e, pilot)
}

/// BEFORE vs AFTER: on a weak battery in strong gusts, a pilot with no battery warning keeps
/// flying until thrust collapses and the drone falls hard. With the battery warning, the pilot
/// lands gently with no fall at both 400 and 8000 Hz on both drones.
#[test]
fn weak_battery_before_falls_after_lands_safely_in_gusts() {
    fn run<const F: u32>(
        drone: &'static ParamsDrone,
        seed: u64,
        with_battery: bool,
        react: bool,
    ) -> (Bilan, bool, bool) {
        // Starts at ~11.28 V (passes arming check), then drains through warn, limit, and collapse.
        let duration_s = if drone.nom == "grand-drone" { 95 } else { 150 };
        let (e, pilot) = weak_trial(drone, seed, 0.80, duration_s);
        let mut ctrl = MissionPilot::<F>::new(drone, with_battery, react);
        let b = observer(&e, F, &mut ctrl, &pilot, None).unwrap();
        (b, ctrl.saw_warning, ctrl.saw_limit)
    }

    for drone in TOUS {
        for &hz in RATES {
            for seed in [1, 2, 3, 4] {
                let (before, after, warned) = match hz {
                    400 => {
                        let (b, _, _) = run::<400>(drone, seed, false, false);
                        let (a, w, _) = run::<400>(drone, seed, true, true);
                        (b, a, w)
                    }
                    _ => {
                        let (b, _, _) = run::<8000>(drone, seed, false, false);
                        let (a, w, _) = run::<8000>(drone, seed, true, true);
                        (b, a, w)
                    }
                };
                let before_impact = before.impact.unwrap_or(0.0);
                let after_impact = after.impact.unwrap_or(0.0);
                println!(
                    "WARN-LAND  {:<11} {hz:>4} Hz seed {seed} | BEFORE impact={before_impact:>6.2} m/s sat={:.2}s | AFTER impact={after_impact:>6.2} m/s tilt={:.1}deg",
                    drone.nom,
                    before.saturated_s,
                    after.inclinaison_max.to_degrees()
                );
                // BEFORE: falls uncommanded from 10 m all the way to the ground despite full stick.
                assert!(
                    before.impact.is_some() && before_impact < -1.8,
                    "expected BEFORE fall on {} {hz} Hz seed {seed}: impact={:?}, sat={:.2}, z={:.2}",
                    drone.nom,
                    before.impact,
                    before.saturated_s,
                    before.fin.position[2]
                );
                // AFTER: warned, landed cleanly without a fall, gentle touchdown, no flip.
                assert!(warned, "{} {hz} Hz seed {seed} never warned", drone.nom);
                assert!(
                    after.fin.au_sol,
                    "{} {hz} Hz seed {seed} did not land",
                    drone.nom
                );
                assert!(
                    after_impact > -1.0,
                    "AFTER fell hard on {} {hz} Hz seed {seed}: impact={after_impact:.2}",
                    drone.nom
                );
                assert!(
                    after.inclinaison_max.to_degrees() < 35.0,
                    "AFTER tilted too much on {} {hz} Hz seed {seed}: {:.1} deg",
                    drone.nom,
                    after.inclinaison_max.to_degrees()
                );
            }
        }
    }
}

/// Even when the pilot misses the warning and only starts landing after feeling the throttle
/// ceiling (Limited), the gradual limit still lets the pilot hold in gusts and land without a fall.
#[test]
fn pilot_landing_on_throttle_limit_in_gusts_never_falls() {
    struct LimitReact<const F: u32>(MissionPilot<F>);
    impl<const F: u32> Controleur for LimitReact<F> {
        fn etat(&mut self, t: u64, e: &Etat) {
            self.0.etat(t, e);
        }
        fn tension(&mut self, v: Option<f64>) {
            self.0.tension(v);
        }
        fn pas(&mut self, m: &Mesures, r: Option<Consigne>, a: Option<Consigne>) -> Sortie {
            if self.0.kernel.battery().level == BatteryLevel::Limited {
                self.0.landing = true;
            }
            self.0.pas(m, r, a)
        }
    }

    fn run<const F: u32>(drone: &'static ParamsDrone, seed: u64) -> (Bilan, bool, f32) {
        let (e, pilot) = weak_trial(drone, seed, 0.80, 65);
        let mut ctrl = LimitReact(MissionPilot::<F>::new(drone, true, false));
        let b = observer(&e, F, &mut ctrl, &pilot, None).unwrap();
        (b, ctrl.0.saw_limit, ctrl.0.min_cap)
    }

    for drone in TOUS {
        for &hz in RATES {
            for seed in [11, 12] {
                let (b, saw_limit, min_cap) = match hz {
                    400 => run::<400>(drone, seed),
                    _ => run::<8000>(drone, seed),
                };
                println!(
                    "LIMIT-LAND {:<11} {hz:>4} Hz seed {seed} | cap={min_cap:.3} impact={:.2} m/s tilt={:.1}deg",
                    drone.nom,
                    b.impact.unwrap_or(0.0),
                    b.inclinaison_max.to_degrees()
                );
                assert!(saw_limit, "{} {hz} Hz seed {seed} never limited", drone.nom);
                assert!(
                    min_cap < 1.0,
                    "{} {hz} Hz seed {seed} cap stayed 1.0",
                    drone.nom
                );
                assert!(
                    b.fin.au_sol,
                    "{} {hz} Hz seed {seed} did not land",
                    drone.nom
                );
                let impact = b.impact.unwrap_or(0.0);
                assert!(
                    impact > -1.0,
                    "{} {hz} Hz seed {seed} fell hard: impact={impact:.2}",
                    drone.nom
                );
            }
        }
    }
}

/// A pilot who refuses to land and keeps holding hover in strong gusts while Limited
/// still stays airborne and controllable (never dropped out of the sky by the limit).
#[test]
fn limited_pilot_can_still_hold_hover_in_gusts() {
    fn run<const F: u32>(drone: &'static ParamsDrone) -> (Bilan, bool, f32) {
        let start = Etat::stationnaire(drone, 2.0, [0.0; 3]);
        let mut e = Essai::new(drone, start, 35_000_000, 7);
        e.physique.vent = [4.0, 0.0, 0.0];
        e.gusts = Some(Gusts::STRONG);
        // Starts at ~11.2 V (passes arming), drains quickly to ~9.9 V (grand) / ~9.6 V (petit)
        // and stays in the Limited zone through strong gusts.
        e.power = Some(Power {
            curve: 0.5,
            charge: if drone.nom == "grand-drone" {
                0.48
            } else {
                0.53
            },
            empty_drop: if drone.nom == "grand-drone" {
                2.7 / 12.6
            } else {
                3.0 / 12.6
            },
            load_drop: 0.10,
            full_thrust_s: 8.0,
        });
        let mut pilot = Pilote::new(drone, Some(2.0));
        trim(&mut pilot, e.power);
        let mut kernel = Noyau::<F>::with_battery(drone, [0.0; 3], limits_for(drone)).unwrap();
        let b = observer(&e, F, &mut kernel, &pilot, None).unwrap();
        let st = kernel.battery();
        (b, st.level == BatteryLevel::Limited, st.throttle_cap)
    }

    for drone in TOUS {
        for &hz in RATES {
            let (b, limited, cap) = match hz {
                400 => run::<400>(drone),
                _ => run::<8000>(drone),
            };
            assert!(limited, "{} {hz} Hz", drone.nom);
            assert!(
                (cap - limits_for(drone).throttle_floor).abs() < 0.02,
                "{cap}"
            );
            assert!(
                b.impact.is_none(),
                "{} {hz} Hz fell during hover: {b:?}",
                drone.nom
            );
            assert_eq!(b.mode, Mode::Pilote);
        }
    }
}

/// Short full-throttle climb on a mid-charge battery causes voltage sag but must not trigger Limited.
#[test]
fn short_full_throttle_climb_in_simu_does_not_limit() {
    struct Punch<const F: u32>(Noyau<F>);
    impl<const F: u32> Controleur for Punch<F> {
        fn tension(&mut self, v: Option<f64>) {
            self.0.tension(v);
        }
        fn pas(&mut self, m: &Mesures, r: Option<Consigne>, a: Option<Consigne>) -> Sortie {
            let r = r.map(|mut r| {
                if (1_000_000..2_500_000).contains(&m.temps_us) {
                    r.gaz = 1.0;
                }
                r
            });
            self.0.pas(m, r, a)
        }
    }

    for drone in [(&GRAND_DRONE), (&PETIT_DRONE)] {
        let start = Etat::stationnaire(drone, 2.0, [0.0; 3]);
        let mut e = Essai::new(drone, start, 6_000_000, 1);
        e.power = Some(Power::severe(0.35));
        let mut pilot = Pilote::new(drone, Some(2.0));
        trim(&mut pilot, e.power);
        let mut ctrl =
            Punch(Noyau::<400>::with_battery(drone, [0.0; 3], limits_for(drone)).unwrap());
        simuler(&e, 400, &mut ctrl, &pilot, None, |_| {}).unwrap();
        assert_ne!(ctrl.0.battery().level, BatteryLevel::Limited);
        assert_eq!(ctrl.0.battery().throttle_cap, 1.0);
        assert_eq!(ctrl.0.battery().fault, BatteryFault::None);
    }
}

/// On the ground with an already weak battery (< arm_min_v), BEFORE takes off and falls,
/// while AFTER refuses arming and keeps the drone safely on the ground.
#[test]
fn weak_battery_at_rest_refuses_takeoff() {
    for drone in TOUS {
        let mut e = Essai::new(drone, Etat::default(), 5_000_000, 1);
        e.power = Some(Power::weak(0.60)); // ~9.96 V open circuit, below arm_min_v for both drones
        let mut pilot = Pilote::new(drone, Some(2.0));
        trim(&mut pilot, e.power);

        let mut before = Noyau::<400>::new(drone, [0.0; 3]).unwrap();
        let b = observer(&e, 400, &mut before, &pilot, None).unwrap();
        assert!(
            b.altitude_max > 0.5,
            "{} BEFORE should have taken off",
            drone.nom
        );

        let mut after = Noyau::<400>::with_battery(drone, [0.0; 3], limits_for(drone)).unwrap();
        let a = observer(&e, 400, &mut after, &pilot, None).unwrap();
        assert_eq!(
            a.mode,
            Mode::Repos,
            "{} AFTER must refuse arming",
            drone.nom
        );
        assert!(a.fin.au_sol && a.altitude_max == 0.0);
        assert!(after.battery().arm_refused);
    }
}
