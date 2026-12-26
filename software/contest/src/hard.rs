//! Hard flights for a set of gains, on the real kernel: knocks, motor limits, gusts.
//! Same flights and limits as `simu/tests/{knock,motor_limits,gust_flights}.rs`. With `warm`,
//! the event comes after a calm flight, so that the second stage of gains is active.
use crate::sim::ControllerKind;
use controle::Gains;
use simu::{
    alea::Alea,
    boucle::{simuler, Essai},
    campagne::{graine_du_vol, observer},
    controleur::{Consigne, Controleur, Mesures, Mode, Noyau, Sortie},
    effects::{Effects, Gusts, Power},
    faults::{run_fault_with, FaultTrial, PlantFault},
    modele::Etat,
    params::ParamsDrone,
    pilote::{Manoeuvre, Pilote},
    study::{trim, Case, Worst},
};

/// Calm flight before the event: 1.5 s for the takeoff check, 0.25 s for the change, and a rest.
pub const WARM_US: u64 = 3_000_000;

/// The two stages of gains. Without `flight`, the first one flies alone.
#[derive(Clone, Copy, Debug)]
pub struct Setup {
    pub takeoff: Gains,
    pub flight: Option<Gains>,
}

impl Setup {
    pub const TODAY: Self = Self {
        takeoff: Gains::DEFAULT,
        flight: None,
    };
    pub fn staged(flight: Gains) -> Self {
        Self {
            takeoff: Gains::DEFAULT,
            flight: Some(flight),
        }
    }
    /// From the first tick, as in issue 259.
    pub fn from_start(gains: Gains) -> Self {
        Self {
            takeoff: gains,
            flight: None,
        }
    }
    pub fn kernel<const F: u32>(&self, drone: &ParamsDrone, angles: [f64; 3]) -> Noyau<F> {
        // Both stages are always set: `Noyau::new` has its own gains.
        Noyau::new(drone, angles)
            .and_then(|k| k.with_gains(self.takeoff))
            .and_then(|k| k.with_flight_gains(self.flight.unwrap_or(self.takeoff)))
            .expect("valid gains")
    }
}

/// A controller that already flew `.1` us.
pub struct Later<C>(pub C, pub u64);

impl<C: Controleur> Controleur for Later<C> {
    fn etat(&mut self, t: u64, e: &Etat) {
        self.0.etat(t, e);
    }
    fn tension(&mut self, v: Option<f64>) {
        self.0.tension(v);
    }
    fn cut_reason(&self) -> Option<controle::safety::CutReason> {
        self.0.cut_reason()
    }
    fn pas(&mut self, m: &Mesures, r: Option<Consigne>, a: Option<Consigne>) -> Sortie {
        let m = Mesures {
            temps_us: m.temps_us + self.1,
            imu_us: m.imu_us + self.1,
            ..*m
        };
        self.0.pas(&m, r, a)
    }
}

/// Flies `e` for [`WARM_US`] without its events, at its first altitude and with the sticks at the
/// first angles, then gives the controller and changes the start of `e`.
pub fn warm_up<C: Controleur>(e: &mut Essai, pilot: &mut Pilote, hz: u32, mut c: C) -> Later<C> {
    let [roll, pitch, _] = e.depart.angles();
    let calm = Essai {
        duree_us: WARM_US,
        radio_muette: None,
        regime_perdu: None,
        ..*e
    };
    let mut hold = *pilot;
    hold.altitude = Some(e.depart.position[2]);
    hold.manoeuvres = [None; 4];
    hold.manoeuvres[0] = Some(Manoeuvre {
        debut_us: 0,
        fin_us: u64::MAX,
        axes: [roll, pitch, 0.0],
    });
    if let Ok(end) = simuler(&calm, hz, &mut c, &hold, None, |_| {}) {
        e.depart = end;
    }
    pilot.gaz_bas_us = 0;
    Later(c, WARM_US)
}

/// One measured value with the limit of the present test.
#[derive(Clone, Debug)]
pub struct Check {
    pub name: String,
    pub value: f64,
    pub limit: f64,
}

/// Forces throttle and sticks in a window, as in `motor_limits.rs`.
struct Window<C> {
    inner: C,
    us: (u64, u64),
    throttle: f64,
    axes: [f64; 3],
}

impl<C: Controleur> Controleur for Window<C> {
    fn tension(&mut self, v: Option<f64>) {
        self.inner.tension(v);
    }
    fn pas(&mut self, m: &Mesures, r: Option<Consigne>, a: Option<Consigne>) -> Sortie {
        let r = r.map(|mut r| {
            if (self.us.0..self.us.1).contains(&m.temps_us) {
                r.gaz = self.throttle;
                r.axes = self.axes;
            }
            r
        });
        self.inner.pas(m, r, a)
    }
}

fn tilt_deg(e: &Etat) -> f64 {
    e.cos_inclinaison().clamp(-1.0, 1.0).acos().to_degrees()
}

/// Largest tilt (deg), time back under 5 deg (s), lost height (m) and last mode after a knock.
pub fn knock<const F: u32>(
    drone: &'static ParamsDrone,
    s: &ControllerKind,
    warm: bool,
    omega: [f64; 3],
    share: f64,
) -> (f64, f64, f64, Mode) {
    let step = u64::from(1_000_000 / F).max(2_500);
    let mut e = Essai::new(
        drone,
        Etat::stationnaire(drone, 20.0, [0.0; 3]),
        4_000_000,
        7,
    );
    let mut pilot = Pilote::new(drone, None);
    let mut kernel = Later(s.controller::<F>(drone, [0.0; 3]), 0);
    if warm {
        kernel = warm_up(&mut e, &mut pilot, F, kernel.0);
    } else {
        pilot.gaz_bas_us = step;
    }
    e.depart.omega = std::array::from_fn(|i| e.depart.omega[i] + omega[i]);
    e.periode_us = step;
    pilot.equilibre *= share;
    let z0 = e.depart.position[2];
    let (mut worst, mut back, mut low, mut mode) = (0.0_f64, 0.0, z0, Mode::Repos);
    let flown = simuler(&e, F, &mut kernel, &pilot, None, |t| {
        let tilt = tilt_deg(t.apres);
        worst = worst.max(tilt);
        if tilt > 5.0 {
            back = t.t_us as f64 * 1e-6;
        }
        low = low.min(t.apres.position[2]);
        mode = t.sortie.mode;
    });
    if flown.is_err() {
        mode = Mode::Arret;
    }
    (worst, back, z0 - low, mode)
}

fn knocks<const F: u32>(
    drone: &'static ParamsDrone,
    s: &ControllerKind,
    warm: bool,
    out: &mut Vec<Check>,
) {
    let wanted = match drone.nom {
        "grand-drone" => [20.0, 50.2, 42.3, 115.5],
        _ => [12.6, 29.4, 24.6, 63.0],
    };
    for share in [1.0, 0.6, 0.15] {
        for (i, limit) in wanted.into_iter().enumerate() {
            let (rate, diagonal) = ([10.0, 18.0][i % 2], (i / 2) as f64);
            let (tilt, back, _, mode) =
                knock::<F>(drone, s, warm, [rate, rate * diagonal, 0.0], share);
            let name = format!("knock {rate} diag {diagonal} throttle {share}");
            let back = if mode == Mode::Pilote { back } else { 99.0 };
            out.push(Check {
                name: format!("{name} tilt"),
                value: tilt,
                limit: limit * 1.03,
            });
            out.push(Check {
                name: format!("{name} back"),
                value: back,
                limit: 0.8,
            });
        }
    }
}

struct Limits {
    name: &'static str,
    z: f64,
    angles: [f64; 3],
    us: [u64; 3],
    throttle: f64,
    axes: [f64; 3],
    max_err: f64,
    post: f64,
    gain: f64,
    weak: bool,
}

fn limits<const F: u32>(
    drone: &'static ParamsDrone,
    s: &ControllerKind,
    warm: bool,
    out: &mut Vec<Check>,
) {
    const TILTED: [f64; 3] = [0.30, -0.25, 0.0];
    let full = |name, z, yaw, max_err, post, weak| Limits {
        name,
        z,
        angles: [0.0; 3],
        us: [3_000_000, 300_000, 1_500_000],
        throttle: 1.0,
        axes: [0.25, -0.15, yaw],
        max_err,
        post,
        gain: f64::INFINITY,
        weak,
    };
    let low = |name, angles, throttle, axes, max_err| Limits {
        name,
        z: 20.0,
        angles,
        us: [2_000_000, 100_000, 1_100_000],
        throttle,
        axes,
        max_err,
        post: f64::INFINITY,
        gain: 0.05,
        weak: false,
    };
    for w in [
        full("full throttle with yaw", 2.0, 3.5, 4.5, 3.0, false),
        full(
            "weak battery full throttle",
            5.0,
            3.0,
            8.0,
            f64::INFINITY,
            true,
        ),
        low("throttle 0", TILTED, 0.0, [0.0, 0.0, 3.5], 4.5),
        low("throttle 0.05", TILTED, 0.05, [0.0, 0.0, 3.5], 4.5),
        low("low throttle tilt", [0.0; 3], 0.05, [0.25, -0.15, 1.0], 5.0),
    ] {
        let start = Etat::stationnaire(drone, w.z, w.angles);
        let mut e = Essai::new(drone, start, w.us[0], 42);
        e.capteurs.amplitude_gyro = 0.0;
        e.capteurs.amplitude_accel = 0.0;
        e.capteurs.bruit_gyro = 1e-4;
        e.capteurs.bruit_accel = 0.0;
        if w.weak {
            e.gusts = Some(Gusts::STRONG);
            e.power = Some(Power::weak(0.75));
        }
        let mut pilot = Pilote::new(drone, Some(w.z));
        let mut kernel = Later(s.controller::<F>(drone, start.angles()), 0);
        if warm {
            kernel = warm_up(&mut e, &mut pilot, F, kernel.0);
        }
        let mut c = Window {
            inner: kernel,
            us: (w.us[1], w.us[2]),
            throttle: w.throttle,
            axes: w.axes,
        };
        let (mut err, mut post, mut gain, mut z0) = (0.0_f64, 0.0_f64, 0.0_f64, None);
        let mut mode = Mode::Repos;
        let _ = simuler(&e, F, &mut c, &pilot, None, |t| {
            mode = t.sortie.mode;
            let [roll, pitch, _] = t.apres.angles();
            if (w.us[1]..w.us[2]).contains(&t.t_us) {
                gain = gain.max(t.apres.position[2] - *z0.get_or_insert(t.avant.position[2]));
                if t.t_us >= w.us[1] + 350_000 {
                    err = err.max((roll - w.axes[0]).hypot(pitch - w.axes[1]).to_degrees());
                }
            } else if (w.us[2] + 500_000..w.us[2] + 1_200_000).contains(&t.t_us) {
                post = post.max(roll.hypot(pitch).to_degrees());
            }
        });
        if mode != Mode::Pilote {
            err = 99.0;
        }
        for (what, value, limit) in [
            ("error", err, w.max_err),
            ("after", post, w.post),
            // A warm start is not still: a small climb can be left from the calm flight.
            ("climb", gain, if warm { f64::INFINITY } else { w.gain }),
        ] {
            if limit.is_finite() {
                out.push(Check {
                    name: format!("{} {what}", w.name),
                    value,
                    limit,
                });
            }
        }
    }
}

/// One minute in strong gusts, `seeds` flights per case.
fn gusts<const F: u32>(
    drone: &'static ParamsDrone,
    s: &ControllerKind,
    seeds: u64,
    out: &mut Vec<Check>,
) {
    for held in [false, true] {
        for power in [None, Some(Power::severe(0.2))] {
            let c = Case {
                drone,
                hz: F,
                held,
                wind: 6.0,
                gusts: Some(Gusts::STRONG),
                power,
                bias: 0.0,
            };
            let mut w = Worst::default();
            for i in 0..seeds {
                let seed = graine_du_vol(1, i);
                let (e, pilot) = c.trial(seed);
                let mut k = s.controller::<F>(drone, e.depart.angles());
                w.add(&observer(&e, F, &mut k, &pilot, None).expect("valid"), seed);
            }
            let name = format!("gusts held {held} weak {}", power.is_some());
            for (what, value, limit) in [
                ("lost", w.lost as f64, 0.5),
                ("error", w.error.0.to_degrees(), 9.0),
                ("tilt", w.tilt.0.to_degrees(), if held { 25.0 } else { 9.0 }),
                ("saturated", w.saturated_s.0, 0.1),
            ] {
                out.push(Check {
                    name: format!("{name} {what}"),
                    value,
                    limit,
                });
            }
        }
    }
}

/// The flights at the motor limits only, from the first tick.
pub fn limit_checks(drone: &'static ParamsDrone, s: &ControllerKind, hz: u32) -> Vec<Check> {
    let mut out = Vec::new();
    match hz {
        400 => limits::<400>(drone, s, false, &mut out),
        _ => limits::<8000>(drone, s, false, &mut out),
    }
    out
}

/// All the hard flights of one drone at 400 or 8000 Hz. Gusts are skipped with 0 seeds.
pub fn checks(
    drone: &'static ParamsDrone,
    s: &ControllerKind,
    hz: u32,
    warm: bool,
    gust_seeds: u64,
) -> Vec<Check> {
    fn all<const F: u32>(
        d: &'static ParamsDrone,
        s: &ControllerKind,
        warm: bool,
        n: u64,
    ) -> Vec<Check> {
        let mut out = Vec::new();
        knocks::<F>(d, s, warm, &mut out);
        limits::<F>(d, s, warm, &mut out);
        if n > 0 {
            gusts::<F>(d, s, n, &mut out);
        }
        out
    }
    match hz {
        400 => all::<400>(drone, s, warm, gust_seeds),
        2000 => all::<2000>(drone, s, warm, gust_seeds),
        _ => all::<8000>(drone, s, warm, gust_seeds),
    }
}

/// One propeller lost `at_us` after the start, 20 m up. Gives the time of a stop in the air (s),
/// the height 1.5 s after the loss and the largest tilt (deg).
pub fn lost_propeller(
    drone: &'static ParamsDrone,
    s: &ControllerKind,
    hz: u32,
    motor: usize,
    at_us: u64,
    seed: u64,
) -> (Option<f64>, f64, f64) {
    let fault = PlantFault::MidAirPropLoss { motor, at_us };
    let mut t = FaultTrial::in_flight(drone, fault, seed);
    t.start = Etat::stationnaire(drone, 20.0, [0.0; 3]);
    t.duration_us = at_us + 1_500_000;
    let r = match hz {
        400 => run_fault_with(&t, hz, &mut s.controller::<400>(drone, [0.0; 3])),
        2000 => run_fault_with(&t, hz, &mut s.controller::<2000>(drone, [0.0; 3])),
        _ => run_fault_with(&t, 8000, &mut s.controller::<8000>(drone, [0.0; 3])),
    }
    .expect("valid trial");
    (
        r.cut_us.map(|c| (c as f64 - at_us as f64) * 1e-6),
        r.end.position[2],
        r.max_tilt_total_deg,
    )
}

/// A random flight that loses its radio after the takeoff check, down to the ground.
/// Gives the impact speed (m/s, 99 without a landing), the gained height (m) and a cut in the air.
pub fn radio_loss(
    drone: &'static ParamsDrone,
    s: &ControllerKind,
    hz: u32,
    seed: u64,
) -> (f64, f64, bool) {
    let mut a = Alea::new(seed);
    let start = Etat::stationnaire(drone, a.entre(2.0, 15.0), [0.0; 3]);
    let mut e = Essai::new(drone, start, 16_000_000, seed);
    let lost = a.entre(2.2e6, 4e6) as u64;
    e.radio_muette = Some((lost, u64::MAX));
    e.physique.masse *= a.entre(0.92, 1.08);
    e.physique.facteurs = [0; 4].map(|_| a.entre(0.85, 1.0));
    e.physique.tau_moteur *= a.entre(0.7, 1.5);
    e.physique.effects = Effects::ALL;
    e.physique.vent = [a.entre(-3.0, 3.0), a.entre(-3.0, 3.0), 0.0];
    e.gusts = Some(Gusts::STRONG.scaled(a.entre(0.3, 1.2)));
    e.power = Some(Power::severe(a.entre(0.3, 1.0)));
    let mut pilot = Pilote::new(drone, Some(start.position[2]));
    pilot.manoeuvres[0] = Some(Manoeuvre {
        debut_us: lost - 300_000,
        fin_us: u64::MAX,
        axes: [a.entre(-0.4, 0.4), a.entre(-0.4, 0.4), a.entre(-1.5, 1.5)],
    });
    trim(&mut pilot, e.power);
    let b = match hz {
        400 => observer(
            &e,
            hz,
            &mut s.controller::<400>(drone, [0.0; 3]),
            &pilot,
            None,
        ),
        2000 => observer(
            &e,
            hz,
            &mut s.controller::<2000>(drone, [0.0; 3]),
            &pilot,
            None,
        ),
        _ => observer(
            &e,
            8000,
            &mut s.controller::<8000>(drone, [0.0; 3]),
            &pilot,
            None,
        ),
    }
    .expect("valid flight");
    let speed = b.impact.map_or(99.0, |v| -v);
    (
        speed,
        b.montee_sans_radio,
        b.air_cut || b.arret_us.is_some(),
    )
}

/// A random knock after the takeoff check, as in `wild_takeoff.rs`. True if the kernel stops.
pub fn random_knock(drone: &'static ParamsDrone, s: &ControllerKind, hz: u32, seed: u64) -> bool {
    let mut r = Alea::new(seed);
    let k = r.entre(0.1, 1.0);
    let fault = PlantFault::Impact {
        at_us: r.entre(1.6e6, 3.5e6) as u64,
        dv_world: [4.0, 4.0, 2.0].map(|v| r.entre(-v, v) * k),
        domega_body: [22.0, 22.0, 8.0].map(|v| r.entre(-v, v) * k),
        duration_us: r.entre(10e3, 50e3) as u64,
    };
    let mut t = FaultTrial::in_flight(drone, fault, seed);
    t.start = Etat::stationnaire(drone, 20.0, [0.0; 3]);
    t.duration_us = 5_000_000;
    t.physique.effects = Effects::ALL;
    t.clip_accel = true;
    let r = match hz {
        400 => run_fault_with(&t, hz, &mut s.controller::<400>(drone, [0.0; 3])),
        2000 => run_fault_with(&t, hz, &mut s.controller::<2000>(drone, [0.0; 3])),
        _ => run_fault_with(&t, 8000, &mut s.controller::<8000>(drone, [0.0; 3])),
    }
    .expect("valid trial");
    r.zero_output || r.cut_us.is_some() || r.final_mode != Mode::Pilote
}

/// Notes when the flight gains are complete.
struct Watch<const F: u32> {
    kernel: Noyau<F>,
    flight: Gains,
    first_us: Option<u64>,
    on: u64,
    all: u64,
}

impl<const F: u32> Controleur for Watch<F> {
    fn tension(&mut self, v: Option<f64>) {
        self.kernel.tension(v);
    }
    fn pas(&mut self, m: &Mesures, r: Option<Consigne>, a: Option<Consigne>) -> Sortie {
        let out = self.kernel.pas(m, r, a);
        self.all += 1;
        if self.kernel.gains() == self.flight {
            self.on += 1;
            self.first_us.get_or_insert(m.temps_us);
        }
        out
    }
}

/// First date with the full flight gains (s), if any, and their share of the flight.
pub fn second_stage(e: &Essai, pilot: &Pilote, hz: u32, flight: Gains) -> (Option<f64>, f64) {
    fn fly<const F: u32>(e: &Essai, pilot: &Pilote, flight: Gains) -> (Option<f64>, f64) {
        let mut w = Watch::<F> {
            kernel: Setup::staged(flight).kernel(e.drone, e.depart.angles()),
            flight,
            first_us: None,
            on: 0,
            all: 0,
        };
        let _ = simuler(e, F, &mut w, pilot, None, |_| {});
        let share = w.on as f64 / w.all.max(1) as f64;
        (w.first_us.map(|t| t as f64 * 1e-6), share)
    }
    match hz {
        400 => fly::<400>(e, pilot, flight),
        2000 => fly::<2000>(e, pilot, flight),
        _ => fly::<8000>(e, pilot, flight),
    }
}

/// Stable with a later command and with a stronger response, as in `marges_de_stabilite` of
/// `simu/tests/vols.rs`?
fn stable_flight(
    drone: &'static ParamsDrone,
    s: &ControllerKind,
    hz: u32,
    ticks: u32,
    gain: f64,
) -> bool {
    match hz {
        400 => stable::<400>(drone, s, ticks, gain),
        2000 => stable::<2000>(drone, s, ticks, gain),
        _ => stable::<8000>(drone, s, ticks, gain),
    }
}

/// The two margins that the present test asks for.
pub fn stable_enough(drone: &'static ParamsDrone, s: &ControllerKind, hz: u32) -> bool {
    let (delay_us, gain) = if drone.nom == "grand-drone" {
        (12_500, 4.0)
    } else {
        (2_500, 1.8)
    };
    stable_flight(drone, s, hz, delay_us / (1_000_000 / hz), 1.0)
        && stable_flight(drone, s, hz, 0, gain)
}

/// Largest delay (us) and gain of the response that it tolerates.
pub fn stability_margins(drone: &'static ParamsDrone, s: &ControllerKind, hz: u32) -> (u32, f64) {
    let ok = |ticks, gain| stable_flight(drone, s, hz, ticks, gain);
    // Last value of a row of good ones, so that a lucky stable point does not count.
    let ms = hz / 400;
    let delay = (1..=16).take_while(|k| ok(k * ms, 1.0)).last().unwrap_or(0);
    let gain = (1..=60)
        .map(|k| 1.0 + 0.2 * f64::from(k))
        .take_while(|g| ok(0, *g))
        .last();
    (delay * 2500, gain.unwrap_or(1.0))
}

/// The flight of `prop_loss_followed_by_a_clipped_ground_impact` in `simu/tests/wild_takeoff.rs`.
pub fn clipped_impact(s: &ControllerKind, hz: u32) -> Option<simu::faults::FaultReport> {
    let drone = simu::params_generes::TOUS[0];
    let loss = PlantFault::MidAirPropLoss {
        motor: 0,
        at_us: 2_000_000,
    };
    let mut t = FaultTrial::in_flight(drone, loss, 604);
    t.duration_us = 3_500_000;
    t.clip_accel = true;
    match hz {
        400 => run_fault_with(&t, 400, &mut s.controller::<400>(drone, [0.0; 3])).ok(),
        _ => run_fault_with(&t, 8000, &mut s.controller::<8000>(drone, [0.0; 3])).ok(),
    }
}

fn stable<const F: u32>(
    drone: &'static ParamsDrone,
    s: &ControllerKind,
    ticks: u32,
    gain: f64,
) -> bool {
    let start = Etat::stationnaire(drone, 2.0, [0.15, -0.12, 0.0]);
    let mut e = Essai::new(drone, start, 8_000_000, 1);
    e.capteurs.amplitude_gyro = 0.0;
    e.capteurs.amplitude_accel = 0.0;
    e.capteurs.bruit_gyro = 1e-5;
    e.capteurs.bruit_accel = 0.0;
    e.retard = ticks as usize;
    e.physique.inertie = e.physique.inertie.map(|i| i / gain);
    let mut c = s.controller::<F>(drone, e.depart.angles());
    observer(&e, F, &mut c, &Pilote::new(drone, Some(2.0)), None)
        .is_ok_and(|b| b.impact.is_none() && b.agitation < 0.05)
}
