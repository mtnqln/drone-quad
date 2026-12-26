//! One flight from a hover to the ground, with a fault, and what hits the ground.
use super::{
    board::{Model, SpinDescent, SpinSet, Table, Watch, WatchSet},
    gains::table,
    link::{Link, Quality},
    plant::{cross, to_body, Body, Fault, V3, V4},
};
use crate::ftc::{FtcConfig, RpmEffectivenessKf, SpinningFtc};
use controle::{
    guard::{Mode, Request},
    Mesures, Profil, Vol,
};
use simu::{
    alea::Alea,
    capteurs::{Capteurs, ConfigCapteurs},
    effects::{Battery, Gusts, Power, Wind},
    modele::Etat,
    params::ParamsDrone,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Hover,
    Climb,
    Descent,
    Turn,
}
pub const PHASES: [Phase; 4] = [Phase::Hover, Phase::Climb, Phase::Descent, Phase::Turn];

#[derive(Clone, Copy)]
pub enum Policy {
    /// The present kernel and a pilot who lands by eye.
    Kernel,
    /// Motors off as soon as the watch finds the fault.
    Cut,
    /// Detector and descent of the first study, unchanged.
    First,
    New(SpinSet),
}

/// All that is drawn for one flight.
#[derive(Clone, Copy)]
pub struct Luck {
    pub seed: u64,
    pub gusts: f64,
    pub wind: V3,
    pub charge: f64,
    pub factors: V4,
    /// Error of the thrust and of the motor delay known by the detector.
    pub thrust_error: f64,
    pub delay_error: f64,
    pub quality: Quality,
    /// Sensor position from the centre (m), its angle (rad) and its errors.
    pub lever: V3,
    pub askew: V3,
    pub gyro_zero: V3,
    pub accel_zero: V3,
    pub shake: f64,
    pub shake_hz: f64,
    /// Vibration after the fault, times the one before.
    pub shake_after: f64,
    /// Spin (rad/s) at which the air stops the drone from turning faster on two motors.
    pub top_spin: f64,
    pub free: f64,
    /// Where the wind pushes, from the centre, m.
    pub push_at: V3,
    pub bad: usize,
    /// Seconds before the fault, after the start at 2.6 s.
    pub wait_s: f64,
    pub way: [f64; 3],
}

impl Luck {
    pub fn draw(p: &ParamsDrone, seed: u64) -> Self {
        let mut a = Alea::new(seed ^ 0x6c6f_7374);
        let small = p.bras_levier_xy_m / 0.156;
        let mut three = |k: f64| -> V3 { [(); 3].map(|_| a.entre(-k, k)) };
        let wind = three(3.);
        let lever = three(0.02 * small);
        let askew = three(0.0175);
        let gyro_zero = three(0.02);
        let accel_zero = three(0.3);
        let push_at = three(0.03 * small);
        let way = three(1.);
        let lost = a.entre(0., 0.05);
        Self {
            seed,
            gusts: a.entre(0., 1.),
            wind: [wind[0], wind[1], 0.],
            charge: a.entre(0.2, 0.9),
            factors: [(); 4].map(|_| a.entre(0.92, 1.04)),
            thrust_error: a.entre(0.75, 1.25),
            delay_error: 2_f64.powf(a.entre(-1., 1.)),
            quality: Quality {
                lost,
                damaged: a.entre(0., 0.02),
                late: 1 + a.parmi(8),
            },
            lever,
            askew,
            gyro_zero,
            accel_zero,
            shake: a.entre(0.5, 2.),
            shake_hz: a.entre(0.85, 1.15),
            shake_after: a.entre(1., 5.),
            top_spin: 22. * 4_f64.powf(a.unite()),
            free: a.entre(1., 1.6),
            push_at,
            bad: a.parmi(4),
            wait_s: a.entre(0., 0.4),
            way,
        }
    }
}

/// One difficulty taken away, to see which one costs the most.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Without {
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
}

impl Luck {
    pub fn without(mut self, w: Without) -> Self {
        match w {
            Without::Nothing => {}
            Without::Air => (self.gusts, self.wind) = (0., [0.; 3]),
            Without::Battery => self.charge = 1.,
            Without::ModelError => (self.thrust_error, self.delay_error) = (1., 1.),
            Without::LinkError => {
                self.quality = Quality {
                    lost: 0.,
                    damaged: 0.,
                    late: 0,
                }
            }
            Without::SensorPlace => (self.lever, self.askew) = ([0.; 3], [0.; 3]),
            Without::SensorZero => (self.gyro_zero, self.accel_zero) = ([0.; 3], [0.; 3]),
            Without::Vibration => (self.shake, self.shake_after) = (0., 1.),
            Without::FastSpin => self.top_spin = 22.,
            Without::UnevenMotors => self.factors = [1.; 4],
        }
        self
    }
}

#[derive(Clone, Copy)]
pub struct Case {
    pub drone: &'static ParamsDrone,
    pub height: f64,
    pub phase: Phase,
    pub fault: Fault,
    pub policy: Policy,
    pub watch: WatchSet,
    /// False: the detector works from the commands alone, without motor speeds.
    pub speeds: bool,
    pub without: Without,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Outcome {
    pub landed: bool,
    /// Speed at the first contact, m/s: down, and along the ground.
    pub down: f64,
    pub along: f64,
    pub tilt: f64,
    pub spin: f64,
    /// Energy of the fall and of the rotation, J.
    pub energy: f64,
    pub turning_j: f64,
    /// Distance from the place of the fault, m.
    pub drift: f64,
    pub time: f64,
    /// Speed of the propellers at contact, part of full speed.
    pub blades: f64,
    /// Seconds with propellers above 30 % of full speed under 2 m, before and after contact.
    pub low_s: f64,
    pub after_s: f64,
    pub found_ms: Option<f64>,
    pub right: bool,
    /// The watch acted before the fault, or on a healthy drone.
    pub false_alarm: bool,
    pub kernel_stop: bool,
    pub why: Option<controle::safety::CutReason>,
    pub top_spin: f64,
    pub clipped: bool,
    pub climb_error: f64,
}

pub fn board_model(p: &ParamsDrone, thrust: f64, delay: f64) -> Model {
    let full = p.poussee_max_moteur_n.min(p.poussee_max_chassis_n) * thrust;
    let [ix, _, iz] = p.inertie_kg_m2;
    Model {
        effect: [
            p.bras_levier_xy_m * full / ix,
            p.bras_levier_xy_m * full / ix,
            p.ratio_couple_poussee_m * full / iz,
            full / p.masse_totale_kg,
        ]
        .map(|x| x as f32),
        flat: ((iz - ix) / ix) as f32,
        motor_s: (p.constante_temps_moteur_s * delay) as f32,
    }
}

fn full_hz(p: &ParamsDrone) -> f64 {
    let [a, b] = p.rotation_stationnaire_hz;
    0.5 * (a + b) / p.commande_equilibre().sqrt()
}

/// The drone, its air, its battery and its sensors.
pub struct World {
    pub body: Body,
    luck: Luck,
    wind: Wind,
    battery: Battery,
    sensors: [Capteurs; 2],
    noise: Alea,
    air: Alea,
    uneven: V4,
    /// Force (N, world) and torque (N m, body) of a knock.
    pub knock: (V3, V3),
    link: Link,
    trim: f64,
    dt: f64,
}

pub struct Reading {
    pub gyro: V3,
    pub accel: V3,
    pub messages: [Option<f32>; 4],
    pub volts: f64,
}

impl World {
    pub fn new(p: &ParamsDrone, luck: Luck, height: f64, dt: f64) -> Self {
        let mut body = Body::new(p, height);
        body.factors = luck.factors;
        body.damping[2] = p.ratio_couple_poussee_m * p.poids_n() / luck.top_spin;
        body.free = luck.free;
        let mut noise = Alea::new(luck.seed);
        let phases = Capteurs::phases(&mut noise);
        let sensors = [1., luck.shake_after].map(|after| {
            let mut c = ConfigCapteurs::nominale(p);
            c.frequence_vibration_hz *= luck.shake_hz;
            c.amplitude_gyro *= luck.shake * after;
            c.amplitude_accel *= luck.shake * after;
            c.biais_gyro = luck.gyro_zero;
            c.biais_accel = luck.accel_zero;
            Capteurs::new(p, c, phases)
        });
        let power = Power::severe(luck.charge);
        let battery = Battery::new(power).unwrap();
        let volts = battery.voltage_v() / simu::effects::FULL_VOLTAGE_V - 0.02;
        Self {
            body,
            luck,
            wind: Wind::new(Gusts::STRONG.scaled(luck.gusts), luck.seed).unwrap(),
            battery,
            sensors,
            noise,
            air: Alea::new(luck.seed ^ 0x0061_6972),
            uneven: [0.; 4],
            knock: ([0.; 3], [0.; 3]),
            link: Link::new(luck.quality, full_hz(p), luck.seed),
            trim: power.command_for(p.commande_equilibre() / (volts * volts)),
            dt,
        }
    }

    /// Throttle of a pilot who sees the drone and wants this height and climb.
    pub fn throttle(&self, height: f64, climb: f64) -> f64 {
        let gap = (height - self.body.position[2]).clamp(-1.5, 1.5);
        (self.trim + 0.25 * gap + 0.15 * (climb - self.body.speed[2])).clamp(0.1, 0.9)
    }

    pub fn sense(&mut self, t_us: u64) -> Reading {
        let (b, l) = (&self.body, &self.luck);
        let e = Etat {
            position: b.position,
            vitesse: b.speed,
            q: b.q,
            omega: b.omega,
            poussees: b.spin2.map(|s| s * b.full_n),
            au_sol: b.touching,
        };
        // Away from the centre, turning adds its own acceleration.
        let away = cross(b.omega, cross(b.omega, l.lever));
        let start = cross(b.turn_rate, l.lever);
        let force = std::array::from_fn(|i| b.force[i] + away[i] + start[i]);
        let set = &self.sensors[usize::from(b.fault != Fault::None)];
        let imu = set.mesurer(t_us as f64 * 1e-6, &e, force, 0., &self.noise.bruit());
        let skew = |v: V3| -> V3 {
            let c = cross(l.askew, v);
            std::array::from_fn(|i| v[i] + c[i])
        };
        Reading {
            gyro: skew(imu.gyro).map(|w| w.clamp(-34.9, 34.9)),
            accel: skew(imu.accel).map(|a| a.clamp(-157., 157.)),
            messages: self.link.read(b.spin2, b.silent()),
            volts: self.battery.voltage_v(),
        }
    }

    pub fn step(&mut self, motors: V4, t_us: u64) {
        let b = &mut self.body;
        let load = b.spin2.iter().sum::<f64>() / 4.;
        let asked = self.battery.step(motors, load, self.dt);
        let gust = self.wind.at(t_us);
        let air: V3 = std::array::from_fn(|i| self.luck.wind[i] + gust[i]);
        let sink = ((air[2] - b.speed[2] - 1.) / 3.).clamp(0., 1.);
        let size = 0.02 + 0.2 * sink;
        // Uneven lift of each propeller, about 4 Hz.
        let keep = (-25. * self.dt).exp();
        let gain = (1. - keep * keep).sqrt() * size;
        let [n, m] = self.air.bruit();
        for (u, n) in self.uneven.iter_mut().zip([n[0], n[1], n[2], m[0]]) {
            *u = (*u * keep + gain * n).clamp(-0.6, 0.6);
        }
        let wind: V3 = std::array::from_fn(|i| b.drag * (air[i] - b.speed[i]));
        let push = cross(self.luck.push_at, to_body(b.q, wind));
        let turn = std::array::from_fn(|i| push[i] + self.knock.1[i]);
        b.step(asked, air, (self.knock.0, turn), self.uneven, self.dt);
    }
}

pub fn kernel<const F: u32>(p: &ParamsDrone) -> Vol<F> {
    let part = if p.nom == "grand-drone" { 0.746 } else { 0.744 };
    Vol::initialiser(Profil {
        gaz_descente: (p.commande_equilibre() * part) as f32,
        angles: [0.; 3],
        drag: (p.trainee_lineaire_n_s_m / p.masse_totale_kg) as f32,
        frequence: p.filtre_coupe_bande_hz as f32,
        bande: None,
    })
    .unwrap()
    .with_soft_descent()
}

/// The board: present kernel, and after an alarm the chosen policy.
pub struct Board<const F: u32> {
    vol: Vol<F>,
    pub watch: Watch,
    policy: Policy,
    old: Option<(RpmEffectivenessKf, SpinningFtc)>,
    old_found: Option<usize>,
    new: Option<SpinDescent>,
    table: Table,
    motors: [f32; 4],
    angles: [f32; 3],
    pub off: bool,
    pub kernel_stop: bool,
    use_speeds: bool,
    pub climb: f64,
}

impl<const F: u32> Board<F> {
    const DT: f32 = 1. / F as f32;

    pub fn new(p: &'static ParamsDrone, luck: &Luck, policy: Policy, set: WatchSet) -> Self {
        let model = board_model(p, luck.thrust_error, luck.delay_error);
        // The first study knew the right thrust. Give it the same error here.
        let old = matches!(policy, Policy::First).then(|| {
            let mut cfg = FtcConfig::default_2khz(p, 0.95);
            cfg.hz = F as f32;
            (
                RpmEffectivenessKf::new(p, 0.002),
                SpinningFtc::new(p, cfg, [0.; 3]),
            )
        });
        Self {
            vol: kernel(p),
            watch: Watch::new(model, set),
            policy,
            old,
            old_found: None,
            new: None,
            table: match policy {
                Policy::New(s) => table(&model, s.tilt.into(), s.turn.into()),
                _ => Table::default(),
            },
            motors: [0.; 4],
            angles: [0.; 3],
            off: false,
            kernel_stop: false,
            use_speeds: true,
            climb: 0.,
        }
    }

    pub fn cut_reason(&self) -> Option<controle::safety::CutReason> {
        self.vol.cut_reason()
    }

    pub fn use_speeds(&mut self, yes: bool) {
        self.use_speeds = yes;
    }

    pub fn found(&self) -> Option<usize> {
        match self.policy {
            Policy::Kernel => None,
            Policy::First => self.old_found,
            _ => self.watch.found,
        }
    }

    pub fn step(&mut self, k: u64, r: &Reading, axes: V3, throttle: f64, on: bool) -> V4 {
        let t_us = k * 1_000_000 / u64::from(F);
        let (gyro, accel) = (r.gyro.map(|x| x as f32), r.accel.map(|x| x as f32));
        if !on {
            self.off = true;
        }
        if self.off {
            return [0.; 4];
        }
        if let Some(d) = &mut self.new {
            let out = d.step(gyro, accel, r.messages, Self::DT);
            self.climb = f64::from(d.climb());
            self.off = out.is_none();
            return out.unwrap_or([0.; 4]).map(f64::from);
        }
        if let (Some((_, d)), Some(lost)) = (&mut self.old, self.old_found) {
            return d.step(r.gyro, Some(lost));
        }
        let request = Request {
            age_us: (t_us % 20_000) as i64,
            enabled: true,
            axes: axes.map(|v| v as f32),
            throttle: if k == 0 { 0.02 } else { throttle as f32 },
        };
        let measured = Mesures {
            temps_us: t_us,
            imu_us: t_us,
            gyro,
            accel,
            rpm: None,
            aide_demandee: false,
        };
        let s = self
            .vol
            .pas_battery(measured, Some(request), None, Some(r.volts as f32));
        if matches!(s.mode, Mode::Stop | Mode::Cut) {
            (self.off, self.kernel_stop) = (true, true);
            return [0.; 4];
        }
        self.watch.read(
            if self.use_speeds {
                r.messages
            } else {
                [None; 4]
            },
            Self::DT,
        );
        self.angles = s.angles;
        if k.is_multiple_of(u64::from(F / 500)) {
            let up = super::board::vertical(s.angles)[2];
            self.watch.step(s.gyro, accel[2], up, self.motors, 0.002);
            if let Some((detector, descent)) = &mut self.old {
                let speeds = self.watch.speeds().map(f64::from);
                let flying = t_us > 100_000 && throttle > 0.15;
                self.old_found = detector.step(r.gyro, r.accel[2], speeds, flying);
                if self.old_found.is_some() {
                    descent.set_angles(self.angles.map(f64::from));
                }
            }
        }
        self.motors = s.moteurs;
        if let Some(lost) = self.found() {
            match self.policy {
                Policy::Cut => self.off = true,
                Policy::New(set) => {
                    self.new = Some(SpinDescent::new(
                        set,
                        self.table,
                        lost,
                        self.angles,
                        &self.watch,
                    ));
                }
                _ => {}
            }
        }
        self.motors.map(f64::from)
    }
}

/// Speed under which a propeller counts as slow, part of full speed squared.
const SLOW: f64 = 0.09;
const LIMIT_S: f64 = 40.;

pub fn fly<const F: u32>(case: &Case, seed: u64) -> Outcome {
    fly_traced::<F>(case, seed, |_, _, _| {})
}

pub fn fly_traced<const F: u32>(
    case: &Case,
    seed: u64,
    mut trace: impl FnMut(f64, &Body, &Board<F>),
) -> Outcome {
    let p = case.drone;
    let luck = Luck::draw(p, seed).without(case.without);
    let dt = 1. / f64::from(F);
    // Before the fault the flight is high up. At the fault it is moved to the wanted height.
    let high = 50.;
    let mut world = World::new(p, luck, high, dt);
    let mut board = Board::<F>::new(p, &luck, case.policy, case.watch);
    board.use_speeds(case.speeds);
    let fault_k = ((2.6 + luck.wait_s) * f64::from(F)) as u64;
    let mut out = Outcome::default();
    let mut aim = high;
    let (mut axes, mut throttle) = ([0.; 3], 0.02);
    let mut from = [0.; 3];
    let mut contact: Option<u64> = None;
    let radio = u64::from(F / 50);

    for k in 0.. {
        let t = k as f64 * dt;
        let since = (k as f64 - fault_k as f64) * dt;
        if k == fault_k {
            aim += case.height - world.body.position[2];
            world.body.position = [0., 0., case.height];
            from = world.body.position;
            world.body.fault = case.fault;
            world.body.bad = luck.bad;
            world.body.since_s = 0.;
        }
        if k % radio == 0 {
            let climb;
            (axes, climb) = pilot(case.phase, &luck, t, since);
            aim += climb * 0.02;
            if since > 0.5 {
                aim = world.body.position[2];
            }
            throttle = world.throttle(aim, climb);
        }
        let reading = world.sense(k * 1_000_000 / u64::from(F));
        // The pilot switches off half a second after the contact.
        let on = contact.is_none_or(|c| (k - c) as f64 * dt < 0.5);
        let motors = board.step(k, &reading, axes, throttle, on);
        if case.fault == Fault::None {
            out.false_alarm |= board.found().is_some();
        }
        if let (Some(i), None) = (board.found(), out.found_ms) {
            out.false_alarm |= k < fault_k;
            out.found_ms = Some(since * 1e3);
            out.right = world.body.fault != Fault::None && i == luck.bad;
        }
        // The first study stops the motors by a perfect knowledge of the contact.
        let motors = if matches!(case.policy, Policy::First) && contact.is_some() {
            [0.; 4]
        } else {
            motors
        };
        let before = world.body;
        world.step(motors, k * 1_000_000 / u64::from(F));
        trace(since, &world.body, &board);
        if k < fault_k {
            continue;
        }
        let b = &world.body;
        let turning = b.blades() > SLOW;
        if contact.is_none() {
            out.top_spin = out.top_spin.max(b.omega[2].abs());
            out.clipped |= b.omega.iter().any(|w| w.abs() > 34.9);
            if turning && b.position[2] < 2. {
                out.low_s += dt;
            }
            if b.clearance() <= 0. {
                contact = Some(k);
                let [x, y, z] = before.speed;
                let square = |v: V3| v.iter().map(|a| a * a).sum::<f64>();
                out.landed = true;
                (out.down, out.along) = (-z, x.hypot(y));
                out.tilt = before.tilt_deg();
                out.spin = before.omega[2].abs();
                out.energy = 0.5 * before.mass * square(before.speed);
                out.turning_j = (0..3)
                    .map(|i| 0.5 * before.inertia[i] * before.omega[i].powi(2))
                    .sum();
                out.drift = (b.position[0] - from[0]).hypot(b.position[1] - from[1]);
                out.time = since;
                out.blades = before.blades().sqrt();
                out.climb_error = (board.climb - z).abs();
                out.kernel_stop = board.kernel_stop;
                out.why = board.cut_reason();
            }
        } else if turning {
            out.after_s += dt;
        }
        if contact.is_some_and(|c| (k - c) as f64 * dt > 1.) || since > LIMIT_S {
            break;
        }
    }
    if !out.landed {
        let b = &world.body;
        out.drift = (b.position[0] - from[0]).hypot(b.position[1] - from[1]);
        out.time = LIMIT_S;
        out.kernel_stop = board.kernel_stop;
        out.why = board.cut_reason();
    }
    out
}

/// Sticks and climb wanted. Half a second after the fault the pilot lands at 1.5 m/s.
fn pilot(phase: Phase, luck: &Luck, t: f64, since: f64) -> (V3, f64) {
    let [a, b, c] = luck.way;
    if since > 0.5 {
        return ([0.; 3], -1.5);
    }
    match phase {
        _ if t < 2.2 => ([0.; 3], 0.),
        Phase::Hover => ([0.05 * a, 0.05 * b, 0.], 0.),
        Phase::Climb => ([0.1 * a, 0.1 * b, 0.], 2.5 + c),
        Phase::Descent => ([0.1 * a, 0.1 * b, 0.], -2. - c),
        Phase::Turn => ([0.5 * a.signum(), 0.4 * b, 3. * c], 0.5 * c),
    }
}
