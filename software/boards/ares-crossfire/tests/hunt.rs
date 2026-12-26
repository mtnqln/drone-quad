//! Defect hunt on the integer kernel, flown as the board runs it (issue 257).
//!
//! One flight goes twice through the same drone, sensor counts and radio: once with the real
//! [`Board`], once with the f32 kernel. **Nothing was measured on the Crossfire: the drone and the
//! ranges of the draws are assumptions.** The limits of the `judge` functions were written before
//! the results. Two were then corrected, they were faults of the test: a stop that the fault asks
//! for says nothing about the impact, and the receiver drops one frame after a jump of the sticks.
//!
//! The long campaign, about 80 s on four threads, with integer overflow checks:
//! ```sh
//! CARGO_PROFILE_TEST_OPT_LEVEL=2 cargo test --offline --test hunt -- --ignored --nocapture --test-threads 1
//! ```
//!
//! Failed flights, seeds 257 to 264. "f32" flies with the same descent throttle as the board:
//!
//! | Flights | Number | Integer before | Integer after | f32 after |
//! |---|---:|---:|---:|---:|
//! | Random, radio loss, lost readings, gyro spikes | 2000 | 222 | 14 | 13 |
//! | The same with gusts, used battery, weak motor, bounces | 2000 | 189 | 8 | 9 |
//! | Knocks up to 22 rad/s, in flight and after take-off | 2000 | 0 | 0 | 0 |
//! | Knocks of 28 to 45 rad/s on one axis | 1000 | 734 | 487 | 354 |
//! | Wrong wiring, blocked, upside down | 1000 | 123 | 123 | 126 |
//! | Landings, fast manoeuvres, slopes up to 9 degrees per axis | 3000 | 0 | 0 | 0 |
//! | 30 minutes, across the wrap of a 32 bit clock | 8 | 0 | 0 | 0 |
//! | Counts at the limits, then arming again (integer only) | 2000 | 0 | 0 | |
mod common;
use board_f103::{
    chain::{Board, Io, Read},
    late_us, read_us,
    sbus_in::SbusInput,
    RxByte, LOOP_HZ, PERIOD_US,
};
use drivers::arming::State;
use fixed::{Decision, Slow};
use simu::{
    alea::{melanger, Alea},
    boucle::Essai,
    campagne::{graine_du_vol, observer, Bilan},
    capteurs::{Injecteur, Panne, TypePanne},
    controle::{self, guard, safety, Profil, Vol},
    controleur::{Consigne, Controleur, Mesures, Mode, Sortie},
    effects::{Effects, Gusts, Power},
    faults::{run_fault_with, tilted_ground, FaultReport, FaultTrial, PlantFault, StickProgram},
    modele::Etat,
    params::ParamsDrone,
    params_generes::{GRAVITE_M_S2 as G, PETIT_DRONE},
    pilote::{Manoeuvre, Pilote},
    study::trim,
};
use std::f64::consts::PI;

/// 560 g in flight (manual, `chassis/motors/ares-crossfire-280.md`). 280 mm taken as the motor
/// diagonal, inertia scaled from petit-drone, 420 g of thrust in the middle of similar motors.
/// All are assumptions.
const CROSSFIRE: ParamsDrone = ParamsDrone {
    nom: "ares-crossfire",
    masse_totale_kg: 0.56,
    inertie_kg_m2: [0.00165, 0.00165, 0.00325],
    bras_levier_xy_m: 0.099,
    poussee_max_moteur_n: 0.42 * G,
    rotation_stationnaire_hz: [100., 140.],
    ..PETIT_DRONE
};

/// Before the flight, both kernels see the drone at rest, switch off, then armed.
const WARM_US: u64 = 2_000_000;
/// Chip filter, sample age, bus, fast part and pulse are about 1.5 ms.
const DELAY: usize = 3;
const FAST_US: u64 = 60;

struct Bus {
    now: u64,
    end: Option<(Read, u64)>,
    broken: bool,
    pulse_end: u64,
    motors: [u16; 4],
    fed: u64,
    unfed: u64,
}

impl Io for Bus {
    fn now_us(&self) -> u64 {
        self.now
    }
    fn start(&mut self, read: Read) -> bool {
        if self.broken {
            return false;
        }
        assert_eq!(self.end, None, "bus collision");
        let len = if read == Read::Gyro { 6 } else { 7 };
        self.end = Some((read, self.now + read_us(len) + 10));
        true
    }
    fn recover(&mut self) {
        self.end = None;
        self.broken = true;
    }
    fn motors(&mut self, values: [u16; 4]) -> bool {
        self.now += FAST_US;
        let free = self.now >= self.pulse_end;
        if free {
            self.pulse_end = self.now + 250;
            self.motors = values;
        }
        free
    }
    fn feed(&mut self) {
        self.unfed = self.unfed.max(self.now - self.fed);
        self.fed = self.now;
    }
}

/// The bytes of the receiver, on their way.
#[derive(Default)]
struct Wire(Vec<(u64, u8)>);

impl Wire {
    fn send(&mut self, tick: u64, c: Consigne) {
        let [x, y, z] = c.axes;
        let channels = [
            channel(x, 0.5),
            channel(y, 0.5),
            1000 + (1000. * c.gaz).round() as u16,
            channel(-z, 2.),
            if c.active { 2000 } else { 1000 },
            1000,
        ];
        let bytes = common::frame(channels, 0).into_iter().enumerate();
        self.0
            .extend(bytes.map(|(i, b)| (tick + 120 * i as u64, b)));
    }
    fn receive(&mut self, tick: u64) -> impl Iterator<Item = RxByte> + '_ {
        let count = self.0.iter().take_while(|(at, _)| *at <= tick).count();
        self.0.drain(..count).map(|(_, byte)| RxByte {
            byte,
            damaged: false,
        })
    }
}

struct Chain {
    board: Board,
    slow: Slow,
    bus: Bus,
    out: Option<fixed::Output>,
    /// Trouble of this tick: readings still to lose, and end of the pause of the main thread.
    lose: (Option<Read>, u32),
    paused_until: u64,
}

fn mode(m: fixed::Mode) -> Mode {
    match m {
        fixed::Mode::Idle => Mode::Repos,
        fixed::Mode::Pilot => Mode::Pilote,
        fixed::Mode::Descent => Mode::Descente,
        fixed::Mode::Cut => Mode::Coupure,
        fixed::Mode::Stop => Mode::Arret,
    }
}

/// Stick position that gives this command, inverse of the calm feel.
fn channel(value: f64, limit: f64) -> u16 {
    let span = 492.;
    let r = (value.abs() / limit).min(1.);
    let x = span * ((1. + 15. * r).sqrt() - 1.) / 3.;
    if x < 0.5 {
        return 1500;
    }
    (1500. + value.signum() * (8. + x)).round() as u16
}

impl Chain {
    fn new(base: u64) -> Self {
        let (board, slow) = Board::new(base - PERIOD_US).unwrap();
        Self {
            board,
            slow,
            bus: Bus {
                now: 0,
                end: None,
                broken: false,
                pulse_end: 0,
                motors: [0; 4],
                fed: base,
                unfed: 0,
            },
            out: None,
            lose: (None, 0),
            paused_until: 0,
        }
    }

    fn readings(&mut self, [gyro, accel]: [[i16; 3]; 2], limit: u64) {
        while let Some((read, end)) = self.bus.end.filter(|(_, end)| *end < limit) {
            self.bus.now = self.bus.now.max(end);
            let raw = if read == Read::Gyro { gyro } else { accel };
            let [a, b, c] = raw.map(i16::to_be_bytes);
            let bytes = match read {
                Read::Gyro => [a[0], a[1], b[0], b[1], c[0], c[1], 9],
                Read::Accel => [1, a[0], a[1], b[0], b[1], c[0], c[1]],
            };
            let bad = self.lose.0 == Some(read) && self.lose.1 > 0;
            self.lose.1 -= u32::from(bad);
            self.bus.end = None;
            self.board.complete((!bad).then_some(bytes), &mut self.bus);
        }
    }

    fn tick(&mut self, tick: u64, raw: [[i16; 3]; 2], wire: &mut Wire) {
        self.bus.now = self.bus.now.max(tick + tick / PERIOD_US % 4);
        self.board.timer(wire.receive(tick), &mut self.bus);
        for read in [Read::Accel, Read::Gyro] {
            self.readings(raw, tick + late_us(read));
            self.bus.now = self.bus.now.max(tick + late_us(read));
            self.board.timer(core::iter::empty(), &mut self.bus);
            if self.bus.broken && tick >= self.paused_until {
                self.bus.now += 60;
                self.bus.broken = false;
                self.board.repaired(&mut self.bus);
            }
        }
        while tick >= self.paused_until {
            let Some(job) = self.board.pop() else { break };
            let d: Decision = self.slow.slow(job).unwrap();
            self.out = Some(*d.output());
            self.board.publish(d, &mut self.bus);
        }
        self.readings(raw, tick + PERIOD_US);
    }
}

enum Brain {
    Int(Box<Chain>),
    /// With its acceleration, read every second tick as on the board, and the same radio driver.
    Float(Box<Vol<LOOP_HZ>>, [f32; 3], Box<SbusInput>),
}

/// What the sensors do besides the noise of the simulator, the same for both kernels.
#[derive(Clone, Copy, Default)]
struct Sensors {
    /// rad/s and m/s², on top of the simulator. Seen at rest too.
    gyro: [f64; 3],
    accel: [f64; 3],
    /// Change of the gyro offset in rad/s per second, for at most 100 s.
    drift: [f64; 3],
    /// Random lost readings and pauses of the main thread, this long apart (µs), for the board.
    trouble_us: u64,
    /// From this date the gyro always gives the same counts.
    frozen_us: Option<u64>,
}

struct Rig {
    brain: Brain,
    wire: Wire,
    sensors: Sensors,
    /// Clock of the board at the start of the flight.
    start_us: u64,
    rest: Option<[f64; 3]>,
    random: Alea,
    next_trouble: u64,
    delay: [[f64; 4]; 2 * DELAY],
    delay_ticks: usize,
    angles: [f64; 3],
    /// From this date: lowest height, and last date over 15 degrees.
    watch_us: u64,
    low: f64,
    tilted_us: u64,
    raw_peak: i16,
    last_air_us: u64,
    peak_thrust: f64,
    /// Estimated pitch before stopping and consecutive us above the board gyro limit.
    first_stop: Option<(f64, u64)>,
    over: u64,
    pitch: f64,
    stopped: bool,
    last: [i16; 3],
}

impl Rig {
    fn new(int: bool, sensors: Sensors, start: &Etat, seed: u64, base: u64) -> Self {
        let [r, p, _] = start.angles();
        let brain = if int {
            Brain::Int(Box::new(Chain::new(base)))
        } else {
            let vol = Vol::initialiser(Profil {
                gaz_descente: 0.12,
                angles: [0.; 3],
                drag: 0.2,
                frequence: 120.,
                bande: None,
            });
            let vol = Box::new(vol.unwrap().with_soft_descent());
            Brain::Float(vol, [0., 0., 9.81], Box::new(SbusInput::new().unwrap()))
        };
        Self {
            brain,
            wire: Wire::default(),
            sensors,
            start_us: base + WARM_US,
            rest: Some([-p.sin(), r.sin() * p.cos(), r.cos() * p.cos()].map(|x| x * G)),
            random: Alea::new(melanger(seed ^ 0x6875_6e74)),
            next_trouble: 500_000,
            delay: [[0.; 4]; 2 * DELAY],
            delay_ticks: DELAY,
            angles: [0.; 3],
            watch_us: u64::MAX,
            low: 99.,
            tilted_us: 0,
            raw_peak: 0,
            last_air_us: 0,
            peak_thrust: 0.,
            first_stop: None,
            over: 0,
            pitch: 0.,
            stopped: false,
            last: [0; 3],
        }
    }

    fn trouble(&mut self, t: u64) {
        let Brain::Int(c) = &mut self.brain else {
            return;
        };
        if self.sensors.trouble_us == 0 || t < self.next_trouble {
            return;
        }
        let a = &mut self.random;
        self.next_trouble = t + 20_000 + a.entre(0., self.sensors.trouble_us as f64) as u64;
        let n = 1 + a.parmi(2) as u32;
        match a.parmi(3) {
            0 => c.lose = (Some(Read::Gyro), n),
            1 => c.lose = (Some(Read::Accel), n),
            // The README promises a flight up to 2 ms.
            _ => c.paused_until = self.start_us + t + PERIOD_US * (1 + a.parmi(4) as u64),
        }
    }

    fn tick(&mut self, at: u64, raw: [[i16; 3]; 2], pilot: Option<Consigne>) -> Sortie {
        if let Some(c) = pilot.filter(|p| p.age_us == 0) {
            self.wire.send(at, c);
        }
        match &mut self.brain {
            Brain::Int(c) => {
                c.tick(at, raw, &mut self.wire);
                let out = c.out.unwrap();
                if let Some(a) = out.angles_urad {
                    self.angles = a.map(|x| f64::from(x) * 1e-6);
                }
                Sortie {
                    moteurs: c.bus.motors.map(|x| f64::from(x) / 2000.),
                    angles: self.angles,
                    mode: mode(out.mode),
                    aide_suivie: false,
                    regime_suivi: false,
                }
            }
            Brain::Float(vol, accel, sbus) => {
                if (at / PERIOD_US).is_multiple_of(2) {
                    *accel = raw[1].map(|x| f32::from(x) / 208.8);
                }
                for b in self.wire.receive(at) {
                    sbus.push(b.byte, b.damaged, at);
                }
                sbus.quiet(at);
                let radio = sbus.command(at).map(|c| guard::Request {
                    age_us: c.age_us,
                    enabled: c.enabled,
                    axes: c.axes.map(|x| f32::from(x) / 1000.),
                    throttle: f32::from(c.throttle) / 2000.,
                });
                let m = controle::Mesures {
                    temps_us: at,
                    imu_us: at,
                    gyro: raw[0].map(|x| f32::from(x) / 939.7),
                    accel: *accel,
                    rpm: None,
                    aide_demandee: false,
                };
                let s = vol.pas(m, radio, None);
                Sortie {
                    moteurs: s.moteurs.map(f64::from),
                    angles: s.angles.map(f64::from),
                    mode: match s.mode {
                        guard::Mode::Idle => Mode::Repos,
                        guard::Mode::Pilot => Mode::Pilote,
                        guard::Mode::Descent => Mode::Descente,
                        guard::Mode::Cut => Mode::Coupure,
                        guard::Mode::Stop => Mode::Arret,
                    },
                    aide_suivie: false,
                    regime_suivi: false,
                }
            }
        }
    }

    /// Like the ADC: rounds and saturates.
    fn raw(&self, t: u64, gyro: [f64; 3], accel: [f64; 3]) -> [[i16; 3]; 2] {
        let s = &self.sensors;
        let seconds = (t as f64 * 1e-6).min(100.);
        [
            std::array::from_fn(|i| {
                ((gyro[i] + s.gyro[i] + s.drift[i] * seconds) * 939.7).round() as i16
            }),
            std::array::from_fn(|i| ((accel[i] + s.accel[i]) * 208.8).round() as i16),
        ]
    }

    fn warm(&mut self, rest: [f64; 3]) {
        for t in (0..WARM_US).step_by(PERIOD_US as usize) {
            let mut raw = self.raw(0, [0.; 3], rest);
            // A real sensor is never frozen.
            raw[0][2] += (t / PERIOD_US % 2) as i16;
            let radio = Consigne {
                age_us: (t % 20_000) as i64,
                active: t >= WARM_US - 100_000,
                axes: [0.; 3],
                gaz: 0.,
            };
            self.tick(self.start_us - WARM_US + t, raw, Some(radio));
        }
    }

    /// The board alone: longest time without a watchdog feed (µs) and lost readings.
    fn board(&self) -> Option<(u64, u32, State)> {
        match &self.brain {
            Brain::Int(c) => Some((c.bus.unfed, c.board.lost, c.board.state())),
            Brain::Float(..) => None,
        }
    }
}

impl Controleur for Rig {
    fn etat(&mut self, t: u64, e: &Etat) {
        if !e.au_sol {
            self.last_air_us = t;
        }
        self.peak_thrust = self.peak_thrust.max(e.poussees.iter().sum());
        if t >= self.watch_us {
            self.low = self.low.min(e.position[2]);
            if e.cos_inclinaison() < 15_f64.to_radians().cos() {
                self.tilted_us = t;
            }
        }
    }
    fn pas(&mut self, m: &Mesures, pilot: Option<Consigne>, _: Option<Consigne>) -> Sortie {
        if let Some(rest) = self.rest.take() {
            self.warm(rest);
        }
        let t = m.temps_us;
        self.trouble(t);
        let mut raw = self.raw(t, m.gyro, m.accel);
        if self.sensors.frozen_us.is_some_and(|at| t >= at) {
            raw[0] = self.last;
        }
        self.last = raw[0];
        self.raw_peak = raw[0]
            .map(i16::saturating_abs)
            .into_iter()
            .fold(self.raw_peak, i16::max);
        let mut out = self.tick(self.start_us + t, raw, pilot);
        self.over = if raw[0].iter().any(|x| x.unsigned_abs() > 30_069) {
            self.over + PERIOD_US
        } else {
            0
        };
        if out.mode == Mode::Arret {
            self.first_stop.get_or_insert((self.pitch, self.over));
        }
        self.pitch = out.angles[1];
        // The pulse of the tick that decides the stop may already run (README of the board).
        let stopped = !matches!(out.mode, Mode::Pilote | Mode::Descente);
        if stopped && !std::mem::replace(&mut self.stopped, stopped) {
            out.moteurs = [0.; 4];
        }
        self.stopped = stopped;
        let i = (t / PERIOD_US) as usize % self.delay_ticks;
        let late = std::mem::replace(&mut self.delay[i], out.moteurs);
        // The end of the last pulse is not worth a delay.
        if out.moteurs != [0.; 4] {
            out.moteurs = late;
        }
        out
    }
    fn cut_reason(&self) -> Option<safety::CutReason> {
        match &self.brain {
            Brain::Int(c) => c.out?.reason.map(|r| match r {
                fixed::CutReason::WildTakeoff => safety::CutReason::WildTakeoff,
                fixed::CutReason::Blocked => safety::CutReason::Blocked,
                fixed::CutReason::UpsideDown => safety::CutReason::UpsideDown,
                fixed::CutReason::Crash => safety::CutReason::Crash,
            }),
            Brain::Float(vol, ..) => vol.cut_reason(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Event {
    Nothing,
    /// Silence of the radio, and its length.
    Silence(u64),
    Frozen,
    /// Gyro error on one axis for 1 to 5 ms, rad/s.
    Spike(f64),
}

struct Plan {
    run: Essai,
    pilot: Pilote,
    sensors: Sensors,
    event: Event,
    at_us: u64,
    /// Clock of the board at power up.
    base: u64,
}

/// `hard`: gusts, used battery, weak motor, damaged propeller, ground effect, slope and bounces.
fn draw(seed: u64, hard: bool) -> Plan {
    let a = &mut Alea::new(seed);
    let start = if a.parmi(2) == 0 {
        Etat::default()
    } else {
        let z = a.entre(2., 5.);
        Etat::stationnaire(&CROSSFIRE, z, [0., 0., a.entre(-PI, PI)])
    };
    let mut run = Essai::new(&CROSSFIRE, start, 7_000_000, melanger(seed));
    run.imu_hz = LOOP_HZ;
    run.regime_perdu = Some((0, u64::MAX));
    run.rotor_hz = a.entre(100., 140.);
    let p = &mut run.physique;
    p.masse *= a.entre(0.85, 1.2);
    let turn = a.entre(0.7, 1.5);
    p.inertie = p.inertie.map(|i| i * turn * a.entre(0.9, 1.1));
    // Weakest and strongest of the similar motors.
    p.poussee_max_moteur = a.entre(0.31, 0.537) * G;
    p.tau_moteur = a.entre(0.015, 0.040);
    p.ratio_couple *= a.entre(0.7, 1.3);
    p.trainee *= a.entre(0.5, 2.);
    p.facteurs = p.facteurs.map(|_| a.entre(0.93, 1.));
    p.vent = [a.entre(-2., 2.), a.entre(-2., 2.), 0.];
    let c = &mut run.capteurs;
    c.frequence_vibration_hz = a.entre(50., 300.);
    let vibration = a.entre(0., 2.);
    c.amplitude_gyro *= vibration;
    c.amplitude_accel *= vibration;
    c.part_rotor = a.unite();
    let noise = a.entre(0.5, 4.);
    c.bruit_gyro *= noise;
    c.bruit_accel *= noise;
    let mut sensors = Sensors {
        gyro: [(); 3].map(|_| a.entre(-0.02, 0.02)),
        accel: [(); 3].map(|_| a.entre(-0.25, 0.25)),
        drift: [(); 3].map(|_| a.entre(-0.0005, 0.0005)),
        trouble_us: 0,
        frozen_us: None,
    };
    if a.parmi(3) == 0 {
        sensors.trouble_us = 200_000;
    }
    let height = start.position[2].max(2.);
    let mut pilot = Pilote::new(&CROSSFIRE, Some(height));
    pilot.equilibre = p.masse * G / (4. * p.poussee_max_moteur);
    for (m, start_us) in pilot.manoeuvres.iter_mut().zip([1_200_000, 4_000_000]) {
        let axes = [0.35, 0.35, 1.5].map(|v| a.entre(-v, v));
        let end_us = start_us + a.entre(200e3, 800e3) as u64;
        *m = Some(Manoeuvre {
            debut_us: start_us,
            fin_us: end_us,
            axes,
        });
    }
    if hard {
        run.gusts = Some(Gusts::STRONG.scaled(a.entre(0., 1.)));
        let mut power = Power::severe(a.entre(0.2, 1.));
        power.curve = a.entre(0., 0.6);
        run.power = Some(power);
        trim(&mut pilot, run.power);
        run.physique.facteurs[a.parmi(4)] *= a.entre(0.8, 1.);
        run.capteurs.amplitude_gyro += a.entre(0., 0.5);
        run.capteurs.amplitude_accel += a.entre(0., 8.);
        let mut yes = || a.parmi(2) == 0;
        run.physique.effects = Effects {
            ground: yes(),
            wash: yes(),
            slow_brake: yes(),
            landing: yes(),
        };
    }
    let at_us = a.entre(100e3, 5000e3) as u64;
    let event = match a.parmi(6) {
        0 | 1 => Event::Nothing,
        2 => Event::Silence(a.entre(50e3, 1500e3) as u64),
        3 => Event::Silence(u64::MAX / 2),
        4 => Event::Frozen,
        _ => Event::Spike(a.entre(-70., 70.)),
    };
    match event {
        Event::Nothing => {}
        Event::Silence(long) => {
            run.radio_muette = Some((at_us, at_us + long));
            run.duree_us = if long > 2_000_000 {
                17_000_000
            } else {
                9_000_000
            };
        }
        Event::Frozen => sensors.frozen_us = Some(at_us),
        Event::Spike(size) => {
            let long = a.entre(1e3, 5e3) as u64;
            let mut p = Panne::new(TypePanne::GyroPic, at_us, at_us + long);
            p.amplitude = size;
            p.axe = Some(a.parmi(3));
            run.injecteur = Injecteur::new(&[p]);
        }
    }
    let base = [10_000, (1 << 32) - 4_000_000, (1 << 31) - 3_000_000][a.parmi(3)] / 1000 * 1000;
    Plan {
        run,
        pilot,
        sensors,
        event,
        at_us,
        base,
    }
}

impl Plan {
    fn fly(&self, int: bool) -> (Bilan, Rig) {
        let e = &self.run;
        let mut rig = Rig::new(int, self.sensors, &e.depart, e.graine, self.base);
        rig.watch_us = self.at_us;
        let b = observer(e, LOOP_HZ, &mut rig, &self.pilot, None).unwrap();
        (b, rig)
    }

    /// The limits, written before the first result.
    fn judge(&self, b: &Bilan) -> Option<&'static str> {
        let at = self.at_us;
        let within = |d: Option<u64>, a: u64, b: u64| d.is_some_and(|d| (a..=b).contains(&d));
        if b.commande_invalide || b.moteurs_apres_arret {
            return Some("motors turn after a stop, or a wrong command");
        }
        let long = matches!(self.event, Event::Silence(d) if d > 2_000_000);
        let wanted = match self.event {
            Event::Frozen => within(b.arret_us, at + 40_000, at + 60_000),
            // Before the throttle is up a loss cuts at once: nothing flies.
            _ if long => {
                b.descente_us
                    .is_none_or(|d| (at + 460_000..=at + 510_000).contains(&d))
                    && within(b.coupure_us, at + 460_000, at + 10_600_000)
            }
            // The receiver drops one frame after a jump of the sticks.
            Event::Silence(d) if d >= 440_000 => b.arret_us.is_none() && b.mode == Mode::Pilote,
            _ => b.mode == Mode::Pilote && b.descente_us.is_none() && b.arret_us.is_none(),
        };
        if b.air_cut {
            return Some("cut in the air");
        }
        if !wanted {
            return Some("wrong reaction");
        }
        if b.inclinaison_max > PI / 3. {
            return Some("tilt over 60 degrees");
        }
        if b.montee_sans_radio > 1. {
            return Some("climb over 1 m without radio");
        }
        // After a stop asked by the fault it can only fall.
        if self.event != Event::Frozen && b.impact.is_some_and(|v| v < -6.) {
            return Some("impact over 6 m/s");
        }
        if b.mode == Mode::Pilote {
            if b.agitation > 0.3 {
                return Some("turns over 0.3 rad/s at the end");
            }
            if b.saturation > 0.2 {
                return Some("motors at a limit over 20 % of the end");
            }
            if b.impact.is_some() && b.descente_us.is_none() {
                return Some("fell to the ground");
            }
        }
        None
    }
}

/// How much worse than f32 a flight that nothing else refuses may be.
fn worse(i: &Bilan, f: &Bilan) -> Option<&'static str> {
    let deg = PI / 180.;
    if i.inclinaison_max > f.inclinaison_max + 5. * deg {
        Some("5 degrees more tilt than f32")
    } else if i.erreur_angle_max > f.erreur_angle_max + 3. * deg {
        Some("3 degrees more angle error than f32")
    } else if i.agitation > f.agitation + 0.1 {
        Some("0.1 rad/s more than f32 at the end")
    } else if i.impact.unwrap_or(0.) < f.impact.unwrap_or(0.) - 1. {
        Some("impact 1 m/s harder than f32")
    } else {
        None
    }
}

/// The rules of a flight with contacts or a fault of the drone.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Contact {
    /// Flies on, level again within 2 s, without a contact of the ground.
    Recover,
    /// Never cut.
    FlyOn,
    /// Stopped or not armed, at last this long after the throttle rises (ms).
    Stop(f64),
}

fn judge_contact(want: Contact, r: &FaultReport, rig: &Rig, end_us: u64) -> Option<&'static str> {
    if r.motors_after_cut {
        return Some("motors turn after a stop");
    }
    let stopped = r.final_mode != Mode::Pilote;
    match want {
        Contact::Stop(_) if !stopped => Some("not stopped"),
        Contact::Stop(limit) if r.time_to_cut_ms.is_some_and(|t| t > limit) => Some("late stop"),
        Contact::Stop(_) => None,
        _ if r.cut_us.is_some() || r.zero_output || stopped => Some("stopped without a reason"),
        Contact::Recover if rig.tilted_us + 1_000_000 > end_us => Some("not level again"),
        Contact::Recover if rig.low < 0.5 => Some("fell to the ground"),
        _ => None,
    }
}

fn worse_contact(want: Contact, [i, f]: [&(FaultReport, Rig); 2]) -> Option<&'static str> {
    match want {
        Contact::Stop(_) => {
            let [a, b] = [i, f].map(|x| x.0.time_to_cut_ms.unwrap_or(0.));
            (b > 0. && a > b + 100.).then_some("stops 100 ms later than f32")
        }
        Contact::Recover if i.1.tilted_us > f.1.tilted_us + 150_000 => {
            Some("level 150 ms later than f32")
        }
        Contact::Recover if i.1.low < f.1.low - 0.5 => Some("falls 0.5 m more than f32"),
        _ => None,
    }
}

/// The same random drone as `draw`, in the rig with contacts.
fn contact(kind: u64, seed: u64) -> (FaultTrial, Sensors, Contact, &'static str) {
    let plan = draw(seed, false);
    let a = &mut Alea::new(melanger(seed ^ 0x636f_6e74));
    let base = |fault, start: Etat, seconds: f64| {
        let mut t = FaultTrial::in_flight(&CROSSFIRE, fault, seed);
        t.physique = plan.run.physique;
        t.physique.vent = [0.; 3];
        t.capteurs = plan.run.capteurs;
        t.start = start;
        t.duration_us = (seconds * 1e6) as u64;
        t
    };
    let sensors = Sensors {
        trouble_us: 0,
        frozen_us: None,
        ..plan.sensors
    };
    let ground = Etat {
        position: [0., 0., 0.03],
        ..Etat::default()
    };
    let high = Etat::stationnaire(&CROSSFIRE, 20., [0.; 3]);
    let m = a.parmi(4);
    let stop = |ms| Contact::Stop(ms);
    match kind {
        0 | 1 => {
            // Same sizes as tests/wild_takeoff.rs. Kind 1 comes before the takeoff is confirmed.
            let k = a.entre(0.1, 1.);
            let hit = PlantFault::Impact {
                at_us: [2_000_000, 500_000][kind as usize],
                dv_world: [4., 4., 2.].map(|v| a.entre(-v, v) * k),
                domega_body: [22., 22., 8.].map(|v| a.entre(-v, v) * k * [1., 0.6][kind as usize]),
                duration_us: a.entre(10e3, 50e3) as u64,
            };
            let name = ["knock", "early knock"][kind as usize];
            (base(hit, high, 5.), sensors, Contact::Recover, name)
        }
        2 => {
            // Rates that pass the 34.9 rad/s of the sensor.
            let mut rate = [0.; 3];
            rate[a.parmi(3)] = a.entre(28., 45.) * [-1., 1.][a.parmi(2)];
            let hit = PlantFault::Impact {
                at_us: 2_000_000,
                dv_world: [0.; 3],
                domega_body: rate,
                duration_us: a.entre(10e3, 30e3) as u64,
            };
            (
                base(hit, high, 6.),
                sensors,
                Contact::Recover,
                "very hard knock",
            )
        }
        3 => {
            // Limits in ms of tests/wild_takeoff.rs and examples/harder.rs, for other drones.
            let (fault, ms) = match a.parmi(8) {
                0 => (PlantFault::SwappedMotors(m, (m + 1 + a.parmi(3)) % 4), 800.),
                1 => (PlantFault::WrongProp(m), 1500.),
                2 => (PlantFault::ReversedMotor(m), 1500.),
                3 => (PlantFault::MissingProp(m), 1500.),
                4 => (PlantFault::BlockedGround { arm: Some(m) }, 1000.),
                5 => (PlantFault::BoardYawDeg([90, -90, 180][a.parmi(3)]), 1500.),
                6 => (PlantFault::AllYawReversed, 2200.),
                _ => (PlantFault::UpsideDown { unaware: true }, 200.),
            };
            let mut t = base(fault, ground, 4.);
            if let PlantFault::UpsideDown { .. } = fault {
                t.start = FaultTrial::takeoff(&CROSSFIRE, fault, seed).start;
            }
            (t, sensors, stop(ms), "wrong wiring")
        }
        4 => {
            let start = Etat::stationnaire(&CROSSFIRE, 2.5, [0.; 3]);
            let mut t = base(PlantFault::None, start, 6.);
            t.program = StickProgram::HardLanding {
                drop_us: 2_000_000,
                low_throttle: a.entre(0.03, 0.15),
                catch_z: a.entre(0.05, 0.8),
                touch_and_go: a.parmi(2) == 0,
            };
            (t, sensors, Contact::FlyOn, "landing")
        }
        5 => {
            let mut t = base(PlantFault::None, high, 8.);
            t.start.position[2] = 4.;
            t.program = StickProgram::FastManoeuvres { seed };
            (t, sensors, Contact::FlyOn, "manoeuvres")
        }
        _ => {
            // Up to 8.6 degrees on each axis. The board refuses to start over 11.8.
            let [r, p] = [(); 2].map(|_| a.entre(-0.15, 0.15));
            let mut t = base(PlantFault::None, tilted_ground(r, p), 4.);
            t.program = StickProgram::SlowTakeoff {
                ramp_us: a.entre(2e5, 2e6) as u64,
                peak: 1.15 * plan.pilot.equilibre,
            };
            (t, sensors, Contact::FlyOn, "slope")
        }
    }
}

fn fly_contact(t: &FaultTrial, sensors: Sensors, int: bool) -> (FaultReport, Rig) {
    let mut start = t.start;
    if t.start.cos_inclinaison() < 0. {
        // Turned over after power up: nothing tells the kernel but the acceleration.
        start = Etat::default();
    }
    let mut rig = Rig::new(int, sensors, &start, t.seed, 10_000);
    if t.fault == PlantFault::BoardInverted {
        rig.rest = rig.rest.map(|[x, y, z]| [x, -y, -z]);
    }
    if let PlantFault::Impact {
        at_us, duration_us, ..
    } = t.fault
    {
        rig.watch_us = at_us + duration_us;
    }
    let r = run_fault_with(t, LOOP_HZ, &mut rig).unwrap();
    (r, rig)
}

fn contacts(kind: u64, n: u64, print: bool) -> [usize; 3] {
    let all = four(n, |i| {
        let seed = graine_du_vol(258 + kind, i);
        let (t, sensors, want, name) = contact(kind, seed);
        let [i, f] = [true, false].map(|int| fly_contact(&t, sensors, int));
        let [a, b] = [&i, &f].map(|x| judge_contact(want, &x.0, &x.1, t.duration_us));
        let w = worse_contact(want, [&i, &f]).filter(|_| a.is_none() && b.is_none());
        if print && (a.is_some() || b.is_some() || w.is_some()) {
            let brief = |(r, g): &(FaultReport, Rig)| {
                format!(
                    "{:?} {:?} cut {:?} after {:.0?} ms, tilt {:.0}, low {:.1}, tilted until {}, raw {}",
                    r.final_mode, r.cut_reason, r.cut_us, r.time_to_cut_ms, r.max_tilt_before_cut_deg,
                    g.low, g.tilted_us, g.raw_peak
                )
            };
            println!("  int {}\n  f32 {}", brief(&i), brief(&f));
            println!(
                "{name} seed={seed} {:?} {:?} | int {a:?} | f32 {b:?} | {w:?}",
                t.fault, t.program
            );
        }
        [a.is_some(), b.is_some(), w.is_some()]
    });
    [0, 1, 2].map(|k| all.iter().filter(|r| r[k]).count())
}

/// `n` results in order, on at most four threads.
fn four<T: Send>(n: u64, f: impl Fn(u64) -> T + Sync) -> Vec<T> {
    if std::thread::available_parallelism().is_ok_and(|n| n.get() == 1) {
        return (0..n).map(f).collect();
    }
    use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
    let next = AtomicU64::new(0);
    let work = || {
        let one = || Some(next.fetch_add(1, Relaxed)).filter(|i| *i < n);
        std::iter::from_fn(one)
            .map(|i| (i, f(i)))
            .collect::<Vec<_>>()
    };
    let mut all: Vec<_> = std::thread::scope(|s| {
        let team = [(); 4].map(|_| s.spawn(work));
        team.into_iter().flat_map(|t| t.join().unwrap()).collect()
    });
    all.sort_unstable_by_key(|(i, _)| *i);
    all.into_iter().map(|(_, r)| r).collect()
}

/// Failures of the integer kernel, of f32, and flights only worse than f32.
fn campaign(n: u64, hard: bool, print: bool) -> [usize; 3] {
    let all = four(n, |i| {
        let seed = graine_du_vol(257, i);
        let plan = draw(seed, hard);
        let ((int, rig), (float, _)) = (plan.fly(true), plan.fly(false));
        let [a, b] = [&int, &float].map(|b| plan.judge(b));
        let unfed = rig.board().is_some_and(|(us, ..)| us > 4000);
        let a = a.or(unfed.then_some("watchdog would reset"));
        let w = worse(&int, &float)
            .filter(|_| plan.event != Event::Frozen && a.is_none() && b.is_none());
        if print && (a.is_some() || b.is_some() || w.is_some()) {
            let brief = |b: &Bilan| {
                format!(
                    "{:?} descent {:?} cut {:?} stop {:?} tilt {:.2} impact {:.1?} climb {:.2}",
                    b.mode,
                    b.descente_us,
                    b.coupure_us,
                    b.arret_us,
                    b.inclinaison_max,
                    b.impact,
                    b.montee_sans_radio
                )
            };
            println!("  int {}\n  f32 {}", brief(&int), brief(&float));
            println!(
                "hard={hard} seed={seed} {:?} at {} start {:.1} m, {} trouble | int {a:?} {:?} raw {} | f32 {b:?} | {w:?}",
                plan.event, plan.at_us, plan.run.depart.position[2], plan.sensors.trouble_us,
                rig.board(), rig.raw_peak,
            );
        }
        [a.is_some(), b.is_some(), w.is_some()]
    });
    [0, 1, 2].map(|k| all.iter().filter(|r| r[k]).count())
}

#[test]
#[ignore = "long campaign"]
fn random_flights() {
    let n = std::env::var("FLIGHTS").map_or(2000, |n| n.parse().unwrap());
    for hard in [false, true] {
        let [int, float, worse] = campaign(n, hard, true);
        println!("random hard={hard}: {n} flights, int {int}, f32 {float}, only worse {worse}");
    }
}

#[test]
#[ignore = "long campaign"]
fn random_contacts() {
    let n = std::env::var("FLIGHTS").map_or(1000, |n| n.parse().unwrap());
    for kind in 0..7 {
        let name = contact(kind, 1).3;
        let [int, float, worse] = contacts(kind, n, true);
        println!("contact {name}: {n} flights, int {int}, f32 {float}, only worse {worse}");
    }
}

/// Half an hour with sticks, gusts and a drifting gyro, across the wrap of a 32 bit clock.
#[test]
#[ignore = "long campaign"]
fn half_an_hour() {
    let all = four(8, |seed| {
        let mut plan = draw(graine_du_vol(259, seed), false);
        plan.run.depart = Etat::stationnaire(&CROSSFIRE, 3., [0.; 3]);
        plan.run.duree_us = 1_800_000_000;
        plan.run.radio_muette = None;
        plan.run.injecteur = Injecteur::default();
        plan.run.gusts = (seed % 2 == 1).then_some(Gusts::STRONG.scaled(0.5));
        plan.event = Event::Nothing;
        plan.pilot.altitude = Some(3.);
        plan.sensors.frozen_us = None;
        plan.sensors.trouble_us = 200_000;
        plan.sensors.drift = plan.sensors.drift.map(|d| d * 0.2);
        plan.base = (1 << 32) - 600_000_000 - 704;
        [true, false].map(|int| {
            let (b, rig) = plan.fly(int);
            (
                plan.judge(&b),
                b.erreur_angle_max.to_degrees(),
                b.inclinaison_max.to_degrees(),
                b.fin,
                rig.board(),
            )
        })
    });
    for [i, f] in all {
        println!("int {:?} error {:.2} tilt {:.1} at {:.1?} {:?} | f32 {:?} error {:.2} tilt {:.1} at {:.1?}",
            i.0, i.1, i.2, i.3.position, i.4, f.0, f.1, f.2, f.3.position);
        assert_eq!(i.0, None);
        assert!(i.1 < f.1 + 1.);
    }
}

/// Counts at the limits, any stick, lost readings and pauses. Then the drone rests: it must arm.
#[test]
#[ignore = "long campaign"]
fn noise_at_the_limits() {
    let bad: Vec<String> = four(2000, |seed| {
        let mut a = Alea::new(melanger(seed));
        let mut rig = Rig::new(true, Sensors::default(), &Etat::default(), seed, 10_000);
        rig.warm([0., 0., G]);
        rig.sensors.trouble_us = [0, 100_000][a.parmi(2)];
        let kind = a.parmi(4);
        let mut raw = [[0i16; 3]; 2];
        let ms = 1 + a.parmi(40) as u64;
        let mut c = Consigne {
            age_us: 0,
            active: true,
            axes: [0.; 3],
            gaz: 0.,
        };
        for t in (0..1_000_000).step_by(500) {
            if t % (ms * 500) == 0 {
                let peak = [32767., 30069., 12000., 3000.][kind];
                let mut any = |p: f64| [-p, p, 0., a.entre(-p, p)][a.parmi(4)] as i16;
                raw = [[(); 3].map(|_| any(peak)), [(); 3].map(|_| any(32767.))];
            }
            raw[0][0] ^= (t / 500 % 2) as i16;
            if t % 20_000 == 0 {
                c.axes = [0.5, 0.5, 2.].map(|v| a.entre(-v, v));
                c.gaz = a.unite();
            }
            c.age_us = (t % 20_000) as i64;
            rig.trouble(t);
            let out = rig.tick(rig.start_us + t, raw, Some(c));
            assert!(out.moteurs.iter().all(|m| (0.0..=1.0).contains(m)));
        }
        let mut last = None;
        for t in (1_000_000..6_000_000u64).step_by(500) {
            let raw = [[0, 0, (t / 500 % 2) as i16], [0, 0, 2048]];
            let c = Consigne {
                age_us: (t % 20_000) as i64,
                active: t > 5_900_000,
                axes: [0.; 3],
                gaz: 0.,
            };
            last = Some(rig.tick(rig.start_us + t, raw, Some(c)));
        }
        let out = last.unwrap();
        let level = out.angles[0].abs() < 0.03 && out.angles[1].abs() < 0.03;
        (out.mode != Mode::Pilote || !level)
            .then(|| format!("seed {seed} kind {kind} {out:?} {:?}", rig.board()))
    })
    .into_iter()
    .flatten()
    .collect();
    for b in bad.iter().take(12) {
        println!("{b}");
    }
    println!(
        "at the limits: 2000 flights, {} do not arm again",
        bad.len()
    );
}

/// A calm hover at 3 m, armed on the ground before.
fn hover(seconds: u64, event: Event, at_us: u64) -> Plan {
    let start = Etat::stationnaire(&CROSSFIRE, 3., [0.; 3]);
    let mut run = Essai::new(&CROSSFIRE, start, seconds * 1_000_000, 257);
    run.imu_hz = LOOP_HZ;
    Plan {
        run,
        pilot: Pilote::new(&CROSSFIRE, Some(3.)),
        sensors: Sensors::default(),
        event,
        at_us,
        base: 10_000,
    }
}

/// The sensor reads up to 34.9 rad/s, the kernel up to 32. One reading in between stopped the motors.
#[test]
fn a_short_knock_over_the_gyro_range_does_not_stop_the_flight() {
    for (long_us, flies) in [(500, true), (45_000, true), (55_000, false)] {
        for size in [-33., 33., 60.] {
            let mut plan = hover(2, Event::Spike(size), 1_000_000);
            // The yaw: the drone stays level, whatever the kernel believes.
            let mut knock = Panne::new(TypePanne::GyroPic, plan.at_us, plan.at_us + long_us);
            (knock.amplitude, knock.axe) = (size, Some(2));
            plan.run.injecteur = Injecteur::new(&[knock]);
            let (b, _) = plan.fly(true);
            assert_eq!(
                b.mode == Mode::Pilote,
                flies,
                "{size} for {long_us} us: {b:?}"
            );
            let stop = plan.at_us + 49_000..=plan.at_us + 52_000;
            assert!(flies || stop.contains(&b.arret_us.unwrap()), "{b:?}");
        }
    }
}

/// With strong motors the descent throttle was above the hover: up for 10 s, then a cut in the air.
#[test]
fn a_radio_loss_never_climbs_away() {
    for grams in [250., 310., 537., 700., 900.] {
        let mut plan = hover(13, Event::Silence(u64::MAX / 2), 1_000_000);
        let thrust = grams * 0.001 * G;
        plan.run.physique.poussee_max_moteur = thrust;
        plan.run.radio_muette = Some((plan.at_us, u64::MAX));
        plan.pilot.equilibre = CROSSFIRE.poids_n() / (4. * thrust);
        let (b, _) = plan.fly(true);
        assert_eq!(plan.judge(&b), None, "{grams} g: {b:?}");
        assert!(
            b.montee_sans_radio < 0.1 && b.impact.unwrap() > -5.,
            "{grams} g: {b:?}"
        );
    }
}

/// A small part of the campaign.
#[test]
fn some_random_flights() {
    for hard in [false, true] {
        let [int, float, worse] = campaign(16, hard, true);
        assert!(int <= float && worse == 0, "{int} {float} {worse}");
    }
    // Knocks, landings, manoeuvres and slopes.
    for kind in [0, 1, 4, 5, 6] {
        assert_eq!(contacts(kind, 8, true), [0; 3], "{}", contact(kind, 1).3);
    }
}

#[path = "hunt/wiring.rs"]
mod wiring;
