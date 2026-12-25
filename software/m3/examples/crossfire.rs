//! Inputs for `probe/integer.rs`, recorded in simulated flights of the small drone.
//! Usage: crossfire calm|gusts|loss|late|random|readme RATE > FILE
#![allow(dead_code)]
use fixed::{Command, Kernel, Mode, Output, Sample, Settings};
use simu::{
    boucle::{simuler, Essai},
    capteurs::{Injecteur, Panne, TypePanne::PerteRadio},
    controleur::{Consigne, Controleur, Mesures, Mode as State, Sortie},
    effects::Gusts,
    modele::Etat,
    params_generes::{GRAVITE_M_S2, PETIT_DRONE},
    pilote::Pilote,
};

pub const NAMES: [&str; 6] = ["calm", "gusts", "loss", "late", "random", "readme"];

pub struct Record {
    pub setup: [u32; 4],
    /// Input and output of each call.
    pub ticks: Vec<([u32; 15], [u32; 13])>,
}

fn output(s: &Output) -> [u32; 13] {
    let [a, b, c, d] = s.motors.map(u32::from);
    let [x, y, z] = s.angles_urad.unwrap_or_default().map(|x| x as u32);
    let present = s.angles_urad.is_some().into();
    let reason = s.reason.map_or(0, |r| r as u32 + 1);
    let (mode, level, fault) = (s.mode as u32, s.level as u32, s.fault as u32);
    [
        a,
        b,
        c,
        d,
        s.armed.into(),
        mode,
        reason,
        level,
        fault,
        present,
        x,
        y,
        z,
    ]
}

struct Board {
    kernel: Kernel,
    ticks: Vec<([u32; 15], [u32; 13])>,
    calls: u32,
    /// Slots lost together, once per half second.
    lost: u32,
    hz: u32,
    last: Option<[f64; 4]>,
}

impl Board {
    fn new(settings: &Settings, lost: u32) -> Self {
        Self {
            kernel: Kernel::new(settings),
            ticks: vec![],
            calls: 0,
            lost,
            hz: settings.hz,
            last: None,
        }
    }
    fn step(&mut self, s: &Sample, radio: Option<Command>) -> Output {
        let out = self.kernel.step(s, radio);
        let signed = |x: i16| i32::from(x) as u32;
        let mut words = [0; 15];
        words[0] = s.time_us as u32;
        words[1] = s.imu_us as u32;
        words[2..5].copy_from_slice(&s.gyro.map(signed));
        words[5..8].copy_from_slice(&s.accel.map(signed));
        words[8] = u32::from(s.gyro_valid)
            | u32::from(s.accel_valid) << 1
            | u32::from(s.battery_mv.is_some()) << 2
            | u32::from(radio.is_some()) << 3
            | u32::from(radio.is_some_and(|r| r.enabled)) << 4;
        words[9] = s.battery_mv.unwrap_or(0).into();
        if let Some(r) = radio {
            words[10] = u32::try_from(r.age_us).expect("radio age");
            words[11..14].copy_from_slice(&r.axes.map(signed));
            words[14] = r.throttle.into();
        }
        self.ticks.push((words, output(&out)));
        out
    }
}

impl Controleur for Board {
    fn pas(&mut self, m: &Mesures, pilot: Option<Consigne>, _: Option<Consigne>) -> Sortie {
        self.calls += 1;
        let missed = self.calls > self.hz && self.calls % (self.hz / 2) < self.lost;
        let sortie = |moteurs, mode| Sortie {
            moteurs,
            angles: [0.; 3],
            mode,
            aide_suivie: false,
            regime_suivi: false,
        };
        if let (true, Some(last)) = (missed, self.last) {
            return sortie(last, State::Pilote);
        }
        let sample = Sample {
            time_us: m.temps_us,
            imu_us: m.imu_us,
            gyro: m.gyro.map(|x| (x * 1024.).round() as i16),
            accel: m.accel.map(|x| (x * 200.).round() as i16),
            gyro_valid: true,
            accel_valid: true,
            // A few mV of noise around a full battery. Assumption.
            battery_mv: Some(12000 + (self.calls % 7) as u16 * 3),
        };
        let radio = pilot.map(|p| Command {
            age_us: p.age_us,
            enabled: p.active,
            axes: p.axes.map(|x| (x * 1000.).round() as i16),
            throttle: (p.gaz * 2000.).round() as u16,
        });
        let out = self.step(&sample, radio);
        let motors = out.motors.map(|x| f64::from(x) / 2000.);
        self.last = Some(motors);
        let mode = match out.mode {
            Mode::Idle => State::Repos,
            Mode::Pilot => State::Pilote,
            Mode::Descent => State::Descente,
            Mode::Cut => State::Coupure,
            Mode::Stop => State::Arret,
        };
        sortie(motors, mode)
    }
}

fn random(board: &mut Board) {
    let mut seed = 1u32;
    let mut draw = |low: i32, high: i32| {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        low + (seed % (high - low + 1) as u32) as i32
    };
    let period = 1_000_000 / board.hz;
    let mut time = 0;
    for tick in 0..8000 {
        time += period + if tick == 500 { 2500 } else { 0 };
        let sample = Sample {
            time_us: time.into(),
            imu_us: time.into(),
            gyro: [draw(-512, 512), draw(-512, 512), draw(0, 4096)].map(|x| x as i16),
            accel: [draw(-100, 100), draw(-100, 100), draw(1862, 2062)].map(|x| x as i16),
            gyro_valid: true,
            accel_valid: true,
            battery_mv: Some(draw(11900, 12100) as u16),
        };
        let axes = [draw(-1000, 1000), draw(-1000, 1000), draw(-5000, 5000)];
        let throttle = if tick == 0 { 0 } else { draw(0, 2000) as u16 };
        let radio = (!(6000..6400).contains(&tick)).then_some(Command {
            age_us: 0,
            enabled: true,
            axes: axes.map(|x| x as i16),
            throttle,
        });
        board.step(&sample, radio);
    }
}

/// The inputs of the worst trace of `fixed/tools/probe.rs`: a late call closes a descent window.
fn readme(board: &mut Board) {
    let p = 1_000_000 / board.hz;
    for i in 1..=650_000 / p {
        let last = i == 650_000 / p;
        let time = u64::from(i * p + if last { 2500 } else { 0 });
        let sample = Sample {
            time_us: time,
            imu_us: time,
            gyro: [(i % 7) as i16, -27, 35],
            accel: [4, -2, 1600 + (i % 3) as i16],
            gyro_valid: true,
            accel_valid: true,
            battery_mv: Some(11700),
        };
        let radio = (i * p <= 300_000).then_some(Command {
            age_us: 0,
            enabled: true,
            axes: [50, -100, 200],
            throttle: if i == 1 { 0 } else { 850 },
        });
        board.step(&sample, radio);
    }
}

/// Same drone, IMU at 500 Hz and radio loss as `simu/tests/crossfire.rs`, 400 g per motor.
pub fn record(name: &str, hz: u32) -> Record {
    let drone = &PETIT_DRONE;
    let seconds = match name {
        "gusts" => 11,
        "loss" => 9,
        _ => 5,
    };
    let mut run = Essai::new(drone, Etat::default(), seconds * 1_000_000, 210);
    run.imu_hz = 500;
    run.retard = (hz / 500) as usize;
    run.regime_perdu = Some((0, u64::MAX));
    run.gusts = (name == "gusts").then_some(Gusts::STRONG);
    if name == "loss" {
        run.injecteur = Injecteur::new(&[Panne::new(PerteRadio, 3_000_000, u64::MAX)]);
    }
    run.physique.poussee_max_moteur = 0.4 * GRAVITE_M_S2;
    let mut pilot = Pilote::new(drone, Some(2.));
    pilot.equilibre = drone.poids_n() / (4. * run.physique.poussee_max_moteur);
    let settings = Settings {
        hz,
        descent: (2000. * 0.744 * pilot.equilibre).round() as u16,
        drag_milli: (1000. * run.physique.trainee / run.physique.masse).round() as u16,
        ..Settings::default()
    };
    // The kernel accepts 2500 µs more than a period: as many whole periods as possible.
    let lost = if name == "late" { hz * 25 / 10_000 } else { 0 };
    let settings = if name == "readme" {
        Settings {
            hz,
            ..Settings::default()
        }
    } else {
        settings
    };
    let mut board = Board::new(&settings, lost);
    if name == "readme" {
        readme(&mut board);
    } else if name == "random" {
        random(&mut board);
    } else {
        simuler(&run, hz, &mut board, &pilot, None, |_| {}).expect("flight");
    }
    let (descent, drag) = (settings.descent.into(), settings.drag_milli.into());
    Record {
        setup: [hz, descent, drag, settings.soft_descent.into()],
        ticks: board.ticks,
    }
}

fn main() {
    let arguments: Vec<_> = std::env::args().collect();
    let [_, name, hz] = &arguments[..] else {
        panic!("crossfire {} RATE", NAMES.join("|"));
    };
    assert!(NAMES.contains(&name.as_str()), "one of {NAMES:?}");
    let all = record(name, hz.parse().expect("rate"));
    let mut modes = [0; 5];
    let line = |words: &[u32]| {
        let words: Vec<_> = words.iter().map(|x| format!("{x:#x}")).collect();
        println!("{}", words.join(" "));
    };
    line(&all.setup);
    for (input, output) in &all.ticks {
        line(input);
        modes[output[5] as usize] += 1;
    }
    eprintln!("{name} {hz} Hz: calls in idle, pilot, descent, cut, stop: {modes:?}");
}
