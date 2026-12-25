//! The whole path on a PC: i-BUS bytes and sensor registers in, DShot words out, both drones,
//! with the simulated physics. The bytes arrive one by one at 115200 baud.
use controle::{frames::dshot, guard, Profil};
use drivers::{
    arming::{Reason, State},
    dshot::{decode, Telemetry},
    flight::Flight,
    icm42688::{Fault, Rotation},
    radio::{Feel, Link, Mapping, Radio},
};
use simu::{
    aide::{Aide, Genre},
    boucle::Essai,
    campagne::{observer, Bilan},
    controleur::{bande_regime, Consigne, Controleur, Mesures, Mode, Noyau, Sortie},
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
    pilote::{Manoeuvre, Pilote},
};
use std::collections::VecDeque;
mod common;
use common::{ibus_frame, line, with_checksum, FakeImu, Rng};

/// Time on the ground before the simulated flight: sensor start and good radio.
const GROUND_US: u64 = 1_200_000;
/// Only for this test, the real motors are not known.
const POLES: u8 = 14;
/// Chip x points left, chip y points back.
const TURN: [[i8; 3]; 3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]];

#[derive(Clone, Copy, Default)]
struct Faults {
    /// From this flight time the receiver sends its failsafe frames.
    failsafe_us: Option<u64>,
    /// The bus is dead in this window.
    bus_us: Option<(u64, u64)>,
    /// The sensor gives a saturated axis in this window.
    saturated_us: Option<(u64, u64)>,
    /// One byte in this number is damaged.
    noise: Option<u32>,
    /// The switch is off from this time.
    off_us: Option<u64>,
}

struct Chain<const F: u32> {
    flight: Flight<F>,
    chip: FakeImu,
    /// Bytes on the wire, with their arrival time.
    wire: VecDeque<(u64, u8)>,
    frame_us: Option<u64>,
    faults: Faults,
    rng: Rng,
    /// Flight time of the first zero words after flying, and largest word after that.
    stopped_us: Option<u64>,
    after_stop: u16,
    flying: bool,
    state: State,
    imu_fault: Option<Fault>,
    /// Loops where the kernel followed the speed of the motors.
    followed: u32,
}

impl<const F: u32> Chain<F> {
    fn new(p: &ParamsDrone, faults: Faults) -> Self {
        Self::with_feel(p, faults, Feel::Normal)
    }

    fn with_feel(p: &ParamsDrone, faults: Faults, feel: Feel) -> Self {
        let profile = Profil {
            gaz_descente: (p.commande_equilibre() * 0.745) as f32,
            angles: [0.; 3],
            drag: (p.trainee_lineaire_n_s_m / p.masse_totale_kg) as f32,
            frequence: p.filtre_coupe_bande_hz as f32,
            bande: bande_regime(p, F),
        };
        let radio = Radio::new(Mapping {
            feel,
            ..Mapping::ASSUMED
        })
        .unwrap();
        let board = Rotation::new(TURN).unwrap();
        let mut c = Self {
            flight: Flight::new(radio, board, profile, true).unwrap(),
            chip: FakeImu::default(),
            wire: VecDeque::new(),
            frame_us: None,
            faults: Faults::default(),
            rng: Rng(42),
            stopped_us: None,
            after_stop: 0,
            flying: false,
            state: State::Disarmed,
            imu_fault: None,
            followed: 0,
        };
        let step = u64::from(1_000_000 / F);
        for t in (0..GROUND_US).step_by(step as usize) {
            if t % 10_000 == 0 {
                c.send(t, [1500, 1500, 1000, 1500, 1000, 1000]);
            }
            let (words, _) = c.loop_once(t, [0.; 3], [0., 0., 9.81], None, None);
            assert_eq!(words, [0; 4], "no motor on the ground");
        }
        assert_eq!((c.state, c.imu_fault), (State::Disarmed, None));
        c.faults = faults;
        c
    }

    fn send(&mut self, t: u64, first: [u16; 6]) {
        let mut channels = [1500; 14];
        channels[..6].copy_from_slice(&first);
        for (i, mut b) in ibus_frame(channels).into_iter().enumerate() {
            if self.faults.noise.is_some_and(|n| self.rng.below(n) == 0) {
                b ^= 1 << self.rng.below(8);
            }
            self.wire.push_back((t + 87 * (i as u64 + 1), b));
        }
    }

    /// Body axes in, motor words out.
    fn loop_once(
        &mut self,
        t: u64,
        gyro: [f64; 3],
        accel: [f64; 3],
        rpm: Option<f32>,
        assist: Option<guard::Request>,
    ) -> ([u16; 4], controle::Sortie) {
        while self.wire.front().is_some_and(|(date, _)| *date <= t) {
            let (_, b) = self.wire.pop_front().unwrap();
            self.flight.radio.push(b, t);
        }
        let chip_axes = |v: [f64; 3]| {
            [0, 1, 2].map(|i| {
                (0..3)
                    .map(|row| f64::from(TURN[row][i]) * v[row])
                    .sum::<f64>()
            })
        };
        let raw = |v: f64, scale: f64| {
            if v.is_nan() {
                i16::MIN
            } else {
                (v / scale).round().clamp(-32766., 32767.) as i16
            }
        };
        let a = chip_axes(accel).map(|v| raw(v, 16. * 9.80665 / 32768.));
        let g = chip_axes(gyro).map(|v| raw(v, 2000f64.to_radians() / 32768.));
        self.chip.raw = [a[0], a[1], a[2], g[0], g[1], g[2]];
        let now = |w: Option<(u64, u64)>| {
            w.is_some_and(|(a, b)| (a + GROUND_US..b + GROUND_US).contains(&t))
        };
        self.chip.dead = now(self.faults.bus_us);
        if now(self.faults.saturated_us) {
            self.chip.raw[3] = 32767;
        }
        self.chip.sample();
        let out = self.flight.tick(&mut self.chip, t, rpm, assist);
        self.state = out.state;
        self.imu_fault = out.imu;
        let words = out.frames.map(|f| {
            let (value, telemetry) = dshot(f, true).expect("checksum");
            assert!(!telemetry && !(1..=47).contains(&value));
            value
        });
        (words, out.kernel)
    }
}

/// ESC side: shortest exact form of the period, in µs.
fn telemetry(rpm: f64) -> u32 {
    let period = (120e6 / (rpm * f64::from(POLES))).round() as u32;
    let exponent = (0..8).find(|e| period >> e < 512).unwrap();
    line(with_checksum((exponent << 9 | period >> exponent) as u16))
}

impl<const F: u32> Controleur for Chain<F> {
    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let t = m.temps_us + GROUND_US;
        if let Some(c) = radio {
            let date = m.temps_us - c.age_us as u64;
            if self.frame_us != Some(date) {
                self.frame_us = Some(date);
                let stick = |v: f64, limit: f64| {
                    let us = v / limit * 492. + 8. * v.signum() * f64::from(u8::from(v != 0.));
                    (1500. + us).round() as u16
                };
                let since = |d: Option<u64>| d.is_some_and(|d| m.temps_us >= d);
                let throttle = if since(self.faults.failsafe_us) {
                    900
                } else {
                    (1000. + 1000. * c.gaz).round() as u16
                };
                let arm = if since(self.faults.off_us) {
                    1000
                } else {
                    2000
                };
                let assist = if m.aide_demandee { 2000 } else { 1000 };
                let [x, y, z] = c.axes;
                let sticks = [stick(x, 0.5), stick(y, 0.5), throttle, stick(-z, 2.)];
                self.send(t, [sticks[0], sticks[1], sticks[2], sticks[3], arm, assist]);
            }
        }
        let rpm = m.regime.filter(|r| *r > 500.).and_then(|r| {
            let answer = decode(telemetry(r)).unwrap();
            assert!(matches!(answer, Telemetry::Period(_)));
            answer.rpm(POLES)
        });
        let assist = aide.map(|a| guard::Request {
            age_us: a.age_us,
            enabled: a.active,
            axes: a.axes.map(|v| v as f32),
            throttle: a.gaz as f32,
        });
        let (words, kernel) = self.loop_once(t, m.gyro, m.accel, rpm, assist);
        self.followed += u32::from(kernel.regime_suivi);
        let off = words == [0; 4];
        if self.stopped_us.is_some() {
            self.after_stop = self.after_stop.max(*words.iter().max().unwrap());
        } else if off && self.flying {
            self.stopped_us = Some(m.temps_us);
        }
        self.flying |= !off;
        Sortie {
            moteurs: words.map(|w| f64::from(w.saturating_sub(48)) / 1999.),
            angles: kernel.angles.map(f64::from),
            mode: match kernel.mode {
                guard::Mode::Idle => Mode::Repos,
                guard::Mode::Pilot => Mode::Pilote,
                guard::Mode::Descent => Mode::Descente,
                guard::Mode::Cut => Mode::Coupure,
                guard::Mode::Stop => Mode::Arret,
            },
            aide_suivie: kernel.assisted,
            regime_suivi: kernel.regime_suivi,
        }
    }
}

fn trial(p: &'static ParamsDrone, seconds: u64) -> (Essai, Pilote) {
    let start = Etat::stationnaire(p, 3.0, [0.; 3]);
    let mut pilot = Pilote::new(p, Some(3.0));
    pilot.manoeuvres[0] = Some(Manoeuvre {
        debut_us: 1_000_000,
        fin_us: 1_600_000,
        axes: [0.2, -0.15, 0.5],
    });
    (Essai::new(p, start, seconds * 1_000_000, 11), pilot)
}

fn fly<const F: u32>(
    p: &'static ParamsDrone,
    seconds: u64,
    faults: Faults,
    silent: Option<(u64, u64)>,
) -> (Bilan, Chain<F>) {
    let (mut e, pilot) = trial(p, seconds);
    e.radio_muette = silent;
    let mut c = Chain::<F>::new(p, faults);
    let b = observer(&e, F, &mut c, &pilot, None).unwrap();
    assert!(!b.commande_invalide && !b.moteurs_apres_arret);
    println!("{} {F} Hz {:?} {b:?}", p.nom, c.state);
    (b, c)
}

/// Runs a check on both drones, at the slowest and the fastest loop.
macro_rules! everywhere {
    ($check:ident) => {
        for p in TOUS {
            $check::<400>(p);
            $check::<8000>(p);
        }
    };
}

fn same_flight<const F: u32>(p: &'static ParamsDrone) {
    let (e, pilot) = trial(p, 6);
    let mut direct = Noyau::<F>::new(p, [0.; 3]).unwrap();
    let a = observer(&e, F, &mut direct, &pilot, None).unwrap();
    let (b, c) = fly::<F>(p, 6, Faults::default(), None);
    assert_eq!((c.state, b.mode), (State::Armed, Mode::Pilote));
    assert!(b.impact.is_none() && b.inclinaison_max > 0.15);
    assert!(
        (a.inclinaison_max - b.inclinaison_max).abs() < 0.02,
        "{a:?}"
    );
    assert!(
        (b.erreur_angle_max - a.erreur_angle_max).abs() < 0.01,
        "{a:?}"
    );
    assert!(b.agitation < a.agitation * 1.3 + 0.01, "{a:?}");
    assert!((b.fin.position[2] - a.fin.position[2]).abs() < 0.2, "{a:?}");
    if bande_regime(p, F).is_some() {
        assert!(c.followed > 5 * F, "motor speed followed: {}", c.followed);
    }
}
#[test]
fn a_normal_flight_is_the_same_as_without_drivers() {
    everywhere!(same_flight);
}

fn silence<const F: u32>(p: &'static ParamsDrone) {
    // The radio comes back at 7 s with the switch still on.
    let (b, c) = fly::<F>(p, 8, Faults::default(), Some((2_000_000, 7_000_000)));
    let (down, cut) = (b.descente_us.unwrap(), b.coupure_us.unwrap());
    assert!((2_470_000..2_510_000).contains(&down), "{down}");
    assert!(
        (2_999_000..3_003_000).contains(&(cut - down)),
        "{}",
        cut - down
    );
    assert_eq!((c.stopped_us, c.after_stop), (Some(cut), 0));
    assert_eq!(c.state, State::Blocked(Reason::RadioLost));
}
#[test]
fn radio_silence_lands_then_cuts_and_stays_cut() {
    everywhere!(silence);
}

fn failsafe<const F: u32>(p: &'static ParamsDrone) {
    let faults = Faults {
        failsafe_us: Some(2_000_000),
        ..Faults::default()
    };
    let (b, c) = fly::<F>(p, 6, faults, None);
    // The frames look fresh, but the descent starts with the first one.
    let (down, cut) = (b.descente_us.unwrap(), b.coupure_us.unwrap());
    assert!((2_002_000..2_006_000).contains(&down), "{down}");
    assert_eq!((c.stopped_us, c.after_stop), (Some(cut), 0));
    assert_eq!(c.flight.radio.link(), Link::Failsafe);
}
#[test]
fn failsafe_frames_start_the_descent() {
    everywhere!(failsafe);
}

fn sensor<const F: u32>(p: &'static ParamsDrone) {
    let window = Some((2_000_000, 2_010_000));
    let bus = Faults {
        bus_us: window,
        ..Faults::default()
    };
    let saturated = Faults {
        saturated_us: window,
        ..Faults::default()
    };
    for faults in [bus, saturated] {
        let (b, c) = fly::<F>(p, 3, faults, None);
        let stop = c.stopped_us.unwrap();
        assert!((2_000_000..=2_002_500).contains(&stop), "{stop}");
        assert_eq!(b.arret_us, Some(stop));
        // The sensor is good again, the switch is still on: no motor.
        assert_eq!((c.after_stop, c.imu_fault), (0, None));
        assert_eq!(c.state, State::Blocked(Reason::Imu));
    }
}
#[test]
fn a_sensor_fault_stops_the_motors_for_good() {
    everywhere!(sensor);
}

#[test]
fn a_short_sensor_fault_is_held_at_8_khz() {
    for p in TOUS {
        let faults = Faults {
            bus_us: Some((2_000_000, 2_001_000)),
            ..Faults::default()
        };
        let (b, c) = fly::<8000>(p, 3, faults, None);
        assert_eq!((c.state, b.arret_us), (State::Armed, None));
        assert!(b.impact.is_none());
    }
}

fn damaged<const F: u32>(p: &'static ParamsDrone) {
    // One byte in 60: about 4 frames in 10 are lost.
    let faults = Faults {
        noise: Some(60),
        ..Faults::default()
    };
    let (b, c) = fly::<F>(p, 6, faults, None);
    assert_eq!((c.state, b.descente_us), (State::Armed, None));
    assert!(b.impact.is_none() && b.inclinaison_max > 0.15);
    assert!(c.flight.radio.rejected_frames() > 50);
}
#[test]
fn damaged_bytes_do_not_disturb_the_flight() {
    everywhere!(damaged);
}

fn switch_off<const F: u32>(p: &'static ParamsDrone) {
    let faults = Faults {
        off_us: Some(2_000_000),
        ..Faults::default()
    };
    let (_, c) = fly::<F>(p, 3, faults, None);
    // One frame lasts 2.8 ms, then the next loop reads it.
    let stop = c.stopped_us.unwrap();
    assert!((2_002_500..2_005_500).contains(&stop), "{stop}");
    assert_eq!((c.after_stop, c.state), (0, State::Disarmed));
}
#[test]
fn the_switch_stops_the_motors_at_once() {
    everywhere!(switch_off);
}

fn assistance<const F: u32>(p: &'static ParamsDrone) {
    let (e, mut pilot) = trial(p, 4);
    for (window, followed) in [(Some((2_000_000, 3_000_000)), true), (None, false)] {
        pilot.aide_us = window;
        let mut c = Chain::<F>::new(p, Faults::default());
        let aide = Aide::new(p, Genre::Stationnaire { altitude: 3.0 });
        let b = observer(&e, F, &mut c, &pilot, Some(aide)).unwrap();
        assert_eq!((b.aide_suivie, c.state), (followed, State::Armed));
        assert!(b.impact.is_none());
    }
}
#[test]
fn the_assist_needs_its_switch() {
    everywhere!(assistance);
}

fn three_feels<const F: u32>(p: &'static ParamsDrone) {
    // Same stick program: calm moves less, lively moves more, all stay safe.
    let (e, pilot) = trial(p, 4);
    let mut tilts = [0.0; 3];
    for (i, feel) in Feel::ALL.into_iter().enumerate() {
        let mut c = Chain::<F>::with_feel(p, Faults::default(), feel);
        let b = observer(&e, F, &mut c, &pilot, None).unwrap();
        assert!(!b.commande_invalide && !b.moteurs_apres_arret);
        assert!(b.impact.is_none(), "{feel:?}: {b:?}");
        assert_eq!((c.state, b.mode), (State::Armed, Mode::Pilote));
        assert!(
            b.inclinaison_max <= f64::from(Mapping::ASSUMED.max_tilt) + 0.02,
            "{feel:?}: {b:?}"
        );
        tilts[i] = b.inclinaison_max;
    }
    assert!(
        tilts[0] > 0.0 && tilts[0] < tilts[1] && tilts[1] < tilts[2],
        "{tilts:?}"
    );
}
#[test]
fn all_three_feels_fly_both_drones_safely() {
    everywhere!(three_feels);
}
