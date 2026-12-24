//! Independent review (issue 66). Each test proved a defect that is now fixed.
use controle::{
    guard::{Mode, Request},
    *,
};
const STEP: u64 = 125;

struct Bench {
    kernel: Vol<8000>,
    tick: u64,
}
impl Bench {
    fn new() -> Self {
        let kernel = Vol::initialiser(Profil {
            gaz_descente: 0.2601675,
            angles: [0.; 3],
            drag: 0.1344,
            frequence: 68.,
            bande: None,
        });
        Self {
            kernel: kernel.unwrap(),
            tick: 0,
        }
    }
    /// One loop on a quiet sensor. `up` is the true vertical in body axes.
    fn step(
        &mut self,
        roll_rate: f32,
        up: [f32; 3],
        radio: Option<Request>,
        assist: Option<Request>,
    ) -> Sortie {
        self.tick += 1;
        let t = self.tick * STEP;
        let noise = (self.tick % 2) as f32 * 1e-4;
        let m = Mesures {
            temps_us: t,
            imu_us: t,
            gyro: [roll_rate + noise, 0., 0.],
            accel: up.map(|x| x * 9.81),
            rpm: None,
            aide_demandee: true,
        };
        self.kernel.pas(m, radio, assist)
    }
    /// Turned by hand around the forward axis, switch off, then one second at rest.
    fn roll_by_hand(&mut self, angle: f32) -> [f32; 3] {
        for i in 1..=8000 {
            let (s, c) = (angle * i as f32 / 8000.).sin_cos();
            let out = self.step(angle, [0., s, c], sticks(false), None);
            assert_eq!(out.mode, Mode::Idle);
        }
        let up = [0., angle.sin(), angle.cos()];
        for _ in 0..8000 {
            self.step(0., up, sticks(false), None);
        }
        up
    }
}
/// Sticks at the centre, throttle at zero.
fn sticks(enabled: bool) -> Option<Request> {
    Some(Request {
        age_us: 0,
        enabled,
        axes: [0.; 3],
        throttle: 0.,
    })
}
fn largest(s: &Sortie) -> f32 {
    s.moteurs.into_iter().fold(0., f32::max)
}

#[test]
fn level_and_low_throttle_keeps_the_motors_low() {
    let mut b = Bench::new();
    let up = b.roll_by_hand(0.);
    for _ in 0..8000 {
        assert!(largest(&b.step(0., up, sticks(true), None)) < 0.01);
    }
}

#[test]
fn radio_loss_at_zero_throttle_on_the_ground_keeps_the_motors_low() {
    let mut b = Bench::new();
    let up = b.roll_by_hand(0.);
    for _ in 0..8000 {
        b.step(0., up, sticks(true), None);
    }
    let out = b.step(0., up, None, None);
    assert!(largest(&out) < 0.1, "{:?} {:?}", out.mode, out.moteurs);
}

#[test]
fn a_full_turn_by_hand_is_level_again() {
    let mut b = Bench::new();
    let up = b.roll_by_hand(std::f32::consts::TAU);
    let out = b.step(0., up, sticks(true), None);
    assert!(
        out.angles[0].abs() < 0.1 && largest(&out) < 0.1,
        "{:?} {:?}",
        out.angles,
        out.moteurs
    );
}

#[test]
fn a_drone_on_its_back_does_not_start() {
    let mut b = Bench::new();
    let up = b.roll_by_hand(3.);
    let out = b.step(0., up, sticks(true), None);
    assert!(largest(&out) < 0.1, "{:?} {:?}", out.mode, out.moteurs);
}

#[test]
fn the_assist_cannot_take_off_at_zero_throttle() {
    let mut b = Bench::new();
    let up = b.roll_by_hand(0.);
    let assist = Some(Request {
        throttle: 0.6,
        ..sticks(true).unwrap()
    });
    for _ in 0..3 {
        let out = b.step(0., up, sticks(true), assist);
        assert!(largest(&out) < 0.1, "{} {:?}", b.tick, out.moteurs);
    }
}

/// Turns by hand at `rate` (rad/s) around a body axis, switch off, then one second at rest.
/// Gives the last angles and the mode at the start.
fn turn<const F: u32>(gaz_descente: f32, drag: f32, axis: usize, rate: f32, angle: f32) -> Turn {
    let mut v = Vol::<F>::initialiser(Profil {
        gaz_descente,
        angles: [0.; 3],
        drag,
        frequence: 68.,
        bande: None,
    })
    .unwrap();
    let moving = (angle / rate.abs() * F as f32) as u64;
    let mut out = None;
    for i in 0..=moving + u64::from(F) {
        let a = rate * i.min(moving) as f32 / F as f32;
        let mut gyro = [(i % 2) as f32 * 1e-4; 3];
        gyro[axis] += if i < moving { rate } else { 0. };
        let (s, c) = a.sin_cos();
        let up = if axis == 0 { [0., s, c] } else { [-s, 0., c] };
        let t = i * 1_000_000 / u64::from(F);
        let m = Mesures {
            temps_us: t,
            imu_us: t,
            gyro,
            accel: up.map(|x| x * 9.81),
            rpm: None,
            aide_demandee: false,
        };
        let last = i == moving + u64::from(F);
        out = Some(v.pas(m, sticks(last), None));
        assert!(last || out.as_ref().unwrap().mode == Mode::Idle);
    }
    let out = out.unwrap();
    Turn {
        angles: out.angles,
        mode: out.mode,
        motors: largest(&out),
    }
}
struct Turn {
    angles: [f32; 3],
    mode: Mode,
    motors: f32,
}
fn full_turns<const F: u32>() {
    use std::f32::consts::{FRAC_PI_2, PI, TAU};
    for (descent, drag) in [(0.2601675, 0.1344), (0.2, 0.28)] {
        for axis in 0..2 {
            for rate in [-7., -2., -0.8, 0.8, 1., 3.1, FRAC_PI_2, 6.] {
                for turns in [1., 2.] {
                    let s = turn::<F>(descent, drag, axis, rate, turns * TAU);
                    let [roll, pitch, _] = s.angles;
                    assert_eq!(s.mode, Mode::Pilot, "{axis} {rate}");
                    assert!(
                        roll.abs() < 0.04 && pitch.abs() < 0.04 && s.motors < 0.1,
                        "{axis} {rate} {turns} {:?} {}",
                        s.angles,
                        s.motors
                    );
                }
                for angle in [FRAC_PI_2, PI] {
                    let s = turn::<F>(descent, drag, axis, rate, angle);
                    assert_eq!((s.mode, s.motors), (Mode::Idle, 0.), "{axis} {rate}");
                }
            }
        }
    }
}
#[test]
fn full_turns_on_both_axes_end_level() {
    full_turns::<400>();
    full_turns::<8000>();
}

#[test]
fn a_refused_start_works_again_once_level() {
    let mut b = Bench::new();
    let up = b.roll_by_hand(1.);
    assert_eq!(b.step(0., up, sticks(true), None).mode, Mode::Idle);
    for i in 1..=8000 {
        let (s, c) = (1. - i as f32 / 8000.).sin_cos();
        b.step(-1., [0., s, c], sticks(false), None);
    }
    // Still moving a moment ago: wait until the drone is at rest.
    let up = [0., 0., 1.];
    assert_eq!(b.step(0., up, sticks(true), None).mode, Mode::Idle);
    for _ in 0..800 {
        b.step(0., up, sticks(false), None);
    }
    let out = b.step(0., up, sticks(true), None);
    assert_eq!(out.mode, Mode::Pilot);
    assert!(largest(&out) < 0.1);
}
