//! Independent review (issue 66). An ignored test proves an open defect: it must pass after the fix.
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
#[ignore = "defect: radio loss on the ground at zero throttle starts the motors"]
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
#[ignore = "defect: a full turn by hand leaves the roll estimate at 2 pi"]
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
#[ignore = "defect: the kernel starts at any tilt, even upside down"]
fn a_drone_on_its_back_does_not_start() {
    let mut b = Bench::new();
    let up = b.roll_by_hand(3.);
    let out = b.step(0., up, sticks(true), None);
    assert!(largest(&out) < 0.1, "{:?} {:?}", out.mode, out.moteurs);
}

#[test]
#[ignore = "defect: the assist raises the throttle while the pilot holds zero"]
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
