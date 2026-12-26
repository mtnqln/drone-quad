//! Two stages of gains: the second only in a flight that the takeoff check confirmed.
use controle::{guard::Mode, guard::Request, Gains, Mesures, Profil, Sortie, Vol};

const FLIGHT: Gains = Gains {
    angle_kp: 5.5,
    kp: 0.18,
    ki: 0.2,
    kd: 0.002,
    yaw_kp: 0.5,
    yaw_ki: 0.3,
};
const STICKS: [f32; 3] = [0.1, -0.05, 0.4];

struct Bench<const F: u32> {
    vol: Vol<F>,
    t: u64,
    /// Added yaw rate, rad/s.
    knock: f32,
}

impl<const F: u32> Bench<F> {
    fn new(flight: Option<Gains>) -> Self {
        let mut vol = Vol::initialiser(Profil {
            gaz_descente: 0.26,
            drag: 0.13,
            angles: [0.; 3],
            frequence: 68.,
            bande: None,
        })
        .unwrap()
        .with_soft_descent();
        if let Some(g) = flight {
            vol.set_flight_gains(g).unwrap();
        }
        Self {
            vol,
            t: 0,
            knock: 0.,
        }
    }
    fn tick(&mut self, radio: Option<(bool, f32, [f32; 3])>) -> Sortie {
        // Small rates that never repeat, so the frozen gyro check stays quiet.
        let mut gyro = [0.02, -0.015, 0.03].map(|g| g + (self.t % 251) as f32 * 1e-5);
        gyro[2] += self.knock;
        let out = self.vol.pas(
            Mesures {
                temps_us: self.t,
                imu_us: self.t,
                gyro,
                accel: [0., 0., 9.81],
                rpm: None,
                aide_demandee: false,
            },
            radio.map(|(enabled, throttle, axes)| Request {
                age_us: 0,
                enabled,
                axes,
                throttle,
            }),
            None,
        );
        self.t += 1_000_000 / u64::from(F);
        out
    }
    /// Seconds with the same radio.
    fn hold(&mut self, s: f32, radio: Option<(bool, f32, [f32; 3])>) -> Sortie {
        let mut out = self.tick(radio);
        for _ in 1..(s * F as f32) as u32 {
            out = self.tick(radio);
        }
        out
    }
    fn fly(&mut self, s: f32) -> Sortie {
        self.hold(s, Some((true, 0.4, STICKS)))
    }
    fn start(&mut self) {
        assert_eq!(self.tick(Some((true, 0., [0.; 3]))).mode, Mode::Pilot);
    }
}

fn stages<const F: u32>() {
    let mut b = Bench::<F>::new(Some(FLIGHT));
    b.start();
    b.fly(1.49);
    assert_eq!(b.vol.gains(), Gains::DEFAULT, "before the takeoff check");
    b.fly(0.1);
    let g = b.vol.gains();
    assert!(g.ki > Gains::DEFAULT.ki && g.ki < FLIGHT.ki, "{g:?}");
    b.fly(0.3);
    assert_eq!(b.vol.gains(), FLIGHT);
    // A short low throttle is not a landing, half a second is.
    b.hold(0.4, Some((true, 0., [0.; 3])));
    b.fly(0.1);
    assert_eq!(b.vol.gains(), FLIGHT);
    b.hold(0.9, Some((true, 0., [0.; 3])));
    assert_eq!(b.vol.gains(), Gains::DEFAULT, "after a landing");
    b.fly(1.45);
    assert_eq!(b.vol.gains(), Gains::DEFAULT);
    b.fly(0.5);
    assert_eq!(b.vol.gains(), FLIGHT);
    // Without radio, the descent uses the takeoff gains. The radio comes back.
    assert_eq!(b.hold(0.4, None).mode, Mode::Descent);
    assert_eq!(b.vol.gains(), Gains::DEFAULT, "without radio");
    b.fly(0.4);
    assert_eq!(b.vol.gains(), FLIGHT);
    // A knock faster than any stick: takeoff gains, then a new healthy flight.
    b.knock = 9.;
    b.fly(0.05);
    b.knock = 0.;
    b.fly(0.3);
    assert_eq!(b.vol.gains(), Gains::DEFAULT, "after a knock");
    b.fly(1.1);
    assert_eq!(b.vol.gains(), Gains::DEFAULT);
    b.fly(0.5);
    assert_eq!(b.vol.gains(), FLIGHT);
    // The switch stops the motors: takeoff gains at once.
    b.tick(Some((false, 0., [0.; 3])));
    assert_eq!(b.vol.gains(), Gains::DEFAULT, "switch off");
    b.start();
    b.fly(1.4);
    assert_eq!(b.vol.gains(), Gains::DEFAULT, "second flight");
}

#[test]
fn flight_gains_need_a_confirmed_flight() {
    stages::<400>();
    stages::<1000>();
    stages::<2000>();
    stages::<8000>();
}

/// The change adds almost nothing to the step of the motors from one tick to the next.
#[test]
fn the_change_makes_no_jump() {
    let mut two = Bench::<400>::new(Some(FLIGHT));
    let mut one = Bench::<400>::new(None);
    two.start();
    one.start();
    let (mut last, mut worst, mut moved) = ([0_f32; 4], 0_f32, 0_f32);
    for i in 0..800 {
        // Full sticks during the change: the worst case for the angle gain.
        let sticks = if i < 610 { STICKS } else { [0.6, -0.5, 2.] };
        let radio = Some((true, 0.4, sticks));
        let (a, b) = (two.tick(radio).moteurs, one.tick(radio).moteurs);
        let gap = std::array::from_fn(|m| a[m] - b[m]);
        for m in 0..4 {
            if i == 610 {
                break; // the sticks jump here, not the gains
            }
            worst = worst.max((gap[m] - last[m]).abs());
            moved = moved.max(gap[m].abs());
        }
        last = gap;
    }
    assert!(moved > 0.02, "the gains did change: {moved}");
    assert!(worst < 0.004, "{worst}");
}

/// Same gains in both stages: the same motors, bit for bit.
#[test]
fn equal_stages_change_nothing() {
    let mut two = Bench::<2000>::new(Some(Gains::DEFAULT));
    let mut one = Bench::<2000>::new(None);
    two.start();
    one.start();
    for _ in 0..2000 * 3 {
        let radio = Some((true, 0.4, STICKS));
        let (a, b) = (two.tick(radio).moteurs, one.tick(radio).moteurs);
        assert_eq!(a.map(f32::to_bits), b.map(f32::to_bits));
    }
}

#[test]
fn flight_gains_are_checked_and_set_before_the_first_tick() {
    let mut b = Bench::<400>::new(None);
    let bad = Gains {
        ki: f32::NAN,
        ..FLIGHT
    };
    assert!(b.vol.set_flight_gains(bad).is_none());
    assert!(b.vol.set_flight_gains(FLIGHT).is_some());
    assert_eq!(b.vol.gains(), Gains::DEFAULT);
    b.start();
    assert!(b.vol.set_flight_gains(FLIGHT).is_none());
}
