#![cfg(feature = "motor-test")]
mod common;
use common::ready;
use drivers::icm42688::{Sample, MAX_AGE_US};
use firmware::{board::*, link::command, motor_test::*, *};

const STEP: u64 = PAUSE_US + RUN_US;
const GOOD: [u16; 5] = [1500, 1500, 1000, 1500, 2000];
const OFF: [u16; 5] = [1500, 1500, 1000, 1500, 1000];

fn frame(channels: [u16; 5]) -> [u8; 32] {
    let mut bytes = [0; 32];
    bytes[..2].copy_from_slice(&[0x20, 0x40]);
    for (i, pair) in bytes[2..30].as_chunks_mut::<2>().0.iter_mut().enumerate() {
        pair.copy_from_slice(&channels.get(i).unwrap_or(&1500).to_le_bytes());
    }
    let sum = bytes[..30].iter().fold(u16::MAX, |a, b| a - u16::from(*b));
    bytes[30..].copy_from_slice(&sum.to_le_bytes());
    bytes
}

struct Bench {
    test: MotorTest,
    now: u64,
}
impl Bench {
    fn new() -> Self {
        Self {
            test: MotorTest::new(ready()).unwrap(),
            now: 0,
        }
    }
    fn at(&mut self, gap: u64, age: u64, failed: bool, radio: Option<[u16; 5]>) -> Output {
        self.now += gap;
        let mut bytes = radio.map(frame).into_iter().flatten();
        self.test.read_radio(self.now, || bytes.next());
        let sample = Sample {
            date_us: self.now - age,
            gyro: [0.; 3],
            accel: [0., 0., 9.81],
        };
        self.test.tick(self.now, Some(sample), failed)
    }
    fn tick(&mut self, radio: Option<[u16; 5]>) -> Option<[f32; 4]> {
        self.at(PERIOD, PERIOD, false, radio).motors
    }
    /// Good radio with the switch off, then on. The first tick with the switch on is included.
    fn started() -> Self {
        let mut b = Self::new();
        b.start();
        b
    }
    fn start(&mut self) {
        for _ in 0..8100 {
            assert_eq!(self.tick(Some(OFF)), None);
        }
        assert_eq!(self.tick(Some(GOOD)), None);
        assert!(self.test.running());
    }
    /// Middle of the first run.
    fn turning() -> Self {
        let mut b = Self::started();
        for _ in 0..(PAUSE_US + RUN_US / 2) / PERIOD {
            b.tick(Some(GOOD));
        }
        assert!(b.tick(Some(GOOD)).is_some());
        b
    }
    /// Stopped, and stays stopped with a good radio until the switch goes off then on.
    fn needs_a_new_start(mut self) {
        assert!(!self.test.running());
        for _ in 0..2 * STEP / PERIOD {
            assert_eq!(self.tick(Some(GOOD)), None);
        }
        self.starts_from_the_first_motor();
    }
    fn starts_from_the_first_motor(mut self) {
        self.start();
        for _ in 0..PAUSE_US / PERIOD - 1 {
            assert_eq!(self.tick(Some(GOOD)), None);
        }
        assert_eq!(turning(self.tick(Some(GOOD))), Some(0));
    }
}
/// Index of the only motor that turns.
fn turning(motors: Option<[f32; 4]>) -> Option<usize> {
    let words = motors?.map(|m| command(Some(m)));
    let k = words.iter().position(|w| *w != command(None))?;
    for (i, word) in words.into_iter().enumerate() {
        assert_eq!(word == command(None), i != k);
    }
    assert_eq!(words[k], command(Some(THROTTLE)));
    Some(k)
}

#[test]
fn one_motor_at_a_time_in_order_then_stop() {
    let mut b = Bench::started();
    for t in (PERIOD..4 * STEP).step_by(PERIOD as usize) {
        let expected = (t % STEP >= PAUSE_US).then_some((t / STEP) as usize);
        assert_eq!(turning(b.tick(Some(GOOD))), expected, "{t}");
        assert!(b.test.running());
    }
    // Time limit.
    assert_eq!(b.tick(Some(GOOD)), None);
    b.needs_a_new_start();
}

#[test]
fn order_and_limits() {
    assert_eq!(
        ORDER,
        ["rear right", "front right", "rear left", "front left"]
    );
    assert_eq!(&PINS[..4], &[(0, 8), (0, 9), (0, 10), (2, 8)]);
    const { assert!(THROTTLE > 0. && THROTTLE <= 0.1) };
    const { assert!(RUN_US <= 1_000_000 && PAUSE_US >= 2 * RUN_US) };
}

#[test]
fn pause_sends_the_stop_value() {
    assert_eq!(command(Some(STOPPED)), command(None));
    // Zero is not a stop: it is the lowest speed.
    assert_ne!(command(Some(0.)), command(None));
}

#[test]
fn never_starts_without_a_clean_switch_edge() {
    // On since power up.
    let mut b = Bench::new();
    for _ in 0..2 * STEP / PERIOD {
        assert_eq!(b.tick(Some(GOOD)), None);
        assert!(!b.test.running());
    }
    let mut raised = GOOD;
    raised[2] = 1100;
    for (ticks, first) in [
        (4000, GOOD), // less than 1 s of good radio
        (8100, raised),
    ] {
        let mut b = Bench::new();
        for _ in 0..ticks {
            b.tick(Some(OFF));
        }
        b.tick(Some(first));
        b.needs_a_new_start();
    }
    // Bad sensor at the edge.
    let mut b = Bench::new();
    for _ in 0..8100 {
        b.tick(Some(OFF));
    }
    b.at(PERIOD, PERIOD, true, Some(GOOD));
    b.needs_a_new_start();
}

#[test]
fn switch_off_stops_at_once() {
    let mut b = Bench::turning();
    assert_eq!(b.tick(Some(OFF)), None);
    assert!(!b.test.running());
    b.starts_from_the_first_motor();
    // Even with another channel out of range.
    let mut b = Bench::turning();
    let mut broken = OFF;
    broken[3] = 900;
    assert_eq!(b.tick(Some(broken)), None);
    assert!(!b.test.running());
    b.starts_from_the_first_motor();
}

#[test]
fn lost_radio_stops_at_once() {
    let mut b = Bench::turning();
    let mut failsafe = GOOD;
    failsafe[2] = 900;
    assert_eq!(b.tick(Some(failsafe)), None);
    b.needs_a_new_start();
    let mut b = Bench::turning();
    let mut broken = GOOD;
    broken[3] = 900;
    assert_eq!(b.tick(Some(broken)), None);
    b.needs_a_new_start();
}

#[test]
fn stale_radio_stops() {
    let mut b = Bench::turning();
    let limit = drivers::arming::RADIO_AGE_US as u64 / PERIOD;
    for _ in 0..limit {
        assert!(b.tick(None).is_some());
    }
    assert_eq!(b.tick(None), None);
    b.needs_a_new_start();
}

#[test]
fn raised_throttle_stops_at_once() {
    for value in [1060, 1500, 2000] {
        let mut b = Bench::turning();
        let mut raised = GOOD;
        raised[2] = value;
        assert_eq!(b.tick(Some(raised)), None);
        b.needs_a_new_start();
    }
}

#[test]
fn sensor_fault_stops_at_once_and_does_not_feed() {
    // Failed transfer, held sample too old, date in the future.
    let mut b = Bench::turning();
    let out = b.at(PERIOD, PERIOD, true, Some(GOOD));
    assert!(out.motors.is_none() && !out.can_feed(true, false));
    b.needs_a_new_start();
    let mut b = Bench::turning();
    let out = b.at(PERIOD, MAX_AGE_US + 1, false, Some(GOOD));
    assert!(out.motors.is_none() && !out.can_feed(true, false));
    b.needs_a_new_start();
    // No sample.
    let mut b = Bench::turning();
    b.now += PERIOD;
    let out = b.test.tick(b.now, None, false);
    assert!(out.motors.is_none() && !out.can_feed(true, false));
    b.needs_a_new_start();
}

#[test]
fn late_loop_stops_at_once() {
    let mut b = Bench::turning();
    let out = b.at(2 * PERIOD, PERIOD, false, Some(GOOD));
    assert!(out.motors.is_none() && !out.can_feed(true, false));
    b.needs_a_new_start();
    let mut b = Bench::turning();
    b.test.overrun();
    assert_eq!(b.tick(Some(GOOD)), None);
    b.needs_a_new_start();
}

#[test]
fn watchdog_rules_are_those_of_the_ground() {
    let mut b = Bench::turning();
    let out = b.at(PERIOD, PERIOD, false, Some(GOOD));
    assert!(out.watchdog(true, false, 100));
    assert!(!out.watchdog(false, false, 100));
    assert!(!out.watchdog(true, true, 100));
    // A held sample does not feed, but a short hold does not stop the test.
    let out = b.at(PERIOD, 2 * PERIOD, false, Some(GOOD));
    assert!(out.motors.is_some() && !out.watchdog(true, false, 100));
}

#[test]
fn motor_test_checks_tilt_on_every_arming() {
    use drivers::arming::{Reason, State};

    // First arming level succeeds, then disarm.
    let mut b = Bench::turning();
    assert_eq!(b.tick(Some(OFF)), None);
    assert!(!b.test.running());

    // Tilt 0.7 rad and try to arm a second time: refused with Reason::Tilt.
    let (s, c) = 0.7f32.sin_cos();
    b.now += PERIOD;
    let mut bytes = frame(GOOD).into_iter();
    b.test.read_radio(b.now, || bytes.next());
    let tilted = Sample {
        date_us: b.now - PERIOD,
        gyro: [0.; 3],
        accel: [0., 9.81 * s, 9.81 * c],
    };
    assert_eq!(b.test.tick(b.now, Some(tilted), false).motors, None);
    assert!(!b.test.running());
    assert_eq!(b.test.state(), State::Blocked(Reason::Tilt));
    assert!(b
        .test
        .reasons(b.now, Some(tilted), false)
        .contains(Reason::Tilt));

    // Return to level, cycle switch OFF then ON: arms cleanly again.
    assert_eq!(b.tick(Some(OFF)), None);
    assert_eq!(b.tick(Some(GOOD)), None);
    assert!(b.test.running());
}
