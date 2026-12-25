//! S-BUS through the whole board logic, next to i-BUS: same arming, same loss, same motors.
use drivers::{
    icm42688::Sample,
    radio::{Link, Protocol, Received},
};
use firmware::{setup::Setup, *};
mod common;
use common::{ready, saved};
#[path = "../../../drivers/tests/common/mod.rs"]
mod wire;

const FAILSAFE: u8 = 8;
const LOST: u8 = 4;
const OFF: [u16; 6] = [1500, 1500, 1000, 1500, 1000, 1000];
const ON: [u16; 6] = [1500, 1500, 1000, 1500, 2000, 1000];
const FLY: [u16; 6] = [1500, 1500, 1300, 1500, 2000, 1000];

#[test]
fn serial_port_settings() {
    // i-BUS as before: 115200 baud, 8N1.
    assert_eq!(
        uart(Protocol::Ibus),
        Uart {
            brr: 365,
            cr1: 0x2024,
            cr2: 0
        }
    );
    // 42 MHz / 100000. Word of 9 bits with an even parity bit, 2 stop bits.
    let sbus = uart(Protocol::Sbus);
    assert_eq!(
        sbus,
        Uart {
            brr: 420,
            cr1: 0x3424,
            cr2: 0x2000
        }
    );
    assert_eq!(sbus.brr * 100_000, APB1);
    assert_eq!(sbus.cr1 & 1 << 9, 0, "even");
}

/// USART status bits: 32 = byte ready, 1 parity, 2 framing, 4 noise, 8 overrun.
#[test]
fn the_queue_marks_damaged_and_missing_bytes() {
    let mut q = Ring::new();
    // Every place of the queue, twice.
    for i in 0..200u32 {
        let error = [0, 1, 2, 4, 8][i as usize % 5];
        q.receive(32 | error, i as u8);
        q.receive(32, 7);
        let got = q.take().unwrap();
        assert_eq!((got.byte, got.damaged), (i as u8, error != 0));
        assert_eq!(q.take(), Some(Received::from(7)));
        assert_eq!(q.take(), None);
    }
    let mut q = Ring::new();
    (0..70).for_each(|b| q.receive(32, b));
    for b in 0..64 {
        let got = q.take().unwrap();
        assert_eq!(
            (got.byte, got.damaged),
            (b, b == 63),
            "bytes are missing after it"
        );
    }
    assert_eq!((q.take(), q.lost), (None, 6));
}

/// The board at 8 kHz, with bytes that arrive at the real speed.
struct Rig {
    fc: Supervisor,
    line: Ring,
    now: u64,
    sbus: bool,
    pending: Vec<(u64, u8)>,
}
impl Rig {
    fn new(setup: Setup) -> Self {
        Self {
            fc: Supervisor::new(setup),
            line: Ring::new(),
            now: 0,
            sbus: setup.mapping.protocol == Protocol::Sbus,
            pending: Vec::new(),
        }
    }
    fn tick(&mut self, error: u32) -> Option<[f32; 4]> {
        self.now += PERIOD;
        let now = self.now;
        while self.pending.first().is_some_and(|(t, _)| *t <= now) {
            let (_, b) = self.pending.remove(0);
            self.line.receive(32 | error, b);
        }
        let line = &mut self.line;
        self.fc.read_radio(now, || line.take());
        let sample = Sample {
            date_us: now - PERIOD,
            gyro: [(now / PERIOD % 2) as f32 * 1e-3; 3],
            accel: [0., 0., 9.81],
        };
        self.fc.tick(now, Some(sample), false).motors
    }
    /// One frame every 7 ms. `None`: the receiver is silent.
    fn play(
        &mut self,
        radio: Option<([u16; 6], u8)>,
        frames: u32,
        error: u32,
    ) -> Vec<Option<[f32; 4]>> {
        let mut out = Vec::new();
        for _ in 0..frames {
            if let Some((first, flags)) = radio {
                let mut channels = [1500; 14];
                channels[..6].copy_from_slice(&first);
                let (bytes, each) = if self.sbus {
                    (wire::sbus_frame(channels, flags).to_vec(), 120)
                } else {
                    (wire::ibus_frame(channels).to_vec(), 87)
                };
                let start = self.now;
                let dated = bytes
                    .into_iter()
                    .zip(1..)
                    .map(|(b, i)| (start + each * i, b));
                self.pending = dated.collect();
            }
            out.extend((0..56).map(|_| self.tick(error)));
        }
        out
    }
    fn good(&mut self, first: [u16; 6], frames: u32) -> Vec<Option<[f32; 4]>> {
        self.play(Some((first, 0)), frames, 0)
    }
    fn flying(setup: Setup) -> Self {
        let mut rig = Self::new(setup);
        assert!(rig.good(OFF, 300).iter().all(Option::is_none));
        rig.good(ON, 5);
        assert!(rig.fc.armed());
        assert!(rig.good(FLY, 60).last().unwrap().is_some());
        rig
    }
}

fn sbus() -> Setup {
    let setup = saved(&["write radio sbus"]);
    assert_eq!(
        (setup.arming, setup.mapping.protocol),
        (Ok(()), Protocol::Sbus)
    );
    setup
}

/// Ticks until the motor values become the descent ones, and until they stop.
fn loss(setup: Setup, lost: Option<([u16; 6], u8)>) -> (usize, usize) {
    let mut rig = Rig::flying(setup);
    let flying = rig.tick(0).unwrap();
    let out = rig.play(lost, 2500, 0);
    let changed = |m: &Option<[f32; 4]>| m.is_none_or(|m| (m[0] - flying[0]).abs() > 0.02);
    let descent = out.iter().position(changed).expect("never saw the loss");
    let cut = out
        .iter()
        .position(Option::is_none)
        .expect("motors never stopped");
    assert!(out[cut..].iter().all(Option::is_none), "no restart alone");
    assert!(!rig.fc.armed());
    // The radio comes back with the switch still on: nothing turns.
    assert!(rig.good(FLY, 300).iter().all(Option::is_none));
    assert!(rig.good(ON, 300).iter().all(Option::is_none));
    // Off, then on.
    rig.good(OFF, 300);
    assert!(rig.good(ON, 5).last().unwrap().is_some());
    (descent, cut)
}

#[test]
fn a_lost_radio_lands_and_cuts_as_with_ibus() {
    let near = |a: usize, b: usize, ticks: usize| a.abs_diff(b) <= ticks;
    // Silence: 0.5 s, then the descent, then the cut. S-BUS adds a few ms at most.
    let ibus = loss(ready(), None);
    let silent = loss(sbus(), None);
    // The receiver repeats the last sticks and says that the frames are old.
    let held = loss(sbus(), Some((FLY, LOST)));
    for (descent, cut) in [silent, held] {
        assert!(near(descent, ibus.0, 80), "{descent} {}", ibus.0);
        assert!(near(cut - descent, ibus.1 - ibus.0, 80), "{cut} {}", ibus.1);
    }
    // The failsafe value of i-BUS, then the value and the flag of S-BUS: at once.
    let low = [1500, 1500, 900, 1500, 2000, 1000];
    let ibus = loss(ready(), Some((low, 0)));
    assert!(ibus.0 < 56 * 3);
    for lost in [(low, 0), (FLY, FAILSAFE), (FLY, FAILSAFE | LOST)] {
        let (descent, cut) = loss(sbus(), Some(lost));
        assert!(near(descent, ibus.0, 16), "{descent} {}", ibus.0);
        assert!(near(cut - descent, ibus.1 - ibus.0, 16), "{cut} {}", ibus.1);
    }
}

#[test]
fn a_loss_before_the_first_takeoff_cuts() {
    for flags in [FAILSAFE, FAILSAFE | LOST] {
        let mut rig = Rig::new(sbus());
        rig.good(OFF, 300);
        assert!(rig.good(ON, 5).last().unwrap().is_some());
        let out = rig.play(Some((ON, flags)), 3, 0);
        assert!(out[56..].iter().all(Option::is_none));
    }
}

#[test]
fn held_or_damaged_frames_never_arm_and_never_change_the_throttle() {
    // Marked by the serial port, or marked as old by the receiver.
    for (flags, error) in [(LOST, 0), (0, 1), (0, 2), (0, 4), (0, 8)] {
        let mut rig = Rig::new(sbus());
        rig.good(OFF, 300);
        assert!(rig
            .play(Some((ON, flags)), 50, error)
            .iter()
            .all(Option::is_none));
        assert!(!rig.fc.armed());

        let mut rig = Rig::flying(sbus());
        let before = rig.tick(0).unwrap();
        let full = [1500, 1500, 2000, 1500, 2000, 1000];
        // 0.35 s: the last good request still flies.
        for motors in rig.play(Some((full, flags)), 50, error) {
            for (a, b) in motors.unwrap().into_iter().zip(before) {
                assert!((a - b).abs() < 0.02, "{a} {b}");
            }
        }
    }
}

#[test]
fn switch_off_stops_the_motors_within_two_frames() {
    let mut rig = Rig::flying(sbus());
    let off = [1500, 1500, 1300, 1500, 1000, 1000];
    let out = rig.good(off, 3);
    let stopped = out.iter().position(Option::is_none).unwrap();
    // 7 ms, the 3 ms frame, 1 ms of silence.
    assert!(stopped <= 90, "{stopped}");
    assert!(out[stopped..].iter().all(Option::is_none));
}

#[test]
fn the_wrong_signal_never_arms() {
    for (setup, sends_sbus) in [(ready(), true), (sbus(), false)] {
        let mut rig = Rig::new(setup);
        rig.sbus = sends_sbus;
        rig.good(OFF, 300);
        assert!(rig.good(ON, 300).iter().all(Option::is_none));
        assert!(!rig.fc.armed());
    }
}

#[test]
fn live_shows_the_loss() {
    let mut rig = Rig::new(sbus());
    rig.good(OFF, 300);
    assert_eq!(rig.fc.live(rig.now, None).link, Some(Link::Good));
    rig.play(Some((OFF, FAILSAFE)), 1, 0);
    let live = rig.fc.live(rig.now, None);
    assert!(live.link == Some(Link::Failsafe) && live.sticks.is_none());
    // Held frames: the link is old after 0.1 s.
    let mut rig = Rig::new(sbus());
    rig.good(OFF, 300);
    rig.play(Some((OFF, LOST)), 20, 0);
    assert!(rig.fc.live(rig.now, None).sticks.is_none());
}

#[test]
fn a_late_loop_never_joins_two_frames() {
    let mut fc = Controller::new([0.; 3], sbus()).unwrap();
    let mut channels = [1500; 14];
    channels[4] = 2000;
    let two = wire::sbus_frame(channels, 0).repeat(2);
    let mut bytes = two.iter().copied();
    fc.read_radio(10_000, || bytes.next());
    fc.read_radio(20_000, || None::<u8>);
    assert_eq!(fc.radio.link(), Link::Waiting);
    assert_eq!(fc.radio.rejected_frames(), 1);
}

#[cfg(feature = "motor-test")]
#[test]
fn the_motor_test_stops_on_an_sbus_loss() {
    for (flags, limit) in [(FAILSAFE, 56 * 2), (LOST, 56 * 17)] {
        let mut test = motor_test::MotorTest::new(sbus()).unwrap();
        let (mut now, mut stopped) = (0, None);
        for frame in 0..900u64 {
            let mut channels = [1500; 14];
            channels[2] = 1000;
            channels[4] = if frame < 300 { 1000 } else { 2000 };
            channels[5] = 1000;
            let lost = frame >= 800;
            let bytes = wire::sbus_frame(channels, if lost { flags } else { 0 });
            for i in 0..56 {
                now += PERIOD;
                // One byte per loop.
                let mut byte = bytes.get(i).copied().into_iter();
                test.read_radio(now, || byte.next());
                let sample = Sample {
                    date_us: now - PERIOD,
                    gyro: [0.; 3],
                    accel: [0., 0., 9.81],
                };
                test.tick(now, Some(sample), false);
                if lost && !test.running() && stopped.is_none() {
                    stopped = Some((frame as usize - 800) * 56 + i);
                }
            }
            assert!(!(310..800).contains(&frame) || test.running(), "{frame}");
        }
        assert!(stopped.is_some_and(|t| t <= limit), "{stopped:?}");
    }
}
