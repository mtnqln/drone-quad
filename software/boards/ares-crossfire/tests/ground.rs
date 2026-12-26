//! The flight chain on the ground: arming, lost readings, order of the hardware calls.
mod common;
use board_f103::{
    chain::{Board, Io, Read},
    RxByte, PERIOD_US,
};
use drivers::arming::{Reason, State};
use fixed::{Mode, Slow};

#[derive(Default)]
struct Bus {
    now: u64,
    calls: Vec<&'static str>,
    reading: Option<Read>,
    closed: bool,
    busy: bool,
    motors: [u16; 4],
}

impl Io for Bus {
    fn now_us(&self) -> u64 {
        self.now
    }
    fn start(&mut self, read: Read) -> bool {
        self.calls
            .push(["gyro", "accel"][usize::from(read == Read::Accel)]);
        if !self.closed {
            assert_eq!(self.reading.replace(read), None);
        }
        !self.closed
    }
    fn recover(&mut self) {
        self.calls.push("recover");
        self.closed = true;
        self.reading = None;
    }
    fn motors(&mut self, values: [u16; 4]) -> bool {
        self.calls.push("motors");
        if !self.busy {
            self.motors = values;
        }
        !self.busy
    }
    fn feed(&mut self) {
        self.calls.push("feed");
    }
}

/// 1.05 s with the switch off: the radio must be steady for 1 s before arming.
const OFF: u32 = 2100;

struct Ground {
    board: Board,
    slow: Slow,
    bus: Bus,
    t: u64,
    ticks: u64,
    /// Arm switch and throttle in µs.
    pilot: Option<(bool, u16)>,
    fail: Option<Read>,
    skip_slow: bool,
    tilted: bool,
}

impl Ground {
    fn new(pilot: Option<(bool, u16)>) -> Self {
        let (board, slow) = Board::new(1_000_000).unwrap();
        Self {
            board,
            slow,
            bus: Bus::default(),
            t: 1_000_000,
            ticks: 0,
            pilot,
            fail: None,
            skip_slow: false,
            tilted: false,
        }
    }

    fn end(&mut self) {
        let Some(read) = self.bus.reading.take() else {
            return;
        };
        let mut bytes = match read {
            Read::Gyro => [0, 5, 0, 5, 0, 5, 0],
            // 27 degrees: 0.4 rad is 23.
            Read::Accel if self.tilted => [1, 4, 0, 0, 1, 8, 0],
            Read::Accel => [1, 0, 1, 0, 1, 8, 0],
        };
        bytes[5] ^= (self.ticks % 2) as u8; // not frozen
        let ok = self.fail != Some(read);
        self.board.complete(ok.then_some(bytes), &mut self.bus);
    }

    /// One tick. Every reading ends in time. The calls of the tick stay in `bus.calls`.
    fn tick(&mut self) {
        self.t += PERIOD_US;
        self.ticks += 1;
        self.bus.calls.clear();
        let mut rx = Vec::new();
        if let (Some((on, throttle)), 0) = (self.pilot, self.ticks % 20) {
            let arm = if on { 2000 } else { 1000 };
            rx.extend(common::frame([1500, 1500, throttle, 1500, arm, 1000], 0));
        }
        let rx = rx.into_iter().map(|byte| RxByte {
            byte,
            damaged: false,
        });
        self.bus.now = self.t + 3;
        self.board.timer(rx, &mut self.bus);
        self.end();
        self.end();
        if self.bus.closed {
            self.bus.closed = false;
            self.bus.now = self.t + 400;
            self.board.repaired(&mut self.bus);
        }
        while let Some(job) = self.board.pop() {
            if !self.skip_slow {
                let d = self.slow.slow(job).unwrap();
                self.board.publish(d, &mut self.bus);
            }
        }
    }

    fn ticks(&mut self, n: u32) {
        (0..n).for_each(|_| self.tick());
    }

    /// Switch off, then on.
    fn armed(throttle: u16) -> Self {
        let mut g = Self::new(Some((false, 1000)));
        g.ticks(OFF);
        g.pilot = Some((true, 1000));
        g.ticks(200);
        assert_eq!(g.board.mode, Mode::Pilot);
        g.pilot = Some((true, throttle));
        g.ticks(100);
        g
    }
}

#[test]
fn motors_come_right_after_the_gyro_and_the_acceleration_every_second_tick() {
    let mut g = Ground::new(None);
    g.ticks(11);
    for _ in 0..5 {
        g.tick();
        assert_eq!(g.bus.calls, ["gyro", "motors", "feed"]);
        g.tick();
        assert_eq!(g.bus.calls, ["gyro", "motors", "feed", "accel"]);
    }
    // A spurious interrupt does nothing.
    g.bus.calls.clear();
    g.board.complete(None, &mut g.bus);
    for phase in [70, 350, 497] {
        g.bus.now = g.t + phase;
        g.board.timer(core::iter::empty(), &mut g.bus);
    }
    assert!(g.bus.calls.is_empty());
}

#[test]
fn a_reset_with_the_switch_on_does_not_arm() {
    let mut g = Ground::new(Some((true, 1000)));
    g.ticks(4000);
    assert_eq!((g.board.mode, g.bus.motors), (Mode::Idle, [0; 4]));
    g.pilot = Some((false, 1000));
    g.ticks(100);
    g.pilot = Some((true, 1000));
    g.ticks(100);
    assert_eq!(g.board.mode, Mode::Pilot);
}

#[test]
fn one_lost_reading_disarms_on_the_ground_only() {
    for read in [Read::Gyro, Read::Accel] {
        for (throttle, wanted) in [(1000, State::Blocked(Reason::Imu)), (1500, State::Armed)] {
            let mut g = Ground::armed(throttle);
            g.fail = Some(read);
            while g.board.lost == 0 {
                g.tick();
            }
            g.fail = None;
            g.ticks(4);
            let stopped = wanted != State::Armed;
            assert_eq!(g.board.state(), wanted, "{read:?} {throttle}");
            assert_eq!(g.bus.motors == [0; 4], stopped);
            // The chain is healthy again, so the watchdog does not reset the board.
            assert!(g.bus.calls.contains(&"feed"));
            if stopped {
                g.ticks(1000);
                assert_eq!(g.bus.motors, [0; 4]);
                g.pilot = Some((false, 1000));
                g.ticks(100);
                g.pilot = Some((true, 1000));
                g.ticks(100);
                assert_eq!(g.board.mode, Mode::Pilot);
            }
        }
    }
}

#[test]
fn a_dead_part_is_not_fed_even_disarmed() {
    for part in 0..4 {
        let mut g = Ground::new(None);
        g.ticks(100);
        match part {
            0 => g.fail = Some(Read::Gyro),
            1 => g.fail = Some(Read::Accel),
            2 => g.skip_slow = true,
            _ => g.bus.busy = true,
        }
        g.ticks(6);
        for _ in 0..100 {
            g.tick();
            assert!(!g.bus.calls.contains(&"feed"), "part {part}");
        }
    }
}

#[test]
fn a_stop_from_the_slow_part_does_not_wait_for_the_next_tick() {
    let mut g = Ground::armed(1500);
    assert_ne!(g.bus.motors, [0; 4]);
    g.skip_slow = true;
    g.tick(); // This job is lost, the kernel stops at the next one.
    g.skip_slow = false;
    g.t += PERIOD_US;
    g.bus.now = g.t;
    g.board.timer(core::iter::empty(), &mut g.bus);
    g.end();
    assert_ne!(g.bus.motors, [0; 4]);
    let d = g.slow.slow(g.board.pop().unwrap()).unwrap();
    g.board.publish(d, &mut g.bus);
    assert_eq!(g.bus.motors, [0; 4]);
}

#[test]
fn a_lost_gyro_stops_a_flight_without_a_reset_and_never_restarts_alone() {
    let mut g = Ground::armed(1500);
    g.fail = Some(Read::Gyro);
    // 2 ms of the last value, then stopped.
    for lost in 1..=8 {
        g.tick();
        assert_eq!(g.bus.motors == [0; 4], lost > 4, "{lost}");
    }
    g.fail = None;
    for tick in 0..2000 {
        g.tick();
        assert_eq!(g.bus.motors, [0; 4]);
        assert!(tick == 0 || g.bus.calls.contains(&"feed"));
    }
    assert_eq!(g.board.state(), State::Blocked(Reason::Imu));
    g.pilot = Some((false, 1000));
    g.ticks(100);
    g.pilot = Some((true, 1000));
    g.ticks(100);
    assert_eq!(g.board.mode, Mode::Pilot);
}

#[test]
fn arming_needs_a_steady_radio_and_a_level_board() {
    let mut g = Ground::new(Some((false, 1000)));
    g.ticks(1000); // 0.5 s
    g.pilot = Some((true, 1000));
    g.ticks(4000);
    assert_eq!(g.board.state(), State::Blocked(Reason::Radio));
    assert_eq!((g.board.mode, g.bus.motors), (Mode::Idle, [0; 4]));
    for (tilt, wanted) in [(true, State::Blocked(Reason::Tilt)), (false, State::Armed)] {
        g.pilot = Some((false, 1000));
        g.ticks(100);
        g.tilted = tilt;
        g.ticks(4);
        g.pilot = Some((true, 1000));
        g.ticks(100);
        assert_eq!(g.board.state(), wanted);
    }
}

#[test]
fn empty_checks_and_full_queue_preserve_fifo_order() {
    let mut g = Ground::new(None);
    let mut next = None;
    assert!(!g.board.has_job());
    for sequence in 1..=12 {
        if (sequence - 1) % 6 == 0 {
            g.board.pop_into(&mut next);
            assert!(next.is_none());
            for _ in 0..6 {
                g.t += PERIOD_US;
                g.bus.now = g.t;
                g.board.timer(core::iter::empty(), &mut g.bus);
                g.end();
                g.end();
            }
        }
        g.board.pop_into(&mut next);
        assert_eq!(g.board.has_job(), sequence % 6 != 0);
        let d = g.slow.slow(next.unwrap()).unwrap();
        assert_eq!(d.sequence(), sequence);
        g.board.publish(d, &mut g.bus);
    }
    g.board.pop_into(&mut next);
    assert!(next.is_none());
}

#[test]
fn raw_readings_keep_the_configured_rotation() {
    use board_f103::pins::IMU_ROTATION;
    use drivers::icm42688::Rotation;
    let rotation = Rotation::new(IMU_ROTATION).unwrap();
    let mut g = Ground::new(None);
    for x in [i16::MIN, -1, 0, 1, i16::MAX] {
        let [a, b] = x.to_be_bytes();
        g.t += PERIOD_US;
        g.bus.now = g.t;
        g.board.timer(core::iter::empty(), &mut g.bus);
        assert_eq!(g.bus.reading.take(), Some(Read::Gyro));
        g.board
            .complete(Some([a, b, 0, 1, 255, 254, 0]), &mut g.bus);
        assert_eq!(g.board.look().gyro, rotation.apply_i16([x, 1, -2]));
        assert_eq!(g.bus.reading.take(), Some(Read::Accel));
        g.board
            .complete(Some([1, 0, 1, a, b, 255, 254]), &mut g.bus);
        assert_eq!(g.board.look().accel, rotation.apply_i16([1, x, -2]));
        g.t += PERIOD_US;
    }
}
