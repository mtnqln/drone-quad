//! The flight chain on the ground: arming, lost readings, order of the hardware calls.
mod common;
use board_f103::{
    chain::{Board, Io, Read},
    RxByte, PERIOD_US,
};
use fixed::{Mode, Slow};

#[derive(Default)]
struct Bus {
    calls: Vec<&'static str>,
    reading: Option<Read>,
    closed: bool,
    busy: bool,
    motors: [u16; 4],
}

impl Io for Bus {
    fn start(&mut self, read: Read) -> bool {
        self.calls
            .push(["gyro", "accel"][usize::from(read == Read::Accel)]);
        if !self.closed {
            assert_eq!(self.reading.replace(read), None);
        }
        !self.closed
    }
    fn release(&mut self) {
        self.calls.push("release");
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
        }
    }

    fn end(&mut self) {
        let Some(read) = self.bus.reading.take() else {
            return;
        };
        let mut bytes = match read {
            Read::Gyro => [0, 5, 0, 5, 0, 5, 0],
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
        self.board.timer(self.t + 3, rx, &mut self.bus);
        self.end();
        self.end();
        if self.bus.closed {
            self.bus.closed = false;
            self.board.repaired(self.t + 400, &mut self.bus);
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
        g.ticks(200);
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
        assert_eq!(g.bus.calls, ["gyro", "release", "motors", "feed"]);
        g.tick();
        assert_eq!(
            g.bus.calls,
            ["gyro", "release", "motors", "feed", "accel", "release"]
        );
    }
    // A spurious interrupt does nothing.
    g.bus.calls.clear();
    g.board.complete(None, &mut g.bus);
    g.board.timer(g.t + 499, core::iter::empty(), &mut g.bus);
    g.board.late(Read::Accel, &mut g.bus);
    g.board.late(Read::Gyro, &mut g.bus);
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
        for (throttle, wanted) in [(1000, Mode::Stop), (1500, Mode::Pilot)] {
            let mut g = Ground::armed(throttle);
            g.fail = Some(read);
            while g.board.lost == 0 {
                g.tick();
            }
            g.fail = None;
            g.ticks(4);
            assert_eq!(g.board.mode, wanted, "{read:?} {throttle}");
            assert_eq!(g.bus.motors == [0; 4], wanted == Mode::Stop);
            // The chain is healthy again, so the watchdog does not reset the board.
            assert!(g.bus.calls.contains(&"feed"));
            if wanted == Mode::Stop {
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
    g.board.timer(g.t, core::iter::empty(), &mut g.bus);
    g.end();
    assert_ne!(g.bus.motors, [0; 4]);
    let d = g.slow.slow(g.board.pop().unwrap()).unwrap();
    g.board.publish(d, &mut g.bus);
    assert_eq!(g.bus.motors, [0; 4]);
}
