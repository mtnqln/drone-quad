//! Blocks the interrupts for 0 to 2000 µs, from every moment of two ticks, in one long flight.
//! Real order of the board: merged timer events, the DMA before the timer, the main thread last.
mod common;
use board_f103::{
    chain::{Board, Io, Read},
    late_us, read_us, RxByte, PERIOD_US,
};
use drivers::arming::{Reason, State};
use fixed::{Decision, Mode, Slow};
use std::collections::VecDeque;

#[derive(Default)]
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
    fn start(&mut self, read: Read) -> bool {
        assert_eq!(self.end, None, "bus collision");
        if !self.broken {
            let len = if read == Read::Gyro { 6 } else { 7 };
            self.end = Some((read, self.now + read_us(len) + 10));
        }
        !self.broken
    }
    fn recover(&mut self) {
        self.broken = true;
        self.end = None;
    }
    fn motors(&mut self, values: [u16; 4]) -> bool {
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

struct Rig {
    board: Board,
    slow: Slow,
    bus: Bus,
    /// A timer event waits for its interrupt.
    event: bool,
    seen: u64,
    ticks: u64,
    wire: VecDeque<(u64, u8)>,
    armed: bool,
    throttle: u16,
    /// The main thread works until this time, then publishes.
    work: Option<(u64, Option<Decision>)>,
}

const TIMER: u8 = 1;
const ALL: u8 = 2;

impl Rig {
    fn step(&mut self, blocked: u8) {
        self.bus.now += 1;
        let now = self.bus.now;
        let phase = now % PERIOD_US;
        self.event |= [0, late_us(Read::Accel) + 1, late_us(Read::Gyro) + 1].contains(&phase);
        if now.is_multiple_of(10_000) {
            let throttle = self.throttle;
            let arm = if self.armed { 2000 } else { 1000 };
            let channels = [1500, 1500, throttle, 1500, arm, 1000];
            let frame = common::frame(channels, 0).into_iter().enumerate();
            self.wire
                .extend(frame.map(|(i, b)| (now + 120 * i as u64, b)));
        }
        if blocked == ALL {
            return;
        }
        if let Some((read, _)) = self.bus.end.filter(|&(_, end)| end <= now) {
            self.bus.end = None;
            let noise = (now / PERIOD_US % 2) as u8;
            self.board.complete(
                Some(match read {
                    Read::Gyro => [0, 5, 0, 5, 0, 5 ^ noise, 0],
                    Read::Accel => [1, 0, 1, 0, 1, 8, noise],
                }),
                &mut self.bus,
            );
        } else if self.event && blocked != TIMER {
            self.event = false;
            self.ticks += u64::from(now / PERIOD_US != self.seen);
            self.seen = now / PERIOD_US;
            let wire = &mut self.wire;
            let rx = std::iter::from_fn(|| {
                let (_, byte) = wire.pop_front_if(|(at, _)| *at <= now)?;
                Some(RxByte {
                    byte,
                    damaged: false,
                })
            });
            self.board.timer(now, rx, &mut self.bus);
        } else if let Some((end, d)) = &mut self.work {
            if now >= *end {
                match d.take() {
                    Some(d) => self.board.publish(d, &mut self.bus),
                    None => {
                        self.bus.broken = false;
                        self.board.repaired(now, &mut self.bus);
                    }
                }
                self.work = None;
            }
        } else if self.bus.broken {
            self.work = Some((now + 60, None));
        } else if let Some(job) = self.board.pop() {
            self.work = Some((now + 150, self.slow.slow(job)));
        }
    }

    /// Switch off, on, then throttle up.
    fn arm(&mut self) {
        // The delays may have damaged many frames in a row: then the radio needs 1 s again.
        for off in [35_000, 1_100_000] {
            for (armed, throttle, us) in [
                (false, 1000, off),
                (true, 1000, 35_000),
                (true, 1500, 35_000),
            ] {
                (self.armed, self.throttle) = (armed, throttle);
                self.run(us, 0);
            }
            if self.board.state() == State::Armed {
                break;
            }
        }
        assert_eq!(self.board.state(), State::Armed);
        self.bus.unfed = 0;
    }

    fn run(&mut self, us: u64, blocked: u8) {
        (0..us).for_each(|_| self.step(blocked));
    }
}

/// Every tick has one fast part, whatever the delay. Up to 1600 µs the flight goes on. Longer, some
/// moments leave the acceleration older than the 2500 µs of the kernel: a clean stop, no reset.
#[test]
fn a_blocked_interrupt_never_repeats_a_tick_and_a_short_one_never_stops_a_flight() {
    let (board, slow) = Board::new(0).unwrap();
    let mut r = Rig {
        board,
        slow,
        bus: Bus::default(),
        event: false,
        seen: 0,
        ticks: 0,
        wire: VecDeque::new(),
        armed: false,
        throttle: 1000,
        work: None,
    };
    r.run(1_100_000, 0);
    r.arm();
    let (mut flown, mut stopped, mut unfed) = (0, 0, 0);
    for blocked in [TIMER, ALL] {
        for start in (0..2 * PERIOD_US).step_by(20) {
            for delay in (0..=2000).step_by(20) {
                r.run(2 * PERIOD_US - r.bus.now % (2 * PERIOD_US) + start, 0);
                r.run(delay, blocked);
                r.run(5 * PERIOD_US - 2 - (start + delay) % PERIOD_US, 0);
                let what = format!("{blocked}, {delay} us from {start}");
                assert_eq!(r.board.flown, r.ticks, "{what}");
                unfed = unfed.max(r.bus.unfed);
                if r.board.state() == State::Armed {
                    assert_eq!(r.board.mode, Mode::Pilot, "{what}");
                    assert_ne!(r.bus.motors, [0; 4], "{what}");
                    flown += 1;
                } else {
                    assert!(delay > 1600, "{what}");
                    assert_eq!(r.board.state(), State::Blocked(Reason::KernelStop));
                    assert_eq!(r.bus.motors, [0; 4], "{what}");
                    r.arm();
                    stopped += 1;
                }
            }
        }
    }
    println!("{flown} delays flown, {stopped} stopped, longest without feed {unfed} us");
    // The watchdog can bite after 5.6 ms.
    assert!(stopped * 20 < flown && unfed < 5000);
}
