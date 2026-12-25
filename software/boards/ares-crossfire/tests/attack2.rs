//! Second independent attack on the Crossfire board program.
//! Each finding failed before its fix. `REVIEW.md` gives the decision for each one.
mod common;
use board_f103::{
    chain::{Board, Io, Read},
    late_us, read_us, start_us, RxByte, PERIOD_US,
};
use drivers::arming::State;
use fixed::{Decision, Kernel, Mode, Sample, Settings, Slow};
use std::collections::VecDeque;

#[derive(Default)]
struct Bus {
    now: u64,
    end: Option<(Read, u64)>,
    broken: bool,
    pulse_end: u64,
    motors: [u16; 4],
    fast_us: u64,
    recovers: u32,
    accel_ok: u32,
}

impl Io for Bus {
    fn now_us(&self) -> u64 {
        self.now
    }
    fn start(&mut self, read: Read) -> bool {
        if self.broken {
            return false;
        }
        assert_eq!(self.end, None, "bus collision");
        let len = if read == Read::Gyro { 6 } else { 7 };
        self.end = Some((read, self.now + read_us(len) + 10));
        true
    }
    fn recover(&mut self) {
        self.broken = true;
        self.end = None;
        self.recovers += 1;
    }
    fn motors(&mut self, values: [u16; 4]) -> bool {
        self.now += self.fast_us;
        let free = self.now >= self.pulse_end;
        if free {
            self.pulse_end = self.now + 250;
            self.motors = values;
        }
        free
    }
    fn feed(&mut self) {}
}

fn finish(board: &mut Board, bus: &mut Bus, limit: u64, tick: u64) {
    while let Some((read, end)) = bus.end {
        if end > limit {
            break;
        }
        bus.now = end;
        bus.end = None;
        let n = (tick % 2) as u8;
        let bytes = match read {
            Read::Gyro => [0, 5, 0, 5, 0, 5 ^ n, 0],
            Read::Accel => {
                bus.accel_ok += 1;
                [1, 0, 1, 0, 1, 8, n]
            }
        };
        board.complete(Some(bytes), bus);
    }
}

fn drain(board: &mut Board, slow: &mut Slow, bus: &mut Bus) {
    while let Some(job) = board.pop() {
        if let Some(d) = slow.slow(job) {
            board.publish(d, bus);
        }
    }
}

fn arm_flight(fast_us: u64) -> (Board, Slow, Bus, u64) {
    let (mut board, mut slow) = Board::new(1_000_000).unwrap();
    let mut t = 1_000_000u64;
    let mut bus = Bus {
        now: t,
        fast_us,
        ..Default::default()
    };
    for tick in 1..=2300u64 {
        t += PERIOD_US;
        bus.now = t;
        let mut rx = Vec::new();
        if tick % 20 == 0 {
            let arm = if tick > 2100 { 2000 } else { 1000 };
            let thr = if tick > 2200 { 1500 } else { 1000 };
            rx.extend(common::frame([1500, 1500, thr, 1500, arm, 1000], 0));
        }
        let rx = rx.into_iter().map(|byte| RxByte {
            byte,
            damaged: false,
        });
        bus.now = t;
        board.timer(rx, &mut bus);
        finish(&mut board, &mut bus, t + PERIOD_US - 1, tick);
        drain(&mut board, &mut slow, &mut bus);
    }
    assert_eq!((board.state(), board.mode), (State::Armed, Mode::Pilot));
    (board, slow, bus, t)
}

#[test]
fn finding_1a_complete_gyro_starts_doomed_accel_and_stops_flight_under_1600_us() {
    // Exact delay.rs model (fast_us = 0), aligned to an Accel tick: 1580 us block (< 1600 us).
    let (mut board, mut slow) = Board::new(0).unwrap();
    let mut bus = Bus::default();
    let mut wire: VecDeque<(u64, u8)> = VecDeque::new();
    let mut event = false;
    let mut work: Option<(u64, Option<Decision>)> = None;
    let (mut armed, mut throttle) = (false, 1000u16);

    let step = |blocked: bool,
                bus: &mut Bus,
                board: &mut Board,
                slow: &mut Slow,
                wire: &mut VecDeque<(u64, u8)>,
                event: &mut bool,
                work: &mut Option<(u64, Option<Decision>)>,
                armed: bool,
                throttle: u16| {
        bus.now += 1;
        let now = bus.now;
        let phase = now % PERIOD_US;
        *event |= [0, late_us(Read::Accel) + 1, late_us(Read::Gyro) + 1].contains(&phase);
        if now.is_multiple_of(10_000) {
            let arm = if armed { 2000 } else { 1000 };
            let f = common::frame([1500, 1500, throttle, 1500, arm, 1000], 0);
            for (i, b) in f.into_iter().enumerate() {
                wire.push_back((now + 120 * i as u64, b));
            }
        }
        if blocked {
            return;
        }
        if let Some((read, _)) = bus.end.filter(|&(_, end)| end <= now) {
            bus.end = None;
            let n = (now / PERIOD_US % 2) as u8;
            if read == Read::Accel {
                bus.accel_ok += 1;
            }
            board.complete(
                Some(match read {
                    Read::Gyro => [0, 5, 0, 5, 0, 5 ^ n, 0],
                    Read::Accel => [1, 0, 1, 0, 1, 8, n],
                }),
                bus,
            );
        } else if *event {
            *event = false;
            let rx = std::iter::from_fn(|| {
                let (_, byte) = wire.pop_front_if(|(at, _)| *at <= now)?;
                Some(RxByte {
                    byte,
                    damaged: false,
                })
            });
            bus.now = now;
            board.timer(rx, bus);
        } else if let Some((end, d)) = work {
            if now >= *end {
                match d.take() {
                    Some(d) => board.publish(d, bus),
                    None => {
                        bus.broken = false;
                        bus.now = now;
                        board.repaired(bus);
                    }
                }
                *work = None;
            }
        } else if bus.broken {
            *work = Some((now + 60, None));
        } else if let Some(job) = board.pop() {
            *work = Some((now + 150, slow.slow(job)));
        }
    };

    for _ in 0..1_100_000 {
        step(
            false, &mut bus, &mut board, &mut slow, &mut wire, &mut event, &mut work, armed,
            throttle,
        );
    }
    armed = true;
    for _ in 0..40_000 {
        step(
            false, &mut bus, &mut board, &mut slow, &mut wire, &mut event, &mut work, armed,
            throttle,
        );
    }
    throttle = 1500;
    for _ in 0..40_000 {
        step(
            false, &mut bus, &mut board, &mut slow, &mut wire, &mut event, &mut work, armed,
            throttle,
        );
    }
    assert_eq!(board.state(), State::Armed);

    // Align to the next Accel tick + 200 us (while Gyro is in flight).
    let before = bus.accel_ok;
    while bus.accel_ok == before {
        step(
            false, &mut bus, &mut board, &mut slow, &mut wire, &mut event, &mut work, armed,
            throttle,
        );
    }
    while bus.now % PERIOD_US != 0 {
        step(
            false, &mut bus, &mut board, &mut slow, &mut wire, &mut event, &mut work, armed,
            throttle,
        );
    }
    for _ in 0..(PERIOD_US + 200) {
        step(
            false, &mut bus, &mut board, &mut slow, &mut wire, &mut event, &mut work, armed,
            throttle,
        );
    }

    // Block all interrupts for 1580 us (< 1600 us limit claimed in README and tests/delay.rs).
    for _ in 0..1580 {
        step(
            true, &mut bus, &mut board, &mut slow, &mut wire, &mut event, &mut work, armed,
            throttle,
        );
    }
    for _ in 0..3000 {
        step(
            false, &mut bus, &mut board, &mut slow, &mut wire, &mut event, &mut work, armed,
            throttle,
        );
    }
    assert_eq!(
        board.state(),
        State::Armed,
        "1580 us interrupt block stopped flight because complete(Gyro) started a doomed Accel"
    );
}

#[test]
fn finding_1b_complete_gyro_at_start_us_starts_doomed_accel_and_breaks_bus() {
    let (mut board, mut slow, mut bus, mut t) = arm_flight(42);
    // Step until no reading is pending and Accel is due on the next tick.
    let before = bus.accel_ok;
    while bus.accel_ok == before {
        t += PERIOD_US;
        bus.now = t;
        board.timer(core::iter::empty(), &mut bus);
        finish(&mut board, &mut bus, t + PERIOD_US - 1, t / PERIOD_US);
        drain(&mut board, &mut slow, &mut bus);
    }
    // One non-accel tick.
    t += PERIOD_US;
    bus.now = t;
    board.timer(core::iter::empty(), &mut bus);
    finish(&mut board, &mut bus, t + PERIOD_US - 1, t / PERIOD_US);
    drain(&mut board, &mut slow, &mut bus);

    // Accel tick arrives at phase = 100 us (<= start_us(Gyro)).
    let rec0 = bus.recovers;
    t += PERIOD_US;
    bus.now = t + 100;
    board.timer(core::iter::empty(), &mut bus);
    assert!(matches!(bus.end, Some((Read::Gyro, _))));
    // Gyro finishes at t + 313 (< 350), fly() ends at t + 355, complete(Gyro) starts Accel ending at t + 590!
    finish(&mut board, &mut bus, t + 350, t / PERIOD_US);
    // Next tick arrives on time; CCR1 at t + 500 + 71 aborts Accel and breaks the bus.
    t += PERIOD_US;
    bus.now = t;
    board.timer(core::iter::empty(), &mut bus);
    bus.now = t + late_us(Read::Accel) + 1;
    board.timer(core::iter::empty(), &mut bus);
    assert_eq!(
        bus.recovers, rec0,
        "100 us tick jitter (< start_us {}) caused complete(Gyro) to start a doomed Accel and break the bus",
        start_us(Read::Gyro)
    );
}

#[test]
fn finding_1c_complete_accel_after_delay_starts_stale_gyro_and_drops_fast_part() {
    // Realistic 60 us fast part (as in tests/flight.rs): Accel ends 8 us past the next tick.
    let (mut board, mut slow, mut bus, mut t) = arm_flight(60);
    while !matches!(bus.end, Some((Read::Accel, _))) {
        t += PERIOD_US;
        bus.now = t;
        board.timer(core::iter::empty(), &mut bus);
        finish(&mut board, &mut bus, t + PERIOD_US - 1, t / PERIOD_US);
        drain(&mut board, &mut slow, &mut bus);
    }

    // Tick T arrives on time: timer sets due = true and waits for Accel.
    t += PERIOD_US;
    bus.now = t;
    let flown0 = board.flown;
    let rec0 = bus.recovers;
    bus.now = t;
    board.timer(core::iter::empty(), &mut bus);

    // Block interrupts from t + 5 to t + 510 (505 us). Accel ended at t + 8, so DMA1_CH5 runs first.
    bus.now = t + 510;
    bus.end = None;
    board.complete(Some([1, 0, 1, 0, 1, 8, 0]), &mut bus);
    // TIM3 runs next at t + 512 (tick T + 500): aborts the Gyro just started for stale tick T.
    bus.now = t + 512;
    board.timer(core::iter::empty(), &mut bus);

    // The fast part of T + 500 comes with the end of its gyro reading.
    finish(&mut board, &mut bus, t + 2 * PERIOD_US - 1, t / PERIOD_US);

    assert_eq!(
        (board.flown - flown0, bus.recovers - rec0),
        (2, 0),
        "complete(Accel) started a Gyro for stale tick T; TIM3 aborted it, broke the bus, and tick T had no fast part"
    );
}

#[test]
fn finding_3_future_accel_us_feeds_watchdog_and_desyncs_fast_from_slow() {
    let (mut fast, mut slow) = Kernel::split(&Settings {
        hz: 2000,
        ..Settings::default()
    });
    let s1 = Sample {
        time_us: 10_000,
        imu_us: 9_875,
        gyro: [5, 5, 5],
        accel: [0, 0, 1960],
        gyro_valid: true,
        accel_valid: true,
        battery_mv: None,
    };
    let (_, j1) = fast.fast(&s1, 10_000, None);
    let _ = fast.publish(slow.slow(j1).unwrap());
    assert!(fast.healthy());

    // Future accel_us (11_000 > now 10_500): Fast clears s.accel_valid in Job and inhibits motors,
    // but saved self.previous beforehand and uses saturating_sub in healthy().
    let s2 = Sample {
        time_us: 10_500,
        imu_us: 10_375,
        ..s1
    };
    let (_, j2) = fast.fast(&s2, 11_000, None);
    let healthy_on_future = fast.healthy();
    let _ = fast.publish(slow.slow(j2).unwrap());
    assert!(
        !healthy_on_future,
        "Fast::healthy() returned true (feeding watchdog) on future accel_us=11000 at now=10500"
    );
}

#[test]
fn finding_5_clock_behind_tim3_aborts_accel_or_misses_late_gyro_timeout() {
    // 2 us clock lag vs TIM3: CCR2 fires at phase = 349 (< late_us(Gyro) = 350), missing timeout.
    let (mut board, _slow, mut bus, mut t) = arm_flight(42);
    t += PERIOD_US;
    bus.now = t;
    board.timer(core::iter::empty(), &mut bus);
    assert!(matches!(bus.end, Some((Read::Gyro, _))));

    // Gyro hangs; TIM3 CCR2 fires 2 us early relative to clock (phase = 349 < 350).
    let rec0 = bus.recovers;
    let flown0 = board.flown;
    bus.now = t + late_us(Read::Gyro) - 1;
    board.timer(core::iter::empty(), &mut bus);
    assert!(
        bus.recovers > rec0 && board.flown == flown0 + 1,
        "2 us clock lag at CCR2 (phase=349) missed late_us(Gyro)=350 timeout"
    );
}
