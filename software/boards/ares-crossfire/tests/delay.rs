//! Delays and faults at every moment of two ticks, each one in a flight of its own.
//! The processor is modelled as on the board: two interrupts that never cut each other, merged timer
//! events, a fast part that takes time, and the main thread that every interrupt stops.
mod common;
use board_f103::{
    chain::{Board, Io, Read},
    late_us, read_us, RxByte, CLOCK_LAG_US, PERIOD_US,
};
use drivers::arming::{Reason, State};
use fixed::{Decision, Mode, Slow};
use std::collections::VecDeque;

const SLOW_US: u64 = 150;
const REPAIR_US: u64 = 60;
/// Start of the timer, long after zero so that its offset can be negative.
const START: u64 = 10_000;
/// The first tick after this one is the fault. An acceleration is read in even ticks before it.
const FAULT: u64 = START + 1_100_000;
/// Until then the drone only waits for a steady radio: one event per 2500 µs and whole frames save time.
const GROUND: u64 = START + 1_030_000;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Fault {
    None,
    /// The next readings end with an error.
    Read(u32),
    /// The bus refuses the next starts.
    Start(u32),
    /// A reading fails, then the lines do not move in the next repairs.
    Repair(u32),
}

#[derive(Clone, Copy, Debug)]
struct Case {
    fast_us: u64,
    /// The interrupt of the DMA goes first, as on the chip.
    dma_first: bool,
    /// Clock of the chain minus the timer.
    offset: i64,
    /// From this time after `FAULT`, for this long.
    from: u64,
    us: u64,
    /// What the delay blocks. The main thread is always blocked.
    timer: bool,
    dma: bool,
    fault: Fault,
}

const CASE: Case = Case {
    fast_us: 42,
    dma_first: true,
    offset: 0,
    from: 0,
    us: 0,
    timer: true,
    dma: true,
    fault: Fault::None,
};

struct Bus {
    now: u64,
    offset: i64,
    fast_us: u64,
    end: Option<(Read, u64)>,
    broken: bool,
    pulse_end: u64,
    motors: [u16; 4],
    fed: u64,
    unfed: u64,
    fault: Fault,
}

impl Bus {
    /// True, `n` times.
    fn fails(&mut self, kind: fn(u32) -> Fault) -> bool {
        let (Fault::Read(n) | Fault::Start(n) | Fault::Repair(n)) = self.fault else {
            return false;
        };
        let yes = n > 0 && self.fault == kind(n) && self.now >= FAULT;
        if yes {
            self.fault = kind(n - 1);
        }
        yes
    }
}

impl Io for Bus {
    fn now_us(&self) -> u64 {
        self.now.wrapping_add_signed(self.offset)
    }
    fn start(&mut self, read: Read) -> bool {
        assert_eq!(self.end, None, "bus collision");
        if self.broken || self.fails(Fault::Start) {
            return false;
        }
        let len = if read == Read::Gyro { 6 } else { 7 };
        self.end = Some((read, self.now + read_us(len) + 10));
        true
    }
    fn recover(&mut self) {
        self.broken = true;
        self.end = None;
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
    fn feed(&mut self) {
        self.unfed = self.unfed.max(self.now - self.fed);
        self.fed = self.now;
    }
}

struct Rig {
    case: Case,
    board: Board,
    slow: Slow,
    bus: Bus,
    /// Next event of the timer.
    event: u64,
    wire: VecDeque<(u64, u8)>,
    /// Work of the main thread: time left, and the answer to publish, or none for a repair.
    work: Option<(u64, Option<Decision>)>,
    retry: u64,
    repair_fails: bool,
    /// Last tick and number of ticks: certainly seen by the chain, then perhaps seen.
    ticks: [(u64, u64); 2],
}

impl Rig {
    fn new(case: Case) -> Self {
        let (board, slow) = Board::new(START).unwrap();
        let mut rig = Self {
            case,
            board,
            slow,
            bus: Bus {
                now: START,
                offset: case.offset,
                fast_us: case.fast_us,
                end: None,
                broken: false,
                pulse_end: 0,
                motors: [0; 4],
                fed: START,
                unfed: 0,
                fault: case.fault,
            },
            event: START + 5 * PERIOD_US,
            wire: VecDeque::new(),
            work: None,
            retry: 0,
            repair_fails: matches!(case.fault, Fault::Repair(_)),
            ticks: [(0, 0); 2],
        };
        for i in 0..115 {
            let t = START + i * 10_000 + 3_000;
            let arm = if t < GROUND { 1000 } else { 2000 };
            let throttle = if t < GROUND + 30_000 { 1000 } else { 1500 };
            let frame = common::frame([1500, 1500, throttle, 1500, arm, 1000], 0);
            let gap = if t < GROUND { 0 } else { 120 };
            let bytes = frame.into_iter().enumerate();
            rig.wire.extend(bytes.map(|(i, b)| (t + gap * i as u64, b)));
        }
        rig
    }

    /// Ticks by the clock of the chain, which counts them a little early. `start`: of an interrupt.
    /// Near the end of a tick, the fast part of the tick before may hide it: not certain.
    fn count(&mut self, start: bool) {
        let time = self.bus.now_us() + CLOCK_LAG_US - START;
        let tick = time / PERIOD_US;
        let certain = start && time % PERIOD_US + 2 * self.bus.fast_us < PERIOD_US;
        for (last, n) in self.ticks.iter_mut().skip(usize::from(!certain)) {
            *n += u64::from(tick > *last);
            *last = tick;
        }
    }

    fn interrupt(&mut self, dma: bool) {
        self.count(true);
        if dma {
            let (read, _) = self.bus.end.take().unwrap();
            let noise = (self.bus.now / PERIOD_US % 2) as u8;
            let bytes = match read {
                Read::Gyro => [0, 5, 0, 5, 0, 5 ^ noise, 0],
                Read::Accel => [1, 0, 1, 0, 1, 8, noise],
            };
            let first = self.repair_fails && self.bus.now >= FAULT;
            self.repair_fails &= !first;
            let bad = first || self.bus.fails(Fault::Read);
            self.board.complete((!bad).then_some(bytes), &mut self.bus);
        } else {
            let now = self.bus.now;
            // Every event up to now is one interrupt.
            while self.event <= now {
                let phase = (self.event - START) % PERIOD_US;
                let [a, g] = [Read::Accel, Read::Gyro].map(|r| late_us(r) + 1);
                self.event += match phase {
                    _ if self.event < GROUND => 5 * PERIOD_US,
                    0 => a,
                    p if p == a => g - a,
                    _ => PERIOD_US - g,
                };
            }
            let wire = &mut self.wire;
            let rx = std::iter::from_fn(|| {
                let (_, byte) = wire.pop_front_if(|(at, _)| *at <= now)?;
                Some(RxByte {
                    byte,
                    damaged: false,
                })
            });
            self.board.timer(rx, &mut self.bus);
        }
        self.count(false);
    }

    /// The end of a work of the main thread.
    fn finish(&mut self, answer: Option<Decision>) {
        if let Some(d) = answer {
            self.board.publish(d, &mut self.bus);
        } else if self.bus.fails(Fault::Repair) {
            self.retry = self.bus.now + PERIOD_US;
        } else {
            self.bus.broken = false;
            self.count(true);
            self.board.repaired(&mut self.bus);
            self.count(false);
        }
    }

    fn pick(&mut self) {
        if self.work.is_some() {
        } else if self.bus.broken && self.bus.now >= self.retry {
            self.work = Some((REPAIR_US, None));
        } else if let Some(job) = self.board.pop() {
            self.work = Some((SLOW_US, Some(self.slow.slow(job).unwrap())));
        }
    }

    fn run(&mut self, limit: u64) {
        let blocked = FAULT + self.case.from..FAULT + self.case.from + self.case.us;
        while self.bus.now < limit {
            let now = self.bus.now;
            let free = |t: u64, yes: bool| {
                if yes && blocked.contains(&t.max(now)) {
                    blocked.end
                } else {
                    t.max(now)
                }
            };
            let timer = free(self.event, self.case.timer);
            let end = self.bus.end.map(|(_, end)| free(end, self.case.dma));
            let dma = end.unwrap_or(u64::MAX);
            let next = timer.min(dma);
            self.pick();
            let start = free(now, true);
            if let Some((left, answer)) = self.work.take() {
                let until = if start < blocked.start {
                    next.min(blocked.start)
                } else {
                    next
                };
                if start + left <= until {
                    self.bus.now = start + left;
                    self.finish(answer);
                    continue;
                }
                self.work = Some((left - until.saturating_sub(start), answer));
                if until < next {
                    self.bus.now = until;
                    continue;
                }
            } else if self.bus.broken && self.retry < next {
                self.bus.now = self.retry;
                continue;
            }
            if next >= limit {
                return;
            }
            self.bus.now = next;
            self.interrupt(dma < timer || dma == timer && self.case.dma_first);
        }
    }

    /// A new flight for each case, until 5 ms after the fault. True if it still flies. If not, it is
    /// a clean stop without a reset.
    fn flies(case: Case) -> bool {
        let mut rig = Self::new(case);
        rig.run(FAULT);
        assert_eq!(rig.board.state(), State::Armed);
        rig.bus.unfed = 0;
        let end = FAULT + case.from + case.us + 10 * PERIOD_US;
        rig.run(end - end % PERIOD_US - 20);
        let [(_, seen), (_, all)] = rig.ticks;
        let flown = rig.board.flown;
        assert!(
            (seen..=all).contains(&flown),
            "{seen} {flown} {all} {case:?}"
        );
        // The watchdog can bite after 5.6 ms.
        assert!(rig.bus.unfed < 4000 && rig.bus.now - rig.bus.fed < 2 * PERIOD_US);
        let flies = rig.board.state() == State::Armed;
        if flies {
            assert_eq!(rig.board.mode, Mode::Pilot, "{case:?}");
        } else {
            let state = rig.board.state();
            let clean = [Reason::KernelStop, Reason::Imu].map(State::Blocked);
            assert!(clean.contains(&state), "{state:?} {case:?}");
        }
        assert_eq!(rig.bus.motors != [0; 4], flies, "{case:?}");
        flies
    }
}

/// Every moment of two ticks, with each time given. The clock, the order of the interrupts and the
/// duration of the fast part change from one flight to the next. Gives the number of flights and of stops.
fn sweep(case: Case, times: impl Iterator<Item = u64> + Clone, safe: u64) -> (u32, u32) {
    let (mut flights, mut stops) = (0, 0);
    for from in (0..2 * PERIOD_US).step_by(23) {
        for us in times.clone() {
            let case = Case {
                fast_us: [42, 60][flights as usize % 2],
                dma_first: flights / 2 % 2 == 0,
                offset: [-2, 0, 5][flights as usize / 4 % 3],
                from,
                us,
                ..case
            };
            let flies = Rig::flies(case);
            assert!(flies || us > safe, "stopped: {case:?}");
            flights += 1;
            stops += u32::from(!flies);
        }
    }
    println!("{flights} flights, {stops} stops: {case:?}");
    (flights, stops)
}

/// Longer delays can leave the acceleration older than the 2500 µs of the kernel. In steps of 5 µs,
/// with every combination of settings, the shortest delay that stopped a flight was 1135 µs.
const SAFE_US: u64 = 1100;

#[test]
fn both_interrupts_blocked() {
    let (_, stops) = sweep(CASE, (0..=2000).step_by(50), SAFE_US);
    assert!(stops > 0, "the limit in the README is too low");
}

#[test]
fn one_interrupt_blocked() {
    let (timer, dma) = (false, false);
    sweep(Case { dma, ..CASE }, (0..=2000).step_by(50), SAFE_US);
    sweep(Case { timer, ..CASE }, (0..=2000).step_by(50), SAFE_US);
}

#[test]
fn main_thread_blocked_or_bus_failing() {
    let slow = Case {
        timer: false,
        dma: false,
        ..CASE
    };
    sweep(slow, (0..=2000).step_by(250), 2000);
    for fault in [
        Fault::Read(1),
        Fault::Read(2),
        Fault::Start(1),
        Fault::Start(2),
        Fault::Repair(1),
    ] {
        sweep(Case { fault, ..CASE }, [0, 300].into_iter(), 300);
    }
    // The bus stays closed for 1.5 ms or more.
    let fault = Fault::Repair(3);
    let (flights, stops) = sweep(Case { fault, ..CASE }, [1].into_iter(), 0);
    assert_eq!(flights, stops);
}
