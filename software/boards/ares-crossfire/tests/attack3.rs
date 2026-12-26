//! Third attack: every order of the interrupts and of the steps of the main loop, with the real
//! `Board`, `Slow` and `Pace`. Then how long each dead part lets the motors turn.
//! `App` copies the loop of `main.rs`, which needs the chip. `the_model_is_the_real_loop` fails when
//! that code changes: then change `App::step` too.
mod common;
use board_f103::{
    chain::{Board, Io, Read},
    late_us, read_us,
    report::Pace,
    RxByte, PERIOD_US,
};
use drivers::arming::State;
use fixed::{Decision, Job, Mode, Slow, MAX_AGE};
use std::{
    collections::{hash_map::DefaultHasher, HashSet},
    hash::{Hash, Hasher},
    mem::{align_of, needs_drop, size_of, MaybeUninit},
};

const FAST_US: u64 = 40;
const PULSE_US: u64 = 250;
const FRAME: u64 = 20;

/// A copy of a value without `Clone`. Only for plain data: numbers, enums, references.
struct Plain<T>(Box<MaybeUninit<T>>);
impl<T> Plain<T> {
    fn new(x: T) -> Self {
        assert!(!needs_drop::<T>());
        let mut to = Box::new(MaybeUninit::zeroed());
        to.write(x);
        Self(to)
    }
    fn get(&mut self) -> &mut T {
        // SAFETY: written in `new` or copied whole in `clone`.
        unsafe { self.0.assume_init_mut() }
    }
    /// Unused bytes between the fields count too: at worst one state is explored twice.
    fn hash(&self, h: &mut impl Hasher) {
        let from = std::hint::black_box(self.0.as_ptr());
        // SAFETY: inside the value, and `u64` only where it fits.
        unsafe {
            if align_of::<T>() == 8 {
                for i in 0..size_of::<T>() / 8 {
                    h.write_u64(from.cast::<u64>().add(i).read_volatile());
                }
            } else {
                for i in 0..size_of::<T>() {
                    h.write_u8(from.cast::<u8>().add(i).read_volatile());
                }
            }
        }
    }
}
impl<T> Clone for Plain<T> {
    fn clone(&self) -> Self {
        let mut to = Box::new(MaybeUninit::zeroed());
        // SAFETY: plain data, checked in `new`.
        unsafe { std::ptr::copy_nonoverlapping(self.0.as_ptr(), to.as_mut_ptr(), 1) };
        Self(to)
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Hash)]
enum Line {
    Free,
    Busy(Read2, u64, End),
    Broken,
}
#[derive(Clone, Copy, PartialEq, Debug, Hash)]
enum Read2 {
    Gyro,
    Accel,
}
#[derive(Clone, Copy, PartialEq, Debug, Hash)]
enum End {
    Good,
    Error,
    Never,
}

#[derive(Clone, Hash, Debug)]
struct Bus {
    now: u64,
    line: Line,
    pulse_end: u64,
    motors: [u16; 4],
    fed: bool,
    pulses: u32,
    /// What the next reading does.
    next: End,
    refuse: bool,
    /// Readings that never end from now on: gyro, acceleration.
    hang: [bool; 2],
    /// SCL goes on after the refused byte, so the STOP comes a byte later (`bus.rs`).
    extra: bool,
    /// End of the last STOP, 0 when it is long over.
    free: u64,
}
/// Longest time from the end of a reading to its STOP, without and with a byte more, plus 5 µs until
/// TIM2 looks. The START of the next reading waits for it, not the interrupt.
const STOP_US: [u64; 2] = [5 + 5, 28 + 5];
impl Bus {
    fn closes(&mut self) {
        self.free = self.now + STOP_US[usize::from(self.extra)];
    }
}
impl Io for Bus {
    fn now_us(&self) -> u64 {
        self.now
    }
    fn start(&mut self, read: Read) -> bool {
        if self.line == Line::Broken || std::mem::take(&mut self.refuse) {
            return false;
        }
        assert_eq!(self.line, Line::Free, "bus collision");
        let (read, len) = match read {
            Read::Gyro => (Read2::Gyro, 6),
            Read::Accel => (Read2::Accel, 7),
        };
        let us = if self.next == End::Error {
            30
        } else {
            read_us(len) + 10
        };
        let how = if self.hang[read as usize] {
            End::Never
        } else {
            self.next
        };
        let from = self.now.max(std::mem::take(&mut self.free));
        self.line = Line::Busy(read, from + us, how);
        self.next = End::Good;
        true
    }
    fn recover(&mut self) {
        self.line = Line::Broken;
    }
    fn motors(&mut self, values: [u16; 4]) -> bool {
        self.now += FAST_US;
        let free = self.now >= self.pulse_end;
        if free {
            self.pulse_end = self.now + PULSE_US;
            self.motors = values;
            self.pulses += 1;
        }
        free
    }
    fn feed(&mut self) {
        self.fed = true;
    }
}

/// Where the main thread is. An interrupt can come before each step.
#[derive(Clone, Copy, PartialEq, Debug, Hash)]
enum At {
    Top,
    Clock,
    Lines,
    Open,
    Repaired,
    Retry,
    Pop,
    Slow,
    Publish,
    Idle,
    Busy,
    Sleep,
    /// Only in the wrong loop that the search must find.
    LateWfi,
    Asleep,
}

#[derive(Clone)]
struct App {
    board: Plain<Board>,
    slow: Plain<Slow>,
    job: Plain<Option<Job>>,
    decision: Plain<Option<Decision>>,
    pace: Plain<Pace>,
    bus: Bus,
    at: At,
    retry: u64,
    event: u64,
    /// Steps of the main thread since the last interrupt.
    steps: u32,
    /// Jobs taken and answers published.
    taken: u64,
    published: u64,
    /// Dates of the last ticks, by number of the fast part.
    dates: [u64; 8],
    flown: u64,
    dead: bool,
    /// From the start of the search.
    watch: bool,
    /// The queue was full.
    lost: bool,
    faults: u32,
    waited: bool,
    /// The main thread looks for work, then sleeps, without the mask.
    wrong: bool,
    frozen: bool,
    arm: bool,
    mute: bool,
    /// The search also moves the main thread to the end of each pause.
    waits: bool,
    /// End of the last pulse that turns a motor, and last feed of the watchdog.
    turned: u64,
    fed: u64,
}

impl App {
    /// In flight, main thread asleep, at the last µs before a tick.
    fn flying() -> Self {
        Self::flying_on(false)
    }
    /// `extra`: see `Bus`.
    fn flying_on(extra: bool) -> Self {
        let (board, slow) = Board::new(0).unwrap();
        let mut a = Self::new(board, slow, 0);
        a.bus.extra = extra;
        a.nominal(2200 * PERIOD_US - 1);
        assert_eq!(a.board.get().state(), State::Armed);
        assert_ne!(a.bus.motors, [0; 4]);
        a.dead = false;
        a.watch = true;
        a
    }

    /// `now`: start of the timer.
    fn new(board: Board, slow: Slow, now: u64) -> Self {
        Self {
            board: Plain::new(board),
            slow: Plain::new(slow),
            job: Plain::new(None),
            decision: Plain::new(None),
            pace: Plain::new(Pace::default()),
            bus: Bus {
                now,
                line: Line::Free,
                pulse_end: 0,
                motors: [0; 4],
                fed: false,
                pulses: 0,
                next: End::Good,
                refuse: false,
                hang: [false; 2],
                extra: false,
                free: 0,
            },
            at: At::Top,
            retry: 0,
            event: now + PERIOD_US,
            steps: 0,
            taken: 0,
            published: 0,
            dates: [0; 8],
            flown: 0,
            dead: false,
            watch: false,
            lost: false,
            faults: 0,
            waited: false,
            wrong: false,
            frozen: false,
            arm: true,
            mute: false,
            waits: true,
            turned: 0,
            fed: 0,
        }
    }

    fn nominal(&mut self, limit: u64) {
        while self.due() <= limit {
            while self.at != At::Asleep {
                self.main(true, false);
            }
            self.interrupt();
        }
        while self.at != At::Asleep {
            self.main(true, false);
        }
        self.bus.now = limit;
    }

    /// The next interrupt of the chain. A reading that never ends has none.
    fn due(&self) -> u64 {
        match self.bus.line {
            Line::Busy(_, end, End::Good | End::Error) => end.min(self.event),
            _ => self.event,
        }
    }

    fn rx(&self, tick: u64) -> Vec<RxByte> {
        if !tick.is_multiple_of(FRAME) || self.mute {
            return vec![];
        }
        let arm = if tick > 2060 && self.arm { 2000 } else { 1000 };
        let throttle = if tick > 2100 { 1500 } else { 1000 };
        common::frame([1500, 1500, throttle, 1500, arm, 1000], 0)
            .map(|byte| RxByte {
                byte,
                damaged: false,
            })
            .into()
    }

    fn interrupt(&mut self) {
        let App { bus, board, .. } = self;
        let board = board.get();
        match bus.line {
            // The interrupt of the DMA goes first when both wait.
            Line::Busy(read, end, how) if how != End::Never && end <= bus.now.max(self.event) => {
                bus.now = bus.now.max(end);
                let n = if self.frozen {
                    0
                } else {
                    (bus.now / PERIOD_US % 2) as u8
                };
                let bytes = match read {
                    Read2::Gyro => [0, 0, 0, 0, 0, n, 0],
                    Read2::Accel => [1, 0, 0, 0, 0, 8, 0],
                };
                // The driver frees or closes the bus before the chain knows.
                bus.line = if how == End::Good {
                    bus.closes();
                    Line::Free
                } else {
                    Line::Broken
                };
                board.complete((how == End::Good).then_some(bytes), bus);
            }
            _ => {
                self.bus.now = self.bus.now.max(self.event);
                let mut rx = vec![];
                while self.event <= self.bus.now {
                    let phase = self.event % PERIOD_US;
                    if phase == 0 {
                        rx = self.rx(self.event / PERIOD_US);
                    }
                    self.event += match phase {
                        0 => late_us(Read::Accel) + 1,
                        p if p < late_us(Read::Gyro) => late_us(Read::Gyro) - late_us(Read::Accel),
                        p => PERIOD_US - p,
                    };
                }
                let board = self.board.get();
                board.timer(rx.into_iter(), &mut self.bus);
            }
        }
        if self.at == At::Asleep {
            self.at = At::Sleep;
        }
        self.steps = 0;
        self.waited = false;
        self.after();
    }

    /// The loop of `main.rs`. `usb`: the UART is ready and a line waits. `stuck`: a line of the bus
    /// does not move.
    fn main(&mut self, usb: bool, stuck: bool) {
        self.steps += 1;
        let App { bus, board, .. } = self;
        let board = board.get();
        self.at = match self.at {
            At::Top if bus.line == Line::Broken => At::Clock,
            At::Top => At::Pop,
            At::Clock if bus.now >= self.retry => At::Lines,
            At::Clock => At::Pop,
            // `repair`: about 50 µs, then the bus opens, and only then the chain hears it.
            At::Lines if stuck => At::Retry,
            At::Lines => At::Open,
            At::Open => {
                bus.line = Line::Free;
                At::Repaired
            }
            At::Repaired => {
                board.repaired(bus);
                At::Pop
            }
            At::Retry => {
                self.retry = bus.now + PERIOD_US;
                At::Pop
            }
            At::Pop => {
                let had = board.has_job();
                *self.job.get() = None;
                board.pop_into(self.job.get());
                assert_eq!(self.job.get().is_some(), had);
                if had {
                    self.taken += 1;
                    At::Slow
                } else {
                    At::Idle
                }
            }
            At::Slow => {
                let d = self.slow.get().slow_ref(self.job.get().as_ref().unwrap());
                let d = d.expect("an old job came back");
                assert!(
                    d.sequence() == self.taken || self.lost,
                    "a job is lost or out of order"
                );
                *self.decision.get() = Some(d);
                At::Publish
            }
            At::Publish => {
                let d = self.decision.get().take().unwrap();
                let (seq, mode) = (d.sequence(), d.output().mode);
                assert!(seq == self.published + 1 || self.lost && seq > self.published);
                board.publish(d, bus);
                self.published = seq;
                self.dead |= !matches!(mode, Mode::Pilot | Mode::Descent);
                self.pace.get().published(self.slow.get().accumulating());
                At::Top
            }
            At::Idle if self.pace.get().idle() && usb => At::Busy,
            At::Idle => At::Sleep,
            // For the report: copies, and `good_run`, which the loop never reads. With or without a byte, the loop starts again.
            At::Busy => At::Top,
            At::Sleep if board.has_job() || bus.line == Line::Broken && bus.now >= self.retry => {
                At::Top
            }
            At::Sleep if self.wrong => At::LateWfi,
            At::Sleep | At::LateWfi => At::Asleep,
            At::Asleep => At::Asleep,
        };
        self.after();
    }

    /// Time of the step on the board, about, from `SPEED.md`.
    fn cost(&self) -> u64 {
        match self.at {
            At::Lines => 50,
            At::Slow => 100,
            At::Pop | At::Publish => 3,
            _ => 1,
        }
    }

    /// With durations. An interrupt cuts the main thread.
    fn real(&mut self, limit: u64, main: bool, stuck: bool) {
        let mut left = self.cost();
        loop {
            let due = self.due().max(self.bus.now);
            let works = main && self.at != At::Asleep;
            let end = self.bus.now + left;
            if works && end <= due && end < limit {
                self.bus.now = end;
                self.main(true, stuck);
                left = self.cost();
            } else if due < limit {
                if works {
                    left -= due - self.bus.now;
                }
                self.interrupt();
                if self.at == At::Sleep {
                    left = 1;
                }
            } else {
                self.bus.now = self.bus.now.max(limit);
                return;
            }
        }
    }

    /// What must hold after every step.
    fn after(&mut self) {
        let bus = &mut self.bus;
        let board = self.board.get();
        if board.flown != self.flown {
            assert_eq!(board.flown, self.flown + 1);
            self.flown = board.flown;
            self.dates[self.flown as usize % 8] = (bus.now - FAST_US) / PERIOD_US * PERIOD_US;
        }
        let fed = std::mem::take(&mut bus.fed);
        let pulse = std::mem::take(&mut bus.pulses) > 0;
        if fed {
            self.fed = bus.now;
        }
        if pulse && bus.motors != [0; 4] {
            self.turned = bus.pulse_end;
        }
        if !self.watch {
            return;
        }
        // The date of the last answer of the main thread, against the tick of the last fast part.
        let age = self.dates[self.flown as usize % 8]
            .saturating_sub(self.dates[self.published as usize % 8]);
        // Six wait, and the main thread holds one.
        self.lost |= self.flown > self.taken + 6;
        if fed {
            assert!(age <= MAX_AGE, "fed for a dead main thread");
        }
        if pulse && bus.motors != [0; 4] {
            assert!(age <= MAX_AGE, "turns for a dead main thread");
            assert!(!self.dead && !self.lost, "a pulse after a stop");
            assert_eq!(board.state(), State::Armed);
        }
        self.dead |= board.state() != State::Armed;
        if self.at == At::Asleep {
            assert!(!board.has_job(), "asleep with a job");
            assert!(
                bus.line != Line::Broken || bus.now < self.retry,
                "asleep with a broken bus"
            );
        }
        assert!(self.steps <= 100, "the main thread never sleeps");
    }

    /// Without any interrupt the main thread ends all its work, then sleeps.
    fn settles(&self) {
        for usb in [true, false] {
            let mut a = self.clone();
            a.steps = 0;
            while a.at != At::Asleep {
                a.main(usb, false);
            }
            assert!(a.lost || a.published == a.flown, "a job without an answer");
        }
    }

    fn key(&self) -> u128 {
        [1u8, 2].iter().fold(0, |all, salt| {
            let mut h = DefaultHasher::new();
            salt.hash(&mut h);
            self.board.hash(&mut h);
            self.slow.hash(&mut h);
            self.pace.hash(&mut h);
            (&self.bus, self.at, self.retry, self.event).hash(&mut h);
            (self.taken, self.published, self.dates, self.dead).hash(&mut h);
            (self.faults, self.waited, self.lost).hash(&mut h);
            all << 64 | u128::from(h.finish())
        })
    }

    /// Every next state. The main thread takes no time, or as long as it wants with `Wait`.
    fn next(&self, stuck: bool) -> Vec<Self> {
        let mut all = vec![];
        let mut add = |f: &dyn Fn(&mut Self)| {
            let mut a = self.clone();
            f(&mut a);
            all.push(a);
        };
        add(&|a| a.interrupt());
        if self.at != At::Asleep {
            add(&|a| a.main(true, false));
            if self.at == At::Idle {
                add(&|a| a.main(false, false));
            }
            if self.at == At::Lines && stuck && self.faults > 0 {
                add(&|a| {
                    a.faults -= 1;
                    a.main(true, true);
                });
            }
            if self.waits && !self.waited && self.due() > self.bus.now + 1 {
                add(&|a| {
                    a.bus.now = a.due() - 1;
                    a.waited = true;
                });
            }
        }
        // The reading that starts in this step fails, never ends or is refused.
        for (end, refuse) in [(End::Error, false), (End::Never, false), (End::Good, true)] {
            for main in [false, true] {
                if self.faults == 0 || main && self.at != At::Repaired {
                    continue;
                }
                let mut a = self.clone();
                a.faults -= 1;
                a.bus.next = end;
                a.bus.refuse = refuse;
                if main {
                    a.main(true, false);
                } else {
                    a.interrupt();
                }
                // Without a start it is the same as no fault.
                if a.bus.next == End::Good && !a.bus.refuse {
                    all.push(a);
                }
            }
        }
        all
    }

    /// Every order until `limit`. Gives the number of different states and the states at the end.
    fn explore(self, limit: u64, stuck: bool) -> (usize, Vec<Self>) {
        let mut seen = HashSet::new();
        let mut open = vec![self];
        let mut ends = vec![];
        while let Some(a) = open.pop() {
            for b in a.next(stuck) {
                if !seen.insert(b.key()) {
                    continue;
                }
                if b.at == At::Pop && b.published + 6 > b.flown {
                    b.settles();
                }
                if b.bus.now >= limit {
                    ends.push(b);
                } else {
                    open.push(b);
                }
            }
        }
        (seen.len(), ends)
    }
}

fn show(name: &str, app: App, ticks: u64, stuck: bool) -> usize {
    let start = std::time::Instant::now();
    let limit = app.bus.now + ticks * PERIOD_US;
    let (n, ends) = app.explore(limit, stuck);
    println!(
        "{name}, {ticks} ticks: {n} states, {} ends, {:?}",
        ends.len(),
        start.elapsed()
    );
    n
}

/// A main thread that stops at each of its steps for these ticks, then every order.
fn late(pauses: &[u64], ticks: u64, faults: u32) -> usize {
    let mut a = App::flying();
    let mut all = 0;
    let mut seen = vec![];
    a.interrupt();
    while a.due() < 2203 * PERIOD_US {
        if a.at == At::Asleep {
            a.interrupt();
            continue;
        }
        if !seen.contains(&a.at) {
            seen.push(a.at);
            for &blocked in pauses {
                let mut b = a.clone();
                let from = b.bus.now;
                while b.due() < from + blocked * PERIOD_US {
                    b.interrupt();
                }
                b.faults = faults;
                b.waits = false;
                all += b.explore(from + (blocked + ticks) * PERIOD_US, true).0;
            }
        }
        a.main(true, false);
    }
    println!("late {seen:?}, {ticks} ticks {faults} faults: {all} states");
    all
}

fn switch_off() -> App {
    let mut a = App::flying();
    a.watch = false;
    a.arm = false;
    a.nominal(2221 * PERIOD_US - 1);
    a.watch = true;
    a
}

/// Just before the kernel sees that the gyro is frozen.
fn frozen() -> App {
    let mut a = App::flying();
    a.frozen = true;
    loop {
        let mut b = a.clone();
        b.nominal(a.bus.now + 2 * PERIOD_US);
        if b.dead {
            return a;
        }
        a.nominal(a.bus.now + PERIOD_US);
    }
}

/// Longest time in µs from the fault to the end of the last pulse that turns a motor, and to the
/// last feed of the watchdog. The fault comes at every µs of two ticks.
fn stop_times(name: &str, main: bool, stuck: bool, fault: impl Fn(&mut App)) -> [u64; 2] {
    let [a, b] = [false, true].map(|extra| stop_times_on(extra, name, main, stuck, &fault));
    [a[0].max(b[0]), a[1].max(b[1])]
}
fn stop_times_on(
    extra: bool,
    name: &str,
    main: bool,
    stuck: bool,
    fault: &impl Fn(&mut App),
) -> [u64; 2] {
    let mut worst = [0; 2];
    let start = App::flying_on(extra);
    let from = start.bus.now;
    // Every µs with `--release`.
    for at in (0..2 * PERIOD_US).step_by(if cfg!(debug_assertions) { 29 } else { 1 }) {
        let mut a = start.clone();
        a.real(from + 4 * PERIOD_US + at, true, false);
        assert!(!a.dead);
        let t = from + 4 * PERIOD_US + at;
        fault(&mut a);
        a.real(t + 12_000, main, stuck);
        assert_ne!(a.turned, 0);
        for (w, end) in worst.iter_mut().zip([a.turned, a.fed]) {
            *w = (*w).max(end.saturating_sub(t));
        }
    }
    println!(
        "{name}: last turn {} us, last feed {} us",
        worst[0], worst[1]
    );
    worst
}

fn hang(a: &mut App, reads: [bool; 2]) {
    a.bus.hang = reads;
    if let Line::Busy(read, _, how) = &mut a.bus.line {
        if reads[*read as usize] {
            *how = End::Never;
        }
    }
}

#[test]
fn each_dead_part_stops_the_motors_in_time() {
    let main = stop_times("main thread", false, false, |_| {});
    let gyro = stop_times("gyro", true, false, |a| hang(a, [true, false]));
    let accel = stop_times("acceleration", true, false, |a| hang(a, [false, true]));
    let bus = stop_times("bus, or interrupt of the DMA", true, false, |a| {
        hang(a, [true; 2])
    });
    let lines = stop_times("line that does not move", true, true, |a| {
        hang(a, [true; 2])
    });
    let timer = stop_times("timer", true, false, |a| a.event = u64::MAX);
    for x in [main, gyro, accel, bus, lines] {
        assert!(x[0] <= 3000 && x[1] <= 3000, "{x:?}");
    }
    assert!(timer[0] <= 1000 && timer[1] <= 1000, "{timer:?}");
    // Radio: the last frame was read at the start.
    let mut a = App::flying();
    a.real(a.bus.now + PERIOD_US, true, false);
    let t = a.bus.now;
    a.mute = true;
    while a.board.get().mode == Mode::Pilot {
        a.real(a.bus.now + PERIOD_US, true, false);
    }
    println!("radio: {:?} after {} us", a.board.get().mode, a.bus.now - t);
    assert_eq!(a.board.get().mode, Mode::Descent);
    assert!(a.bus.now - t <= 501_000);
}

/// The search finds a wake-up that is lost when the last look and WFI are not under one mask.
#[test]
fn a_look_without_the_mask_is_found() {
    let mut a = App::flying();
    a.wrong = true;
    let found = std::panic::catch_unwind(move || a.explore(2202 * PERIOD_US, false));
    let text = found
        .err()
        .and_then(|e| e.downcast_ref::<&str>().map(|s| s.to_string()));
    assert_eq!(text.as_deref(), Some("asleep with a job"));
}

#[test]
fn every_order_of_the_main_loop_and_the_interrupts() {
    let mut a = App::flying();
    show("no fault", a.clone(), 2, false);
    a.faults = 1;
    show("1 fault", a, 1, true);
    show("switch off", switch_off(), 2, false);
    show("frozen gyro", frozen(), 2, false);
    late(&[7], 1, 0);
    let mut a = App::flying_on(true);
    show("extra byte", a.clone(), 2, false);
    a.faults = 1;
    show("extra byte, 1 fault", a, 1, true);
}

/// With `--release`, a minute or two.
#[test]
#[ignore = "long"]
fn every_order_deeper() {
    let mut a = App::flying();
    show("no fault", a.clone(), 12, false);
    show("switch off", switch_off(), 12, false);
    show("frozen gyro", frozen(), 12, false);
    let pauses = [0, 1, 2, 3, 4, 5, 6, 7, 8];
    late(&pauses, 2, 0);
    late(&pauses, 1, 1);
    a.faults = 1;
    show("1 fault", a.clone(), 8, true);
    a.faults = 2;
    show("2 faults", a.clone(), 5, true);
    a.faults = 3;
    show("3 faults", a, 4, true);
    let mut a = App::flying_on(true);
    show("extra byte", a.clone(), 12, false);
    a.faults = 1;
    show("extra byte, 1 fault", a.clone(), 8, true);
    a.faults = 2;
    show("extra byte, 2 faults", a, 5, true);
}

/// Code without comments and spaces.
fn code(text: &str) -> String {
    let lines = text.lines().map(str::trim);
    let code: Vec<_> = lines.filter(|l| !l.starts_with("//")).collect();
    code.concat().split_whitespace().collect()
}

/// FNV-1a.
fn sum(text: &str) -> u64 {
    text.bytes().fold(0xcbf2_9ce4_8422_2325, |h, b| {
        (h ^ u64::from(b)).wrapping_mul(0x100_0000_01b3)
    })
}

#[test]
fn the_model_is_the_real_loop() {
    let main = code(include_str!("../src/main.rs"));
    let from = main.find("loop{iffree(bus::broken)").unwrap();
    let to = main.find("fnstart()").unwrap();
    let irqs = main.find("unsafeextern\"C\"fnTIM3_IRQ").unwrap();
    assert_eq!(
        [&main[from..to], &main[irqs..]].map(sum),
        [1958058328437281862, 9905666142233945711],
        "main.rs changed: change App::main and App::interrupt too, then these numbers"
    );
}

/// `Bus` above and `virtual/src/i2c.rs` rest on this driver.
#[test]
fn the_model_is_the_real_bus() {
    assert_eq!(
        sum(&code(include_str!("../src/hw/bus.rs"))),
        5301256147775052145,
        "bus.rs changed: read Bus, App::interrupt and At::Lines again, run the virtual board, then \
         change this number"
    );
}

/// Between `Board::new` and the start of the timer, the chip copies the board: 161 to 241 µs in the
/// image of issue 252, counted with `software/m3`. The ticks must follow the timer, not `Board::new`.
#[test]
fn a_slow_start_does_not_move_the_ticks() {
    for delay in (0..PERIOD_US).step_by(60) {
        let (mut board, slow) = Board::new(10_000 - delay).unwrap();
        board.begin(10_000);
        let mut a = App::new(board, slow, 10_000);
        a.bus.extra = delay % 120 == 0;
        // The watchdog can already bite after 5.6 ms.
        a.real(10_000 + 5 * PERIOD_US, true, false);
        assert_ne!(a.fed, 0);
        a.real(10_000 + 2300 * PERIOD_US, true, false);
        let board = a.board.get();
        assert_eq!((board.state(), board.lost), (State::Armed, 0), "{delay} us");
        assert!(a.bus.now - a.fed < PERIOD_US);
    }
    let main = code(include_str!("../src/main.rs"));
    assert!(main.contains("board(|b,_|b.begin(hw::micros()));}hw::start_chain();"));
}

/// Every order of 10 events: an answer in or at the end of a window of the attitude, or no job left.
#[test]
fn usb_waits_for_one_light_job_and_never_starves() {
    for mut n in 0..3u32.pow(10) {
        let mut pace = Pace::default();
        let (mut jobs, mut light, mut refused) = (0, false, 0);
        for _ in 0..10 {
            if n % 3 == 2 {
                let free = pace.idle();
                assert!(!free || jobs == 1, "a byte after a backlog");
                assert!(!light || jobs != 1 || free, "a light job without a byte");
                refused = if free || jobs != 1 { 0 } else { refused + 1 };
                assert!(refused < 2, "no byte");
                (jobs, light) = (0, false);
            } else {
                light = n % 3 == 0;
                pace.published(light);
                jobs += 1;
            }
            n /= 3;
        }
    }
}
