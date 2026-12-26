//! The simulated petit-drone flies the real `Board`, with the real S-BUS and sensor bytes.
//! Only the clock, the registers and the motor pads are fake.
mod common;
use board_f103::{
    chain::{Board, Io, Read},
    late_us, read_us, RxByte, LOOP_HZ, PERIOD_US,
};
use fixed::{Decision, Job, Mode, Slow};
use simu::{
    boucle::{simuler, Essai},
    controleur::{Consigne, Controleur, Mesures, Mode as State, Sortie},
    effects::Gusts,
    modele::Etat,
    params_generes::PETIT_DRONE,
    pilote::Pilote,
};

// Optional input for count.rs. Keep the tests and their assertions in the loop.
fn trace(event: std::fmt::Arguments<'_>) {
    static ENABLED: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    if *ENABLED.get_or_init(|| std::env::var_os("TRACE_FLIGHT").is_some()) {
        println!("@{event}");
    }
}

/// The radio must be steady for 1 s before arming.
const ARM: u64 = 1_100_000;
const FAULT: u64 = 4_000_000;
/// Computation of the fast part, more than the count in the README.
const FAST_US: u64 = 60;
const PULSE_US: u64 = 250;
const REPAIR_US: u64 = 60;

#[derive(Clone, Copy, PartialEq, Debug)]
enum Case {
    Calm,
    Gust,
    Silence,
    /// This many readings end at once with an error.
    Error(Read, u32),
    /// This many readings never end, and block the bus until its repair.
    Hang(Read, u32),
    /// The timer interrupt is blocked for this many ticks.
    LateTicks(u64),
    /// The main thread stops for two ticks before, during and after the slow part.
    Delayed,
    // From here the motors must stop.
    SlowDead,
    SensorReset,
    Frozen,
    /// The bus still works, but the motor timer stays busy.
    PadsDead,
    ChainDead,
}

impl Case {
    /// Longest time from the fault to the last motor command, and to the last watchdog feed.
    fn stop(self) -> Option<(u64, u64)> {
        match self {
            Case::Error(_, u32::MAX) | Case::Hang(_, u32::MAX) => Some((3500, 3500)),
            Case::SlowDead | Case::SensorReset => Some((3500, 3500)),
            // The kernel stops, but the chain is healthy.
            Case::Frozen => Some((51_000, u64::MAX)),
            Case::PadsDead | Case::ChainDead => Some((500, 500)),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Line {
    Free,
    Busy(Read, u64),
    Broken,
}

struct Bus {
    now: u64,
    line: Line,
    pulse_end: u64,
    motors: [u16; 4],
    pads_dead: bool,
    turned: u64,
    fed: u64,
    longest_unfed: u64,
    hung: u32,
}

impl Io for Bus {
    fn now_us(&self) -> u64 {
        self.now
    }
    fn start(&mut self, read: Read) -> bool {
        if self.line == Line::Broken {
            return false;
        }
        assert_eq!(self.line, Line::Free, "bus collision");
        let len = if read == Read::Gyro { 6 } else { 7 };
        self.line = Line::Busy(read, self.now + read_us(len) + 10);
        true
    }
    fn recover(&mut self) {
        self.hung += u32::from(matches!(self.line, Line::Busy(..)));
        self.line = Line::Broken;
    }
    fn motors(&mut self, values: [u16; 4]) -> bool {
        trace(format_args!("motor {values:?}"));
        assert!(values.iter().all(|&x| x <= 2000));
        self.now += FAST_US;
        if self.now < self.pulse_end || self.pads_dead {
            return false;
        }
        self.pulse_end = self.now + PULSE_US;
        self.motors = values;
        if values != [0; 4] {
            self.turned = self.now;
        }
        true
    }
    fn feed(&mut self) {
        self.longest_unfed = self.longest_unfed.max(self.now - self.fed);
        self.fed = self.now;
    }
}

struct Flight {
    board: Board,
    slow: Slow,
    bus: Bus,
    mode: Mode,
    angles: [f64; 3],
    job: Option<Job>,
    decision: Option<Decision>,
    wire: Vec<(u64, u8)>,
    case: Case,
    bad: u32,
    frozen: Option<[i16; 3]>,
}

impl Flight {
    fn new(case: Case) -> Self {
        let (board, slow) = Board::new(10_000 - PERIOD_US).unwrap();
        Self {
            board,
            slow,
            bus: Bus {
                now: 0,
                line: Line::Free,
                pulse_end: 0,
                motors: [0; 4],
                pads_dead: false,
                turned: 0,
                fed: 10_000,
                longest_unfed: 0,
                hung: 0,
            },
            mode: Mode::Idle,
            angles: [0.; 3],
            job: None,
            decision: None,
            wire: Vec::new(),
            case,
            bad: 0,
            frozen: None,
        }
    }

    /// The sensor answers, or not.
    fn end_reading(&mut self, m: &Mesures, read: Read) {
        let fault = m.temps_us >= FAULT;
        let mut raw = match read {
            Read::Gyro => m.gyro.map(|x| (x * 939.7).round() as i16),
            Read::Accel => m.accel.map(|x| (x * 208.8).round() as i16),
        };
        if self.case == Case::Frozen && fault && read == Read::Gyro {
            raw = *self.frozen.get_or_insert(raw);
        }
        let mut status = 1;
        if self.case == Case::SensorReset && fault {
            (raw, status) = ([0; 3], 0);
        }
        let [a, b, c] = raw.map(i16::to_be_bytes);
        let bytes = match read {
            Read::Gyro => [a[0], a[1], b[0], b[1], c[0], c[1], 99],
            Read::Accel => [status, a[0], a[1], b[0], b[1], c[0], c[1]],
        };
        let bad = matches!(self.case, Case::Error(r, n) if fault && r == read && self.bad < n);
        if bad {
            self.bad += 1;
        } else {
            self.bus.line = Line::Free;
        }
        trace(format_args!("{read:?} {} {bytes:?}", self.bus.now));
        self.board.complete((!bad).then_some(bytes), &mut self.bus);
    }

    /// Everything that ends before `limit`, in order.
    fn readings(&mut self, m: &Mesures, limit: u64) {
        while let Line::Busy(read, end) = self.bus.line {
            let hang = matches!(self.case, Case::Hang(r, n)
                if m.temps_us >= FAULT && r == read && self.bus.hung < n);
            if hang || end >= limit {
                return;
            }
            self.bus.now = self.bus.now.max(end);
            self.end_reading(m, read);
        }
    }

    fn stopped(&self, t: u64, at: u64) -> bool {
        self.case == Case::Delayed && (at..at + 2 * PERIOD_US).contains(&t)
            || self.case == Case::SlowDead && t >= FAULT
    }

    /// The main thread, before its slow part.
    fn repair(&mut self, t: u64) {
        if self.bus.line == Line::Broken && !self.stopped(t, FAULT) {
            self.bus.now += REPAIR_US;
            self.bus.line = Line::Free;
            self.board.repaired(&mut self.bus);
        }
    }

    fn main_thread(&mut self, t: u64) {
        if self.stopped(t, FAULT) {
            return;
        }
        loop {
            if self.decision.is_none() {
                self.job = self.job.take().or_else(|| self.board.pop());
                if self.job.is_none() || self.stopped(t, FAULT + 100_000) {
                    return;
                }
                self.decision = self.slow.slow(self.job.take().unwrap());
            }
            if self.stopped(t, FAULT + 200_000) {
                return;
            }
            let d = self.decision.take().unwrap();
            self.mode = d.output().mode;
            if let Some(angles) = d.output().angles_urad {
                self.angles = angles.map(|x| f64::from(x) * 1e-6);
            }
            self.board.publish(d, &mut self.bus);
        }
    }
}

impl Controleur for Flight {
    fn pas(&mut self, m: &Mesures, pilot: Option<Consigne>, _: Option<Consigne>) -> Sortie {
        let t = m.temps_us;
        let tick = t + 10_000;
        if let Some(p) = pilot.filter(|p| p.age_us == 0) {
            assert_eq!(p.axes, [0.; 3]);
            let mut channels = [1500; 6];
            channels[2] = 1000 + (1000. * p.gaz).round() as u16;
            channels[4] = if t < ARM { 1000 } else { 2000 };
            let frame = common::frame(channels, 0).into_iter().enumerate();
            self.wire
                .extend(frame.map(|(i, b)| (tick + 120 * i as u64, b)));
        }
        let blocked = match self.case {
            Case::LateTicks(n) => (FAULT..FAULT + n * PERIOD_US).contains(&t),
            Case::ChainDead => t >= FAULT,
            _ => false,
        };
        self.bus.pads_dead = self.case == Case::PadsDead && t >= FAULT;
        if !blocked {
            trace(format_args!("tick {tick}"));
            let count = self.wire.iter().take_while(|(at, _)| *at <= tick).count();
            for &(_, byte) in &self.wire[..count] {
                trace(format_args!("rx {byte}"));
            }
            let rx = self.wire.drain(..count).map(|(_, byte)| RxByte {
                byte,
                damaged: false,
            });
            // The interrupt starts a little late, never the same.
            self.bus.now = self.bus.now.max(tick + t / PERIOD_US % 4);
            trace(format_args!("timer {}", self.bus.now));
            self.board.timer(rx, &mut self.bus);
            for read in [Read::Accel, Read::Gyro] {
                self.readings(m, tick + late_us(read));
                self.bus.now = self.bus.now.max(tick + late_us(read));
                trace(format_args!("timer {}", self.bus.now));
                self.board.timer(core::iter::empty(), &mut self.bus);
                self.repair(t);
            }
            trace(format_args!("main"));
            self.main_thread(t);
            self.readings(m, tick + PERIOD_US);
        }
        // The pads are low when no pulse comes. What the ESC then does is not verified.
        let silent = self.bus.pulse_end + PERIOD_US < tick;
        Sortie {
            moteurs: self.bus.motors.map(|x| {
                if silent && self.case.stop().is_some() {
                    0.
                } else {
                    f64::from(x) / 2000.
                }
            }),
            angles: self.angles,
            mode: match self.mode {
                Mode::Idle => State::Repos,
                Mode::Pilot => State::Pilote,
                Mode::Descent => State::Descente,
                Mode::Cut => State::Coupure,
                Mode::Stop => State::Arret,
            },
            aide_suivie: false,
            regime_suivi: false,
        }
    }
}

fn fly(case: Case) {
    trace(format_args!("case {case:?}"));
    let mut flight = Flight::new(case);
    let seconds = if case == Case::Silence { 15 } else { 6 };
    let mut run = Essai::new(&PETIT_DRONE, Etat::default(), seconds * 1_000_000, 218);
    run.imu_hz = LOOP_HZ;
    run.retard = 1;
    run.regime_perdu = Some((0, u64::MAX));
    run.gusts = (case == Case::Gust).then_some(Gusts::STRONG);
    run.radio_muette = (case == Case::Silence).then_some((FAULT, u64::MAX));
    let mut pilot = Pilote::new(run.drone, Some(2.));
    pilot.gaz_bas_us = ARM + 100_000;
    let mut peak = 0_f64;
    let mut impact = 0_f64;
    let mut cut = None;
    let end = simuler(&run, LOOP_HZ, &mut flight, &pilot, None, |tick| {
        let t = tick.t_us;
        let out = tick.sortie;
        if t < ARM {
            assert_eq!(out.moteurs, [0.; 4], "{case:?} at {t} us");
        }
        if t < ARM + 800_000 || (case.stop().is_some() && t >= FAULT) {
            return;
        }
        // The last frame ends 17_120 us before FAULT, and is read at the next tick.
        if case == Case::Silence && t >= FAULT + 483_500 {
            if !tick.avant.au_sol && tick.apres.au_sol {
                impact = -tick.avant.vitesse[2];
            }
            if out.mode == State::Coupure || cut.is_some() {
                assert_eq!(out.mode, State::Coupure);
                assert!(tick.avant.au_sol);
                // The pulse of the first tick may already run.
                if cut.is_some() {
                    assert_eq!(out.moteurs, [0.; 4]);
                }
                cut.get_or_insert(t - FAULT);
            } else {
                assert_eq!(out.mode, State::Descente);
            }
        } else {
            assert_eq!(out.mode, State::Pilote, "{case:?} at {t} us");
            assert_ne!(out.moteurs, [0.; 4]);
            assert!(!tick.apres.au_sol);
            peak = peak.max(tick.apres.cos_inclinaison().acos().to_degrees());
        }
    })
    .unwrap();
    let bus = &flight.bus;
    let after = |date: u64| date.saturating_sub(FAULT + 10_000);
    println!(
        "{case:?}: peak {peak:.2} deg, last turn {} us and last feed {} us after the fault, \
         longest without feed {} us, impact {impact:.2} m/s, cut {cut:?} us, {} lost",
        after(bus.turned),
        after(bus.fed),
        bus.longest_unfed,
        flight.board.lost,
    );
    assert!(peak < 9.);
    match case {
        Case::Error(_, n) | Case::Hang(_, n) if n < u32::MAX => assert!(flight.board.lost >= n),
        Case::Calm | Case::Gust | Case::Silence | Case::Delayed => {
            assert_eq!(flight.board.lost, 0)
        }
        _ => {}
    }
    if let Some((turn, feed)) = case.stop() {
        assert!(after(bus.turned) <= turn && after(bus.fed) <= feed);
        assert!(end.au_sol);
        return;
    }
    // The watchdog can bite after 5.6 ms.
    assert!(bus.longest_unfed < 4000);
    if case == Case::Silence {
        assert!(end.au_sol && impact > 0. && impact < 4.);
        assert!((3_000_000..=10_500_000).contains(&cut.unwrap()));
    } else {
        assert!((end.position[2] - 2.).abs() < 0.15);
    }
}

#[test]
fn calm_gusts_and_radio_loss() {
    for case in [Case::Calm, Case::Gust, Case::Silence] {
        fly(case);
    }
}

#[test]
fn short_failures_do_not_stop_a_flight() {
    use Read::*;
    for read in [Gyro, Accel] {
        for n in [1, 2] {
            fly(Case::Error(read, n));
            fly(Case::Hang(read, n));
        }
    }
    fly(Case::LateTicks(1));
    fly(Case::LateTicks(3));
    fly(Case::Delayed);
}

#[test]
fn lasting_failures_stop_the_motors_in_time() {
    use Read::*;
    for read in [Gyro, Accel] {
        fly(Case::Error(read, u32::MAX));
        fly(Case::Hang(read, u32::MAX));
    }
    for case in [
        Case::SlowDead,
        Case::SensorReset,
        Case::Frozen,
        Case::PadsDead,
        Case::ChainDead,
    ] {
        fly(case);
    }
}
