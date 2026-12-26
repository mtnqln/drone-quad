//! What the board tells the PC over USB: one line of text about five times per second, and one line
//! after a stop. Nothing is received. The main thread takes one byte at a time when it has nothing
//! else to do, so the flight chain never waits for it.
//!
//! `name=value` separated by spaces, then `*` and the XOR of all characters before it, in hexadecimal.
use crate::{
    boot::Boot,
    chain::{Board, Look},
    SYSCLK_HZ,
};
use drivers::{
    arming::{State, REASONS},
    mpu6xxx::Fault,
    radio::Link,
};

/// The tool that writes the flash looks for this text. The zero byte ends it.
#[used]
pub static MARKER: [u8; MARKER_TEXT.len()] = *MARKER_TEXT;
#[cfg(feature = "motors")]
const MARKER_TEXT: &[u8; 32] = b"DRONEQUAD:ares-crossfire:motors\0";
#[cfg(not(feature = "motors"))]
const MARKER_TEXT: &[u8; 35] = b"DRONEQUAD:ares-crossfire:no-motors\0";

pub const PERIOD_US: u64 = 200_000;

/// Why the program stopped, with a number: kHz of the crystal, identity or register of the sensor,
/// last four digits (hexadecimal) of the address of a clock register, number of resets.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stop(pub Cause, pub i32);

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cause {
    Software,
    Processor,
    Clock,
    CrystalSilent,
    CrystalSpeed,
    CrystalStopped,
    SensorSilent,
    SensorUnknown,
    SensorRefuses,
    SensorNoData,
    /// Too many resets by the watchdog.
    ResetLoop,
}

impl Cause {
    /// By number, for the reason kept in the RAM.
    pub const ALL: [Self; 11] = [
        Self::Software,
        Self::Processor,
        Self::Clock,
        Self::CrystalSilent,
        Self::CrystalSpeed,
        Self::CrystalStopped,
        Self::SensorSilent,
        Self::SensorUnknown,
        Self::SensorRefuses,
        Self::SensorNoData,
        Self::ResetLoop,
    ];

    pub const fn code(self) -> &'static str {
        match self {
            Self::Software => "software",
            Self::Processor => "processor",
            Self::Clock => "clock",
            Self::CrystalSilent => "crystal-silent",
            Self::CrystalSpeed => "crystal-speed",
            Self::CrystalStopped => "crystal-stopped",
            Self::SensorSilent => "sensor-silent",
            Self::SensorUnknown => "sensor-unknown",
            Self::SensorRefuses => "sensor-refuses",
            Self::SensorNoData => "sensor-no-data",
            Self::ResetLoop => "reset-loop",
        }
    }
}

impl From<Cause> for Stop {
    fn from(cause: Cause) -> Self {
        Self(cause, 0)
    }
}

impl From<Fault> for Stop {
    fn from(fault: Fault) -> Self {
        match fault {
            Fault::Bus | Fault::StuckBus | Fault::NoAnswer => Cause::SensorSilent.into(),
            Fault::Identity(id) => Self(Cause::SensorUnknown, id.into()),
            Fault::Config(register) => Self(Cause::SensorRefuses, register.into()),
            Fault::Reset | Fault::NoData | Fault::Damaged => Cause::SensorNoData.into(),
            Fault::Clock => Cause::Software.into(),
        }
    }
}

/// From `RCC_CSR` (RM0008 §7.3.10). A power-up also sets the flag of the pin, so the pin comes last.
pub const fn reset_cause(csr: u32) -> &'static str {
    if csr & 1 << 29 != 0 {
        "watchdog"
    } else if csr & 1 << 28 != 0 {
        "software"
    } else if csr & 1 << 27 != 0 {
        "power"
    } else if csr & 1 << 26 != 0 {
        "pin"
    } else {
        "other"
    }
}

/// After this many resets by the watchdog without a good run, the board stays stopped.
pub const MAX_RESETS: u32 = 5;
/// Length of a good run.
pub const GOOD_RUN_US: u64 = 10_000_000;

/// Resets by the watchdog in a row, this one included. `kept`: the last count and its complement, in a
/// RAM that has any value after a power-up. A power-up or the reset pin always gives 0.
pub const fn count_resets(csr: u32, kept: [u32; 2]) -> u32 {
    if csr & 1 << 27 != 0 || csr & 1 << 29 == 0 {
        0
    } else if kept[0] != !kept[1] {
        1
    } else if kept[0] < MAX_RESETS {
        kept[0] + 1
    } else {
        MAX_RESETS
    }
}

/// Durations in cycles: mean since the last line, longest since the start.
#[derive(Clone, Copy, Default)]
pub struct Meter {
    sum: u32,
    count: u32,
    worst: u32,
}

impl Meter {
    pub fn add(&mut self, cycles: u32) {
        self.sum = self.sum.saturating_add(cycles);
        self.count += 1;
        self.worst = self.worst.max(cycles);
    }

    pub fn take(&mut self) -> Self {
        let last = *self;
        (self.sum, self.count) = (0, 0);
        last
    }

    fn us(self) -> [Value; 2] {
        const MHZ: u32 = SYSCLK_HZ / 1_000_000;
        [self.sum / self.count.max(1) / MHZ, self.worst / MHZ].map(|x| Value::Number(x as i32))
    }
}

/// What changes from one line to the next.
#[derive(Clone, Copy, Default)]
pub struct Now {
    pub stage: &'static str,
    pub look: Look,
    /// End of the gyro reading to the end of the fast part, and slow part. Interrupts included.
    pub fast: Meter,
    pub slow: Meter,
    /// Bytes of the radio with an error, and repairs of the bus of the sensor.
    pub damaged: u32,
    pub repairs: u32,
}

impl Now {
    pub fn boot(boot: &Boot) -> Self {
        let (gyro, accel) = boot.last;
        Self {
            stage: if boot.who == 0 { "sensor" } else { "still" },
            look: Look {
                gyro,
                accel,
                ..Look::default()
            },
            ..Self::default()
        }
    }

    pub fn run(board: &Board) -> Self {
        Self {
            stage: "run",
            look: board.look(),
            ..Self::default()
        }
    }
}

#[derive(Clone, Copy)]
enum Value {
    Word(&'static str),
    Number(i32),
    Hex(u8),
}

/// Each name with its separator, in the order of `Report::values`.
type Names = &'static [&'static str];
const RUN: [&str; 28] = [
    "", " ms=", " stage=", " gyro=", ",", ",", " acc=", ",", ",", " ch=", ",", ",", ",", ",", ",",
    " link=", " arm=", " hz=", " fast=", ",", " slow=", ",", " lost=", " rxbad=", " fix=", " hse=",
    " reset=", " who=",
];
/// Short: after a stop in flight the watchdog leaves about 5 ms, 60 characters.
const STOP: [&str; 3] = ["\r\nSTOP", " why=", " detail="];

/// A line, made one value at a time.
pub struct Line {
    names: Names,
    values: [Value; RUN.len()],
    next: usize,
    text: [u8; 32],
    len: usize,
    sent: usize,
    sum: u8,
}

impl Line {
    fn new(names: Names, values: [Value; RUN.len()]) -> Self {
        Self {
            names,
            values,
            next: 0,
            text: [0; 32],
            len: 0,
            sent: 0,
            sum: 0,
        }
    }

    pub fn stop(Stop(cause, detail): Stop) -> Self {
        let mut values = [Value::Word(""); RUN.len()];
        values[1] = Value::Word(cause.code());
        values[2] = Value::Number(detail);
        Self::new(&STOP, values)
    }

    fn put(&mut self, byte: u8) {
        if let Some(place) = self.text.get_mut(self.len) {
            *place = byte;
            self.len += 1;
        }
    }

    fn put_all(&mut self, text: &str) {
        text.bytes().for_each(|b| self.put(b));
    }

    fn hex(&mut self, byte: u8) {
        for digit in [byte >> 4, byte & 15] {
            self.put(digit + if digit < 10 { b'0' } else { b'A' - 10 });
        }
    }

    fn number(&mut self, n: i32) {
        if n < 0 {
            self.put(b'-');
        }
        let n = n.unsigned_abs();
        let mut unit = 1;
        while n / unit >= 10 {
            unit *= 10;
        }
        while unit > 0 {
            self.put(b'0' + (n / unit % 10) as u8);
            unit /= 10;
        }
    }

    /// The next piece in `text`. False after the last one.
    fn refill(&mut self) -> bool {
        (self.len, self.sent) = (0, 0);
        match (self.names.get(self.next), self.values.get(self.next)) {
            (Some(name), Some(&value)) => {
                self.put_all(name);
                match value {
                    Value::Word(word) => self.put_all(word),
                    Value::Number(n) => self.number(n),
                    Value::Hex(byte) => self.hex(byte),
                }
                for b in &self.text[..self.len] {
                    self.sum ^= if *b < b' ' { 0 } else { *b };
                }
            }
            _ if self.next == self.names.len() => {
                self.put(b'*');
                self.hex(self.sum);
                self.put_all("\r\n");
            }
            _ => return false,
        }
        self.next += 1;
        true
    }

    fn done(&self) -> bool {
        self.sent == self.len && self.next > self.names.len()
    }
}

impl Iterator for Line {
    type Item = u8;

    fn next(&mut self) -> Option<u8> {
        if self.sent == self.len && !self.refill() {
            return None;
        }
        let byte = self.text.get(self.sent).copied();
        self.sent += 1;
        byte
    }
}

/// One byte after a single light job. Never add a line start to a backlog.
#[derive(Default)]
pub struct Pace {
    pending: bool,
    ready: bool,
    skipped: bool,
}

impl Pace {
    pub fn published(&mut self, accumulating: bool) {
        // Invalid samples can reset every window. Still report them.
        self.ready = !self.pending && (accumulating || self.skipped);
        self.skipped = !self.ready;
        self.pending = true;
    }

    pub fn idle(&mut self) -> bool {
        self.pending = false;
        core::mem::take(&mut self.ready)
    }
}

pub struct Report {
    line: Line,
    next_us: u64,
    /// Date and fast parts at the last line, for the number per second.
    last: (u64, u64),
    hse_mhz: u32,
    reset: &'static str,
    pub who: u8,
}

impl Report {
    pub fn new(hse_mhz: u32, reset: &'static str) -> Self {
        let mut line = Line::new(&[], [Value::Word(""); RUN.len()]);
        line.next = 1;
        Self {
            line,
            next_us: 0,
            last: (0, 0),
            hse_mhz,
            reset,
            who: 0,
        }
    }

    /// There is a byte to send.
    pub fn busy(&self, now_us: u64) -> bool {
        !self.line.done() || now_us >= self.next_us
    }

    /// The next byte. `now` is only asked at the start of a line.
    pub fn byte(&mut self, now_us: u64, now: impl FnOnce() -> Now) -> Option<u8> {
        if self.line.done() && now_us >= self.next_us {
            self.next_us = now_us + PERIOD_US;
            let values = self.values(now_us, now());
            self.line = Line::new(&RUN, values);
        }
        self.line.next()
    }

    fn values(&mut self, now_us: u64, now: Now) -> [Value; RUN.len()] {
        use Value::{Hex, Number, Word};
        let count = |n: u32| Number(n.min(i32::MAX as u32) as i32);
        let look = now.look;
        let (then, before) = core::mem::replace(&mut self.last, (now_us, look.flown));
        // 0 until the first whole period of the loop.
        let hz = if before == 0 {
            0
        } else {
            (look.flown - before) as u32 * 100_000 / ((now_us - then) as u32 / 10).max(1)
        };
        // 16.4 counts per deg/s, 2048 per g, rounded.
        let round = |n: i32, d: i32| Number((n + d / 2 * n.signum()) / d);
        let [gx, gy, gz] = look.gyro.map(|v| round(i32::from(v) * 10, 164));
        let [ax, ay, az] = look.accel.map(|v| round(i32::from(v) * 1000, 2048));
        let [c1, c2, c3, c4, c5, c6] = look.channels.map(|v| Number(v.into()));
        let link = match look.link {
            Link::Waiting => "waiting",
            Link::Good if !look.fresh => "silent",
            Link::Good => "good",
            Link::OutOfRange => "out-of-range",
            Link::Failsafe => "failsafe",
        };
        let arm = match look.state {
            State::Disarmed => "ready",
            State::Armed => "armed",
            State::Blocked(reason) => reason.code(),
        };
        let [fast, fast_worst] = now.fast.us();
        let [slow, slow_worst] = now.slow.us();
        [
            Word(image()),
            Number((now_us / 1000) as i32),
            Word(now.stage),
            gx,
            gy,
            gz,
            ax,
            ay,
            az,
            c1,
            c2,
            c3,
            c4,
            c5,
            c6,
            Word(link),
            Word(arm),
            count(hz),
            fast,
            fast_worst,
            slow,
            slow_worst,
            count(look.lost),
            count(now.damaged),
            count(now.repairs),
            count(self.hse_mhz),
            Word(self.reset),
            Hex(self.who),
        ]
    }
}

/// The part of the marker that says which image runs.
fn image() -> &'static str {
    core::str::from_utf8(&MARKER[10..MARKER.len() - 1]).unwrap_or("")
}

// The longest piece must fit in `Line::text`.
const _: () = {
    let mut i = 0;
    while i < REASONS.len() {
        assert!(" arm=".len() + REASONS[i].code.len() <= 32);
        i += 1;
    }
    assert!(MARKER.len() - 11 <= 32);
};
