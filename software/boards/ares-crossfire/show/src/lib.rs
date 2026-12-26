//! Turns the lines of the board into one screen in plain words. Nothing here can send.
#![forbid(unsafe_code)]

pub mod page;

use backup::{Error, Link};
use drivers::arming::Reason;
use std::{collections::HashMap, fmt::Write, io, str::FromStr, time::Duration};
use ui::state::AlarmLevel;

/// A right line of the board.
#[derive(Clone, Debug, PartialEq)]
pub enum Message {
    Status(Box<Status>),
    Stop { why: String, detail: i64 },
}

#[derive(Clone, Debug, PartialEq)]
pub struct Status {
    pub image: String,
    pub stage: String,
    pub ms: u64,
    /// deg/s and thousandths of g, axes forward, left, up.
    pub gyro: [i32; 3],
    pub acc: [i32; 3],
    /// µs, 0 without a radio frame.
    pub channels: [u16; 6],
    pub link: String,
    pub arm: String,
    pub hz: u32,
    /// Mean and worst, in µs.
    pub fast: [u32; 2],
    pub slow: [u32; 2],
    pub lost: u32,
    pub damaged: u32,
    pub repairs: u32,
    pub hse: u32,
    pub reset: String,
    pub who: u8,
}

/// None for a line that is cut, damaged or not from this board.
pub fn parse(line: &str) -> Option<Message> {
    let (text, sum) = line.trim_matches(['\r', '\n']).rsplit_once('*')?;
    let xor = text.bytes().fold(0, |a, b| a ^ b);
    if sum.len() != 2 || u8::from_str_radix(sum, 16) != Ok(xor) {
        return None;
    }
    let mut words = text.split(' ');
    let first = words.next()?;
    let fields: HashMap<&str, &str> = words.filter_map(|w| w.split_once('=')).collect();
    let text = |name| fields.get(name).map(|v| v.to_string());
    fn list<T: FromStr, const N: usize>(text: &str) -> Option<[T; N]> {
        let values: Option<Vec<T>> = text.split(',').map(|v| v.parse().ok()).collect();
        values?.try_into().ok()
    }
    if first == "STOP" {
        return Some(Message::Stop {
            why: text("why")?,
            detail: fields.get("detail")?.parse().ok()?,
        });
    }
    let number = |name| fields.get(name)?.parse().ok();
    Some(Message::Status(Box::new(Status {
        image: first.to_string(),
        stage: text("stage")?,
        ms: fields.get("ms")?.parse().ok()?,
        gyro: list(fields.get("gyro")?)?,
        acc: list(fields.get("acc")?)?,
        channels: list(fields.get("ch")?)?,
        link: text("link")?,
        arm: text("arm")?,
        hz: number("hz")?,
        fast: list(fields.get("fast")?)?,
        slow: list(fields.get("slow")?)?,
        lost: number("lost")?,
        damaged: number("rxbad")?,
        repairs: number("fix")?,
        hse: number("hse")?,
        reset: text("reset")?,
        who: u8::from_str_radix(fields.get("who")?, 16).ok()?,
    })))
}

/// Without a right line for this long, the text screen says so.
const SILENCE_MS: u64 = 2000;
/// A stop stays on the screen for this long: the board starts again and stops again.
const STOP_MS: u64 = 5000;

/// Single source of wording shared by the text screen and the live page.
pub const STOP_TITLE: &str = "THE BOARD STOPPED";
pub const SILENCE_TITLE: &str = "NOTHING READABLE FROM THE BOARD";
pub const SILENCE_ACTION: &str =
    "Is our program on it? Is this the right port? Are the two BOOT0 holes free? \
     Unplug the cable, wait 5 seconds, plug it in again.";
pub const WAITING_TEXT: &str = "Waiting for the board...";
pub const UNPLUGGED_TITLE: &str = "USB CABLE UNPLUGGED";

pub fn unplugged_action() -> String {
    Error::Unplugged.to_string()
}

pub fn restarts_words(count: u32) -> (String, &'static str) {
    (
        format!("The board started again {count} times since this window opened."),
        "Look at 'Last start' and at the message above, if any. A bad cable also does it.",
    )
}

pub fn damaged_lines_text(count: u32) -> String {
    format!("{count} lines were damaged on the way. A few are normal.")
}

/// What was received. All dates are in ms, from any start.
#[derive(Default)]
pub struct Screen {
    bytes: Vec<u8>,
    event_seq: u64,
    status: Option<(u64, u64, Status)>,
    before: Option<Status>,
    stop: Option<(u64, u64, String, i64)>,
    saw_motors_image: bool,
    pub restarts: u32,
    pub unreadable: u32,
    opened: Option<u64>,
}

/// One row shared by the text screen and the live page.
pub struct Item {
    pub code: &'static str,
    pub name: &'static str,
    pub value: String,
    pub alarm: Option<ItemAlarm>,
}

pub struct ItemAlarm {
    pub level: AlarmLevel,
    pub action: String,
}

fn item_alarm(wrong: bool, level: AlarmLevel, action: &str) -> Option<ItemAlarm> {
    wrong.then(|| ItemAlarm {
        level,
        action: action.into(),
    })
}

fn item(code: &'static str, name: &'static str, value: String, alarm: Option<ItemAlarm>) -> Item {
    Item {
        code,
        name,
        value,
        alarm,
    }
}

impl Screen {
    /// Marks when listening began so silence detection has a start time.
    pub fn touch(&mut self, now: u64) {
        self.opened.get_or_insert(now);
    }

    /// True when a whole line came, right or not.
    pub fn byte(&mut self, byte: u8, now: u64) -> bool {
        self.opened.get_or_insert(now);
        if byte != b'\n' {
            // A longer text is not from this board.
            if self.bytes.len() < 400 {
                self.bytes.push(byte);
            }
            return false;
        }
        let line = String::from_utf8_lossy(&std::mem::take(&mut self.bytes)).into_owned();
        if line.trim().is_empty() {
            return false;
        }
        match parse(&line) {
            Some(Message::Status(s)) => {
                self.event_seq += 1;
                if !s.image.ends_with(":no-motors") {
                    self.saw_motors_image = true;
                }
                let old = self
                    .status
                    .replace((now, self.event_seq, *s))
                    .map(|(_, _, s)| s);
                let new = self.status.as_ref().map_or(0, |(_, _, s)| s.ms);
                if old.as_ref().is_some_and(|old| new < old.ms) {
                    self.restarts += 1;
                    self.before = None;
                } else {
                    self.before = old;
                }
            }
            Some(Message::Stop { why, detail }) => {
                self.event_seq += 1;
                self.stop = Some((now, self.event_seq, why, detail));
            }
            None => self.unreadable += 1,
        }
        true
    }

    /// The whole screen.
    pub fn text(&mut self, now: u64) -> String {
        let opened = *self.opened.get_or_insert(now);
        let mut out =
            String::from("Ares Crossfire board. This tool only reads. Ctrl+C to leave.\n\n");
        if let Some((at, _, why, detail)) = &self.stop {
            if now.saturating_sub(*at) < STOP_MS {
                let (what, todo) = stop_words(why, *detail);
                let _ = writeln!(out, "!! {STOP_TITLE}: {what}\n   -> {todo}\n");
            }
        }
        let fresh = |at: u64| now.saturating_sub(at) < SILENCE_MS;
        match &self.status {
            Some((at, _, s)) if fresh(*at) => {
                for row in rows(s, self.before.as_ref()) {
                    let mark = if row.alarm.is_some() { "!!" } else { "ok" };
                    let _ = writeln!(out, "{mark} {:<16} {}", row.name, row.value);
                    if let Some(a) = row.alarm {
                        let _ = writeln!(out, "   -> {}", a.action);
                    }
                }
            }
            _ if fresh(opened) || self.stop.as_ref().is_some_and(|s| fresh(s.0)) => {
                let _ = writeln!(out, "{WAITING_TEXT}");
            }
            _ => {
                let (first, rest) = SILENCE_ACTION
                    .split_once(" Unplug")
                    .unwrap_or((SILENCE_ACTION, ""));
                if rest.is_empty() {
                    let _ = writeln!(out, "!! {SILENCE_TITLE}\n   -> {first}");
                } else {
                    let _ = writeln!(out, "!! {SILENCE_TITLE}\n   -> {first}\n      Unplug{rest}");
                }
            }
        }
        if self.restarts > 0 {
            let (what, todo) = restarts_words(self.restarts);
            let _ = writeln!(out, "\n!! {what}\n   -> {todo}");
        }
        // The first line is often cut.
        if self.unreadable > 1 {
            let _ = writeln!(out, "\n{}", damaged_lines_text(self.unreadable));
        }
        out
    }
}

pub(crate) fn motors_item(motors: bool) -> Item {
    item(
        "motors-image",
        "Program",
        if motors {
            "WITH MOTORS"
        } else {
            "without motors"
        }
        .into(),
        item_alarm(
            motors,
            AlarmLevel::Danger,
            "Unplug the battery and take the propellers off NOW. Use the image without motors.",
        ),
    )
}

pub(crate) fn rows(s: &Status, before: Option<&Status>) -> Vec<Item> {
    let mut rows: Vec<Item> = Vec::new();
    let motors = !s.image.ends_with(":no-motors");
    rows.push(motors_item(motors));
    let still = s.gyro.iter().all(|g| g.abs() <= 3);
    let sum = f64::sqrt(s.acc.iter().map(|&a| f64::from(a).powi(2)).sum()) / 1000.;
    let (stage_text, stage_alarm) = match s.stage.as_str() {
        "run" => ("runs", None),
        "sensor" => ("starts the sensor", None),
        "still" => (
            "waits",
            item_alarm(
                true,
                AlarmLevel::Warn,
                if !still {
                    "It must not move. If it is still, the gyro is wrong by more than 3 deg/s: note the values."
                } else if (sum - 1.).abs() > 0.025 {
                    "The total acceleration must be 0.97 to 1.03 g. If the board is still, the sensor is off: note the values."
                } else {
                    "Put it flat and leave it alone: it must be still and level for 0.1 second."
                },
            ),
        ),
        _ => (
            "unknown step",
            item_alarm(
                true,
                AlarmLevel::Danger,
                "This tool and the program on the board are not from the same version.",
            ),
        ),
    };
    rows.push(item("board-stage", "Board", stage_text.into(), stage_alarm));
    rows.push(item(
        "watchdog-reset",
        "Last start",
        match s.reset.as_str() {
            "power" => "normal, power came",
            "pin" => "reset button or reset line",
            "watchdog" => "WATCHDOG: the program had stopped",
            "software" => "asked by a program",
            _ => "unknown cause",
        }
        .into(),
        item_alarm(
            s.reset == "watchdog",
            AlarmLevel::Danger,
            "Our program stopped and started again. Unplug and plug in. If it comes back, note the message.",
        ),
    ));
    rows.push(item(
        "crystal",
        "Crystal",
        format!("{} MHz", s.hse),
        item_alarm(
            ![8, 12].contains(&s.hse),
            AlarmLevel::Danger,
            "Only 8 and 12 MHz are known.",
        ),
    ));
    let sensor = match s.who {
        0x68 => "MPU-6050",
        0x70 => "MPU-6500",
        0 => "no answer yet",
        _ => "unknown",
    };
    rows.push(item(
        "sensor-id",
        "Sensor",
        format!("{sensor} (0x{:02X})", s.who),
        item_alarm(
            s.stage != "sensor" && ![0x68, 0x70].contains(&s.who),
            AlarmLevel::Danger,
            "Tell us this number.",
        ),
    ));
    if s.stage == "sensor" {
        return rows;
    }
    let [x, y, z] = s.acc;
    rows.push(item("position", "Position", position(s.acc), None));
    rows.push(item(
        "accel-scale",
        "Acceleration",
        format!("forward {x}, left {y}, up {z} thousandths of g, total {sum:.2} g"),
        item_alarm(
            still && (sum - 1.).abs() > 0.05,
            AlarmLevel::Warn,
            "A board at rest must show 1.00 g. Tell us the values in each position.",
        ),
    ));
    let [gx, gy, gz] = s.gyro;
    rows.push(item(
        "rotation",
        "Rotation",
        format!("roll right {gx}, nose down {gy}, turn left {gz} deg/s"),
        None,
    ));
    if s.stage != "run" {
        rows.push(item(
            "radio-link",
            "Radio",
            "not read before the board runs".into(),
            None,
        ));
        return rows;
    }
    radio(s, &mut rows);
    rows.push(item(
        "loop-rate",
        "Loops",
        if s.hz == 0 {
            "measuring".into()
        } else {
            format!("{} per second", s.hz)
        },
        item_alarm(
            s.hz != 0 && s.hz.abs_diff(2000) > 20,
            AlarmLevel::Danger,
            "It must be 2000. Tell us the number.",
        ),
    ));
    for (code, name, [mean, worst], limit) in [
        ("fast-part", "Fast part", s.fast, 70),
        ("slow-part", "Slow part", s.slow, 450),
    ] {
        rows.push(item(
            code,
            name,
            format!("{mean} µs on average, {worst} µs at worst (limit {limit})"),
            item_alarm(
                worst > limit,
                AlarmLevel::Danger,
                "Slower than calculated. Tell us both numbers. Do not fly with it.",
            ),
        ));
    }
    let old = |f: fn(&Status) -> u32| before.map_or(0, f);
    for (code, name, count, was, todo) in [
        (
            "lost-readings",
            "Lost readings",
            s.lost,
            old(|b| b.lost),
            "The sensor or its wires. Do not touch the board. If it goes on, note the number.",
        ),
        (
            "bus-repairs",
            "Bus repairs",
            s.repairs,
            old(|b| b.repairs),
            "The wires of the sensor were blocked. If it goes on, note the number.",
        ),
        (
            "bad-radio-bytes",
            "Bad radio bytes",
            s.damaged,
            old(|b| b.damaged),
            "Check the signal wire and the ground of the receiver. If all bytes are bad, the signal is not inverted.",
        ),
    ] {
        rows.push(item(
            code,
            name,
            format!("{count}, {} now", count.saturating_sub(was)),
            item_alarm(count > was, AlarmLevel::Warn, todo),
        ));
    }
    rows
}

fn radio(s: &Status, rows: &mut Vec<Item>) {
    let (link, level, todo) = match s.link.as_str() {
        "good" => ("good", AlarmLevel::Warn, None),
        "waiting" => (
            "nothing yet",
            AlarmLevel::Warn,
            Some("Switch the transmitter on. Check the receiver, its power and the signal wire on SBUS_IN."),
        ),
        "silent" => (
            "silent, the values below are old",
            AlarmLevel::Danger,
            Some("The receiver sends nothing more. Check the transmitter and the signal wire."),
        ),
        "out-of-range" => (
            "a value is out of range",
            AlarmLevel::Warn,
            Some("Set the end points of the transmitter to 1000 and 2000."),
        ),
        _ => (
            "LOST, the receiver says so",
            AlarmLevel::Danger,
            Some("Switch the transmitter on, and bring it closer."),
        ),
    };
    rows.push(item(
        "radio-link",
        "Radio",
        link.into(),
        todo.map(|a| ItemAlarm {
            level,
            action: a.into(),
        }),
    ));
    if s.channels != [0; 6] {
        let names = [
            "roll",
            "pitch",
            "throttle",
            "yaw",
            "arm switch",
            "assist switch",
        ];
        let text: Vec<String> = names
            .iter()
            .zip(s.channels)
            .map(|(n, c)| format!("{n} {c}"))
            .collect();
        let bad = s.channels.iter().any(|c| !(950..=2050).contains(c));
        rows.push(item(
            "radio-channels",
            "Channels 1 to 6",
            text.join(", "),
            item_alarm(
                bad,
                AlarmLevel::Warn,
                "Each value must stay between 950 and 2050.",
            ),
        ));
    }
    let (code, state, todo) = match s.arm.as_str() {
        "ready" => ("arming", "not armed, ready".to_string(), None),
        "armed" => ("arming", "ARMED".to_string(), None),
        raw => match Reason::from_code(raw) {
            Some(r) => (
                r.code(),
                format!("refused. {}", r.sentence()),
                Some(r.action().to_string()),
            ),
            None => (
                "arming-unknown",
                format!("refused: {raw}"),
                Some("Unknown reason: tell us.".to_string()),
            ),
        },
    };
    rows.push(item(
        code,
        "Arming",
        state,
        todo.map(|action| ItemAlarm {
            level: AlarmLevel::Warn,
            action,
        }),
    ));
}

/// Words for a board at rest, from the direction of gravity.
fn position([x, y, z]: [i32; 3]) -> String {
    let angle = |v: i32, w: f64| f64::from(v).atan2(w).to_degrees().round() as i32;
    let [fx, fy, fz] = [x, y, z].map(f64::from);
    if z <= 0 && z < -(x.abs().max(y.abs())) {
        return "upside down".into();
    }
    let nose = angle(x, fy.hypot(fz));
    let side = angle(y, fx.hypot(fz));
    let mut parts = Vec::new();
    if nose.abs() >= 3 {
        parts.push(format!(
            "nose {} {} degrees",
            if nose > 0 { "UP" } else { "DOWN" },
            nose.abs()
        ));
    }
    if side.abs() >= 3 {
        parts.push(format!(
            "{} side UP {} degrees",
            if side > 0 { "left" } else { "right" },
            side.abs()
        ));
    }
    if parts.is_empty() {
        "level".into()
    } else {
        parts.join(", ")
    }
}

pub fn stop_words(why: &str, detail: i64) -> (String, &'static str) {
    let again = "Unplug the cable, wait 5 seconds, plug it in again. If it comes back, tell us this message.";
    let note = "Note the number and tell us. Do not try anything else.";
    match why {
        "crystal-silent" => ("the crystal does not start".into(), again),
        "crystal-stopped" => ("the crystal stopped while running".into(), again),
        "crystal-speed" => (format!("the crystal runs at about {:.1} MHz, only 8 and 12 are known", detail as f64 / 1000.), note),
        "sensor-silent" => ("the motion sensor does not answer".into(), "Unplug, wait 5 seconds, plug in. If it comes back, the sensor is broken or on other pins: tell us."),
        "sensor-unknown" => (format!("another motion sensor, identity 0x{detail:02X}"), note),
        "sensor-refuses" => (format!("the motion sensor refuses the setting 0x{detail:02X}"), note),
        "sensor-no-data" => ("the motion sensor answers but does not measure".into(), again),
        "clock" => ("a clock of the chip does not start".into(), again),
        "reset-loop" => (format!("the program restarted {detail} times in a row, so it stays stopped, motors off"), "Read the other STOP reason, it is the cause. Unplug, wait 5 seconds, plug in. If it comes back, tell us."),
        "software" | "processor" => (format!("an error in our program ({why})"), "Tell us what you did just before."),
        _ => (format!("unknown reason {why}"), "This tool and the program on the board are not from the same version."),
    }
}

/// Until the cable is unplugged. `now` in ms. It only reads from `port`.
pub fn watch(
    port: &mut dyn Link,
    now: impl Fn() -> u64,
    out: &mut dyn io::Write,
) -> Result<(), Error> {
    let mut screen = Screen::default();
    let mut drawn = None;
    loop {
        let byte = match port.byte(Duration::from_millis(500)) {
            Ok(byte) => Some(byte),
            Err(Error::Silent) => None,
            Err(e) => return Err(e),
        };
        let now = now();
        let whole = byte.is_some_and(|b| screen.byte(b, now));
        // Also without a right line, so that a silence shows.
        if whole || drawn.is_none_or(|at| now >= at + 500) {
            drawn = Some(now);
            let text = screen.text(now);
            // Home and clear.
            if write!(out, "\x1b[H\x1b[2J{text}")
                .and_then(|()| out.flush())
                .is_err()
            {
                return Ok(());
            }
        }
    }
}
