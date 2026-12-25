//! Turns the lines of the board into one screen in plain words. Nothing here can send.
#![forbid(unsafe_code)]

use backup::{Error, Link};
use drivers::arming::Reason;
use std::{collections::HashMap, fmt::Write, io, str::FromStr, time::Duration};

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

/// Without a right line for this long, the screen says so.
const SILENCE_MS: u64 = 2000;
/// A stop stays on the screen for this long: the board starts again and stops again.
const STOP_MS: u64 = 5000;

/// What was received. All dates are in ms, from any start.
#[derive(Default)]
pub struct Screen {
    bytes: Vec<u8>,
    status: Option<(u64, Status)>,
    before: Option<Status>,
    stop: Option<(u64, String, i64)>,
    pub restarts: u32,
    pub unreadable: u32,
    opened: Option<u64>,
}

/// One row: name, value, and what to do if it is wrong.
type Row = (&'static str, String, Option<String>);

fn alarm(wrong: bool, advice: &str) -> Option<String> {
    wrong.then(|| advice.into())
}

impl Screen {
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
                let old = self.status.replace((now, *s)).map(|(_, s)| s);
                let new = self.status.as_ref().map_or(0, |(_, s)| s.ms);
                if old.as_ref().is_some_and(|old| new < old.ms) {
                    self.restarts += 1;
                    self.before = None;
                } else {
                    self.before = old;
                }
            }
            Some(Message::Stop { why, detail }) => self.stop = Some((now, why, detail)),
            None => self.unreadable += 1,
        }
        true
    }

    /// The whole screen.
    pub fn text(&mut self, now: u64) -> String {
        let opened = *self.opened.get_or_insert(now);
        let mut out =
            String::from("Ares Crossfire board. This tool only reads. Ctrl+C to leave.\n\n");
        if let Some((at, why, detail)) = &self.stop {
            if now.saturating_sub(*at) < STOP_MS {
                let (what, todo) = stop_words(why, *detail);
                let _ = writeln!(out, "!! THE BOARD STOPPED: {what}\n   -> {todo}\n");
            }
        }
        let fresh = |at: u64| now.saturating_sub(at) < SILENCE_MS;
        match &self.status {
            Some((at, s)) if fresh(*at) => {
                for (name, value, wrong) in rows(s, self.before.as_ref()) {
                    let mark = if wrong.is_some() { "!!" } else { "ok" };
                    let _ = writeln!(out, "{mark} {name:<16} {value}");
                    if let Some(todo) = wrong {
                        let _ = writeln!(out, "   -> {todo}");
                    }
                }
            }
            _ if fresh(opened) || self.stop.as_ref().is_some_and(|s| fresh(s.0)) => {
                out.push_str("Waiting for the board...\n");
            }
            _ => out.push_str(
                "!! NOTHING READABLE FROM THE BOARD\n   -> Is our program on it? Is this the right port? Are the two BOOT0 holes free?\n      \
                 Unplug the cable, wait 5 seconds, plug it in again.\n",
            ),
        }
        if self.restarts > 0 {
            let _ = writeln!(out, "\n!! The board started again {} times since this window opened.\n   -> Look at 'Last start' and at the message above, if any. A bad cable also does it.", self.restarts);
        }
        // The first line is often cut.
        if self.unreadable > 1 {
            let _ = writeln!(
                out,
                "\n{} lines were damaged on the way. A few are normal.",
                self.unreadable
            );
        }
        out
    }
}

fn rows(s: &Status, before: Option<&Status>) -> Vec<Row> {
    let mut rows: Vec<Row> = Vec::new();
    let motors = !s.image.ends_with(":no-motors");
    rows.push((
        "Program",
        if motors {
            "WITH MOTORS"
        } else {
            "without motors"
        }
        .into(),
        alarm(
            motors,
            "Unplug the battery and take the propellers off NOW. Use the image without motors.",
        ),
    ));
    let still = s.gyro.iter().all(|g| g.abs() <= 3);
    let sum = f64::sqrt(s.acc.iter().map(|&a| f64::from(a).powi(2)).sum()) / 1000.;
    let stage = match s.stage.as_str() {
        "run" => ("runs", None),
        "sensor" => ("starts the sensor", None),
        "still" => (
            "waits",
            Some(if !still {
                "It must not move. If it is still, the gyro is wrong by more than 3 deg/s: note the values."
            } else if (sum - 1.).abs() > 0.025 {
                "The total acceleration must be 0.97 to 1.03 g. If the board is still, the sensor is off: note the values."
            } else {
                "Put it flat and leave it alone: it must be still and level for 0.1 second."
            }),
        ),
        _ => (
            "unknown step",
            Some("This tool and the program on the board are not from the same version."),
        ),
    };
    rows.push(("Board", stage.0.into(), stage.1.map(str::to_string)));
    rows.push((
        "Last start",
        match s.reset.as_str() {
            "power" => "normal, power came",
            "pin" => "reset button or reset line",
            "watchdog" => "WATCHDOG: the program had stopped",
            "software" => "asked by a program",
            _ => "unknown cause",
        }
        .into(),
        alarm(s.reset == "watchdog", "Our program stopped and started again. Unplug and plug in. If it comes back, note the message."),
    ));
    rows.push((
        "Crystal",
        format!("{} MHz", s.hse),
        alarm(![8, 12].contains(&s.hse), "Only 8 and 12 MHz are known."),
    ));
    let sensor = match s.who {
        0x68 => "MPU-6050",
        0x70 => "MPU-6500",
        0 => "no answer yet",
        _ => "unknown",
    };
    rows.push((
        "Sensor",
        format!("{sensor} (0x{:02X})", s.who),
        alarm(
            s.stage != "sensor" && ![0x68, 0x70].contains(&s.who),
            "Tell us this number.",
        ),
    ));
    if s.stage == "sensor" {
        return rows;
    }
    let [x, y, z] = s.acc;
    rows.push(("Position", position(s.acc), None));
    rows.push((
        "Acceleration",
        format!("forward {x}, left {y}, up {z} thousandths of g, total {sum:.2} g"),
        alarm(
            still && (sum - 1.).abs() > 0.05,
            "A board at rest must show 1.00 g. Tell us the values in each position.",
        ),
    ));
    let [gx, gy, gz] = s.gyro;
    rows.push((
        "Rotation",
        format!("roll right {gx}, nose down {gy}, turn left {gz} deg/s"),
        None,
    ));
    if s.stage != "run" {
        rows.push(("Radio", "not read before the board runs".into(), None));
        return rows;
    }
    radio(s, &mut rows);
    rows.push((
        "Loops",
        if s.hz == 0 {
            "measuring".into()
        } else {
            format!("{} per second", s.hz)
        },
        alarm(
            s.hz != 0 && s.hz.abs_diff(2000) > 20,
            "It must be 2000. Tell us the number.",
        ),
    ));
    for (name, [mean, worst], limit) in [("Fast part", s.fast, 70), ("Slow part", s.slow, 450)] {
        rows.push((
            name,
            format!("{mean} µs on average, {worst} µs at worst (limit {limit})"),
            alarm(
                worst > limit,
                "Slower than calculated. Tell us both numbers. Do not fly with it.",
            ),
        ));
    }
    let old = |f: fn(&Status) -> u32| before.map_or(0, f);
    for (name, count, was, todo) in [
        ("Lost readings", s.lost, old(|b| b.lost), "The sensor or its wires. Do not touch the board. If it goes on, note the number."),
        ("Bus repairs", s.repairs, old(|b| b.repairs), "The wires of the sensor were blocked. If it goes on, note the number."),
        ("Bad radio bytes", s.damaged, old(|b| b.damaged), "Check the signal wire and the ground of the receiver. If all bytes are bad, the signal is not inverted."),
    ] {
        rows.push((
            name,
            format!("{count}, {} now", count.saturating_sub(was)),
            alarm(count > was, todo),
        ));
    }
    rows
}

fn radio(s: &Status, rows: &mut Vec<Row>) {
    let (link, todo) = match s.link.as_str() {
        "good" => ("good", None),
        "waiting" => ("nothing yet", Some("Switch the transmitter on. Check the receiver, its power and the signal wire on SBUS_IN.")),
        "silent" => (
            "silent, the values below are old",
            Some("The receiver sends nothing more. Check the transmitter and the signal wire."),
        ),
        "out-of-range" => ("a value is out of range", Some("Set the end points of the transmitter to 1000 and 2000.")),
        _ => ("LOST, the receiver says so", Some("Switch the transmitter on, and bring it closer.")),
    };
    rows.push(("Radio", link.into(), todo.map(str::to_string)));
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
        rows.push((
            "Channels 1 to 6",
            text.join(", "),
            alarm(bad, "Each value must stay between 950 and 2050."),
        ));
    }
    let (state, todo) = match s.arm.as_str() {
        "ready" => ("not armed, ready".to_string(), None),
        "armed" => ("ARMED".to_string(), None),
        code => match Reason::from_code(code) {
            Some(r) => (
                format!("refused. {}", r.sentence()),
                Some(r.action().to_string()),
            ),
            None => (
                format!("refused: {code}"),
                Some("Unknown reason: tell us.".to_string()),
            ),
        },
    };
    rows.push(("Arming", state, todo));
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

fn stop_words(why: &str, detail: i64) -> (String, &'static str) {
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
