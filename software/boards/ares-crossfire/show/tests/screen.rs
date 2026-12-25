//! With a fake board: no test opens a port.
use backup::{frame::Frame, Error, Link};
use show::{parse, watch, Message, Screen};
use std::{cell::Cell, time::Duration};

const GOOD: &str = "ares-crossfire:no-motors ms=5000 stage=run gyro=0,-1,2 acc=5,-10,1002 \
    ch=1500,1500,1000,1500,1000,1000 link=good arm=ready hz=2000 fast=32,44 slow=90,240 \
    lost=0 rxbad=0 fix=0 hse=8 reset=power who=68";

fn sealed(text: &str) -> String {
    format!("{text}*{:02X}\r\n", text.bytes().fold(0, |a, b| a ^ b))
}

fn shown(lines: &[String]) -> String {
    let mut screen = Screen::default();
    for (i, line) in lines.iter().enumerate() {
        line.bytes().for_each(|b| {
            screen.byte(b, 200 * i as u64);
        });
    }
    screen.text(200 * lines.len() as u64)
}

fn with(from: &str, to: &str) -> String {
    assert!(GOOD.contains(from), "{from}");
    sealed(&GOOD.replace(from, to))
}

#[test]
fn a_good_board_has_no_alarm() {
    let text = shown(&[sealed(GOOD), with("ms=5000", "ms=5200")]);
    assert!(!text.contains("!!") && !text.contains("->"), "{text}");
    for word in [
        "without motors",
        "level",
        "total 1.00 g",
        "MPU-6050",
        "throttle 1000",
        "2000 per second",
    ] {
        assert!(text.contains(word), "{word}\n{text}");
    }
}

#[test]
fn each_wrong_value_has_an_alarm_and_an_advice() {
    for (from, to) in [
        (":no-motors", ":motors"),
        ("stage=run", "stage=still"),
        ("stage=run", "stage=other"),
        ("5,-10,1002", "5,-10,1200"),
        ("ch=1500", "ch=2100"),
        ("link=good", "link=waiting"),
        ("link=good", "link=failsafe"),
        ("link=good", "link=silent"),
        ("link=good", "link=out-of-range"),
        ("arm=ready", "arm=radio"),
        ("arm=ready", "arm=new-reason"),
        ("hz=2000", "hz=1900"),
        ("fast=32,44", "fast=32,90"),
        ("slow=90,240", "slow=90,900"),
        ("lost=0", "lost=1"),
        ("rxbad=0", "rxbad=25"),
        ("fix=0", "fix=2"),
        ("hse=8", "hse=16"),
        ("reset=power", "reset=watchdog"),
        ("who=68", "who=71"),
    ] {
        let text = shown(&[sealed(GOOD), with(from, to)]);
        assert_eq!(text.matches("!!").count(), 1, "{to}\n{text}");
        assert_eq!(text.matches("->").count(), 1, "{to}\n{text}");
    }
    // An old loss is no news.
    let text = shown(&[with("lost=0", "lost=4"), with("lost=0", "lost=4")]);
    assert!(text.contains("4, 0 now") && !text.contains("!!"), "{text}");
}

#[test]
fn tilts_have_the_right_words() {
    for (acc, words) in [
        ("500,0,866", "nose UP 30 degrees"),
        ("-500,0,866", "nose DOWN 30 degrees"),
        ("0,500,866", "left side UP 30 degrees"),
        ("0,-500,866", "right side UP 30 degrees"),
        ("0,0,-1000", "upside down"),
    ] {
        let text = shown(&[with("5,-10,1002", acc)]);
        assert!(text.contains(words), "{acc}\n{text}");
    }
}

#[test]
fn a_damaged_line_is_never_shown() {
    let line = sealed(GOOD);
    assert!(matches!(parse(&line), Some(Message::Status(_))));
    for i in 0..line.len() - 2 {
        for bit in 0..7 {
            let mut bytes = line.clone().into_bytes();
            bytes[i] ^= 1 << bit;
            // The same checksum with small letters is right.
            if !bytes.eq_ignore_ascii_case(line.as_bytes()) || i < line.len() - 4 {
                assert_eq!(parse(&String::from_utf8_lossy(&bytes)), None, "{i} {bit}");
            }
        }
        assert_eq!(parse(&line[..i]), None);
    }
    for junk in ["", "*", "*00", "a*61", "STOP*00", "é*é", "x=1*zz"] {
        assert_eq!(parse(junk), None, "{junk}");
    }
    for missing in [" hz=2000", " who=68", ",1002", " link=good"] {
        assert_eq!(parse(&with(missing, "")), None, "{missing}");
    }
}

#[test]
fn a_restart_and_a_stop_are_seen() {
    let stop = sealed("STOP why=sensor-silent detail=0");
    let text = shown(&[
        sealed(GOOD),
        format!("\r\n{stop}"),
        with("ms=5000", "ms=10"),
    ]);
    assert!(
        text.contains("THE BOARD STOPPED: the motion sensor does not answer"),
        "{text}"
    );
    assert!(text.contains("started again 1 times"), "{text}");

    // The stop leaves the screen, and then the silence shows.
    let mut screen = Screen::default();
    stop.bytes().for_each(|b| {
        screen.byte(b, 0);
    });
    assert!(!screen.text(1000).contains("NOTHING"));
    let text = screen.text(6000);
    assert!(
        text.contains("NOTHING READABLE") && !text.contains("STOPPED"),
        "{text}"
    );
}

/// Gives a text, a silence, then a pulled cable. Any `send` is an error of the tool.
struct Cable<'a>(Vec<Option<u8>>, &'a Cell<u64>);

impl Link for Cable<'_> {
    fn send(&mut self, _: &Frame) -> Result<(), Error> {
        panic!("this tool must never write");
    }
    fn byte(&mut self, wait: Duration) -> Result<u8, Error> {
        match self.0.pop() {
            Some(Some(byte)) => Ok(byte),
            Some(None) => {
                self.1.set(self.1.get() + wait.as_millis() as u64);
                Err(Error::Silent)
            }
            None => Err(Error::Unplugged),
        }
    }
}

#[test]
fn the_tool_only_reads_until_the_cable_is_pulled() {
    let clock = Cell::new(0);
    // Noise of a wrong speed, a cut line, a good line, 3 s of silence.
    let mut bytes: Vec<Option<u8>> = [0xff, 0, b'\n', 200].map(Some).to_vec();
    bytes.extend(
        sealed(GOOD)[40..]
            .bytes()
            .chain(sealed(GOOD).bytes())
            .map(Some),
    );
    bytes.extend([None; 6]);
    bytes.reverse();
    let mut out = Vec::new();
    let end = watch(&mut Cable(bytes, &clock), || clock.get(), &mut out);
    assert_eq!(end, Err(Error::Unplugged));
    let text = String::from_utf8(out).unwrap();
    let screens: Vec<&str> = text.split("\x1b[H\x1b[2J").collect();
    assert!(screens.iter().any(|s| s.contains("MPU-6050")));
    assert!(screens.last().unwrap().contains("NOTHING READABLE"));
}
