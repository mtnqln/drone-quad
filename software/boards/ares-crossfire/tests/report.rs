//! The lines of the board, read by the tool of the PC.
mod common;
use board_f103::{
    chain::{Board, Io, Look, Read},
    report::{reset_cause, Cause, Line, Meter, Now, Report, Stop, MARKER},
    usart1_brr, RxByte, HSI_HZ, PERIOD_US, SYSCLK_HZ,
};
use drivers::{
    arming::{State, REASONS},
    mpu6xxx::Fault,
    radio::Link,
};
use show::{parse, Message, Screen, Status};

fn read(line: impl Iterator<Item = u8>) -> Message {
    let text = String::from_utf8(line.collect()).unwrap();
    parse(&text).unwrap_or_else(|| panic!("{text}"))
}

fn status(report: &mut Report, now_us: u64, now: Now) -> Status {
    let first = report.byte(now_us, || now).unwrap();
    let rest = std::iter::from_fn(|| report.byte(now_us, || panic!("one copy per line")));
    match read(std::iter::once(first).chain(rest)) {
        Message::Status(s) => *s,
        stop => panic!("{stop:?}"),
    }
}

#[derive(Default)]
struct Bus {
    now: u64,
    reading: Option<Read>,
}

impl Io for Bus {
    fn now_us(&self) -> u64 {
        self.now
    }
    fn start(&mut self, read: Read) -> bool {
        self.reading = Some(read);
        true
    }
    fn recover(&mut self) {}
    fn motors(&mut self, _: [u16; 4]) -> bool {
        true
    }
    fn feed(&mut self) {}
}

/// The real chain on a fake sensor and a fake radio, for one second and a half.
#[test]
fn the_pc_shows_what_the_board_measures() {
    let (mut board, mut slow) = Board::new(0).unwrap();
    let mut bus = Bus::default();
    let mut report = Report::new(8, reset_cause(3 << 26));
    report.who = 0x68;
    let mut screen = Screen::default();
    let mut lines = 0;
    let mut wire = std::collections::VecDeque::new();
    for tick in 1..=3000u64 {
        bus.now = tick * PERIOD_US;
        if tick % 20 == 0 {
            wire.extend(common::frame([1500, 1510, 1000, 1490, 1000, 1000], 0));
        }
        let n = wire.len().min(5);
        let rx = wire.drain(..n).map(|byte| RxByte {
            byte,
            damaged: false,
        });
        board.timer(rx, &mut bus);
        while let Some(read) = bus.reading.take() {
            bus.now += 210;
            // 5 deg/s to the left, and the nose 30 degrees up.
            board.complete(
                Some(match read {
                    Read::Gyro => [0, 0, 0, 0, 0, 82, 0],
                    Read::Accel => [1, 4, 0, 0, 0, 6, 237 ^ (tick / 2 % 2) as u8],
                }),
                &mut bus,
            );
        }
        while let Some(job) = board.pop() {
            board.publish(slow.slow(job).unwrap(), &mut bus);
        }
        for _ in 0..8 {
            if let Some(byte) = report.byte(bus.now, || Now::run(&board)) {
                lines += u32::from(screen.byte(byte, bus.now / 1000));
            }
        }
    }
    assert_eq!((lines, screen.unreadable, screen.restarts), (8, 0, 0));
    let text = screen.text(1500);
    for words in [
        "without motors",
        "normal, power came",
        "8 MHz",
        "MPU-6050 (0x68)",
        "nose UP 30 degrees",
        "total 1.00 g",
        "roll right 0, nose down 0, turn left 5 deg/s",
        "roll 1500, pitch 1510, throttle 1000, yaw 1490, arm switch 1000, assist switch 1000",
        "2000 per second",
    ] {
        assert!(text.contains(words), "{words}\n{text}");
    }
    #[cfg(not(feature = "motors"))]
    assert!(!text.contains("!!"), "{text}");
    #[cfg(feature = "motors")]
    {
        assert_eq!(text.matches("!!").count(), 1, "{text}");
        assert!(text.contains("!! Program          WITH MOTORS"), "{text}");
        assert!(
            text.contains("Unplug the battery and take the propellers off NOW"),
            "{text}"
        );
    }

    // The receiver stops sending: the last good frame must not look alive.
    for tick in 3001..=3600u64 {
        bus.now = tick * PERIOD_US;
        board.timer(std::iter::empty(), &mut bus);
        bus.reading = None;
        board.complete(None, &mut bus);
        for _ in 0..8 {
            if let Some(byte) = report.byte(bus.now, || Now::run(&board)) {
                screen.byte(byte, bus.now / 1000);
            }
        }
    }
    let text = screen.text(1800);
    assert!(text.contains("!! Radio            silent"), "{text}");
}

#[test]
fn five_lines_per_second_and_silence_between() {
    let mut report = Report::new(8, "power");
    let mut lines = 0;
    for ms in 0..1000 {
        let now = ms * 1000;
        assert_eq!(report.busy(now), report.busy(now));
        while report.busy(now) {
            lines += u32::from(report.byte(now, Now::default) == Some(b'\n'));
        }
        assert_eq!(report.byte(now, || panic!("too early")), None);
    }
    assert_eq!(lines, 5);
}

#[test]
fn every_state_and_every_extreme_value_is_read_back() {
    let states = REASONS
        .iter()
        .map(|r| State::Blocked(r.reason))
        .chain([State::Disarmed, State::Armed]);
    let links = [Link::Waiting, Link::Good, Link::OutOfRange, Link::Failsafe];
    let mut longest = Meter::default();
    longest.add(u32::MAX);
    longest.add(u32::MAX);
    for (i, state) in states.enumerate() {
        let look = Look {
            gyro: [i16::MIN, i16::MAX, 8],
            accel: [i16::MIN, i16::MAX, -1],
            channels: [u16::MAX; 6],
            link: links[i % 4],
            fresh: true,
            state,
            flown: u64::MAX,
            lost: u32::MAX,
        };
        let now = Now {
            stage: "run",
            look,
            fast: longest,
            slow: longest,
            damaged: u32::MAX,
            repairs: u32::MAX,
        };
        let mut report = Report::new(12, "watchdog");
        report.who = 0xff;
        let s = status(&mut report, u64::from(u32::MAX), now);
        assert_eq!(s.gyro, [-1998, 1998, 0]);
        assert_eq!(s.acc, [-16000, 16000, 0]);
        assert_eq!((s.lost, s.who, s.hse), (i32::MAX as u32, 0xff, 12));
        assert_eq!(s.fast[1], u32::MAX / 72);
        let code = match state {
            State::Blocked(reason) => reason.code(),
            State::Armed => "armed",
            State::Disarmed => "ready",
        };
        assert_eq!(s.arm, code);
    }
}

#[test]
fn the_loops_per_second_and_the_durations_are_right() {
    let mut report = Report::new(8, "power");
    let look = |flown| Look {
        flown,
        ..Look::default()
    };
    let mut meter = Meter::default();
    let mut at = |ms: u64, flown, meter: Meter| {
        let now = Now {
            look: look(flown),
            fast: meter,
            ..Now::default()
        };
        status(&mut report, ms * 1000, now)
    };
    assert_eq!(at(1000, 0, meter).hz, 0);
    assert_eq!(at(1200, 390, meter).hz, 0);
    meter.add(72 * 30);
    meter.add(72 * 50);
    let s = at(1400, 790, meter.take());
    assert_eq!((s.hz, s.fast), (2000, [40, 50]));
    meter.add(72 * 20);
    let s = at(1600, 1170, meter.take());
    assert_eq!((s.hz, s.fast), (1900, [20, 50]));
    assert_eq!(at(1800, 1170, meter.take()).hz, 0);
}

/// 5.6 ms before the shortest watchdog, less 0.5 ms since the last feed, at 11.5 bytes per ms.
#[test]
fn every_stop_is_short_and_known_by_the_tool() {
    let faults = [
        Fault::Bus,
        Fault::NoAnswer,
        Fault::Identity(0x71),
        Fault::Config(0x1b),
        Fault::NoData,
        Fault::Clock,
    ];
    let causes = [
        Cause::Processor,
        Cause::Clock,
        Cause::CrystalSilent,
        Cause::CrystalStopped,
    ];
    let stops = faults
        .map(Stop::from)
        .into_iter()
        .chain(causes.map(Stop::from));
    for stop in stops.chain([Stop(Cause::CrystalSpeed, 16_000)]) {
        assert!(Line::stop(stop).count() <= 58, "{stop:?}");
        let mut screen = Screen::default();
        // It starts with a new line, so a cut line before it does not hide it.
        b"acc=1,"
            .iter()
            .copied()
            .chain(Line::stop(stop))
            .for_each(|b| {
                screen.byte(b, 0);
            });
        let text = screen.text(1);
        assert!(text.contains("THE BOARD STOPPED"), "{text}");
        assert!(!text.contains("unknown reason"), "{text}");
        for (cause, words) in [
            (Cause::SensorUnknown, "0x71"),
            (Cause::SensorRefuses, "0x1B"),
            (Cause::CrystalSpeed, "16.0 MHz"),
        ] {
            assert_eq!(stop.0 == cause, text.contains(words), "{text}");
        }
    }
}

#[test]
fn registers_and_marker() {
    assert_eq!(usart1_brr(SYSCLK_HZ), 625);
    let slow = HSI_HZ as f64 / f64::from(usart1_brr(HSI_HZ));
    assert!((slow / 115_200. - 1.).abs() < 0.007);
    for (bits, name) in [
        (1 << 29 | 1 << 26, "watchdog"),
        (1 << 28 | 1 << 26, "software"),
        (3 << 26, "power"),
        (1 << 26, "pin"),
        (0, "other"),
    ] {
        assert_eq!(reset_cause(bits | 3), name);
    }
    assert!(MARKER.starts_with(b"DRONEQUAD:ares-crossfire:") && MARKER.ends_with(b"motors\0"));
}

#[test]
fn one_byte_after_each_light_job_keeps_five_reports_per_second() {
    let (mut board, mut slow) = Board::new(0).unwrap();
    let mut bus = Bus::default();
    let mut report = Report::new(8, "power");
    let mut lines = 0;
    let mut slots = 0;
    let mut pace = board_f103::report::Pace::default();
    for tick in 1..=2000 {
        bus.now = tick * PERIOD_US;
        board.timer(core::iter::empty(), &mut bus);
        while let Some(read) = bus.reading.take() {
            bus.now += 210;
            let bytes = match read {
                Read::Gyro => [0, 0, 0, 0, 0, tick as u8, 0],
                Read::Accel => [1, 0, 0, 0, 0, 8, 0],
            };
            board.complete(Some(bytes), &mut bus);
        }
        let d = slow.slow(board.pop().unwrap()).unwrap();
        board.publish(d, &mut bus);
        slots += usize::from(slow.accumulating());
        pace.published(slow.accumulating());
        if pace.idle() {
            lines += usize::from(report.byte(bus.now, || Now::run(&board)) == Some(b'\n'));
        }
    }
    // First two ticks have no acceleration. Of the next 1998, 399 close a window.
    assert_eq!((slots, lines), (1599, 5));
}

#[test]
fn no_usb_on_backlog_and_no_saved_permission() {
    let mut pace = board_f103::report::Pace::default();
    assert!(!pace.idle());
    pace.published(true);
    pace.published(true);
    assert!(!pace.idle());
    pace.published(true);
    assert!(pace.idle());
    assert!(!pace.idle());
    pace.published(false);
    assert!(!pace.idle());
    pace.published(false);
    assert!(pace.idle());
    pace.published(false);
    pace.published(true);
    pace.published(true);
    assert!(!pace.idle());
}

#[test]
fn the_pc_explains_every_stop_of_the_board() {
    for cause in board_f103::report::Cause::ALL {
        let (what, _) = show::stop_words(cause.code(), 5);
        assert!(!what.contains("unknown reason"), "{}", cause.code());
    }
}
