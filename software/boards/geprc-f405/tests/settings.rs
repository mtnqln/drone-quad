//! Settings from the internal flash to the kernel, on a fake flash controller.
mod common;
use common::*;
use drivers::{icm42688::Sample, radio::Mapping};
use firmware::{
    board::*,
    console::{Console, ANSWER, LINE, RESTART},
    sectors::*,
    setup::{code, Refusal, Setup},
    *,
};
use settings::{Error, Flash, Values, RECORD};
use std::panic::{catch_unwind, AssertUnwindSafe};

fn tilt(memory: &Memory) -> f32 {
    loaded(memory).mapping.max_tilt
}

// Storage.

#[test]
fn the_image_cannot_reach_the_settings() {
    let linker = include_str!("../memory.x");
    assert!(linker.contains("FLASH : ORIGIN = 0x08000000, LENGTH = 768K"));
    assert!(linker.contains("SETTINGS : ORIGIN = 0x080C0000, LENGTH = 256K"));
    assert_eq!(SETTINGS_SECTORS[0].1, 0x0800_0000 + 768 * 1024);
    assert_eq!(SETTINGS_SECTORS[1].1, 0x0800_0000 + 896 * 1024);
    // Sectors 0 to 3 have 16 KiB, sector 4 has 64, and 5 to 11 have 128.
    for (number, start) in SETTINGS_SECTORS {
        assert_eq!(start, 0x0802_0000 + (number - 5) * 0x2_0000);
    }
}

#[test]
fn the_slow_watchdog_covers_an_erase_and_still_ends() {
    let clocks = (SAVE_RELOAD + 1) * (4 << SAVE_DIVIDER);
    // 17 to 47 kHz, in ms. An erase takes 4 s at most, then 10 words.
    assert!((5000..6000).contains(&(clocks / 47)));
    assert!((15_000..16_000).contains(&(clocks / 17)));
    const { assert!(SAVE_RELOAD < 4096 && SAVE_DIVIDER < 7) };
}

#[test]
fn a_save_is_found_after_a_restart_and_the_flash_is_locked() {
    let memory = blank();
    for t in [20, 30, 40] {
        let mut chip = Fake::new(&memory);
        chip.sr |= 0x10;
        let mut flash = Sectors::new(chip);
        let mut console = Console::load(&mut flash);
        assert!(!flash.used(), "reading needs no restart");
        for line in [&format!("write max_tilt {t}"), "confirm"] {
            console.line(line.as_bytes(), false, &mut flash);
            assert!(!flash.used());
        }
        assert_eq!(console.line(b"save", false, &mut flash), "Saved.\n");
        assert!(flash.used());
        // Always locked and with the same caches again: see the checks in the fake.
        assert_eq!(tilt(&memory), t as f32 / 100.);
        assert_eq!(loaded(&memory).arming, Ok(()));
    }
}

/// The cut can come at each register or memory access of a save.
#[test]
fn a_power_cut_at_each_step_never_gives_wrong_settings() {
    for saves in 0..3 {
        let before = blank();
        for t in 0..saves {
            session(
                &before,
                &[&format!("write max_tilt {}", 20 + t), "confirm", "save"],
            );
        }
        let old = tilt(&before);
        let mut cut = 0;
        for power in 0..=1000 {
            assert!(power < 1000, "a save without a cut must work");
            let memory: Memory = std::rc::Rc::new(before.as_ref().clone());
            let mut flash = Sectors::new(Fake::new(&memory));
            let mut console = Console::load(&mut flash);
            console.line(b"write max_tilt 55", false, &mut flash);
            console.line(b"confirm", false, &mut flash);
            let mut chip = Fake::new(&memory);
            chip.power = power;
            let mut flash = Sectors::new(chip);
            let done = console.line(b"save", false, &mut flash) == "Saved.\n";
            let after = loaded(&memory);
            let new = after.mapping.max_tilt == 0.55;
            assert!(new || after.mapping.max_tilt == old, "cut at {power}");
            if done {
                assert!(new && after.arming.is_ok());
                break;
            }
            assert!(console.arming().is_err());
            // Defaults never arm, and new settings only when they are complete.
            if saves == 0 && !new {
                assert!(after.arming.is_err());
            }
            // The user can always save again.
            session(&memory, &["write max_tilt 33", "confirm", "save"]);
            assert_eq!((tilt(&memory), loaded(&memory).arming), (0.33, Ok(())));
            cut += 1;
        }
        assert!(cut > 80, "{cut}");
    }
}

#[test]
fn a_bad_sector_keeps_the_old_settings_and_forbids_arming() {
    for fault in 0..3 {
        let memory = blank();
        session(&memory, &["write max_tilt 20", "confirm", "save"]);
        let mut chip = Fake::new(&memory);
        match fault {
            0 => {
                // The second slot has worn cells with old bytes.
                memory.borrow_mut()[1].fill(0x5a);
                chip.worn = Some(1);
            }
            1 => chip.protected = true,
            _ => chip.dead_watchdog = true,
        }
        let mut flash = Sectors::new(chip);
        let mut console = Console::load(&mut flash);
        console.line(b"write max_tilt 55", false, &mut flash);
        console.line(b"confirm", false, &mut flash);
        let answer = console.line(b"save", false, &mut flash).to_owned();
        assert!(
            answer.starts_with("Error: The memory did not save"),
            "{answer}"
        );
        assert_eq!(console.arming(), Err(Refusal::Settings(Error::NotSaved)));
        // The pads are low and the watchdog is slow: a restart is still needed.
        assert!(flash.used());
        assert_eq!(tilt(&memory), 0.2);
    }
}

#[test]
fn an_endless_erase_ends_with_the_watchdog() {
    let memory = blank();
    let mut chip = Fake::new(&memory);
    chip.stuck = true;
    let mut flash = Sectors::new(chip);
    let end = catch_unwind(AssertUnwindSafe(|| flash.erase(0)));
    let text = end.unwrap_err();
    assert_eq!(text.downcast_ref::<&str>(), Some(&"watchdog reset"));
}

#[test]
fn accesses_are_bounded() {
    let memory = blank();
    let mut flash = Sectors::new(Fake::new(&memory));
    assert_eq!(read(&mut flash, 1), Some([0xff; RECORD]));
    assert_eq!(read(&mut flash, 2), None);
    assert_eq!(flash.read(0, &mut [0; RECORD + 1]), None);
    assert_eq!(flash.erase(2), None);
    // No program without an erase, so never with turning motors.
    assert_eq!(flash.program(0, &[0; RECORD]), None);
    assert_eq!(flash.erase(0), Some(()));
    assert_eq!(flash.program(2, &[0; RECORD]), None);
    assert_eq!(flash.program(0, &[0; RECORD + 4]), None);
    assert_eq!(flash.program(0, &[0; 3]), None);
    assert_eq!(*memory.borrow(), [[0xff; KEPT]; 2]);
}

// Text.

#[test]
fn nothing_is_saved_or_changed_while_armed() {
    let memory = blank();
    let mut flash = Sectors::new(Fake::new(&memory));
    let mut console = Console::load(&mut flash);
    console.line(b"write max_tilt 55", false, &mut flash);
    console.line(b"confirm", false, &mut flash);
    for line in ["save", "confirm", "reset", "write max_tilt 20"] {
        let answer = console.line(line.as_bytes(), true, &mut flash);
        assert!(answer.starts_with("Error: The drone is armed."), "{answer}");
    }
    assert!(!flash.used());
    assert_eq!(*memory.borrow(), [[0xff; KEPT]; 2]);
    assert_eq!(console.line(b"save", false, &mut flash), "Saved.\n");
}

struct Port {
    console: Console,
    flash: Sectors<Fake>,
}
impl Port {
    fn new() -> Self {
        let mut flash = Sectors::new(Fake::new(&blank()));
        Self {
            console: Console::load(&mut flash),
            flash,
        }
    }
    /// All answers to this text, once every byte was read.
    fn send(&mut self, armed: bool, text: &str) -> Vec<String> {
        let mut bytes = text.bytes().peekable();
        let mut answers = Vec::new();
        loop {
            let empty = bytes.peek().is_none();
            let answer = self.console.poll(armed, || bytes.next(), &mut self.flash);
            answers.extend(answer.map(str::to_owned));
            if empty || armed {
                return answers;
            }
        }
    }
}

#[test]
fn lines_arrive_in_pieces() {
    let mut p = Port::new();
    assert!(p.send(false, "read max").is_empty());
    let answers = p.send(false, "_tilt\r\n\r\nread arm\n");
    assert_eq!(answers.len(), 2);
    assert!(answers[0].starts_with("max_tilt = 50\n"));
    assert!(answers[1].starts_with("arm = 5\n"));
}

#[test]
fn a_long_line_is_dropped_and_never_cut() {
    let mut p = Port::new();
    let write = "write max_tilt 5";
    // The whole line fits, or nothing is done.
    let fits = format!("write{}max_tilt 55\n", " ".repeat(LINE - 16));
    assert_eq!(fits.len(), LINE + 1);
    assert!(p.send(false, &fits)[0].starts_with("Changed."));
    let long = format!("{}{write}5\n", " ".repeat(LINE - write.len()));
    let answers = p.send(false, &long);
    assert_eq!(
        answers,
        ["Error: this line is too long. Nothing changed.\n"]
    );
    let endless = "x".repeat(10_000) + "\nread max_tilt\n";
    let answers = p.send(false, &endless);
    assert_eq!(answers.len(), 2);
    assert!(answers[1].starts_with("max_tilt = 55\n"));
}

#[test]
fn text_received_while_armed_never_runs_later() {
    let mut p = Port::new();
    p.send(false, "write max_tilt 20");
    // Not read while armed. The driver still holds it at the next poll.
    assert!(p.send(true, "\nreset\n").is_empty());
    assert!(p
        .send(false, "\nwrite max_tilt 30\nwrite max_ti")
        .is_empty());
    assert!(p.send(false, "lt 40\n").is_empty());
    let answers = p.send(false, "read max_tilt\n");
    assert!(answers[0].starts_with("max_tilt = 50\n"), "{answers:?}");
}

#[test]
fn every_answer_fits() {
    let longest =
        "write roll 11 reversed, pitch 12 reversed, yaw 13 reversed, throttle 10, arm 14, assist 9";
    let more = "write failsafe_channel 10, sensor -x -y +z, max_yaw_rate 450";
    let answers = session(&blank(), &[longest, more, "list", "read sensor"]);
    for a in &answers {
        assert!(!a.starts_with("Error"), "{a}");
    }
    assert!(answers[2].len() < ANSWER - 200, "{}", answers[2].len());
    assert!(RESTART.ends_with('\n'));
}

// Use by the board.

#[test]
fn an_empty_memory_gives_the_defaults_and_refuses_arming() {
    let setup = loaded(&blank());
    assert_eq!(setup.arming, Err(Refusal::Settings(Error::NotConfirmed)));
    let (m, a) = (setup.mapping, Mapping::ASSUMED);
    let axes = |m: Mapping| [m.roll, m.pitch, m.yaw].map(|x| (x.channel, x.reversed));
    assert_eq!(axes(m), axes(a));
    assert_eq!(
        (m.throttle, m.arm, m.assist, m.max_tilt, m.max_yaw_rate),
        (a.throttle, a.arm, a.assist, a.max_tilt, a.max_yaw_rate)
    );
    let v = [1., 2., 3.];
    let board = ROTATION.map(|r| (0..3).map(|i| f32::from(r[i]) * v[i]).sum::<f32>());
    assert_eq!(setup.rotation.apply(v), board);
    assert_eq!(Values::default().motor_outputs(), [0, 1, 2, 3]);
    let list = &session(&blank(), &["list"])[0];
    assert!(list.contains("Nothing was saved yet") && list.contains("must be checked"));
    // The setting and the drawing of the board must say the same.
    let rotation = Values::defaults_for(board::SETTINGS)
        .unwrap()
        .rotation()
        .unwrap();
    let axes = [1., 2., 3.];
    let drawn = board::ROTATION.map(|r| (0..3).map(|i| f32::from(r[i]) * axes[i]).sum::<f32>());
    assert_eq!(rotation.apply(axes), drawn);
    let answers = session(
        &blank(),
        &[
            "read sensor",
            "write sensor +x +y +z",
            "reset",
            "read sensor",
        ],
    );
    assert!(answers[0].contains("Default: -x -y +z."), "{}", answers[0]);
    assert!(
        answers[3].starts_with("sensor = -x -y +z\n"),
        "{}",
        answers[3]
    );
}

#[test]
fn a_reversed_motor_is_refused_not_ignored() {
    let line = "write motor_directions reversed normal normal normal";
    let answers = session(&blank(), &[line, "read motor_directions"]);
    assert!(answers[0].starts_with("Error: This firmware cannot reverse a motor."));
    assert!(answers[1].starts_with("motor_directions = normal normal normal normal\n"));

    // Saved by another firmware: use the crate alone.
    let memory = blank();
    let mut flash = Sectors::new(Fake::new(&memory));
    let mut other = settings::Settings::load(&mut flash);
    for l in [line, "confirm", "save"] {
        let state = drivers::arming::State::Disarmed;
        other.apply(l.as_bytes(), state, &mut flash).unwrap();
    }
    assert_eq!(loaded(&memory).arming, Err(Refusal::Directions));
    let list = &session(&memory, &["list"])[0];
    assert!(list.contains("No arming: This firmware cannot reverse a motor."));
    // The other settings can still change, and the way out works.
    let fix = "write motor_directions normal normal normal normal";
    let answers = session(&memory, &["write max_tilt 40", fix, "confirm", "save"]);
    assert!(
        answers.iter().all(|a| !a.starts_with("Error")),
        "{answers:?}"
    );
    assert_eq!(loaded(&memory).arming, Ok(()));
}

#[test]
fn debugger_codes() {
    let refused = |e| Err(Refusal::Settings(e));
    assert_eq!(code(Ok(())), 0);
    assert_eq!(code(refused(Error::NotConfirmed)), 1);
    assert_eq!(code(refused(Error::NotSaved)), 2);
    assert_eq!(code(Err(Refusal::Directions)), 3);
}

fn frame(channels: [u16; 6]) -> [u8; 32] {
    let mut bytes = [0; 32];
    bytes[..2].copy_from_slice(&[0x20, 0x40]);
    for (i, pair) in bytes[2..30].as_chunks_mut::<2>().0.iter_mut().enumerate() {
        pair.copy_from_slice(&channels.get(i).unwrap_or(&1500).to_le_bytes());
    }
    let sum = bytes[..30].iter().fold(u16::MAX, |a, b| a - u16::from(*b));
    bytes[30..].copy_from_slice(&sum.to_le_bytes());
    bytes
}
const OFF: [u16; 6] = [1500, 1500, 1000, 1500, 1000, 1000];
const ON: [u16; 6] = [1500, 1500, 1000, 1500, 2000, 1000];

struct Flight {
    fc: Supervisor,
    now: u64,
}
impl Flight {
    fn new(setup: Setup) -> Self {
        Self {
            fc: Supervisor::new(setup),
            now: 0,
        }
    }
    fn tick(&mut self, channels: [u16; 6]) -> Option<[f32; 4]> {
        self.now += PERIOD;
        let mut bytes = frame(channels).into_iter();
        self.fc.read_radio(self.now, || bytes.next());
        let sample = Sample {
            date_us: self.now - PERIOD,
            gyro: [(self.now / PERIOD % 2) as f32 * 1e-3; 3],
            accel: [0., 0., 9.81],
        };
        self.fc.tick(self.now, Some(sample), false).motors
    }
    fn hold(&mut self, channels: [u16; 6], ticks: u32) -> Option<[f32; 4]> {
        (0..ticks).map(|_| self.tick(channels)).last().flatten()
    }
    /// Motors 50 ms after full sticks at half throttle.
    fn turn(setup: Setup, off: [u16; 6], on: [u16; 6], stick: [u16; 6]) -> [f32; 4] {
        let mut f = Self::new(setup);
        assert_eq!(f.hold(off, 9000), None);
        assert!(f.tick(on).is_some());
        f.hold(stick, 400).unwrap()
    }
}

#[test]
fn arming_waits_for_confirmed_and_saved_settings() {
    let refused = Err(Refusal::Settings(Error::NotConfirmed));
    let mut f = Flight::new(loaded(&blank()));
    assert_eq!(f.fc.arming(), refused);
    for channels in [OFF, ON, OFF, ON] {
        assert_eq!(f.hold(channels, 9000), None);
        assert!(!f.fc.armed());
    }
    // Allowed with the switch on: it must go off then on, after good radio.
    f.fc.set_arming(Ok(()));
    assert_eq!(f.hold(ON, 9000), None);
    assert_eq!(f.hold(OFF, 9000), None);
    assert!(f.tick(ON).is_some());
    // Never cuts the motors.
    f.fc.set_arming(refused);
    assert!(f.tick(ON).is_some());
    assert_eq!(f.fc.arming(), Ok(()));
    assert_eq!(f.tick(OFF), None);
    f.fc.set_arming(refused);
    assert_eq!(f.hold(OFF, 9000), None);
    assert_eq!(f.hold(ON, 9000), None);
}

#[test]
fn a_fault_keeps_the_settings_and_the_refusal() {
    let mut f = Flight::new(loaded(&blank()));
    f.hold(OFF, 9000);
    f.fc.overrun();
    f.hold(OFF, 9000);
    assert_eq!(f.tick(ON), None);
    let mut f = Flight::new(saved(&["write arm 6, assist 5"]));
    f.hold(OFF, 9000);
    f.fc.overrun();
    f.hold(OFF, 9000);
    assert_eq!(f.tick(ON), None);
    f.tick(OFF);
    assert!(f.tick([1500, 1500, 1000, 1500, 1000, 2000]).is_some());
}

#[test]
fn the_radio_settings_reach_the_kernel() {
    let mut right = ON;
    (right[0], right[2]) = (2000, 1500);
    let normal = Flight::turn(ready(), OFF, ON, right);
    // M1 and M2 are on the right side: leaning right needs more power on the left.
    assert!(
        normal[2] > normal[0] + 0.01 && normal[3] > normal[1] + 0.01,
        "{normal:?}"
    );

    let other = Flight::turn(saved(&["write roll 1 reversed"]), OFF, ON, right);
    assert!(other[0] > other[2] + 0.01, "{other:?}");

    // Roll and throttle swapped on the transmitter.
    let swap = |mut c: [u16; 6]| {
        c.swap(0, 2);
        c
    };
    let setup = saved(&[
        "write roll 3 normal, throttle 1",
        "write failsafe_channel 1",
    ]);
    assert_eq!(
        Flight::turn(setup, swap(OFF), swap(ON), swap(right)),
        normal
    );

    let less = Flight::turn(saved(&["write max_tilt 10"]), OFF, ON, right);
    assert!(
        less[2] - less[0] < 0.5 * (normal[2] - normal[0]),
        "{less:?}"
    );
    assert!(less[2] > less[0]);

    let mut left = ON;
    (left[3], left[2]) = (1000, 1500);
    let normal = Flight::turn(ready(), OFF, ON, left);
    let less = Flight::turn(saved(&["write max_yaw_rate 50"]), OFF, ON, left);
    let yaw = |m: [f32; 4]| (m[0] + m[3] - m[1] - m[2]).abs();
    assert!(yaw(normal) > 0.01);
    assert!(yaw(less) < 0.5 * yaw(normal), "{less:?} {normal:?}");
}

#[test]
fn the_motor_outputs_reach_the_pads() {
    let mut right = ON;
    (right[0], right[1], right[2]) = (2000, 1700, 1500);
    let normal = Flight::turn(ready(), OFF, ON, right);
    let moved = Flight::turn(saved(&["write motor_outputs 2 3 4 1"]), OFF, ON, right);
    // M1 on output 2, M2 on 3, M3 on 4, M4 on 1.
    assert_eq!(moved, [normal[3], normal[0], normal[1], normal[2]]);
    assert_ne!(moved, normal);
}

#[test]
fn the_sensor_setting_reaches_the_samples() {
    let setup = saved(&["write sensor +y -x +z"]);
    assert_eq!(setup.rotation.apply([1., 2., 3.]), [2., -1., 3.]);
}

#[cfg(feature = "motor-test")]
mod motor_test {
    use super::*;
    use firmware::motor_test::*;

    fn run(test: &mut MotorTest, now: &mut u64, channels: [u16; 6], us: u64) -> Option<[f32; 4]> {
        let mut last = None;
        for _ in 0..us / PERIOD {
            *now += PERIOD;
            let mut bytes = frame(channels).into_iter();
            test.read_radio(*now, || bytes.next());
            let sample = Sample {
                date_us: *now - PERIOD,
                gyro: [0.; 3],
                accel: [0., 0., 9.81],
            };
            last = test.tick(*now, Some(sample), false).motors;
        }
        last
    }

    #[test]
    fn uses_the_same_outputs() {
        let mut test = MotorTest::new(saved(&["write motor_outputs 2 3 4 1"])).unwrap();
        let mut now = 0;
        run(&mut test, &mut now, OFF, 1_100_000);
        let mut pads = Vec::new();
        for _ in 0..4 {
            run(&mut test, &mut now, ON, PAUSE_US);
            let motors = run(&mut test, &mut now, ON, RUN_US).unwrap();
            pads.push(motors.iter().position(|m| *m == THROTTLE).unwrap());
        }
        assert_eq!(pads, [1, 2, 3, 0]);
    }

    #[test]
    fn refuses_like_the_flight_image() {
        let mut test = MotorTest::new(loaded(&blank())).unwrap();
        let mut now = 0;
        for channels in [OFF, ON, OFF, ON] {
            run(&mut test, &mut now, channels, 1_100_000);
            assert!(!test.running());
        }
        test.set_arming(Ok(()));
        run(&mut test, &mut now, ON, 1_100_000);
        assert!(!test.running());
        run(&mut test, &mut now, OFF, 1_100_000);
        run(&mut test, &mut now, ON, PERIOD);
        assert!(test.running());
        test.set_arming(Err(Refusal::Directions));
        assert_eq!(test.arming(), Ok(()));
        run(&mut test, &mut now, OFF, PERIOD);
        test.set_arming(Err(Refusal::Directions));
        run(&mut test, &mut now, OFF, 1_100_000);
        run(&mut test, &mut now, ON, PAUSE_US);
        assert!(!test.running());
    }
}
