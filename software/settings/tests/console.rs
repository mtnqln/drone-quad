mod common;
use common::*;
use drivers::{
    arming::{Reason, State},
    radio::Radio,
};
use settings::{Board, Error, Reply, Settings, Values, TABLE};

fn new() -> (Settings, SimFlash) {
    let mut flash = SimFlash::default();
    (Settings::load(&mut flash), flash)
}

fn text(s: &mut Settings, flash: &mut SimFlash, line: &str) -> String {
    let mut out = String::new();
    s.run(line.as_bytes(), State::Disarmed, flash, &mut out)
        .unwrap();
    out
}

#[test]
fn a_normal_session() {
    let (mut s, mut flash) = new();
    let list = text(&mut s, &mut flash, "list");
    assert_eq!(list.lines().count(), TABLE.len() + 2);
    assert!(list.starts_with("roll = 1 normal\n"));
    assert!(list.contains("Nothing was saved yet"));
    assert!(text(&mut s, &mut flash, "read yaw").starts_with("yaw = 4 reversed\n"));
    assert!(text(&mut s, &mut flash, "  write  yaw 4   normal \r\n").starts_with("Changed."));
    assert_eq!(send(&mut s, &mut flash, "save"), Err(Error::NotConfirmed));
    send(&mut s, &mut flash, "confirm").unwrap();
    assert_eq!(s.arming_allowed(), Err(Error::NotSaved));
    assert_eq!(text(&mut s, &mut flash, "save"), "Saved.\n");
    assert_eq!(s.arming_allowed(), Ok(()));
    assert!(text(&mut s, &mut flash, "list").ends_with("Confirmed and saved.\n"));
    // No useless wear of the memory.
    let writes = flash.writes;
    assert_eq!(text(&mut s, &mut flash, "save"), "Already saved.\n");
    assert_eq!(flash.writes, writes);
    // Any change must be checked again. The same value is not a change.
    send(&mut s, &mut flash, "write yaw 4 normal").unwrap();
    assert_eq!(s.arming_allowed(), Ok(()));
    send(&mut s, &mut flash, "write max_tilt 20").unwrap();
    assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed));
}

#[test]
fn a_changed_feel_needs_confirm_and_save() {
    let mut flash = SimFlash::default();
    let mut s = Settings::load(&mut flash);
    send(&mut s, &mut flash, "confirm").unwrap();
    send(&mut s, &mut flash, "save").unwrap();
    assert_eq!(s.arming_allowed(), Ok(()));
    for word in ["normal", "lively", "calm"] {
        send(&mut s, &mut flash, &format!("write feel {word}")).unwrap();
        assert_eq!(s.values().mapping().feel.name(), word);
        assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed));
        send(&mut s, &mut flash, "confirm").unwrap();
        assert_eq!(s.arming_allowed(), Err(Error::NotSaved));
        send(&mut s, &mut flash, "save").unwrap();
        assert_eq!(s.arming_allowed(), Ok(()));
        assert_eq!(
            Settings::load(&mut flash).values().mapping().feel.name(),
            word
        );
    }
}

#[test]
fn custom_board_defaults_are_used_on_load_read_and_reset() {
    let custom = Values::defaults_for(Board {
        sensor: 0x892,
        motor_outputs: 0x4321,
        motor_directions: 0,
        radio: 1,
    })
    .unwrap();
    let mut flash = SimFlash::default();
    let mut s = Settings::load_with(&mut flash, custom);
    assert_eq!(*s.values(), custom);
    assert_eq!(*s.defaults(), custom);

    let list = text(&mut s, &mut flash, "list");
    assert!(list.contains("sensor = -x -y +z\n"), "{list}");
    assert!(list.contains("motor_outputs = 4 3 2 1\n"), "{list}");
    assert!(list.contains("radio = sbus\n"), "{list}");

    let read = text(&mut s, &mut flash, "read sensor");
    assert!(read.contains("Default: -x -y +z."), "{read}");

    send(&mut s, &mut flash, "write sensor +x +y +z").unwrap();
    send(&mut s, &mut flash, "reset").unwrap();
    assert_eq!(*s.values(), custom);
    assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed));
    send(&mut s, &mut flash, "confirm").unwrap();
    send(&mut s, &mut flash, "save").unwrap();
    assert_eq!(s.arming_allowed(), Ok(()));
    assert_eq!(*Settings::load_with(&mut flash, custom).values(), custom);
}

#[test]
fn reset_gives_the_defaults_and_must_be_confirmed() {
    let mut flash = SimFlash::default();
    save_tilt(&mut flash, 20);
    let mut s = Settings::load(&mut flash);
    let before = flash.slots;
    send(&mut s, &mut flash, "reset").unwrap();
    assert_eq!(*s.values(), Values::default());
    assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed));
    assert_eq!(flash.slots, before, "only save writes");
}

#[test]
fn channels_swap_in_one_line_or_not_at_all() {
    let (mut s, mut flash) = new();
    let error = text(&mut s, &mut flash, "write roll 3 normal");
    assert!(error.starts_with("Error: roll and throttle use the same channel."));
    send(&mut s, &mut flash, "write roll 3 normal, throttle 1").unwrap();
    assert_eq!(s.values().raw()[..4], [3, 2, 0x104, 1]);
    let before = *s.values();
    assert!(send(&mut s, &mut flash, "write max_tilt 20, pitch 99 normal").is_err());
    assert_eq!(*s.values(), before);
}

#[test]
fn wrong_lines_get_a_clear_error() {
    let (mut s, mut flash) = new();
    for (line, error) in [
        ("", "Unknown command."),
        ("hello", "Unknown command."),
        ("save now", "Unknown command."),
        ("read", "Unknown setting."),
        ("read pid", "Unknown setting."),
        ("write", "Unknown setting."),
        ("write max_tilt 20,", "Unknown setting."),
        ("write max_tilt", "max_tilt accepts 10 to 65."),
        ("write max_tilt 66", "max_tilt accepts 10 to 65."),
        ("write max_tilt 9", "max_tilt accepts 10 to 65."),
        ("write max_tilt +20", "max_tilt accepts 10 to 65."),
        ("write max_tilt 20 30", "max_tilt accepts 10 to 65."),
        ("write max_tilt 99999999999", "max_tilt accepts 10 to 65."),
        ("write arm 0", "arm accepts 1 to 14."),
        ("write arm 15", "arm accepts 1 to 14."),
        (
            "write roll 1",
            "roll accepts 1 to 14, then normal or reversed.",
        ),
        (
            "write roll 257 normal",
            "roll accepts 1 to 14, then normal or reversed.",
        ),
        (
            "write motor_outputs 1 2 2 4",
            "motor_outputs accepts 1 2 3 4 in any order, each one once.",
        ),
        (
            "write sensor +x +y -z",
            "sensor accepts a real chip position",
        ),
        ("write failsafe_high 1000", "A lost link would look like"),
        ("write arm 7, arm 8", "arm is twice in this line."),
        ("write radio crsf", "radio accepts ibus or sbus."),
        ("write radio 1", "radio accepts ibus or sbus."),
        ("write radio ibus sbus", "radio accepts ibus or sbus."),
        ("write feel fast", "feel accepts calm, normal or lively."),
        ("write feel 1", "feel accepts calm, normal or lively."),
        (
            "write feel calm lively",
            "feel accepts calm, normal or lively.",
        ),
    ] {
        let out = text(&mut s, &mut flash, line);
        assert!(out.starts_with(&format!("Error: {error}")), "{line}: {out}");
        assert_eq!(*s.values(), Values::default());
    }
    let bytes = s.apply(&[0xff, 0xfe], State::Disarmed, &mut flash);
    assert_eq!(bytes, Err(Error::Text));
}

#[test]
fn nothing_changes_while_armed() {
    let mut flash = SimFlash::default();
    save_tilt(&mut flash, 20);
    let mut s = Settings::load(&mut flash);
    let (values, slots) = (*s.values(), flash.slots);
    for line in [
        "write max_tilt 30",
        "write feel lively",
        "write radio sbus",
        "reset",
        "confirm",
        "save",
    ] {
        let result = s.apply(line.as_bytes(), State::Armed, &mut flash);
        assert_eq!(result, Err(Error::Armed));
    }
    assert_eq!((*s.values(), flash.slots), (values, slots));
    assert_eq!(s.arming_allowed(), Ok(()));
    assert_eq!(s.apply(b"list", State::Armed, &mut flash), Ok(Reply::List));
    let blocked = State::Blocked(Reason::SwitchNotOff);
    assert!(s.apply(b"write max_tilt 30", blocked, &mut flash).is_ok());
}

/// Random bytes and random mixes of real words: no panic, never a bad set of values,
/// no change while armed, and arming only with settings that a restart would give back.
#[test]
fn random_lines_never_break_the_rules() {
    let words = "read write write write list save save confirm confirm reset , , 0 1 2 3 4 5 9 14 20 65 66 940 2051 normal reversed calm lively +x -y +z ibus sbus";
    let words: Vec<&str> = words
        .split(' ')
        .chain(TABLE.iter().map(|s| s.name))
        .collect();
    let mut rng = Rng(2026);
    let (mut s, mut flash) = new();
    let (mut changes, mut saves) = (0, 0);
    for _ in 0..200_000 {
        let line: Vec<u8> = match rng.below(4) {
            0 => (0..rng.below(80)).map(|_| rng.below(256) as u8).collect(),
            1 => {
                let word = ["confirm", "save"][rng.below(2)];
                word.into()
            }
            2 => {
                let i = rng.below(TABLE.len());
                let raw = rng.below(0x1000) as u16;
                let shown = settings::Shown(TABLE[i].kind, raw % 70);
                format!("write {} {shown}", TABLE[i].name).into()
            }
            _ => {
                let picked: Vec<&str> = (0..rng.below(8))
                    .map(|_| words[rng.below(words.len())])
                    .collect();
                picked.join(" ").into()
            }
        };
        let armed = rng.below(4) == 0;
        let state = if armed { State::Armed } else { State::Disarmed };
        let (values, slots) = (*s.values(), flash.slots);
        let mut out = String::new();
        s.run(&line, state, &mut flash, &mut out).unwrap();
        assert!(out.ends_with('\n'));
        let changed = values != *s.values();
        let written = slots != flash.slots;
        assert!(!(armed && (changed || written)));
        changes += usize::from(changed);
        saves += usize::from(written);
        if changed {
            assert!(Values::new(s.values().raw()).is_ok());
            assert!(Radio::new(s.values().mapping()).is_some());
            assert!(s.values().rotation().is_some());
            assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed));
        }
        if s.arming_allowed().is_ok() {
            assert_eq!(Settings::load(&mut flash).values(), s.values());
        }
    }
    assert!(changes > 1000 && saves > 1000, "{changes} {saves}");
}
