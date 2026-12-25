mod common;
use common::Rng;
use drivers::radio::{Feel, Mapping, Protocol, Radio};
use settings::{Board, Error, Kind, Shown, Values, COUNT, TABLE};

fn at(name: &str) -> usize {
    TABLE.iter().position(|s| s.name == name).unwrap()
}

fn with(changes: &[(&str, u16)]) -> Result<Values, Error> {
    let mut raw = Values::default().raw();
    for (name, v) in changes {
        raw[at(name)] = *v;
    }
    Values::new(raw)
}

/// Every field, because `Mapping` has no comparison.
fn fields(m: Mapping) -> impl PartialEq + std::fmt::Debug {
    let f = m.failsafe;
    (
        [m.roll, m.pitch, m.yaw].map(|a| (a.channel, a.reversed)),
        [m.throttle, m.arm, m.assist, f.channel],
        (
            [m.max_tilt, m.max_yaw_rate],
            m.feel.name(),
            m.protocol,
            [m.deadband, m.switch_on, f.low, f.high],
        ),
    )
}

#[test]
fn defaults_equal_the_drivers_and_identity_rotation() {
    let v = Values::default();
    assert_eq!(fields(v.mapping()), fields(Mapping::ASSUMED));
    let axes = [1., 2., 3.];
    assert_eq!(v.rotation().unwrap().apply(axes), axes);
    assert_eq!(v.motor_outputs(), [0, 1, 2, 3]);
    assert_eq!(v.motors_reversed(), [false; 4]);
    assert!(Values::new(v.raw()).is_ok());
}

#[test]
fn board_defaults_override_hardware_fields_and_reject_bad_values() {
    let board = Board {
        sensor: 0x892,
        motor_outputs: 0x4321,
        motor_directions: 0,
        radio: 1,
    };
    let v = Values::defaults_for(board).unwrap();
    assert_eq!(v.rotation().unwrap().apply([1., 2., 3.]), [-1., -2., 3.]);
    assert_eq!(v.motor_outputs(), [3, 2, 1, 0]);
    assert_eq!(v.motors_reversed(), [false; 4]);
    assert_eq!(v.mapping().protocol, Protocol::Sbus);

    for bad in [
        Board {
            sensor: 0x002,
            ..Board::GENERIC
        },
        Board {
            motor_outputs: 0x1123,
            ..Board::GENERIC
        },
        Board {
            motor_directions: 16,
            ..Board::GENERIC
        },
        Board {
            radio: 2,
            ..Board::GENERIC
        },
    ] {
        assert!(matches!(Values::defaults_for(bad), Err(Error::Value(_))));
    }
}

#[test]
fn the_table_is_short_and_complete() {
    // 15 until issue 203 asked for the `radio` setting.
    const { assert!(COUNT <= 16) };
    for (i, s) in TABLE.iter().enumerate() {
        assert_eq!(at(s.name), i, "name used twice");
        assert!(!s.unit.is_empty() && s.help.ends_with('.'));
        assert_eq!(s.help.matches(". ").count(), 0, "one sentence");
    }
}

/// All 65536 raw values of every setting: the limits hold and the text form reads back.
#[test]
fn every_limit_is_exact() {
    for s in &TABLE {
        let accepted: Vec<u16> = (0..=u16::MAX).filter(|v| s.kind.accepts(*v)).collect();
        let count = match s.kind {
            Kind::Channel => 14,
            Kind::Stick => 28,
            Kind::Number { min, max } => {
                assert_eq!((accepted[0], *accepted.last().unwrap()), (min, max));
                usize::from(max - min) + 1
            }
            Kind::Rotation | Kind::Outputs => 24,
            Kind::Directions => 16,
            Kind::Feel => 3,
            Kind::Radio => 2,
        };
        assert_eq!(accepted.len(), count, "{}", s.name);
        for v in accepted {
            let text = Shown(s.kind, v).to_string();
            assert_eq!(s.kind.parse(text.split(' ')), Some(v), "{text}");
        }
    }
    // The upper limits of the kernel, through the radio driver.
    for (name, max) in [("max_tilt", 65), ("max_yaw_rate", 450)] {
        assert!(Radio::new(with(&[(name, max)]).unwrap().mapping()).is_some());
        assert_eq!(
            with(&[(name, max + 1)]),
            Err(Error::Value(&TABLE[at(name)]))
        );
    }
}

#[test]
fn feel_is_calm_by_default_and_all_three_share_the_limits() {
    let default = Values::default();
    assert_eq!(default.mapping().feel, Feel::Calm);
    assert_eq!(
        Shown(Kind::Feel, default.raw()[at("feel")]).to_string(),
        "calm"
    );
    for (raw, word, feel) in [
        (0, "calm", Feel::Calm),
        (1, "normal", Feel::Normal),
        (2, "lively", Feel::Lively),
    ] {
        let v = with(&[("feel", raw), ("max_tilt", 65), ("max_yaw_rate", 450)]).unwrap();
        let m = v.mapping();
        assert_eq!((m.feel, m.max_tilt, m.max_yaw_rate), (feel, 0.65, 4.5));
        assert_eq!(Shown(Kind::Feel, raw).to_string(), word);
        assert!(Radio::new(m).is_some());
    }
    assert_eq!(with(&[("feel", 3)]), Err(Error::Value(&TABLE[at("feel")])));
}

#[test]
fn the_receiver_is_ibus_by_default() {
    assert_eq!(Values::default().mapping().protocol, Protocol::Ibus);
    for (raw, word, protocol) in [(0, "ibus", Protocol::Ibus), (1, "sbus", Protocol::Sbus)] {
        let m = with(&[("radio", raw)]).unwrap().mapping();
        assert_eq!(m.protocol, protocol);
        assert_eq!(Shown(Kind::Radio, raw).to_string(), word);
        // Nothing else changes: same limits, same failsafe values.
        let same = Mapping {
            protocol: Protocol::Ibus,
            ..m
        };
        assert_eq!(fields(same), fields(Mapping::ASSUMED));
        assert!(Radio::new(m).is_some());
    }
    assert_eq!(
        with(&[("radio", 2)]),
        Err(Error::Value(&TABLE[at("radio")]))
    );
}

#[test]
fn two_functions_never_share_a_channel() {
    let used = ["roll", "pitch", "yaw", "throttle", "arm", "assist"];
    for (i, a) in used.iter().enumerate() {
        for b in &used[i + 1..] {
            let error = with(&[(a, 9), (b, 9)]);
            assert_eq!(error, Err(Error::SameChannel(&TABLE[at(a)], &TABLE[at(b)])));
        }
    }
    // The direction does not hide it.
    assert!(with(&[("roll", 0x102)]).is_err());
}

#[test]
fn failsafe_values_never_look_like_a_stick() {
    let failsafe = |channel, low, high| {
        with(&[
            ("failsafe_channel", channel),
            ("failsafe_low", low),
            ("failsafe_high", high),
        ])
    };
    assert!(failsafe(3, 0, 949).is_ok());
    assert_eq!(failsafe(3, 0, 950), Err(Error::FailsafeInSticks));
    assert_eq!(failsafe(3, 2050, 4095), Err(Error::FailsafeInSticks));
    assert!(failsafe(3, 2051, 4095).is_ok());
    assert!(failsafe(7, 1000, 1200).is_ok());
    assert_eq!(failsafe(7, 1201, 1200), Err(Error::FailsafeOrder));
}

/// Our checks and the ones of `Radio::new` must agree on every combination.
#[test]
fn accepted_radio_settings_are_accepted_by_the_driver() {
    let mut rng = Rng(91);
    let mut accepted = 0;
    for _ in 0..200_000 {
        let mut m = Mapping::ASSUMED;
        let mut raw = Values::default().raw();
        let channel = [0; 7].map(|_| rng.below(8));
        for (i, c) in channel.into_iter().enumerate() {
            raw[i] = c as u16 + 1;
        }
        m.roll.channel = channel[0];
        m.pitch.channel = channel[1];
        m.yaw.channel = channel[2];
        (m.throttle, m.arm, m.assist) = (channel[3], channel[4], channel[5]);
        let edges = [0, 949, 950, 951, 2049, 2050, 2051, 4095];
        let [low, high] = [0; 2].map(|_| edges[rng.below(8)]);
        m.failsafe = drivers::radio::Signature {
            channel: channel[6],
            low,
            high,
        };
        (raw[7], raw[8]) = (low, high);
        let ours = Values::new(raw);
        assert_eq!(ours.is_ok(), Radio::new(m).is_some(), "{raw:?}");
        accepted += usize::from(ours.is_ok());
    }
    assert!(accepted > 100);
}

#[test]
fn motors_are_wired_once_and_the_sensor_is_a_real_position() {
    let v = with(&[("motor_outputs", 0x4213), ("motor_directions", 0b0101)]).unwrap();
    assert_eq!(v.motor_outputs(), [3, 1, 0, 2]);
    assert_eq!(v.motors_reversed(), [true, false, true, false]);
    for (name, bad) in [
        ("motor_outputs", 0x1134),
        ("motor_outputs", 0x0123),
        ("motor_outputs", 0x2345),
        // The same axis twice, a mirror, an axis that does not exist.
        ("sensor", 0x002),
        ("sensor", 0x812),
        ("sensor", 0x013),
        ("sensor", 0x1012),
    ] {
        assert_eq!(with(&[(name, bad)]), Err(Error::Value(&TABLE[at(name)])));
    }
}
