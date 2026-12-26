use drivers::arming::{ReasonSet, REASONS};
use std::borrow::Cow;
use ui::state::{
    Alarm, AlarmLevel, ArmingState, FlightMode, RadioLink, Stale, State, Sticks, VerdictKind,
};

#[test]
fn unknown_state_serializes_nulls_and_never_zero() {
    let state = State::unknown("Board serial", false);
    assert_eq!(state.verdict().kind, VerdictKind::Unknown);
    let json = state.to_json();
    assert!(json.contains("\"source_name\":\"Board serial\""), "{json}");
    assert!(json.contains("\"is_demo\":false"), "{json}");
    assert!(json.contains("\"time_us\":null"), "{json}");
    assert!(json.contains("\"arming\":null"), "{json}");
    assert!(json.contains("\"mode\":null"), "{json}");
    assert!(json.contains("\"arming_reasons\":null"), "{json}");
    assert!(json.contains("\"attitude_rad\":null"), "{json}");
    assert!(json.contains("\"sticks\":null"), "{json}");
    assert!(json.contains("\"radio\":null"), "{json}");
    assert!(json.contains("\"motors\":[null,null,null,null]"), "{json}");
    assert!(json.contains("\"imu_ok\":null"), "{json}");
    assert!(json.contains("\"gyro_rad_s\":null"), "{json}");
    assert!(json.contains("\"accel_m_s2\":null"), "{json}");
    assert!(json.contains("\"battery_v\":null"), "{json}");
    assert!(json.contains("\"altitude_m\":null"), "{json}");
    assert!(json.contains("\"loop_us\":null"), "{json}");
    assert!(json.contains("\"lost_imu\":null"), "{json}");
    assert!(json.contains("\"lost_radio\":null"), "{json}");
}

#[test]
fn non_finite_floats_serialize_as_null_not_zero() {
    let mut state = State::unknown("Test", false);
    state.attitude_rad = Some([Some(f32::NAN), Some(f32::INFINITY), Some(f32::NEG_INFINITY)]);
    state.motors = [Some(f32::NAN), Some(0.5), Some(f32::INFINITY), None];
    state.battery_v = Some(f32::NAN);
    state.sticks = Some(Sticks {
        roll: Some(f32::NAN),
        pitch: Some(0.25),
        yaw: Some(f32::INFINITY),
        throttle: Some(0.0),
        arm_switch: Some(false),
        assist_switch: None,
    });
    state.radio = Some(RadioLink {
        ok: Some(true),
        rssi_pct: Some(f32::NAN),
        age_ms: Some(f32::INFINITY),
    });

    let json = state.to_json();
    assert!(!json.contains("NaN"), "{json}");
    assert!(!json.contains("inf"), "{json}");
    assert!(json.contains("\"attitude_rad\":[null,null,null]"), "{json}");
    assert!(json.contains("\"motors\":[null,0.500,null,null]"), "{json}");
    assert!(json.contains("\"battery_v\":null"), "{json}");
    assert!(json.contains("\"rssi_pct\":null"), "{json}");
    assert!(json.contains("\"age_ms\":null"), "{json}");
}

#[test]
fn every_arming_reason_comes_verbatim_from_drivers_arming_reasons() {
    for info in &REASONS {
        let mut set = ReasonSet::EMPTY;
        set.add(info.reason);
        let mut state = State::unknown("Bench", false);
        state.arming = Some(ArmingState::Blocked);
        state.mode = Some(FlightMode::Idle);
        state.arming_reasons = Some(set);
        state.imu_ok = Some(true);

        let alarms = state.alarms();
        let found = alarms.iter().find(|a| a.code == info.code);
        let alarm = found.unwrap_or_else(|| panic!("missing alarm for {}", info.code));
        assert_eq!(alarm.what, info.sentence);
        assert_eq!(alarm.action, info.action);

        let json = state.to_json();
        assert!(json.contains(info.code), "missing code in json: {json}");
        assert!(
            json.contains(info.sentence),
            "missing sentence in json: {json}"
        );
        assert!(json.contains(info.action), "missing action in json: {json}");
    }
}

#[test]
fn arming_reasons_keep_priority_order_from_drivers_table() {
    let mut set = ReasonSet::EMPTY;
    set.add(drivers::arming::Reason::Throttle);
    set.add(drivers::arming::Reason::Imu);
    set.add(drivers::arming::Reason::Radio);

    let mut state = State::unknown("Bench", false);
    state.arming = Some(ArmingState::Disarmed);
    state.mode = Some(FlightMode::Idle);
    state.arming_reasons = Some(set);

    let codes: Vec<&str> = state.alarms().iter().map(|a| a.code).collect();
    let imu_pos = codes.iter().position(|c| *c == "imu").expect("imu");
    let radio_pos = codes.iter().position(|c| *c == "radio").expect("radio");
    let thr_pos = codes
        .iter()
        .position(|c| *c == "throttle")
        .expect("throttle");
    assert!(imu_pos < radio_pos && radio_pos < thr_pos, "{codes:?}");
}

#[test]
fn beginner_verdicts_cover_ready_flying_failsafe_fault_cannot_arm() {
    // Ready to fly
    let mut ready = State::unknown("Bench", false);
    ready.arming = Some(ArmingState::Disarmed);
    ready.mode = Some(FlightMode::Idle);
    ready.arming_reasons = Some(ReasonSet::EMPTY);
    ready.imu_ok = Some(true);
    ready.radio = Some(RadioLink {
        ok: Some(true),
        rssi_pct: Some(100.0),
        age_ms: Some(10.0),
    });
    assert_eq!(ready.verdict().kind, VerdictKind::Ready);
    assert!(ready.alarms().is_empty());

    // Flying
    let mut flying = ready.clone();
    flying.arming = Some(ArmingState::Armed);
    flying.mode = Some(FlightMode::Pilot);
    assert_eq!(flying.verdict().kind, VerdictKind::Flying);
    assert!(flying.alarms().is_empty());

    // Failsafe descent in flight
    let mut failsafe = flying.clone();
    failsafe.mode = Some(FlightMode::Descent);
    failsafe.radio = Some(RadioLink {
        ok: Some(false),
        rssi_pct: Some(0.0),
        age_ms: Some(600.0),
    });
    assert_eq!(failsafe.verdict().kind, VerdictKind::Failsafe);
    assert!(failsafe
        .alarms()
        .iter()
        .any(|a| a.level == AlarmLevel::Danger));

    // Sensor fault in flight
    let mut fault = flying.clone();
    fault.arming = Some(ArmingState::Blocked);
    fault.mode = Some(FlightMode::Stop);
    fault.imu_ok = Some(false);
    let mut rs = ReasonSet::EMPTY;
    rs.add(drivers::arming::Reason::Imu);
    fault.arming_reasons = Some(rs);
    assert_eq!(fault.verdict().kind, VerdictKind::Fault);
    assert!(fault.alarms().iter().any(|a| a.code == "imu"));

    // Cannot arm
    let mut cannot = ready;
    let mut rs = ReasonSet::EMPTY;
    rs.add(drivers::arming::Reason::Throttle);
    cannot.arming_reasons = Some(rs);
    assert_eq!(cannot.verdict().kind, VerdictKind::CannotArm);
    assert_eq!(cannot.alarms()[0].code, "throttle");
}

#[test]
fn json_escapes_special_characters_in_source_name() {
    let state = State::unknown("Port \"/dev/tty\" \\ \n\t", false);
    let json = state.to_json();
    assert!(
        json.contains("\"source_name\":\"Port \\\"/dev/tty\\\" \\\\ \\n\\t\""),
        "{json}"
    );
}

#[test]
fn partial_attitude_allows_unknown_yaw_alone() {
    let mut state = State::unknown("Bench", false);
    state.attitude_rad = Some([Some(0.25), Some(-0.15), None]);
    state.attitude_note = Some("Tilt from \"gravity\"\nstill".into());
    let json = state.to_json();
    assert!(
        json.contains("\"attitude_rad\":[0.2500,-0.1500,null]"),
        "{json}"
    );
    assert!(
        json.contains("\"attitude_note\":\"Tilt from \\\"gravity\\\"\\nstill\""),
        "{json}"
    );

    let empty = State::unknown("Bench", false);
    assert!(empty.to_json().contains("\"attitude_note\":null"));
}

#[test]
fn stale_serializes_and_forces_fault_verdict() {
    let clean = State::unknown("Bench", false);
    assert!(clean.to_json().contains("\"stale\":null"));

    let mut state = State::unknown("Bench", false);
    state.arming = Some(ArmingState::Armed);
    state.mode = Some(FlightMode::Pilot);
    state.stale = Some(Stale {
        title: Cow::Borrowed("OLD DATA"),
        detail: Cow::Borrowed("No line for 1 s"),
        action: Cow::Borrowed("Check the cable."),
    });
    assert_eq!(state.verdict().kind, VerdictKind::Fault);
    assert_eq!(state.verdict().label, "NO LIVE DATA");
    let json = state.to_json();
    assert!(
        json.contains(
            "\"stale\":{\"title\":\"OLD DATA\",\"detail\":\"No line for 1 s\",\"action\":\"Check the cable.\"}"
        ),
        "{json}"
    );
}

#[test]
fn source_alarms_order_danger_first_warn_last_and_deduplicate() {
    let mut state = State::unknown("Bench", false);
    state.arming = Some(ArmingState::Armed);
    state.mode = Some(FlightMode::Pilot);
    state.imu_ok = Some(false);
    state.source_alarms = vec![
        Alarm {
            level: AlarmLevel::Warn,
            code: "custom-warn",
            what: Cow::Borrowed("Minor warning"),
            action: Cow::Borrowed("Inspect later."),
        },
        Alarm {
            level: AlarmLevel::Danger,
            code: "first-danger",
            what: Cow::Borrowed("First danger alarm"),
            action: Cow::Borrowed("Stop now."),
        },
        Alarm {
            level: AlarmLevel::Danger,
            code: "first-danger",
            what: Cow::Borrowed("Duplicate"),
            action: Cow::Borrowed("Ignored."),
        },
        Alarm {
            level: AlarmLevel::Danger,
            code: "second-danger",
            what: Cow::Borrowed("Second danger alarm"),
            action: Cow::Borrowed("Check wiring."),
        },
    ];

    let alarms = state.alarms();
    let codes: Vec<&str> = alarms.iter().map(|a| a.code).collect();
    assert_eq!(
        codes,
        vec!["first-danger", "second-danger", "imu", "custom-warn"]
    );
    assert_eq!(state.verdict().kind, VerdictKind::Fault);
    assert_eq!(state.verdict().summary, "First danger alarm");

    // Radio danger alarm from source prevents duplicate derived "radio" alarm.
    let mut radio_state = State::unknown("Bench", false);
    radio_state.radio = Some(RadioLink {
        ok: Some(false),
        rssi_pct: None,
        age_ms: None,
    });
    radio_state.source_alarms.push(Alarm {
        level: AlarmLevel::Danger,
        code: "radio-link",
        what: Cow::Borrowed("Radio: LOST"),
        action: Cow::Borrowed("Switch transmitter on."),
    });
    let rcodes: Vec<&str> = radio_state.alarms().iter().map(|a| a.code).collect();
    assert_eq!(rcodes, vec!["radio-link"]);
}

#[test]
fn unknown_mode_supports_ready_and_armed_verdicts() {
    let mut ready = State::unknown("Bench", false);
    ready.arming = Some(ArmingState::Disarmed);
    ready.mode = None;
    ready.arming_reasons = Some(ReasonSet::EMPTY);
    ready.imu_ok = Some(true);
    ready.radio = Some(RadioLink {
        ok: Some(true),
        rssi_pct: None,
        age_ms: None,
    });
    assert_eq!(ready.verdict().kind, VerdictKind::Ready);

    let mut armed = ready;
    armed.arming = Some(ArmingState::Armed);
    assert_eq!(armed.verdict().kind, VerdictKind::Flying);
    assert_eq!(armed.verdict().label, "ARMED");
}

#[test]
fn extra_details_serialize_as_label_value_pairs() {
    let empty = State::unknown("Bench", false);
    assert!(empty.to_json().contains("\"extra_details\":[]"));

    let mut state = State::unknown("Bench", false);
    state.extra_details = vec![
        (Cow::Borrowed("Crystal"), Cow::Borrowed("8 MHz")),
        (Cow::Borrowed("Sensor"), Cow::Owned("Type \"A\"".into())),
    ];
    let json = state.to_json();
    assert!(
        json.contains(
            "\"extra_details\":[{\"label\":\"Crystal\",\"value\":\"8 MHz\"},{\"label\":\"Sensor\",\"value\":\"Type \\\"A\\\"\"}]"
        ),
        "{json}"
    );
}

#[test]
fn screen_starts_with_no_data_and_never_good() {
    let state = State::unknown("Bench", false);
    let screen = state.screen();
    assert_eq!(screen.level, "unknown");
    assert_eq!(screen.word, "No data");
    assert!(screen.no_data);
    assert!(!screen.alarm);
    assert!(screen.action.contains("Do not fly"), "{}", screen.action);
    let json = state.to_json();
    assert!(
        json.contains(
            "\"screen\":{\"level\":\"unknown\",\"word\":\"No data\",\"action\":\"Check the cable, then reload the page. Do not fly.\",\"no_data\":true,\"alarm\":false}"
        ),
        "{json}"
    );

    // Stale data is never shown as live, even when old values are still present.
    let mut stale = State::unknown("Bench", false);
    stale.battery_v = Some(12.4);
    stale.arming = Some(ArmingState::Armed);
    stale.stale = Some(Stale {
        title: Cow::Borrowed("OLD DATA"),
        detail: Cow::Borrowed("No line for 1 s"),
        action: Cow::Borrowed("Check the cable."),
    });
    let screen = stale.screen();
    assert_eq!(screen.level, "unknown");
    assert_eq!(screen.word, "No data");
    assert_eq!(screen.action, "Check the cable.");
    assert!(screen.no_data);
}

#[test]
fn screen_shows_one_word_one_action_and_test_only() {
    let mut ready = State::unknown("Bench", false);
    ready.time_us = Some(1000);
    ready.arming = Some(ArmingState::Disarmed);
    ready.mode = Some(FlightMode::Idle);
    ready.arming_reasons = Some(ReasonSet::EMPTY);
    ready.imu_ok = Some(true);
    ready.radio = Some(RadioLink {
        ok: Some(true),
        rssi_pct: Some(95.0),
        age_ms: Some(10.0),
    });
    let screen = ready.screen();
    assert_eq!(screen.level, "good");
    assert_eq!(screen.word, "Ready to fly");
    assert!(screen.action.contains("arm switch"));

    let mut test_only = ready.clone();
    test_only.no_motors = true;
    let screen = test_only.screen();
    assert!(screen.word.contains("TEST ONLY"), "{}", screen.word);
    assert!(screen.action.contains("cannot turn a motor"));

    let mut flying = ready.clone();
    flying.arming = Some(ArmingState::Armed);
    flying.mode = Some(FlightMode::Pilot);
    let screen = flying.screen();
    assert_eq!(screen.level, "good");
    assert_eq!(screen.word, "Flying");
    assert!(screen.action.contains("Keep clear of people"));

    flying.no_motors = true;
    let screen = flying.screen();
    assert!(screen.word.contains("TEST ONLY"), "{}", screen.word);
}

#[test]
fn folded_warning_becomes_main_and_danger_alarm_replaces_it() {
    let mut state = State::unknown("Bench", false);
    state.time_us = Some(1);
    state.arming = Some(ArmingState::Disarmed);
    state.mode = Some(FlightMode::Idle);
    state.arming_reasons = Some(ReasonSet::EMPTY);
    state.imu_ok = Some(true);
    state.radio = Some(RadioLink {
        ok: Some(true),
        rssi_pct: Some(95.0),
        age_ms: Some(10.0),
    });
    state.source_alarms.push(Alarm {
        level: AlarmLevel::Warn,
        code: "folded-warning",
        what: Cow::Borrowed("A folded detail needs attention."),
        action: Cow::Borrowed("Fix the folded detail."),
    });
    let screen = state.screen();
    assert_eq!(screen.level, "warning");
    assert_eq!(screen.word, "A folded detail needs attention.");
    assert_eq!(screen.action, "Fix the folded detail.");
    assert!(!screen.alarm);

    state.source_alarms.push(Alarm {
        level: AlarmLevel::Danger,
        code: "urgent-alarm",
        what: Cow::Borrowed("Stop now."),
        action: Cow::Borrowed("Unplug the battery."),
    });
    let screen = state.screen();
    assert_eq!(screen.level, "stop");
    assert_eq!(screen.word, "Stop now.");
    assert_eq!(screen.action, "Unplug the battery.");
    assert!(screen.alarm);
}

#[test]
fn ui_sources_contain_no_board_names() {
    let banned = [
        "ares",
        "crossfire",
        "f103",
        "stm32",
        "geprc",
        "f405",
        "boards/",
    ];
    let src_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    for entry in std::fs::read_dir(&src_dir).expect("read ui/src") {
        let path = entry.expect("entry").path();
        if path.is_file() {
            let text = std::fs::read_to_string(&path)
                .expect("read file")
                .to_ascii_lowercase();
            for word in banned {
                assert!(
                    !text.contains(word),
                    "{} must stay generic, found {word:?}",
                    path.display()
                );
            }
        }
    }
}

#[test]
fn the_page_uses_the_shared_age_limit() {
    let line = format!("const STALE_MS = {};", ui::state::STALE_MS);
    assert!(ui::server::page_html().contains(&line), "{line}");
}

#[test]
fn a_silent_source_keeps_only_the_motors_alarm() {
    let mut state = State::unknown("Board", false);
    state.arming = Some(ArmingState::Disarmed);
    state.mode = Some(FlightMode::Idle);
    state.arming_reasons = Some(ReasonSet::EMPTY);
    state.imu_ok = Some(true);
    state.battery_v = Some(11.1);
    state.radio = Some(RadioLink {
        ok: Some(true),
        ..RadioLink::default()
    });
    assert_eq!(state.screen().word, "Ready to fly");

    let silent = state.silent();
    let screen = silent.screen();
    assert_eq!((screen.level, &*screen.word), ("unknown", "No data"));
    assert!(screen.no_data && !screen.alarm && !screen.action.is_empty());
    assert_eq!(silent.battery_v, None);
    assert_eq!(silent.arming, None);
    assert_eq!(silent.source_name, "Board");

    // The motors alarm stays, also behind another alarm. The others go.
    for code in ["other", "motors-image"] {
        state.source_alarms.push(Alarm {
            level: AlarmLevel::Danger,
            code,
            what: Cow::Borrowed(code),
            action: Cow::Borrowed("Remove the propellers."),
        });
    }
    let silent = state.silent();
    let screen = silent.screen();
    assert_eq!((screen.level, &*screen.word), ("stop", "motors-image"));
    assert_eq!(screen.action, "Remove the propellers.");
    assert!(screen.no_data && screen.alarm);
    assert_eq!(silent.alarms().len(), 1);
    assert_eq!(silent.silent(), silent);

    // The words of the source about its silence stay.
    state.source_alarms.clear();
    state.stale = Some(Stale {
        title: Cow::Borrowed("Unplugged"),
        detail: Cow::Borrowed("The port is gone."),
        action: Cow::Borrowed("Plug the cable in."),
    });
    assert_eq!(state.silent().screen().action, "Plug the cable in.");
}
