use drivers::arming::{ReasonSet, REASONS};
use ui::state::{AlarmLevel, ArmingState, FlightMode, RadioLink, State, Sticks, VerdictKind};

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
    state.attitude_rad = Some([f32::NAN, f32::INFINITY, f32::NEG_INFINITY]);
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
