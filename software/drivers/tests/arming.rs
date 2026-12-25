use controle::guard::{Mode, Request};
use drivers::arming::{
    accel_level, accel_level_raw, angles_level, Gate, Reason, ReasonSet, State, MAX_ARM_TILT,
    RADIO_AGE_US, RADIO_US, REASONS,
};

const STEP: u64 = 2500;
fn radio(enabled: bool, throttle: f32) -> Option<Request> {
    Some(Request {
        age_us: 0,
        enabled,
        axes: [0.; 3],
        throttle,
    })
}
struct Bench {
    gate: Gate,
    t: u64,
    kernel: Mode,
    imu: bool,
    tilt: bool,
    assist: bool,
}
impl Bench {
    fn new() -> Self {
        Self {
            gate: Gate::default(),
            t: 0,
            kernel: Mode::Idle,
            imu: true,
            tilt: true,
            assist: false,
        }
    }
    /// One loop. The fake kernel gives 0.3 as soon as it receives an enabled request.
    fn step(&mut self, r: Option<Request>) -> Option<[f32; 4]> {
        self.t += STEP;
        let seen = self
            .gate
            .update(self.t, r, self.imu, self.tilt, self.assist);
        let on = seen.is_some_and(|r| r.enabled);
        if seen.is_some() && matches!(self.kernel, Mode::Idle | Mode::Pilot) {
            self.kernel = if on { Mode::Pilot } else { Mode::Idle };
        }
        let motors = if matches!(self.kernel, Mode::Pilot | Mode::Descent) {
            [0.3; 4]
        } else {
            [0.; 4]
        };
        self.gate.motors(self.kernel, motors)
    }
    fn wait(&mut self, r: Option<Request>, us: u64) {
        for _ in 0..us / STEP {
            assert_eq!(self.step(r), None);
        }
    }
    fn armed() -> Self {
        let mut b = Self::new();
        b.wait(radio(false, 0.), RADIO_US + STEP);
        assert_eq!(b.step(radio(true, 0.)), Some([0.3; 4]));
        assert_eq!(b.gate.state(), State::Armed);
        b
    }
}

#[test]
fn normal_arming_and_immediate_stop() {
    let mut b = Bench::armed();
    for _ in 0..1000 {
        assert_eq!(b.step(radio(true, 0.6)), Some([0.3; 4]));
    }
    assert_eq!(b.step(radio(false, 0.6)), None);
    assert_eq!(b.gate.state(), State::Disarmed);
    // A second start at once is allowed, the radio was good the whole time.
    assert_eq!(b.step(radio(true, 0.)), Some([0.3; 4]));
}

#[test]
fn a_switch_already_on_at_power_up_never_arms() {
    let mut b = Bench::new();
    b.wait(radio(true, 0.), 5_000_000);
    assert_eq!(b.gate.state(), State::Blocked(Reason::SwitchNotOff));
    b.step(radio(false, 0.));
    assert_eq!(b.gate.state(), State::Disarmed);
}

#[test]
fn each_missing_condition_blocks_until_the_switch_is_off() {
    for reason in [
        Reason::Imu,
        Reason::Tilt,
        Reason::Radio,
        Reason::Throttle,
        Reason::Kernel,
    ] {
        let mut b = Bench::new();
        let wait = if reason == Reason::Radio {
            RADIO_US - 2 * STEP
        } else {
            RADIO_US
        };
        b.wait(radio(false, 0.), wait);
        b.imu = reason != Reason::Imu;
        b.tilt = reason != Reason::Tilt;
        if reason == Reason::Kernel {
            b.kernel = Mode::Stop;
            b.step(radio(false, 0.));
        }
        let throttle = if reason == Reason::Throttle {
            0.051
        } else {
            0.05
        };
        assert_eq!(b.step(radio(true, throttle)), None);
        assert_eq!(b.gate.state(), State::Blocked(reason));
        // The condition comes back, the switch stays on: still no motor.
        b.imu = true;
        b.tilt = true;
        b.kernel = Mode::Idle;
        b.wait(radio(true, 0.), 3_000_000);
        assert_eq!(b.gate.state(), State::Blocked(reason));
        b.step(radio(false, 0.));
        assert!(b.step(radio(true, 0.05)).is_some(), "{reason:?}");
    }
}

#[test]
fn not_a_number_throttle_does_not_arm() {
    let mut b = Bench::new();
    b.wait(radio(false, 0.), RADIO_US + STEP);
    assert_eq!(b.step(radio(true, f32::NAN)), None);
    assert_eq!(b.gate.state(), State::Blocked(Reason::Throttle));
}

#[test]
fn the_radio_time_starts_again_after_a_gap() {
    for gap in [
        None,
        radio(false, 0.).map(|r| Request {
            age_us: RADIO_AGE_US + 1,
            ..r
        }),
    ] {
        let mut b = Bench::new();
        b.wait(radio(false, 0.), RADIO_US);
        b.wait(gap, STEP);
        b.wait(radio(false, 0.), RADIO_US - STEP);
        b.step(radio(true, 0.));
        assert_eq!(b.gate.state(), State::Blocked(Reason::Radio));
    }
}

#[test]
fn an_old_frame_neither_arms_nor_unlocks() {
    let old = |enabled| {
        radio(enabled, 0.).map(|r| Request {
            age_us: RADIO_AGE_US + 1,
            ..r
        })
    };
    let mut b = Bench::new();
    b.wait(old(false), STEP);
    assert_eq!(b.gate.state(), State::Blocked(Reason::SwitchNotOff));
    b.wait(radio(false, 0.), RADIO_US + STEP);
    b.wait(old(true), STEP);
    assert_eq!(b.gate.state(), State::Disarmed);
}

#[test]
fn faults_in_flight_stay_until_the_switch_is_off() {
    for (kernel, reason) in [
        (Mode::Stop, Reason::KernelStop),
        (Mode::Cut, Reason::RadioLost),
        (Mode::Idle, Reason::KernelStop),
    ] {
        let mut b = Bench::armed();
        // The kernel changes its mind after the request.
        assert!(
            b.gate
                .update(b.t + STEP, radio(true, 0.5), true, true, false)
                .unwrap()
                .enabled
        );
        assert_eq!(b.gate.motors(kernel, [0.3; 4]), None);
        assert_eq!(b.gate.state(), State::Blocked(reason));
        b.t += STEP;
        b.wait(radio(true, 0.), 2_000_000);
        b.step(radio(false, 0.));
        assert_eq!(b.gate.state(), State::Disarmed);
    }
    let mut b = Bench::armed();
    b.imu = false;
    assert_eq!(b.step(radio(true, 0.5)), None);
    b.imu = true;
    b.wait(radio(true, 0.), 2_000_000);
    assert_eq!(b.gate.state(), State::Blocked(Reason::Imu));
}

#[test]
fn radio_loss_in_flight_is_left_to_the_kernel() {
    let mut b = Bench::armed();
    b.kernel = Mode::Descent;
    for _ in 0..400 {
        assert_eq!(b.step(None), Some([0.3; 4]));
    }
    b.kernel = Mode::Pilot;
    assert_eq!(b.step(radio(true, 0.5)), Some([0.3; 4]));
}

#[test]
fn bad_motor_values_are_a_fault() {
    for bad in [f32::NAN, f32::INFINITY, -0.01, 1.01] {
        let mut b = Bench::armed();
        b.gate
            .update(b.t + STEP, radio(true, 0.5), true, true, false);
        assert_eq!(b.gate.motors(Mode::Pilot, [0.3, 0.3, bad, 0.3]), None);
        assert_eq!(b.gate.state(), State::Blocked(Reason::Motors));
    }
}

#[test]
fn the_kernel_never_sees_an_enabled_request_before_arming() {
    let mut g = Gate::default();
    for i in 0..2000 {
        let r = g
            .update(i * STEP, radio(true, 0.), true, true, false)
            .unwrap();
        assert!(!r.enabled);
        g.motors(Mode::Idle, [0.; 4]);
    }
    assert!(g.update(0, None, true, true, false).is_none());
}

#[test]
fn the_assist_switch_must_be_off_to_start() {
    let mut b = Bench::new();
    b.wait(radio(false, 0.), RADIO_US + STEP);
    b.assist = true;
    assert_eq!(b.step(radio(true, 0.)), None);
    assert_eq!(b.gate.state(), State::Blocked(Reason::Assist));
    // The assist goes off, but the start needs a new off and on.
    b.assist = false;
    b.wait(radio(true, 0.), RADIO_US);
    b.wait(radio(false, 0.), STEP);
    assert_eq!(b.step(radio(true, 0.)), Some([0.3; 4]));
    // Once started, the switch is free.
    b.assist = true;
    assert_eq!(b.step(radio(true, 0.5)), Some([0.3; 4]));
}

#[test]
fn every_reason_has_unique_code_sentence_and_action() {
    assert!(!REASONS.is_empty());
    let mut seen_codes = std::collections::HashSet::new();
    let mut seen_reasons = std::collections::HashSet::new();
    for (idx, info) in REASONS.iter().enumerate() {
        assert!(!info.code.is_empty(), "empty code at {idx}");
        assert!(
            info.code
                .bytes()
                .all(|b| b.is_ascii_lowercase() || b == b'-'),
            "bad code format: {}",
            info.code
        );
        assert!(
            seen_codes.insert(info.code),
            "duplicate code: {}",
            info.code
        );
        assert!(
            seen_reasons.insert(info.reason as u8),
            "duplicate reason: {:?}",
            info.reason
        );
        assert!(
            !info.sentence.trim().is_empty(),
            "missing sentence for {:?}",
            info.reason
        );
        assert!(
            !info.action.trim().is_empty(),
            "missing action for {:?}",
            info.reason
        );
        assert_eq!(info.reason.info(), info);
        assert_eq!(info.reason.code(), info.code);
        assert_eq!(info.reason.sentence(), info.sentence);
        assert_eq!(info.reason.action(), info.action);
        assert_eq!(Reason::from_code(info.code), Some(info.reason));
    }
    assert_eq!(Reason::from_code(""), None);
    assert_eq!(Reason::from_code("armed"), None);
    assert_eq!(Reason::from_code("unknown-code"), None);

    // ReasonSet iterates in priority order regardless of insertion order.
    let mut set = ReasonSet::EMPTY;
    for info in REASONS.iter().rev() {
        set.add(info.reason);
    }
    let collected: Vec<Reason> = set.iter().collect();
    let expected: Vec<Reason> = REASONS.iter().map(|r| r.reason).collect();
    assert_eq!(collected, expected);
    assert_eq!(set.first(), Some(REASONS[0].reason));
}

#[test]
fn tilt_check_boundaries_and_invalid_inputs() {
    assert!(angles_level([0., 0., 0.]));
    assert!(angles_level([MAX_ARM_TILT, -MAX_ARM_TILT, 3.0]));
    assert!(!angles_level([MAX_ARM_TILT + 0.01, 0., 0.]));
    assert!(!angles_level([0., -(MAX_ARM_TILT + 0.01), 0.]));
    assert!(!angles_level([f32::NAN, 0., 0.]));
    assert!(!angles_level([0., f32::INFINITY, 0.]));

    assert!(accel_level([0., 0., 9.81]));
    let (s_ok, c_ok) = (MAX_ARM_TILT - 0.01).sin_cos();
    assert!(accel_level([0., 9.81 * s_ok, 9.81 * c_ok]));
    assert!(accel_level([-9.81 * s_ok, 0., 9.81 * c_ok]));
    let (s_bad, c_bad) = (MAX_ARM_TILT + 0.01).sin_cos();
    assert!(!accel_level([0., 9.81 * s_bad, 9.81 * c_bad]));
    assert!(!accel_level([9.81 * s_bad, 0., 9.81 * c_bad]));
    // Upside down, freefall, NaN/Inf.
    assert!(!accel_level([0., 0., -9.81]));
    assert!(!accel_level([0., 0., 0.]));
    assert!(!accel_level([f32::NAN, 0., 9.81]));
    assert!(!accel_level([0., 0., f32::INFINITY]));
}

#[test]
fn tilt_is_checked_on_second_arming_but_not_in_flight() {
    let mut b = Bench::armed();
    // Tilting in flight never cuts the motors.
    b.tilt = false;
    for _ in 0..400 {
        assert_eq!(b.step(radio(true, 0.5)), Some([0.3; 4]));
    }
    // Land on a slope and disarm.
    assert_eq!(b.step(radio(false, 0.)), None);
    assert_eq!(b.gate.state(), State::Disarmed);
    // Second arming attempt while still tilted: must be refused with Reason::Tilt.
    assert_eq!(b.step(radio(true, 0.)), None);
    assert_eq!(b.gate.state(), State::Blocked(Reason::Tilt));
    // Returning to level while switch stays on remains blocked.
    b.tilt = true;
    assert_eq!(b.step(radio(true, 0.)), None);
    assert_eq!(b.gate.state(), State::Blocked(Reason::Tilt));
    // Cycling switch off then on while level arms cleanly.
    assert_eq!(b.step(radio(false, 0.)), None);
    assert_eq!(b.step(radio(true, 0.)), Some([0.3; 4]));
    assert_eq!(b.gate.state(), State::Armed);
}

#[test]
fn gate_reports_all_active_reasons_most_important_first() {
    let mut b = Bench::new();
    // Before radio is steady, tilted, throttle high, assist on, switch not seen off.
    let set = b.gate.reasons(STEP, radio(true, 0.5), false, false, true);
    let list: Vec<Reason> = set.iter().collect();
    assert_eq!(
        list,
        vec![
            Reason::Imu,
            Reason::Tilt,
            Reason::Radio,
            Reason::SwitchNotOff,
            Reason::Throttle,
            Reason::Assist,
            Reason::Kernel,
        ]
    );
    // Once all clear and disarmed, reasons is empty.
    b.wait(radio(false, 0.), RADIO_US + STEP);
    let clear = b
        .gate
        .reasons(b.t + STEP, radio(false, 0.), true, true, false);
    assert!(clear.is_empty());
}

#[test]
fn the_raw_level_rule_is_the_same_as_in_si_units() {
    for angle in -180i32..=180 {
        let (s, c) = (angle as f32).to_radians().sin_cos();
        for g in [2048., 8192., 32000.] {
            for v in [[g * s, 0., g * c], [0., g * s, g * c]] {
                let raw = v.map(|x| x.round() as i16);
                assert_eq!(accel_level_raw(raw), accel_level(v), "{angle}");
                assert_eq!(accel_level_raw(raw), angle.abs() <= 22, "{angle}");
            }
        }
    }
    assert!(!accel_level_raw([i16::MIN; 3]) && !accel_level_raw([0; 3]));
    assert!(accel_level_raw([0, 0, 1]));
}
