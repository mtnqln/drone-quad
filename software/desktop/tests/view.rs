//! The words and the values, and the thread that reads the source. No window.
use desktop::{
    feed::{Feed, Sample},
    view::{View, MAX_AGE},
};
use drivers::arming::ReasonSet;
use std::{
    borrow::Cow,
    sync::mpsc,
    time::{Duration, Instant},
};
use ui::{
    demo::DemoSource,
    state::{
        Alarm, AlarmLevel, ArmingState, FlightMode, RadioLink, Source, Stale, State, Sticks,
        STALE_MS,
    },
};

const TICK: Duration = Duration::from_millis(5);

fn ready() -> State {
    let mut state = State::unknown("Test source", false);
    state.seq = 7;
    state.time_us = Some(61_000_000);
    state.arming = Some(ArmingState::Disarmed);
    state.mode = Some(FlightMode::Idle);
    state.arming_reasons = Some(ReasonSet::EMPTY);
    state.imu_ok = Some(true);
    state.battery_v = Some(12.34);
    state.radio = Some(RadioLink {
        ok: Some(true),
        rssi_pct: Some(95.6),
        age_ms: Some(12.0),
    });
    state.sticks = Some(Sticks {
        roll: Some(0.5),
        pitch: Some(-0.25),
        yaw: Some(0.0),
        throttle: Some(0.0),
        arm_switch: Some(false),
        assist_switch: None,
    });
    state.attitude_rad = Some([Some(0.1), Some(-0.1), None]);
    state.motors = [Some(0.0), Some(0.5), Some(1.0), None];
    state.extra_details = vec![(Cow::Borrowed("Port"), Cow::Borrowed("USB"))];
    state
}

fn motors_image() -> State {
    let mut state = ready();
    state.source_alarms.push(Alarm {
        level: AlarmLevel::Danger,
        code: "motors-image",
        what: Cow::Borrowed("WITH MOTORS"),
        action: Cow::Borrowed("Remove the propellers."),
    });
    state
}

fn seen(state: State, age: Duration, stopped: bool) -> View {
    let at = Instant::now();
    let sample = Sample {
        at,
        state,
        rate_hz: Some(20.0),
    };
    View::new(Some(&sample), stopped, at + age)
}

fn live(state: State) -> View {
    seen(state, Duration::ZERO, false)
}

fn assert_no_value(view: &View) {
    assert!(view.screen.no_data);
    assert_ne!(view.screen.level, "good");
    assert!(view.readouts().iter().all(|(_, v)| v == "unknown"));
    assert_eq!(view.sticks(), [None, None]);
    assert_eq!(view.pose(), None);
    assert!(view.motors().iter().all(|(_, m)| m.is_none()));
    let rows = [view.state_rows(), view.link_rows(), view.raw_rows()].concat();
    assert_eq!(rows.len(), 29);
    for (label, value) in rows {
        assert_eq!(value, None, "{label} must be unknown");
    }
    assert!(view.extra_rows().is_empty());
}

#[test]
fn it_starts_with_no_data() {
    for stopped in [false, true] {
        let view = View::new(None, stopped, Instant::now());
        assert_no_value(&view);
        assert_eq!(view.screen.word, "No data");
        assert!(view.screen.action.contains("Do not fly"));
        assert_eq!(view.name, "Waiting for data");
        assert_eq!(
            view.fresh,
            if stopped { "Stream stopped" } else { "No data" }
        );
    }
}

#[test]
fn silence_after_ready_is_no_data() {
    assert_eq!(MAX_AGE.as_millis(), 450);
    assert_eq!(STALE_MS, 450);
    for ms in [0, 449, 450] {
        let view = seen(ready(), Duration::from_millis(ms), false);
        assert_eq!((&*view.screen.word, view.fresh), ("Ready to fly", "Live"));
        assert_eq!(view.screen.level, "good");
    }
    for ms in [451, 1000, 3_600_000] {
        let view = seen(ready(), Duration::from_millis(ms), false);
        assert_eq!((&*view.screen.word, view.fresh), ("No data", "Old data"));
        assert_no_value(&view);
        assert!(view.alarms.is_empty());
        assert!(!view.screen.action.contains("reload the page"));
        assert_eq!(view.name, "Test source");
    }
    // A dead source is no data at once.
    let view = seen(ready(), Duration::ZERO, true);
    assert_eq!(
        (&*view.screen.word, view.fresh),
        ("No data", "Stream stopped")
    );
    assert_no_value(&view);
}

#[test]
fn the_motors_alarm_stays_during_silence() {
    assert_eq!(live(motors_image()).screen.word, "WITH MOTORS");
    for (ms, stopped) in [(451, false), (9000, false), (0, true)] {
        let view = seen(motors_image(), Duration::from_millis(ms), stopped);
        assert_eq!(view.screen.word, "WITH MOTORS");
        assert_eq!(view.screen.action, "Remove the propellers.");
        assert_eq!(view.screen.level, "stop");
        assert!(view.screen.alarm);
        assert_no_value(&view);
    }
}

#[test]
fn a_source_that_says_stale_shows_no_value() {
    let mut state = ready();
    state.stale = Some(Stale {
        title: Cow::Borrowed("Unplugged"),
        detail: Cow::Borrowed("The port is gone."),
        action: Cow::Borrowed("Plug the cable in."),
    });
    // The words of the source stay when its thread also goes silent.
    for ms in [0, 5000] {
        let view = seen(state.clone(), Duration::from_millis(ms), false);
        assert_no_value(&view);
        assert_eq!((&*view.screen.word, view.fresh), ("No data", "Old data"));
        assert_eq!(view.screen.action, "Plug the cable in.");
        assert_eq!(view.stale_rows()[0].1.as_deref(), Some("Unplugged"));
    }
    // A source that sends snapshots without any value.
    let view = live(State::unknown("", false));
    assert_no_value(&view);
    assert_eq!((view.fresh, &*view.name), ("No data", "Local source"));
}

#[test]
fn the_screen_is_the_one_of_the_shared_code() {
    let mut source = DemoSource::new(&simu::params_generes::GRAND_DRONE);
    let mut levels = std::collections::BTreeSet::new();
    for _ in 0..source.loop_frames() {
        let state = source.next();
        let view = live(state.clone());
        assert_eq!(view.screen, state.screen());
        assert_eq!(view.alarms, state.alarms());
        levels.insert(view.screen.level);
    }
    assert!(
        levels.contains("good") && levels.contains("stop"),
        "{levels:?}"
    );

    let mut unsure = ready();
    unsure.imu_ok = None;
    let view = live(unsure.clone());
    assert_eq!(view.screen, unsure.screen());
    assert_eq!((view.screen.level, view.fresh), ("warning", "Live"));
}

#[test]
fn values_have_their_units_and_directions() {
    let view = live(ready());
    let values = view.readouts().map(|(_, v)| v);
    assert_eq!(values, ["12.3 V", "96%", "1:01"]);
    assert_eq!(view.sticks(), [Some([0.0, -1.0]), Some([0.5, -0.25])]);
    assert_eq!(view.pose(), Some([0.1, -0.1, 0.0]));
    assert_eq!(
        view.motors().map(|(_, m)| m),
        [Some(0.0), Some(0.5), Some(1.0), None]
    );
    let rows = [view.state_rows(), view.link_rows(), view.raw_rows()].concat();
    let value = |name: &str| rows.iter().find(|r| r.0 == name).unwrap().1.as_deref();
    assert_eq!(value("Roll"), Some("5.7° right"));
    assert_eq!(value("Pitch"), Some("5.7° up"));
    assert_eq!(value("Yaw"), None);
    assert_eq!(value("Signal"), Some("96% · age 12 ms"));
    assert_eq!(value("Left stick"), Some("throttle 0% · yaw 0%"));
    assert_eq!(value("Right stick"), Some("pitch -25% · roll +50%"));
    assert_eq!(value("Arm switch"), Some("OFF"));
    assert_eq!(value("Assist switch"), None);
    assert_eq!(value("Refusal codes"), Some("None"));
    assert_eq!(value("Sample / stream rate"), Some("#7 (20.0 Hz)"));
    assert_eq!(value("Altitude"), None);
    assert_eq!(view.extra_rows()[0].1.as_deref(), Some("USB"));

    let mut lost = ready();
    lost.radio = Some(RadioLink {
        ok: Some(false),
        rssi_pct: Some(3.0),
        age_ms: None,
    });
    assert_eq!(live(lost).readouts()[1].1, "Lost");
}

#[test]
fn a_value_that_is_not_a_number_is_unknown() {
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let mut state = ready();
        state.battery_v = Some(bad);
        state.radio = Some(RadioLink {
            ok: None,
            rssi_pct: Some(bad),
            age_ms: Some(bad),
        });
        state.sticks = Some(Sticks {
            roll: Some(bad),
            throttle: Some(bad),
            ..Sticks::default()
        });
        state.attitude_rad = Some([Some(bad), Some(0.0), Some(0.0)]);
        state.motors = [Some(bad); 4];
        state.gyro_rad_s = Some([bad; 3]);
        state.accel_m_s2 = Some([0.0, bad, 0.0]);
        let view = live(state);
        assert_eq!(view.readouts()[0].1, "unknown");
        assert_eq!(view.readouts()[1].1, "unknown");
        assert_eq!((view.sticks(), view.pose()), ([None, None], None));
        assert!(view.motors().iter().all(|(_, m)| m.is_none()));
        let rows = [view.state_rows(), view.link_rows(), view.raw_rows()].concat();
        for (label, value) in rows {
            let value = value.unwrap_or_default();
            assert!(!value.contains("NaN") && !value.contains("inf"), "{label}");
        }
    }
}

/// Gives ready states, then does something bad.
struct Bad<F: FnMut()> {
    good: u32,
    then: F,
}

impl<F: FnMut()> Source for Bad<F> {
    fn next(&mut self) -> State {
        if self.good == 0 {
            (self.then)();
        }
        self.good = self.good.saturating_sub(1);
        ready()
    }
}

fn now(feed: &Feed) -> View {
    let stopped = feed.stopped();
    View::new(feed.latest().as_deref(), stopped, Instant::now())
}

fn wait_for(what: &str, fits: impl Fn() -> bool) {
    let start = Instant::now();
    while !fits() {
        assert!(start.elapsed() < Duration::from_secs(10), "{what}");
        std::thread::sleep(Duration::from_millis(2));
    }
}

#[test]
fn a_source_that_panics_becomes_no_data_and_wakes_the_window() {
    let (wake, woken) = mpsc::channel();
    let source = Bad {
        good: 3,
        then: || panic!("expected by this test"),
    };
    let feed = Feed::start(source, TICK, move || {
        let _ = wake.send(());
    })
    .unwrap();
    // Three snapshots and the end: the window is told each time, then the channel closes.
    assert_eq!(woken.iter().count(), 4);
    assert!(feed.stopped());
    assert_eq!(feed.latest().unwrap().state.screen().word, "Ready to fly");
    let view = now(&feed);
    assert_eq!(
        (&*view.screen.word, view.fresh),
        ("No data", "Stream stopped")
    );
    assert_no_value(&view);
}

#[test]
fn a_stuck_source_never_blocks_the_window_and_becomes_no_data() {
    let (release, stuck) = mpsc::channel::<()>();
    let source = Bad {
        good: 2,
        then: move || {
            let _ = stuck.recv();
        },
    };
    let feed = Feed::start(source, TICK, || {}).unwrap();
    wait_for("a first snapshot", || feed.latest().is_some());
    wait_for("silence", || now(&feed).screen.word == "No data");
    assert!(!feed.stopped(), "stuck, not dead");
    let before = Instant::now();
    for _ in 0..1000 {
        now(&feed);
    }
    drop(feed); // Also closing does not wait for the source.
    assert!(before.elapsed() < Duration::from_secs(2));
    drop(release);
}

#[test]
fn closing_ends_the_thread() {
    let (wake, woken) = mpsc::channel();
    let source = Bad {
        good: u32::MAX,
        then: || {},
    };
    let feed = Feed::start(source, TICK, move || {
        let _ = wake.send(());
    })
    .unwrap();
    wait_for("a rate", || {
        feed.latest().is_some_and(|s| s.rate_hz.is_some())
    });
    drop(feed);
    // The channel closes only when the thread is gone.
    while woken.recv_timeout(Duration::from_secs(10)).is_ok() {}
    assert_eq!(
        woken.recv_timeout(Duration::ZERO),
        Err(mpsc::RecvTimeoutError::Disconnected)
    );
}
