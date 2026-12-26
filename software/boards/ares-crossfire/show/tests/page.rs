//! Tests for the Crossfire live page adapter. Fake ports only — never opens a real port.
use backup::{frame::Frame, Error, Link};
use drivers::arming::Reason;
use show::{
    page::{
        attitude_from_gravity, parse_args, sticks_from_channels, BoardSource, CliMode,
        PAGE_SILENCE_MS,
    },
    restarts_words, stop_words, unplugged_action, Screen, SILENCE_ACTION, SILENCE_TITLE,
    STOP_TITLE, UNPLUGGED_TITLE,
};
use std::{
    f32::consts::PI,
    io::{Read, Write},
    net::TcpStream,
    sync::{
        atomic::{AtomicU64, Ordering},
        mpsc, Arc, Mutex,
    },
    time::{Duration, Instant},
};
use ui::{
    server::spawn,
    state::{AlarmLevel, ArmingState, Source, VerdictKind},
};

const GOOD: &str = "ares-crossfire:no-motors ms=5000 stage=run gyro=0,-1,2 acc=0,0,1000 \
    ch=1500,1500,1000,1500,1000,1000 link=good arm=ready hz=2000 fast=32,44 slow=90,240 \
    lost=0 rxbad=0 fix=0 hse=8 reset=power who=68";

fn sealed(text: &str) -> String {
    format!("{text}*{:02X}\r\n", text.bytes().fold(0, |a, b| a ^ b))
}

fn with(from: &str, to: &str) -> String {
    assert!(GOOD.contains(from), "{from}");
    sealed(&GOOD.replace(from, to))
}

fn feed(screen: &mut Screen, line: &str, now: u64) {
    for b in line.bytes() {
        screen.byte(b, now);
    }
}

fn assert_close(actual: f32, expected: f32, tol: f32, label: &str) {
    assert!(
        (actual - expected).abs() <= tol,
        "{label}: got {actual}, expected {expected} (tol {tol})"
    );
}

#[test]
fn gravity_attitude_matches_kernel_axes_and_leaves_yaw_unknown() {
    let eps = 0.01;
    // Front lifted: +X acceleration (forward points slightly up toward sky -> gravity has +X).
    // Kernel axes: nose down is positive, so front lifted (nose UP) is negative pitch.
    let (att, note) = attitude_from_gravity([500, 0, 866], [0, 0, 0]);
    let [Some(r), Some(p), y] = att.expect("still front lifted") else {
        panic!("roll and pitch must be known");
    };
    assert_close(r, 0.0, eps, "front lifted roll");
    assert_close(p, -30f32.to_radians(), eps, "front lifted pitch");
    assert!(y.is_none(), "yaw must stay unknown");
    assert!(note.to_ascii_lowercase().contains("yaw"));

    // Front lowered (nose DOWN) -> positive pitch.
    let (att, _) = attitude_from_gravity([-500, 0, 866], [0, 0, 0]);
    let [Some(r), Some(p), y] = att.expect("still front lowered") else {
        panic!("roll and pitch must be known");
    };
    assert_close(r, 0.0, eps, "front lowered roll");
    assert_close(p, 30f32.to_radians(), eps, "front lowered pitch");
    assert!(y.is_none());

    // Left side lifted: gravity has +Y (left) -> roll right is positive.
    let (att, _) = attitude_from_gravity([0, 500, 866], [0, 0, 0]);
    let [Some(r), Some(p), y] = att.expect("still left lifted") else {
        panic!("roll and pitch must be known");
    };
    assert_close(r, 30f32.to_radians(), eps, "left lifted roll");
    assert_close(p, 0.0, eps, "left lifted pitch");
    assert!(y.is_none());

    // Right side lifted: gravity has -Y -> negative roll.
    let (att, _) = attitude_from_gravity([0, -500, 866], [0, 0, 0]);
    let [Some(r), Some(p), y] = att.expect("still right lifted") else {
        panic!("roll and pitch must be known");
    };
    assert_close(r, -30f32.to_radians(), eps, "right lifted roll");
    assert_close(p, 0.0, eps, "right lifted pitch");
    assert!(y.is_none());

    // Upside down: |roll| ~= pi, pitch ~= 0.
    let (att, _) = attitude_from_gravity([0, 0, -1000], [0, 0, 0]);
    let [Some(r), Some(p), y] = att.expect("still upside down") else {
        panic!("roll and pitch must be known");
    };
    assert_close(r.abs(), PI, eps, "upside down roll");
    assert_close(p, 0.0, eps, "upside down pitch");
    assert!(y.is_none());

    // Gyro signs pass through to rad/s in kernel axes (roll right, nose down, turn left).
    let mut screen = Screen::default();
    feed(&mut screen, &with("gyro=0,-1,2", "gyro=20,-10,30"), 100);
    let s = screen.ui_state("fake", 150, false, None, 1);
    let g = s.gyro_rad_s.expect("gyro");
    assert_close(g[0], 20f32.to_radians(), 0.002, "gyro x");
    assert_close(g[1], -10f32.to_radians(), 0.002, "gyro y");
    assert_close(g[2], 30f32.to_radians(), 0.002, "gyro z");
}

#[test]
fn tilt_from_gravity_is_hidden_while_moving_and_explained() {
    // Rotating faster than 3 deg/s.
    let (att, note) = attitude_from_gravity([500, 0, 866], [10, 0, 0]);
    assert!(att.is_none(), "moving gyro must hide tilt");
    assert!(note.to_ascii_lowercase().contains("moving"), "{note}");

    // Linear acceleration far from 1 g.
    let (att, note) = attitude_from_gravity([0, 0, 1200], [0, 0, 0]);
    assert!(att.is_none(), "linear accel must hide tilt");
    assert!(note.to_ascii_lowercase().contains("still"), "{note}");

    // Within thresholds: still and ~1 g.
    let (att, _) = attitude_from_gravity([500, 0, 866], [0, -1, 2]);
    assert!(matches!(att, Some([Some(_), Some(_), None])));

    // End-to-end through Screen::ui_state.
    let mut screen = Screen::default();
    feed(&mut screen, &with("gyro=0,-1,2", "gyro=15,0,0"), 100);
    let s = screen.ui_state("fake", 200, false, None, 1);
    assert!(s.attitude_rad.is_none());
    assert!(s
        .attitude_note
        .as_deref()
        .is_some_and(|n| n.to_ascii_lowercase().contains("moving")));
}

#[test]
fn sticks_follow_thumb_direction_and_hide_when_link_not_good() {
    // Roll right, pitch forward, throttle up, yaw right, both switches on.
    let st = sticks_from_channels([2000, 2000, 2000, 2000, 1800, 1800]).expect("sticks");
    assert_close(st.roll.unwrap(), 1.0, 0.001, "roll right");
    assert_close(st.pitch.unwrap(), 1.0, 0.001, "pitch forward");
    assert_close(st.throttle.unwrap(), 1.0, 0.001, "throttle high");
    assert_close(st.yaw.unwrap(), 1.0, 0.001, "yaw right");
    assert_eq!(st.arm_switch, Some(true));
    assert_eq!(st.assist_switch, Some(true));

    // Roll left, pitch back, throttle low, yaw left, both switches off.
    let st = sticks_from_channels([1000, 1000, 1000, 1000, 1000, 1000]).expect("sticks");
    assert_close(st.roll.unwrap(), -1.0, 0.001, "roll left");
    assert_close(st.pitch.unwrap(), -1.0, 0.001, "pitch back");
    assert_close(st.throttle.unwrap(), 0.0, 0.001, "throttle low");
    assert_close(st.yaw.unwrap(), -1.0, 0.001, "yaw left");
    assert_eq!(st.arm_switch, Some(false));
    assert_eq!(st.assist_switch, Some(false));

    // Centered.
    let st = sticks_from_channels([1500, 1500, 1500, 1500, 1500, 1500]).expect("sticks");
    assert_close(st.roll.unwrap(), 0.0, 0.001, "roll center");
    assert_close(st.pitch.unwrap(), 0.0, 0.001, "pitch center");
    assert_close(st.yaw.unwrap(), 0.0, 0.001, "yaw center");

    // All zeros means no frame yet.
    assert!(sticks_from_channels([0; 6]).is_none());

    // Old sticks must never look live when link is not "good".
    for link in ["silent", "waiting", "failsafe", "out-of-range"] {
        let mut screen = Screen::default();
        feed(
            &mut screen,
            &with("link=good", &format!("link={link}")),
            100,
        );
        let s = screen.ui_state("fake", 200, false, None, 1);
        assert!(s.sticks.is_none(), "link={link} must hide sticks");
    }
}

#[test]
fn normal_line_leaves_unsupported_fields_unknown_and_ready() {
    let mut screen = Screen::default();
    feed(&mut screen, &sealed(GOOD), 100);
    let s = screen.ui_state("fake", 200, false, None, 7);
    assert!(!s.is_demo);
    assert_eq!(s.arming, Some(ArmingState::Disarmed));
    assert_eq!(s.mode, None);
    assert_eq!(s.imu_ok, Some(true));
    assert_eq!(s.verdict().kind, VerdictKind::Ready);
    assert!(s.alarms().is_empty(), "{:?}", s.alarms());
    assert!(s.stale.is_none());

    // Unknown values stay None (serialized as null, never 0).
    assert_eq!(s.attitude_rad.unwrap()[2], None);
    assert_eq!(s.battery_v, None);
    assert_eq!(s.motors, [None; 4]);
    assert_eq!(s.radio.unwrap().ok, Some(true));
    assert_eq!(s.radio.unwrap().rssi_pct, None);
    assert_eq!(s.radio.unwrap().age_ms, None);
    assert_eq!(s.altitude_m, None);
    assert_eq!(s.lost_radio, None);

    let json = s.to_json();
    assert!(json.contains("\"battery_v\":null"));
    assert!(json.contains("\"motors\":[null,null,null,null]"));
    assert!(json.contains("\"rssi_pct\":null"));
    assert!(json.contains("\"age_ms\":null"));
    assert!(json.contains("\"mode\":null"));
}

#[test]
fn damaged_lines_and_silence_clear_old_values_and_show_stale() {
    let mut screen = Screen::default();
    feed(&mut screen, &sealed(GOOD), 0);
    // Damaged line does not refresh freshness.
    feed(&mut screen, "ares-crossfire:no-motors bad*00\r\n", 500);
    // Still fresh before 1 s.
    assert!(screen.ui_state("fake", 999, false, None, 1).stale.is_none());

    // Silent at >= 1000 ms: stale, danger alarm, all live values cleared!
    let s = screen.ui_state("fake", PAGE_SILENCE_MS, false, None, 2);
    let stale = s.stale.as_ref().expect("stale on silence");
    assert_eq!(stale.title, SILENCE_TITLE);
    assert_eq!(stale.action, SILENCE_ACTION);
    assert_eq!(s.verdict().kind, VerdictKind::Fault);
    assert_eq!(s.alarms()[0].level, AlarmLevel::Danger);
    assert_eq!(s.attitude_rad, None);
    assert_eq!(s.sticks, None);
    assert_eq!(s.radio, None);
    assert_eq!(s.imu_ok, None);
    assert_eq!(s.gyro_rad_s, None);
    assert_eq!(s.accel_m_s2, None);
    assert_eq!(s.arming, None);
    assert_eq!(s.loop_us, None);
    assert_eq!(s.time_us, None);

    // Only damaged lines from startup also become stale after 1 s.
    let mut only_bad = Screen::default();
    only_bad.touch(0);
    feed(&mut only_bad, "garbage*FF\r\n", 300);
    feed(&mut only_bad, "more-garbage*00\r\n", 700);
    let s = only_bad.ui_state("fake", PAGE_SILENCE_MS, false, None, 1);
    assert_eq!(s.stale.unwrap().title, SILENCE_TITLE);
}

#[test]
fn stop_restart_unplugged_and_motors_image_alarms() {
    // 1. Stop after normal line clears live values and uses stop_words.
    let mut screen = Screen::default();
    feed(&mut screen, &sealed(GOOD), 100);
    feed(&mut screen, &sealed("STOP why=sensor-silent detail=0"), 300);
    let s = screen.ui_state("fake", 400, false, None, 1);
    let (what, todo) = stop_words("sensor-silent", 0);
    let stale = s.stale.as_ref().expect("stale on stop");
    assert_eq!(stale.title, STOP_TITLE);
    assert_eq!(stale.detail, what);
    assert_eq!(stale.action, todo);
    assert_eq!(s.attitude_rad, None);
    assert_eq!(s.sticks, None);
    assert_eq!(s.arming, None);
    assert_eq!(s.alarms()[0].level, AlarmLevel::Danger);

    // 2. Restart (ms goes backwards) triggers danger alarm with restarts_words(1).
    feed(&mut screen, &with("ms=5000", "ms=10"), 500);
    let s = screen.ui_state("fake", 600, false, None, 2);
    assert!(s.stale.is_none());
    let (rw, rt) = restarts_words(1);
    assert!(s
        .alarms()
        .iter()
        .any(|a| a.level == AlarmLevel::Danger && a.what == rw && a.action == rt));
    assert_eq!(s.verdict().kind, VerdictKind::Fault);

    // 3. Unplugged clears live values and uses UNPLUGGED_TITLE & unplugged_action().
    let s = screen.ui_state("fake", 700, true, Some("Cable pulled"), 3);
    let stale = s.stale.as_ref().expect("stale on unplugged");
    assert_eq!(stale.title, UNPLUGGED_TITLE);
    assert_eq!(stale.action, unplugged_action());
    assert_eq!(s.attitude_rad, None);
    assert_eq!(s.sticks, None);
    assert_eq!(s.arming, None);

    // 4. Image WITH MOTORS is ALWAYS the first alarm, even after STOP, silence, or watchdog!
    let mut motors_screen = Screen::default();
    feed(
        &mut motors_screen,
        &sealed(
            &GOOD
                .replace(":no-motors", ":motors")
                .replace("reset=power", "reset=watchdog"),
        ),
        100,
    );
    let live_m = motors_screen.ui_state("fake", 200, false, None, 1);
    assert_eq!(live_m.alarms()[0].code, "motors-image");
    assert_eq!(live_m.alarms()[0].level, AlarmLevel::Danger);
    assert!(live_m.alarms()[0].what.contains("WITH MOTORS"));

    feed(
        &mut motors_screen,
        &sealed("STOP why=sensor-silent detail=0"),
        300,
    );
    let stopped_m = motors_screen.ui_state("fake", 400, false, None, 2);
    assert_eq!(stopped_m.alarms()[0].code, "motors-image");
    assert_eq!(stopped_m.verdict().label, "STOPPED — FAULT");

    let silent_m = motors_screen.ui_state("fake", 5000, false, None, 3);
    assert_eq!(silent_m.alarms()[0].code, "motors-image");
}

#[test]
fn text_screen_and_page_share_the_exact_same_words() {
    let cases = [
        sealed(&GOOD.replace(":no-motors", ":motors")),
        with("link=good", "link=failsafe"),
        with("link=good", "link=silent"),
        with("arm=ready", "arm=radio"),
        with("reset=power", "reset=watchdog"),
        with("hz=2000", "hz=1900"),
    ];
    for line in cases {
        let mut screen = Screen::default();
        feed(&mut screen, &line, 100);
        let text = screen.text(200);
        let state = screen.ui_state("fake", 200, false, None, 1);
        for alarm in state.alarms() {
            assert!(
                text.contains(alarm.action.as_ref()),
                "action mismatch:\n{:?}\nvs\n{text}",
                alarm
            );
        }
        for (label, value) in &state.extra_details {
            assert!(
                text.contains(label.as_ref()) && text.contains(value.as_ref()),
                "detail mismatch: {label}={value}\nvs\n{text}"
            );
        }
    }
    // Check known arming reason wording comes verbatim from drivers::arming::Reason.
    let mut screen = Screen::default();
    feed(&mut screen, &with("arm=ready", "arm=radio"), 100);
    let s = screen.ui_state("fake", 200, false, None, 1);
    let radio_alarm = s
        .alarms()
        .iter()
        .find(|a| a.code == Reason::Radio.code())
        .expect("radio reason alarm")
        .clone();
    assert_eq!(radio_alarm.what, Reason::Radio.sentence());
    assert_eq!(radio_alarm.action, Reason::Radio.action());
    // Ensure not duplicated.
    assert_eq!(
        s.alarms()
            .iter()
            .filter(|a| a.code == Reason::Radio.code())
            .count(),
        1
    );
}

struct FakeCable {
    rx: mpsc::Receiver<Option<u8>>,
}

impl Link for FakeCable {
    fn send(&mut self, _: &Frame) -> Result<(), Error> {
        panic!("page adapter must never write to the port");
    }

    fn byte(&mut self, wait: Duration) -> Result<u8, Error> {
        match self.rx.recv_timeout(wait) {
            Ok(Some(b)) => Ok(b),
            Ok(None) | Err(mpsc::RecvTimeoutError::Timeout) => Err(Error::Silent),
            Err(mpsc::RecvTimeoutError::Disconnected) => Err(Error::Unplugged),
        }
    }
}

#[test]
fn reader_thread_never_blocks_page_and_full_http_sse_chain_works() {
    let (tx, rx) = mpsc::channel();
    let clock_ms = Arc::new(AtomicU64::new(0));
    let clock_for_src = Arc::clone(&clock_ms);
    let mut source = BoardSource::spawn("Fake Crossfire", FakeCable { rx }, move || {
        clock_for_src.load(Ordering::Relaxed)
    })
    .expect("spawn source");

    // While the cable is completely silent/blocking, next() must return immediately.
    let t0 = Instant::now();
    let initial = source.next();
    assert!(
        t0.elapsed() < Duration::from_millis(50),
        "next() blocked for {:?}",
        t0.elapsed()
    );
    assert!(initial.stale.is_none());

    // Push a tilted live line through the fake cable and verify update.
    for b in with("0,0,1000", "500,0,866").bytes() {
        tx.send(Some(b)).unwrap();
    }
    let deadline = Instant::now() + Duration::from_secs(2);
    let mut saw_live = false;
    while Instant::now() < deadline {
        let s = source.next();
        if s.verdict().kind == VerdictKind::Ready && s.attitude_rad.is_some() {
            saw_live = true;
            break;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    assert!(saw_live, "did not receive live state from reader thread");

    // Drop the source and verify clean thread stop; then test full HTTP + SSE chain.
    drop(source);
    drop(tx);

    let (tx2, rx2) = mpsc::channel();
    let clock2 = Arc::new(AtomicU64::new(0));
    let clock2_src = Arc::clone(&clock2);
    let tx_holder = Arc::new(Mutex::new(Some(tx2)));
    let board_source = BoardSource::spawn("Fake Crossfire", FakeCable { rx: rx2 }, move || {
        clock2_src.load(Ordering::Relaxed)
    })
    .expect("spawn source 2");

    // Feed normal line before starting server.
    for b in with("0,0,1000", "0,500,866").bytes() {
        tx_holder
            .lock()
            .unwrap()
            .as_ref()
            .unwrap()
            .send(Some(b))
            .unwrap();
    }
    let server = spawn(0, board_source, Duration::from_millis(25)).expect("spawn server");
    let addr = server.addr();

    // Check GET / returns 200 OK with CSP.
    let mut page_conn = TcpStream::connect(addr).expect("connect /");
    page_conn
        .set_read_timeout(Some(Duration::from_secs(2)))
        .unwrap();
    page_conn
        .write_all(format!("GET / HTTP/1.1\r\nHost: 127.0.0.1:{}\r\n\r\n", addr.port()).as_bytes())
        .unwrap();
    let mut html = String::new();
    page_conn.read_to_string(&mut html).unwrap();
    assert!(html.starts_with("HTTP/1.1 200 OK\r\n"), "{html}");
    assert!(html.contains("Content-Security-Policy:"));

    // Check SSE /events carries live JSON, then unplugged stale JSON after channel closes.
    let mut sse = TcpStream::connect(addr).expect("connect /events");
    sse.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    sse.write_all(
        format!(
            "GET /events HTTP/1.1\r\nHost: 127.0.0.1:{}\r\n\r\n",
            addr.port()
        )
        .as_bytes(),
    )
    .unwrap();
    let mut buf = [0u8; 4096];
    let mut seen = String::new();
    let mut got_ready = false;
    let d1 = Instant::now() + Duration::from_secs(2);
    while Instant::now() < d1 && !got_ready {
        if let Ok(n) = sse.read(&mut buf) {
            if n == 0 {
                break;
            }
            seen.push_str(&String::from_utf8_lossy(&buf[..n]));
            if seen.contains("\"kind\":\"ready\"")
                && seen.contains("\"source_name\":\"Fake Crossfire\"")
            {
                got_ready = true;
            }
        }
    }
    assert!(got_ready, "SSE never showed ready state:\n{seen}");

    // Unplug the fake cable and advance clock.
    tx_holder.lock().unwrap().take();
    clock2.store(200, Ordering::Relaxed);
    seen.clear();
    let mut got_unplugged = false;
    let d2 = Instant::now() + Duration::from_secs(2);
    while Instant::now() < d2 && !got_unplugged {
        if let Ok(n) = sse.read(&mut buf) {
            if n == 0 {
                break;
            }
            seen.push_str(&String::from_utf8_lossy(&buf[..n]));
            if seen.contains(UNPLUGGED_TITLE) && seen.contains("\"attitude_rad\":null") {
                got_unplugged = true;
            }
        }
    }
    assert!(
        got_unplugged,
        "SSE never showed unplugged stale state:\n{seen}"
    );

    drop(sse);
    server.stop();
}

#[test]
fn cli_parser_supports_text_and_page_modes() {
    assert_eq!(
        parse_args(&["/dev/ttyUSB0".into()]).unwrap(),
        CliMode::Text {
            path: "/dev/ttyUSB0".into()
        }
    );
    assert_eq!(
        parse_args(&["--page".into(), "/dev/ttyUSB0".into()]).unwrap(),
        CliMode::Page {
            path: "/dev/ttyUSB0".into(),
            port: 8765,
            open_browser: true,
        }
    );
    assert_eq!(
        parse_args(&[
            "/dev/ttyUSB0".into(),
            "--page".into(),
            "--port".into(),
            "9000".into(),
            "--no-open".into(),
        ])
        .unwrap(),
        CliMode::Page {
            path: "/dev/ttyUSB0".into(),
            port: 9000,
            open_browser: false,
        }
    );
    assert!(parse_args(&[]).is_err());
    assert!(parse_args(&["--page".into()]).is_err());
    assert!(parse_args(&["--unknown".into(), "/dev/ttyUSB0".into()]).is_err());
    assert!(parse_args(&["--port".into(), "8000".into(), "/dev/ttyUSB0".into()]).is_err());
    assert!(parse_args(&[
        "--page".into(),
        "--port".into(),
        "bad".into(),
        "/dev/ttyUSB0".into()
    ])
    .is_err());
}

#[test]
#[ignore = "uses headless Chromium to save screenshots in software/ui/build/"]
fn capture_chromium_screenshots() {
    use std::path::PathBuf;
    use std::process::Command;

    let out_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../ui/build");
    std::fs::create_dir_all(&out_dir).expect("create software/ui/build");

    let scenarios: &[(&str, &str, u64)] = &[
        (
            "live-tilted",
            "ares-crossfire:no-motors ms=5000 stage=run gyro=0,-1,2 acc=500,0,866 \
             ch=1750,1500,1200,1250,1000,1000 link=good arm=ready hz=2000 fast=32,44 slow=90,240 \
             lost=0 rxbad=0 fix=0 hse=8 reset=power who=68",
            200,
        ),
        (
            "with-motors",
            "ares-crossfire:motors ms=5000 stage=run gyro=0,0,0 acc=0,0,1000 \
             ch=1500,1500,1000,1500,1000,1000 link=good arm=ready hz=2000 fast=32,44 slow=90,240 \
             lost=0 rxbad=0 fix=0 hse=8 reset=power who=68",
            200,
        ),
        (
            "silent",
            "ares-crossfire:no-motors ms=5000 stage=run gyro=0,0,0 acc=500,0,866 \
             ch=1800,1500,1400,1800,1800,1000 link=good arm=armed hz=2000 fast=32,44 slow=90,240 \
             lost=0 rxbad=0 fix=0 hse=8 reset=power who=68",
            2500,
        ),
    ];

    for (name, line, elapsed_ms) in scenarios {
        let (tx, rx) = mpsc::channel();
        let clock = Arc::new(AtomicU64::new(0));
        let clock_src = Arc::clone(&clock);
        let source =
            BoardSource::spawn("Ares Crossfire (fake port)", FakeCable { rx }, move || {
                clock_src.load(Ordering::Relaxed)
            })
            .expect("spawn source");
        for b in sealed(line).bytes() {
            tx.send(Some(b)).unwrap();
        }
        // Let reader thread parse the line before advancing clock past silence threshold.
        std::thread::sleep(Duration::from_millis(120));
        clock.store(*elapsed_ms, Ordering::Relaxed);

        let server = spawn(0, source, Duration::from_millis(25)).expect("spawn server");
        let url = format!("http://{}/", server.addr());

        for (w, h) in [(1280, 1000), (400, 1100)] {
            let shot = out_dir.join(format!("{name}-{w}.png"));
            let status = Command::new("/usr/bin/chromium")
                .args([
                    "--headless=new",
                    "--no-sandbox",
                    "--disable-gpu",
                    "--disable-dev-shm-usage",
                    "--disable-extensions",
                    "--disable-background-networking",
                    "--timeout=15000",
                    &format!("--window-size={w},{h}"),
                    &format!("--screenshot={}", shot.display()),
                    &url,
                ])
                .status()
                .expect("run chromium");
            assert!(
                status.success(),
                "chromium screenshot failed for {name}-{w}"
            );
            assert!(shot.exists(), "missing screenshot {}", shot.display());
        }

        drop(tx);
        server.stop();
    }
}

#[test]
fn an_image_without_motors_is_never_ready_to_fly() {
    for (arm, label) in [
        ("ready", "CHECKS OK — TEST ONLY"),
        ("armed", "ARMED — TEST ONLY"),
    ] {
        let mut screen = Screen::default();
        feed(&mut screen, &with("arm=ready", &format!("arm={arm}")), 0);
        let verdict = screen.ui_state("board", 10, false, None, 1).verdict();
        assert_eq!(verdict.label, label);
        assert!(verdict.summary.contains("cannot turn a motor"));
    }
}
