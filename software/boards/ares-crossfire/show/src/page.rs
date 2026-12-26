//! Live page adapter for the Ares Crossfire board. Read-only: reads in its own thread and never writes.
use crate::{
    damaged_lines_text, motors_item, restarts_words, rows, stop_words, unplugged_action, Item,
    Screen, SILENCE_ACTION, SILENCE_TITLE, STOP_MS, STOP_TITLE, UNPLUGGED_TITLE, WAITING_TEXT,
};
use backup::{Error, Link};
use drivers::{
    arming::{Reason, ReasonSet},
    radio::Mapping,
};
use std::{
    borrow::Cow,
    io,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    thread::{self, JoinHandle},
    time::Duration,
};
use ui::state::{Alarm, AlarmLevel, ArmingState, RadioLink, Source, Stale, State, Sticks};

pub const DEFAULT_PORT: u16 = 8765;
/// Without a valid line for 1 second, the live page marks data as old and clears live readings.
pub const PAGE_SILENCE_MS: u64 = 1000;
const LOOP_TARGET_US: u32 = 500;
const G_M_S2: f32 = 9.81;

pub const MOVING_NOTE: &str = "Board is moving — tilt from gravity is shown only when still.";
pub const STILL_NOTE: &str = "Tilt from gravity while still — yaw (turn angle) is unknown.";

/// Roll and pitch from gravity when the board is still (`|gyro| <= 3 deg/s` and `|accel| ~ 1 g`).
/// Kernel axes: roll right positive, nose down positive, yaw (turn left) always unknown.
pub fn attitude_from_gravity(
    acc: [i32; 3],
    gyro: [i32; 3],
) -> (Option<[Option<f32>; 3]>, &'static str) {
    let still = gyro.iter().all(|g| g.abs() <= 3);
    let sum_g = f64::sqrt(acc.iter().map(|&a| f64::from(a).powi(2)).sum()) / 1000.0;
    if !still || (sum_g - 1.0).abs() > 0.05 {
        return (None, MOVING_NOTE);
    }
    let [x, y, z] = acc.map(|v| v as f32);
    let roll = y.atan2(z);
    let pitch = (-x).atan2(y.hypot(z));
    (Some([Some(roll), Some(pitch), None]), STILL_NOTE)
}

/// Converts raw channel values (µs) to stick positions following the thumb direction (right is +).
pub fn sticks_from_channels(channels: [u16; 6]) -> Option<Sticks> {
    if channels == [0; 6] {
        return None;
    }
    let in_range = |c: u16| (950..=2050).contains(&c);
    let axis = |c: u16| in_range(c).then(|| ((f32::from(c) - 1500.0) / 500.0).clamp(-1.0, 1.0));
    let throttle = |c: u16| in_range(c).then(|| ((f32::from(c) - 1000.0) / 1000.0).clamp(0.0, 1.0));
    let sw_on = Mapping::ASSUMED.switch_on;
    let switch = |c: u16| in_range(c).then_some(c >= sw_on);
    Some(Sticks {
        roll: axis(channels[0]),
        pitch: axis(channels[1]),
        throttle: throttle(channels[2]),
        yaw: axis(channels[3]),
        arm_switch: switch(channels[4]),
        assist_switch: switch(channels[5]),
    })
}

fn push_item_alarm(state: &mut State, row: &Item) {
    if let Some(a) = &row.alarm {
        state.source_alarms.push(Alarm {
            level: a.level,
            code: row.code,
            what: Cow::Owned(format!("{}: {}", row.name, row.value)),
            action: Cow::Owned(a.action.clone()),
        });
    }
}

impl Screen {
    /// Converts the latest board state into a generic `ui::state::State` using the shared wording.
    pub fn ui_state(
        &mut self,
        source_name: &str,
        now: u64,
        unplugged: bool,
        port_error: Option<&str>,
        seq: u64,
    ) -> State {
        let opened = *self.opened.get_or_insert(now);
        let mut state = State::unknown(source_name, false);
        state.seq = seq;

        // An image WITH MOTORS always appears first, even during stop, silence, or unplug.
        if self.saw_motors_image {
            push_item_alarm(&mut state, &motors_item(true));
        }

        if unplugged {
            let detail = port_error.unwrap_or("The connection was lost.");
            let action = unplugged_action();
            state.stale = Some(Stale {
                title: Cow::Borrowed(UNPLUGGED_TITLE),
                detail: Cow::Owned(detail.to_string()),
                action: Cow::Owned(action.clone()),
            });
            state.source_alarms.push(Alarm {
                level: AlarmLevel::Danger,
                code: "board-unplugged",
                what: Cow::Borrowed(UNPLUGGED_TITLE),
                action: Cow::Owned(action),
            });
            return state;
        }

        let active_stop = self
            .stop
            .as_ref()
            .filter(|(at, _, _, _)| now.saturating_sub(*at) < STOP_MS);
        let stop_after_status = active_stop.is_some_and(|(_, stop_seq, _, _)| {
            self.status
                .as_ref()
                .is_none_or(|(_, st_seq, _)| *stop_seq > *st_seq)
        });

        if stop_after_status {
            if let Some((_, _, why, detail)) = active_stop {
                let (what, todo) = stop_words(why, *detail);
                state.stale = Some(Stale {
                    title: Cow::Borrowed(STOP_TITLE),
                    detail: Cow::Owned(what.clone()),
                    action: Cow::Borrowed(todo),
                });
                state.source_alarms.push(Alarm {
                    level: AlarmLevel::Danger,
                    code: "board-stopped",
                    what: Cow::Owned(format!("{STOP_TITLE}: {what}")),
                    action: Cow::Borrowed(todo),
                });
            }
            if self.restarts > 0 {
                let (what, todo) = restarts_words(self.restarts);
                state.source_alarms.push(Alarm {
                    level: AlarmLevel::Danger,
                    code: "board-restarted",
                    what: Cow::Owned(what),
                    action: Cow::Borrowed(todo),
                });
            }
            return state;
        }

        let fresh = |at: u64| now.saturating_sub(at) < PAGE_SILENCE_MS;
        if let Some((at, _, s)) = &self.status {
            if fresh(*at) {
                state.time_us = Some(s.ms.saturating_mul(1000));
                state.no_motors = s.image.ends_with(":no-motors");
                if s.stage != "sensor" {
                    state.imu_ok = Some([0x68, 0x70].contains(&s.who));
                    state.gyro_rad_s = Some(s.gyro.map(|g| (g as f32).to_radians()));
                    state.accel_m_s2 = Some(s.acc.map(|a| a as f32 * G_M_S2 / 1000.0));
                    let (att, note) = attitude_from_gravity(s.acc, s.gyro);
                    state.attitude_rad = att;
                    state.attitude_note = Some(note.into());
                }
                if s.stage == "run" {
                    let link_ok = match s.link.as_str() {
                        "good" => Some(true),
                        "waiting" => None,
                        _ => Some(false),
                    };
                    state.radio = Some(RadioLink {
                        ok: link_ok,
                        rssi_pct: None,
                        age_ms: None,
                    });
                    if s.link == "good" {
                        state.sticks = sticks_from_channels(s.channels);
                    }
                    match s.arm.as_str() {
                        "ready" => {
                            state.arming = Some(ArmingState::Disarmed);
                            state.arming_reasons = Some(ReasonSet::EMPTY);
                        }
                        "armed" => {
                            state.arming = Some(ArmingState::Armed);
                            state.arming_reasons = Some(ReasonSet::EMPTY);
                        }
                        code => {
                            state.arming = Some(ArmingState::Blocked);
                            if let Some(reason) = Reason::from_code(code) {
                                let mut set = ReasonSet::EMPTY;
                                set.add(reason);
                                state.arming_reasons = Some(set);
                            }
                        }
                    }
                    state.loop_us = Some(s.fast[0]);
                    state.loop_max_us = Some(s.fast[1]);
                    state.loop_target_us = Some(LOOP_TARGET_US);
                    state.lost_imu = Some(s.lost);
                }

                let items = rows(s, self.before.as_ref());
                let known_arm_code = Reason::from_code(&s.arm).map(Reason::code);
                for row in &items {
                    state
                        .extra_details
                        .push((Cow::Borrowed(row.name), Cow::Owned(row.value.clone())));
                    if row.code == "motors-image" || Some(row.code) == known_arm_code {
                        continue;
                    }
                    push_item_alarm(&mut state, row);
                }
                if self.unreadable > 1 {
                    state.extra_details.push((
                        Cow::Borrowed("Damaged lines"),
                        Cow::Owned(damaged_lines_text(self.unreadable)),
                    ));
                }
                if let Some((_, _, why, detail)) = active_stop {
                    let (what, todo) = stop_words(why, *detail);
                    state.source_alarms.push(Alarm {
                        level: AlarmLevel::Danger,
                        code: "board-stopped",
                        what: Cow::Owned(format!("{STOP_TITLE}: {what}")),
                        action: Cow::Borrowed(todo),
                    });
                }
                if self.restarts > 0 {
                    let (what, todo) = restarts_words(self.restarts);
                    state.source_alarms.push(Alarm {
                        level: AlarmLevel::Danger,
                        code: "board-restarted",
                        what: Cow::Owned(what),
                        action: Cow::Borrowed(todo),
                    });
                }
                return state;
            }
        }

        if self.status.is_none() && fresh(opened) {
            state.attitude_note = Some(WAITING_TEXT.into());
            return state;
        }

        state.stale = Some(Stale {
            title: Cow::Borrowed(SILENCE_TITLE),
            detail: Cow::Borrowed("No valid line received from the board for more than 1 second."),
            action: Cow::Borrowed(SILENCE_ACTION),
        });
        state.source_alarms.push(Alarm {
            level: AlarmLevel::Danger,
            code: "board-silent",
            what: Cow::Borrowed(SILENCE_TITLE),
            action: Cow::Borrowed(SILENCE_ACTION),
        });
        if self.restarts > 0 {
            let (what, todo) = restarts_words(self.restarts);
            state.source_alarms.push(Alarm {
                level: AlarmLevel::Danger,
                code: "board-restarted",
                what: Cow::Owned(what),
                action: Cow::Borrowed(todo),
            });
        }
        state
    }
}

struct Shared {
    screen: Screen,
    unplugged: bool,
    port_error: Option<String>,
}

/// Reads the board port in a background thread so the HTTP server never blocks on serial I/O.
pub struct BoardSource {
    source_name: String,
    shared: Arc<Mutex<Shared>>,
    stop: Arc<AtomicBool>,
    join: Option<JoinHandle<()>>,
    clock: Arc<dyn Fn() -> u64 + Send + Sync>,
    seq: u64,
}

impl BoardSource {
    pub fn spawn(
        source_name: impl Into<String>,
        mut port: impl Link + Send + 'static,
        clock: impl Fn() -> u64 + Send + Sync + 'static,
    ) -> io::Result<Self> {
        let clock: Arc<dyn Fn() -> u64 + Send + Sync> = Arc::new(clock);
        let mut screen = Screen::default();
        screen.touch(clock());
        let shared = Arc::new(Mutex::new(Shared {
            screen,
            unplugged: false,
            port_error: None,
        }));
        let stop = Arc::new(AtomicBool::new(false));
        let shared_t = Arc::clone(&shared);
        let stop_t = Arc::clone(&stop);
        let clock_t = Arc::clone(&clock);
        let join = thread::Builder::new()
            .name("crossfire-read".into())
            .spawn(move || {
                while !stop_t.load(Ordering::Relaxed) {
                    match port.byte(Duration::from_millis(100)) {
                        Ok(byte) => {
                            let now = clock_t();
                            if let Ok(mut g) = shared_t.lock() {
                                g.screen.byte(byte, now);
                            }
                        }
                        Err(Error::Silent) => {}
                        Err(err) => {
                            if let Ok(mut g) = shared_t.lock() {
                                g.unplugged = true;
                                g.port_error = Some(err.to_string());
                            }
                            break;
                        }
                    }
                }
            })?;
        Ok(Self {
            source_name: source_name.into(),
            shared,
            stop,
            join: Some(join),
            clock,
            seq: 0,
        })
    }
}

impl Source for BoardSource {
    fn next(&mut self) -> State {
        self.seq += 1;
        let now = (self.clock)();
        let Ok(mut g) = self.shared.lock() else {
            let mut s = State::unknown(&self.source_name, false);
            s.seq = self.seq;
            return s;
        };
        let unplugged = g.unplugged;
        let err = g.port_error.clone();
        g.screen
            .ui_state(&self.source_name, now, unplugged, err.as_deref(), self.seq)
    }
}

impl Drop for BoardSource {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CliMode {
    Text {
        path: String,
    },
    Page {
        path: String,
        port: u16,
        open_browser: bool,
    },
}

pub fn parse_args(args: &[String]) -> Result<CliMode, String> {
    let mut page = false;
    let mut port = DEFAULT_PORT;
    let mut port_set = false;
    let mut open_browser = true;
    let mut no_open_set = false;
    let mut path: Option<String> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--page" => page = true,
            "--no-open" => {
                no_open_set = true;
                open_browser = false;
            }
            "--port" => {
                i += 1;
                let raw = args.get(i).ok_or("Missing port number after --port")?;
                port = raw
                    .parse::<u16>()
                    .map_err(|_| format!("Invalid port number: {raw}"))?;
                port_set = true;
            }
            flag if flag.starts_with('-') => return Err(format!("Unknown option: {flag}")),
            value => {
                if path.is_some() {
                    return Err(format!("Unexpected extra argument: {value}"));
                }
                path = Some(value.to_string());
            }
        }
        i += 1;
    }

    let path = path.ok_or("Missing serial port path, for example: /dev/ttyUSB0")?;
    if !page && (port_set || no_open_set) {
        return Err("--port and --no-open require --page".into());
    }
    if page {
        Ok(CliMode::Page {
            path,
            port,
            open_browser,
        })
    } else {
        Ok(CliMode::Text { path })
    }
}
