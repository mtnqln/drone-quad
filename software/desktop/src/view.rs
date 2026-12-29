//! What the window shows, as text and numbers. No window code here, and no safety rule:
//! the state, the alarms and the main screen come from `ui::state`.
use crate::feed::Sample;
use std::{
    borrow::Cow,
    time::{Duration, Instant},
};
use ui::state::{Alarm, ArmingState, FlightMode, Screen, Stale, State, STALE_MS};

pub const MAX_AGE: Duration = Duration::from_millis(STALE_MS);

/// One line of "Details". `None` is unknown.
pub type Row = (Cow<'static, str>, Option<String>);

/// Everything to draw, already decided.
pub struct View {
    pub name: String,
    pub demo: bool,
    /// How fresh the data is, in one or two words.
    pub fresh: &'static str,
    pub screen: Screen,
    /// The live values. All of them are unknown when `screen.no_data` is true.
    pub values: State,
    pub alarms: Vec<Alarm>,
    pub stale: Option<Stale>,
    pub rate_hz: Option<f32>,
}

impl View {
    /// `stopped` is true when the source can never send again.
    pub fn new(sample: Option<&Sample>, stopped: bool, now: Instant) -> Self {
        let old = stopped || sample.is_none_or(|s| now.saturating_duration_since(s.at) > MAX_AGE);
        let mut state = match sample {
            None => State::unknown("Waiting for data", false),
            Some(s) if old => s.state.silent(),
            Some(s) => s.state.clone(),
        };
        let no_data = state.screen().no_data;
        let fresh = match (sample, stopped) {
            (_, true) => "Stream stopped",
            (None, _) => "No data",
            (Some(_), _) if old || (no_data && state.stale.is_some()) => "Old data",
            _ if no_data => "No data",
            _ => "Live",
        };
        // The default action speaks of a web page. This one is for a window.
        if no_data {
            let stale = state.stale.get_or_insert(Stale {
                title: Cow::Borrowed("No data"),
                detail: Cow::Borrowed("The source gave no value."),
                action: Cow::Borrowed(""),
            });
            if stale.action.is_empty() {
                stale.action =
                    Cow::Borrowed("Check the cable, then start this program again. Do not fly.");
            }
        }
        Self {
            screen: state.screen(),
            alarms: state.alarms(),
            stale: state.stale.clone(),
            demo: state.is_demo,
            rate_hz: sample.and_then(|s| s.rate_hz).filter(|_| !no_data),
            name: if state.source_name.is_empty() {
                "Local source".into()
            } else {
                state.source_name.clone()
            },
            values: if no_data {
                State::unknown("", state.is_demo)
            } else {
                state
            },
            fresh,
        }
    }

    /// Battery, radio and time on.
    pub fn readouts(&self) -> [(&'static str, String); 3] {
        let v = &self.values;
        let known = |x: Option<String>| x.unwrap_or_else(|| "unknown".into());
        let radio = match self.link() {
            Some("OK") => self.signal().or(Some("OK".into())),
            link => link.map(Into::into),
        };
        [
            ("Battery", known(number(v.battery_v, 1, " V"))),
            ("Radio", known(radio)),
            ("Time on", known(v.time_us.map(minutes))),
        ]
    }

    fn link(&self) -> Option<&'static str> {
        let ok = self.values.radio?.ok?;
        Some(if ok { "OK" } else { "Lost" })
    }

    fn signal(&self) -> Option<String> {
        number(self.values.radio?.rssi_pct, 0, "%")
    }

    /// Left and right stick, `[x, y]` from -1 to 1, up is positive. `None` is unknown.
    pub fn sticks(&self) -> [Option<[f32; 2]>; 2] {
        let s = self.values.sticks.unwrap_or_default();
        let both = |x, y| Some([finite(x)?.clamp(-1.0, 1.0), finite(y)?.clamp(-1.0, 1.0)]);
        [
            both(s.yaw, s.throttle.map(|t| t * 2.0 - 1.0)),
            both(s.roll, s.pitch),
        ]
    }

    /// Roll, pitch and yaw in radians, when roll and pitch are known. An unknown yaw is
    /// drawn straight ahead, and "Details" says that it is unknown.
    pub fn pose(&self) -> Option<[f32; 3]> {
        let [roll, pitch, yaw] = self.values.attitude_rad?;
        Some([finite(roll)?, finite(pitch)?, finite(yaw).unwrap_or(0.0)])
    }

    /// Motor outputs from 0 to 1.
    pub fn motors(&self) -> [(&'static str, Option<f32>); 4] {
        let m = self
            .values
            .motors
            .map(|m| finite(m).map(|m| m.clamp(0.0, 1.0)));
        [
            ("M1 rear-right", m[0]),
            ("M2 front-right", m[1]),
            ("M3 rear-left", m[2]),
            ("M4 front-left", m[3]),
        ]
    }

    pub fn state_rows(&self) -> Vec<Row> {
        let v = &self.values;
        let verdict = (!self.screen.no_data).then(|| v.verdict());
        let [roll, pitch, yaw] = v.attitude_rad.unwrap_or_default();
        let mut rows = vec![
            row(
                "Arming",
                v.arming.map(|a| {
                    match a {
                        ArmingState::Disarmed => "Disarmed",
                        ArmingState::Armed => "Armed",
                        ArmingState::Blocked => "Blocked",
                    }
                    .into()
                }),
            ),
            row(
                "Mode",
                v.mode.map(|m| {
                    match m {
                        FlightMode::Idle => "Idle",
                        FlightMode::Pilot => "Pilot",
                        FlightMode::Descent => "Failsafe descent",
                        FlightMode::Cut => "Motors cut",
                        FlightMode::Stop => "Stopped",
                    }
                    .into()
                }),
            ),
            row("Verdict", verdict.as_ref().map(|v| v.label.into())),
            row("Checks", verdict.map(|v| v.summary.into())),
            row("Sensor", sensor(v.imu_ok)),
            row("Battery", number(v.battery_v, 2, " V")),
            // Kernel axes: right, nose down and left are positive.
            row("Roll", degrees(roll, "right", "left")),
            row("Pitch", degrees(pitch, "down", "up")),
            row("Yaw", degrees(yaw, "left", "right")),
        ];
        if let Some(note) = v.attitude_note.as_ref().filter(|n| !n.is_empty()) {
            rows.push(row("Attitude note", Some(note.clone())));
        }
        rows
    }

    /// Formatted stick description for accessible labels and "Details":
    /// `0` = left (throttle, yaw), `1` = right (pitch, roll).
    pub fn stick_caption(&self, index: usize) -> Option<String> {
        let s = self.values.sticks.unwrap_or_default();
        let pair = |a: &str, x: Option<String>, b: &str, y: Option<String>| {
            Some(format!("{a} {} · {b} {}", x?, y?))
        };
        match index {
            0 => {
                let throttle = number(s.throttle.map(|t| t * 100.0), 0, "%");
                pair("throttle", throttle, "yaw", percent(s.yaw))
            }
            _ => pair("pitch", percent(s.pitch), "roll", percent(s.roll)),
        }
    }

    pub fn link_rows(&self) -> Vec<Row> {
        let v = &self.values;
        let s = v.sticks.unwrap_or_default();
        let age = v.radio.and_then(|r| number(r.age_ms, 0, " ms"));
        let signal = (self.signal().is_some() || age.is_some()).then(|| {
            format!(
                "{} · age {}",
                self.signal().unwrap_or("Unknown".into()),
                age.unwrap_or("unknown".into())
            )
        });
        let on = |x: Option<bool>| x.map(|x| if x { "ON" } else { "OFF" }.into());
        let mut rows = vec![
            row("Radio link", self.link().map(Into::into)),
            row("Signal", signal),
            row("Left stick", self.stick_caption(0)),
            row("Right stick", self.stick_caption(1)),
            row("Arm switch", on(s.arm_switch)),
            row("Assist switch", on(s.assist_switch)),
        ];
        if let Some(event) = v.demo_event {
            rows.push(row("Demo event", Some(event.into())));
        }
        rows
    }

    pub fn raw_rows(&self) -> Vec<Row> {
        let v = &self.values;
        let us = |x: Option<u32>| x.map(|x| format!("{x} µs"));
        let count = |x: Option<u32>| x.map(|x| x.to_string());
        let gyro = |i: usize| number(v.gyro_rad_s.map(|g| g[i]), 3, " rad/s");
        let accel = v
            .accel_m_s2
            .filter(|a| a.iter().all(|x| x.is_finite()))
            .map(|[x, y, z]| format!("{x:.2}, {y:.2}, {z:.2} m/s²"));
        let rate = number(self.rate_hz, 1, " Hz").unwrap_or("rate unknown".into());
        let codes = v.arming_reasons.map(|reasons| {
            let codes: Vec<_> = reasons.iter().map(|r| r.info().code).collect();
            if codes.is_empty() {
                "None".into()
            } else {
                codes.join(", ")
            }
        });
        let loop_name = if v.is_demo {
            "Loop time (this PC)"
        } else {
            "Loop time"
        };
        vec![
            row(loop_name, us(v.loop_us)),
            row("Worst loop time", us(v.loop_max_us)),
            row("Target period", us(v.loop_target_us)),
            row("Lost sensor readings", count(v.lost_imu)),
            row("Lost radio frames", count(v.lost_radio)),
            row("IMU health", sensor(v.imu_ok)),
            row("Gyro X (roll)", gyro(0)),
            row("Gyro Y (pitch)", gyro(1)),
            row("Gyro Z (yaw)", gyro(2)),
            row("Accel X / Y / Z", accel),
            row("Altitude", number(v.altitude_m, 2, " m")),
            row(
                "Drone clock",
                v.time_us.map(|t| format!("{:.2} s", t as f64 / 1e6)),
            ),
            row(
                "Sample / stream rate",
                (!self.screen.no_data).then(|| format!("#{} ({rate})", v.seq)),
            ),
            row("Refusal codes", codes),
        ]
    }

    pub fn stale_rows(&self) -> Vec<Row> {
        let Some(s) = &self.stale else {
            return Vec::new();
        };
        vec![
            row("Problem", Some(s.title.to_string())),
            row("Detail", Some(s.detail.to_string())),
            row("What to do", Some(s.action.to_string())),
        ]
    }

    pub fn extra_rows(&self) -> Vec<Row> {
        let extra = self.values.extra_details.iter();
        extra
            .map(|(label, value)| (label.clone(), Some(value.to_string())))
            .collect()
    }
}

fn row(label: &'static str, value: Option<String>) -> Row {
    (Cow::Borrowed(label), value)
}

/// A value that is not a number is unknown.
fn finite(x: Option<f32>) -> Option<f32> {
    x.filter(|x| x.is_finite())
}

fn number(x: Option<f32>, digits: usize, unit: &str) -> Option<String> {
    finite(x).map(|x| format!("{x:.digits$}{unit}"))
}

fn percent(x: Option<f32>) -> Option<String> {
    let p = (finite(x)? * 100.0).round() as i32;
    Some(if p > 0 {
        format!("+{p}%")
    } else {
        format!("{p}%")
    })
}

fn degrees(rad: Option<f32>, plus: &str, minus: &str) -> Option<String> {
    let d = finite(rad)?.to_degrees();
    let side = if d > 0.0 { plus } else { minus };
    Some(if d.abs() < 0.05 {
        "0.0°".into()
    } else {
        format!("{:.1}° {side}", d.abs())
    })
}

fn sensor(ok: Option<bool>) -> Option<String> {
    ok.map(|ok| if ok { "OK" } else { "FAULT" }.into())
}

fn minutes(us: u64) -> String {
    let s = us / 1_000_000;
    format!("{}:{:02}", s / 60, s % 60)
}
