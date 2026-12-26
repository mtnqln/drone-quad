//! Shared telemetry state and single-function data source interface.
use drivers::arming::{Reason, ReasonSet};
use std::{borrow::Cow, fmt::Write as _};

/// Data older than this is never shown as live. Nine lost samples at 20 Hz.
/// `index.html` has the same number, and a test checks that they are equal.
pub const STALE_MS: u64 = 450;

/// One source of live or simulated data for the interface.
///
/// Any future real board adapter only needs to implement this single method.
pub trait Source {
    /// Returns the next state snapshot.
    fn next(&mut self) -> State;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArmingState {
    Disarmed,
    Armed,
    Blocked,
}

impl ArmingState {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Disarmed => "disarmed",
            Self::Armed => "armed",
            Self::Blocked => "blocked",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlightMode {
    Idle,
    Pilot,
    Descent,
    Cut,
    Stop,
}

impl FlightMode {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::Pilot => "pilot",
            Self::Descent => "descent",
            Self::Cut => "cut",
            Self::Stop => "stop",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sticks {
    /// From -1.0 (left) to 1.0 (right).
    pub roll: Option<f32>,
    /// From -1.0 (back, nose up) to 1.0 (forward, nose down).
    pub pitch: Option<f32>,
    /// From -1.0 (left) to 1.0 (right): the opposite of the kernel axis.
    pub yaw: Option<f32>,
    /// Normalized 0.0..=1.0.
    pub throttle: Option<f32>,
    pub arm_switch: Option<bool>,
    pub assist_switch: Option<bool>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RadioLink {
    pub ok: Option<bool>,
    /// Signal quality in percent (0..=100), if known.
    pub rssi_pct: Option<f32>,
    /// Age of the latest frame in milliseconds, if known.
    pub age_ms: Option<f32>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AlarmLevel {
    Danger,
    Warn,
}

impl AlarmLevel {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Danger => "danger",
            Self::Warn => "warn",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Alarm {
    pub level: AlarmLevel,
    pub code: &'static str,
    pub what: Cow<'static, str>,
    pub action: Cow<'static, str>,
}

/// Source-reported staleness: data is missing, silent, stopped, or disconnected.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Stale {
    pub title: Cow<'static, str>,
    pub detail: Cow<'static, str>,
    pub action: Cow<'static, str>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VerdictKind {
    Ready,
    Flying,
    CannotArm,
    Failsafe,
    Fault,
    Unknown,
}

impl VerdictKind {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Ready => "ready",
            Self::Flying => "flying",
            Self::CannotArm => "cannot-arm",
            Self::Failsafe => "failsafe",
            Self::Fault => "fault",
            Self::Unknown => "unknown",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Verdict {
    pub kind: VerdictKind,
    pub label: &'static str,
    pub summary: Cow<'static, str>,
}

/// What the main screen shows: one state word and one next action.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Screen {
    /// CSS level: `unknown`, `good`, `warning` or `stop`.
    pub level: &'static str,
    pub word: Cow<'static, str>,
    pub action: Cow<'static, str>,
    /// No live value may be shown; every value is unknown.
    pub no_data: bool,
    /// A danger alarm replaces the state and fills the screen.
    pub alarm: bool,
}

/// Complete snapshot shown by the UI. Any unknown value is `None`, never `0`.
#[derive(Clone, Debug, PartialEq)]
pub struct State {
    pub source_name: String,
    pub is_demo: bool,
    /// The program on the board cannot turn a motor: never say that it is ready to fly.
    pub no_motors: bool,
    pub demo_event: Option<&'static str>,
    pub seq: u64,
    pub time_us: Option<u64>,
    pub arming: Option<ArmingState>,
    pub mode: Option<FlightMode>,
    pub arming_reasons: Option<ReasonSet>,
    /// `[roll, pitch, yaw]` in radians, kernel axes: right, nose down and left are positive.
    pub attitude_rad: Option<[Option<f32>; 3]>,
    pub attitude_note: Option<String>,
    pub stale: Option<Stale>,
    pub source_alarms: Vec<Alarm>,
    pub extra_details: Vec<(Cow<'static, str>, Cow<'static, str>)>,
    pub sticks: Option<Sticks>,
    pub radio: Option<RadioLink>,
    /// Normalized motor outputs M1..M4 (`0.0..=1.0`), `None` if unknown.
    pub motors: [Option<f32>; 4],
    pub imu_ok: Option<bool>,
    pub gyro_rad_s: Option<[f32; 3]>,
    pub accel_m_s2: Option<[f32; 3]>,
    pub battery_v: Option<f32>,
    pub altitude_m: Option<f32>,
    pub loop_us: Option<u32>,
    pub loop_max_us: Option<u32>,
    pub loop_target_us: Option<u32>,
    pub lost_imu: Option<u32>,
    pub lost_radio: Option<u32>,
}

fn reason_level(reason: Reason, blocked: bool) -> AlarmLevel {
    match reason {
        Reason::Imu
        | Reason::Battery
        | Reason::Motors
        | Reason::KernelStop
        | Reason::RadioLost
        | Reason::MotorDirections => AlarmLevel::Danger,
        _ if blocked => AlarmLevel::Danger,
        _ => AlarmLevel::Warn,
    }
}

fn push_alarm(alarms: &mut Vec<Alarm>, alarm: Alarm) {
    if alarms.iter().any(|a| a.code == alarm.code) {
        return;
    }
    alarms.push(alarm);
}

fn push_reason(alarms: &mut Vec<Alarm>, reason: Reason, blocked: bool) {
    let info = reason.info();
    push_alarm(
        alarms,
        Alarm {
            level: reason_level(reason, blocked),
            code: info.code,
            what: Cow::Borrowed(info.sentence),
            action: Cow::Borrowed(info.action),
        },
    );
}

fn is_fault_reason(reason: Reason) -> bool {
    matches!(
        reason,
        Reason::Imu | Reason::KernelStop | Reason::RadioLost | Reason::Motors
    )
}

impl State {
    pub fn unknown(source_name: impl Into<String>, is_demo: bool) -> Self {
        Self {
            source_name: source_name.into(),
            is_demo,
            no_motors: false,
            demo_event: None,
            seq: 0,
            time_us: None,
            arming: None,
            mode: None,
            arming_reasons: None,
            attitude_rad: None,
            attitude_note: None,
            stale: None,
            source_alarms: Vec::new(),
            extra_details: Vec::new(),
            sticks: None,
            radio: None,
            motors: [None; 4],
            imu_ok: None,
            gyro_rad_s: None,
            accel_m_s2: None,
            battery_v: None,
            altitude_m: None,
            loop_us: None,
            loop_max_us: None,
            loop_target_us: None,
            lost_imu: None,
            lost_radio: None,
        }
    }

    /// What stays true of this snapshot when its source goes silent: nothing live, so
    /// every value is unknown. Only one alarm stays: a program that can turn the motors
    /// is still dangerous without data.
    pub fn silent(&self) -> Self {
        let mut silent = Self::unknown(self.source_name.clone(), self.is_demo);
        silent.stale = Some(self.stale.clone().unwrap_or(Stale {
            title: Cow::Borrowed("Data stopped"),
            detail: Cow::Borrowed("The last values are too old to show."),
            action: Cow::Borrowed(""),
        }));
        silent.source_alarms = self
            .alarms()
            .into_iter()
            .filter(|a| a.code == "motors-image")
            .collect();
        silent
    }

    /// Active alarms ordered most urgent first. All arming refusal wording comes
    /// directly from `drivers::arming::REASONS`.
    pub fn alarms(&self) -> Vec<Alarm> {
        let mut alarms = Vec::new();
        let blocked = self.arming == Some(ArmingState::Blocked);

        for alarm in self
            .source_alarms
            .iter()
            .filter(|a| a.level == AlarmLevel::Danger)
        {
            push_alarm(&mut alarms, alarm.clone());
        }

        if self.mode == Some(FlightMode::Descent) {
            push_alarm(
                &mut alarms,
                Alarm {
                    level: AlarmLevel::Danger,
                    code: "failsafe-descent",
                    what: Cow::Borrowed("Radio link lost in flight — soft descent is active."),
                    action: Cow::Borrowed(
                        "Restore the transmitter link or stay clear and disarm once on the ground.",
                    ),
                },
            );
        }

        if let Some(reasons) = self.arming_reasons {
            for reason in reasons.iter() {
                push_reason(&mut alarms, reason, blocked);
            }
        }

        if self.imu_ok == Some(false) {
            push_reason(&mut alarms, Reason::Imu, true);
        }
        if self.mode == Some(FlightMode::Cut) {
            push_reason(&mut alarms, Reason::RadioLost, true);
        }
        if self.mode == Some(FlightMode::Stop) && self.imu_ok != Some(false) {
            push_reason(&mut alarms, Reason::KernelStop, true);
        }
        let has_radio_alarm = alarms
            .iter()
            .chain(self.source_alarms.iter())
            .any(|a| matches!(a.code, "radio" | "radio-link"));
        if self.radio.and_then(|r| r.ok) == Some(false)
            && self.mode != Some(FlightMode::Descent)
            && !has_radio_alarm
        {
            push_reason(&mut alarms, Reason::Radio, blocked);
        }

        for alarm in self
            .source_alarms
            .iter()
            .filter(|a| a.level == AlarmLevel::Warn)
        {
            push_alarm(&mut alarms, alarm.clone());
        }

        alarms
    }

    /// Beginner summary: can I fly, and if not, why.
    pub fn verdict(&self) -> Verdict {
        let alarms = self.alarms();
        let has_source_danger = self
            .source_alarms
            .iter()
            .any(|a| a.level == AlarmLevel::Danger);

        if let Some(stale) = &self.stale {
            let first_danger = alarms.first().filter(|a| a.level == AlarmLevel::Danger);
            let label = if first_danger.is_some_and(|a| a.code == "motors-image") {
                "STOPPED — FAULT"
            } else {
                "NO LIVE DATA"
            };
            let summary = first_danger.map_or_else(|| stale.title.clone(), |a| a.what.clone());
            return Verdict {
                kind: VerdictKind::Fault,
                label,
                summary,
            };
        }

        if has_source_danger {
            let summary = alarms.first().map_or_else(
                || Cow::Borrowed("Source reported a critical fault."),
                |a| a.what.clone(),
            );
            return Verdict {
                kind: VerdictKind::Fault,
                label: "STOPPED — FAULT",
                summary,
            };
        }

        let Some(arming) = self.arming else {
            return Verdict {
                kind: VerdictKind::Unknown,
                label: "STATUS UNKNOWN",
                summary: Cow::Borrowed("Waiting for complete status from the drone. Do not fly."),
            };
        };

        if self.mode == Some(FlightMode::Descent) {
            return Verdict {
                kind: VerdictKind::Failsafe,
                label: "FAILSAFE DESCENT",
                summary: Cow::Borrowed("Radio link lost in flight. Drone is descending slowly."),
            };
        }

        let has_fault = matches!(self.mode, Some(FlightMode::Stop | FlightMode::Cut))
            || self.imu_ok == Some(false)
            || (arming == ArmingState::Blocked
                && self
                    .arming_reasons
                    .is_some_and(|rs| rs.iter().any(is_fault_reason)));

        if has_fault {
            let summary = alarms.first().map_or_else(
                || Cow::Borrowed("Motors stopped for safety."),
                |a| a.what.clone(),
            );
            return Verdict {
                kind: VerdictKind::Fault,
                label: "STOPPED — FAULT",
                summary,
            };
        }

        if arming == ArmingState::Armed && matches!(self.mode, Some(FlightMode::Pilot) | None) {
            if self.no_motors {
                return Verdict {
                    kind: VerdictKind::Flying,
                    label: "ARMED — TEST ONLY",
                    summary: Cow::Borrowed("This program cannot turn a motor."),
                };
            }
            return if self.mode.is_some() {
                Verdict {
                    kind: VerdictKind::Flying,
                    label: "FLYING",
                    summary: Cow::Borrowed("Armed and under pilot control."),
                }
            } else {
                Verdict {
                    kind: VerdictKind::Flying,
                    label: "ARMED",
                    summary: Cow::Borrowed("Board reports armed."),
                }
            };
        }

        if !alarms.is_empty() || arming == ArmingState::Blocked {
            let summary = alarms.first().map_or_else(
                || Cow::Borrowed("Arming is currently blocked."),
                |a| a.what.clone(),
            );
            return Verdict {
                kind: VerdictKind::CannotArm,
                label: "CANNOT FLY YET",
                summary,
            };
        }

        let checks_confirmed = arming == ArmingState::Disarmed
            && matches!(self.mode, Some(FlightMode::Idle) | None)
            && self.arming_reasons == Some(ReasonSet::EMPTY)
            && self.imu_ok == Some(true)
            && self.radio.and_then(|r| r.ok) == Some(true);

        if checks_confirmed && self.no_motors {
            Verdict {
                kind: VerdictKind::Ready,
                label: "CHECKS OK — TEST ONLY",
                summary: Cow::Borrowed("This program cannot turn a motor. It cannot fly."),
            }
        } else if checks_confirmed {
            Verdict {
                kind: VerdictKind::Ready,
                label: "READY TO FLY",
                summary: Cow::Borrowed(
                    "All checks passed. Flip the arm switch with low throttle when clear.",
                ),
            }
        } else {
            Verdict {
                kind: VerdictKind::Unknown,
                label: "STATUS UNKNOWN",
                summary: Cow::Borrowed(
                    "Some safety checks are unknown. Do not fly until confirmed.",
                ),
            }
        }
    }

    fn has_live_data(&self) -> bool {
        self.time_us.is_some()
            || self.arming.is_some()
            || self.mode.is_some()
            || self.attitude_rad.is_some()
            || self.sticks.is_some()
            || self.radio.is_some()
            || self.imu_ok.is_some()
            || self.battery_v.is_some()
            || self.altitude_m.is_some()
            || self.motors.iter().any(Option::is_some)
            || !self.extra_details.is_empty()
            || !self.source_alarms.is_empty()
    }

    /// Main screen rules. Alarms and warnings come from `alarms()`, so the page
    /// never repeats them in JavaScript.
    pub fn screen(&self) -> Screen {
        let alarms = self.alarms();
        let first_danger = alarms.iter().find(|a| a.level == AlarmLevel::Danger);
        if self.stale.is_some() || !self.has_live_data() {
            if let Some(alarm) = first_danger.filter(|a| a.code == "motors-image") {
                return Screen {
                    level: "stop",
                    word: alarm.what.clone(),
                    action: alarm.action.clone(),
                    no_data: true,
                    alarm: true,
                };
            }
            let action = self
                .stale
                .as_ref()
                .map(|s| s.action.clone())
                .filter(|a| !a.is_empty())
                .unwrap_or(Cow::Borrowed(
                    "Check the cable, then reload the page. Do not fly.",
                ));
            return Screen {
                level: "unknown",
                word: Cow::Borrowed("No data"),
                action,
                no_data: true,
                alarm: false,
            };
        }

        if let Some(alarm) = first_danger {
            return Screen {
                level: "stop",
                word: alarm.what.clone(),
                action: alarm.action.clone(),
                no_data: false,
                alarm: true,
            };
        }

        let verdict = self.verdict();
        if matches!(verdict.kind, VerdictKind::Fault | VerdictKind::Failsafe) {
            return Screen {
                level: "stop",
                word: Cow::Borrowed("Stopped — fault"),
                action: Cow::Borrowed("Do not fly. Check the drone."),
                no_data: false,
                alarm: true,
            };
        }

        if let Some(alarm) = alarms.iter().find(|a| a.level == AlarmLevel::Warn) {
            return Screen {
                level: "warning",
                word: alarm.what.clone(),
                action: alarm.action.clone(),
                no_data: false,
                alarm: false,
            };
        }

        match verdict.kind {
            VerdictKind::Ready if self.no_motors => Screen {
                level: "good",
                word: Cow::Borrowed("Checks OK — TEST ONLY"),
                action: verdict.summary,
                no_data: false,
                alarm: false,
            },
            VerdictKind::Ready => Screen {
                level: "good",
                word: Cow::Borrowed("Ready to fly"),
                action: Cow::Borrowed("Flip the arm switch with low throttle when clear."),
                no_data: false,
                alarm: false,
            },
            VerdictKind::Flying if self.no_motors => Screen {
                level: "good",
                word: Cow::Borrowed("Armed — TEST ONLY"),
                action: verdict.summary,
                no_data: false,
                alarm: false,
            },
            VerdictKind::Flying if self.mode.is_some() => Screen {
                level: "good",
                word: Cow::Borrowed("Flying"),
                action: Cow::Borrowed("Keep clear of people. Land and disarm before handling."),
                no_data: false,
                alarm: false,
            },
            VerdictKind::Flying => Screen {
                level: "good",
                word: Cow::Borrowed("Armed"),
                action: Cow::Borrowed("Disarm before touching the drone."),
                no_data: false,
                alarm: false,
            },
            VerdictKind::CannotArm => Screen {
                level: "warning",
                word: Cow::Borrowed("Cannot fly yet"),
                action: verdict.summary,
                no_data: false,
                alarm: false,
            },
            VerdictKind::Unknown => Screen {
                level: "warning",
                word: Cow::Borrowed("Status unknown"),
                action: verdict.summary,
                no_data: false,
                alarm: false,
            },
            VerdictKind::Fault | VerdictKind::Failsafe => unreachable!(),
        }
    }

    pub fn to_json(&self) -> String {
        let mut out = String::with_capacity(1024);
        out.push('{');

        push_key(&mut out, "source_name");
        push_str(&mut out, &self.source_name);

        out.push(',');
        push_key(&mut out, "is_demo");
        push_bool(&mut out, self.is_demo);

        out.push(',');
        push_key(&mut out, "demo_event");
        push_opt_str(&mut out, self.demo_event);

        out.push(',');
        push_key(&mut out, "seq");
        let _ = write!(out, "{}", self.seq);

        out.push(',');
        push_key(&mut out, "time_us");
        push_opt_u64(&mut out, self.time_us);

        out.push(',');
        push_key(&mut out, "arming");
        push_opt_str(&mut out, self.arming.map(ArmingState::as_str));

        out.push(',');
        push_key(&mut out, "mode");
        push_opt_str(&mut out, self.mode.map(FlightMode::as_str));

        out.push(',');
        push_key(&mut out, "verdict");
        let verdict = self.verdict();
        out.push('{');
        push_key(&mut out, "kind");
        push_str(&mut out, verdict.kind.as_str());
        out.push(',');
        push_key(&mut out, "label");
        push_str(&mut out, verdict.label);
        out.push(',');
        push_key(&mut out, "summary");
        push_str(&mut out, &verdict.summary);
        out.push('}');

        out.push(',');
        push_key(&mut out, "screen");
        let screen = self.screen();
        out.push('{');
        push_key(&mut out, "level");
        push_str(&mut out, screen.level);
        out.push(',');
        push_key(&mut out, "word");
        push_str(&mut out, &screen.word);
        out.push(',');
        push_key(&mut out, "action");
        push_str(&mut out, &screen.action);
        out.push(',');
        push_key(&mut out, "no_data");
        push_bool(&mut out, screen.no_data);
        out.push(',');
        push_key(&mut out, "alarm");
        push_bool(&mut out, screen.alarm);
        out.push('}');

        out.push(',');
        push_key(&mut out, "stale");
        match &self.stale {
            None => out.push_str("null"),
            Some(stale) => {
                out.push('{');
                push_key(&mut out, "title");
                push_str(&mut out, &stale.title);
                out.push(',');
                push_key(&mut out, "detail");
                push_str(&mut out, &stale.detail);
                out.push(',');
                push_key(&mut out, "action");
                push_str(&mut out, &stale.action);
                out.push('}');
            }
        }

        out.push(',');
        push_key(&mut out, "alarms");
        let alarms = self.alarms();
        out.push('[');
        for (i, alarm) in alarms.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            out.push('{');
            push_key(&mut out, "level");
            push_str(&mut out, alarm.level.as_str());
            out.push(',');
            push_key(&mut out, "code");
            push_str(&mut out, alarm.code);
            out.push(',');
            push_key(&mut out, "what");
            push_str(&mut out, &alarm.what);
            out.push(',');
            push_key(&mut out, "action");
            push_str(&mut out, &alarm.action);
            out.push('}');
        }
        out.push(']');

        out.push(',');
        push_key(&mut out, "arming_reasons");
        match self.arming_reasons {
            None => out.push_str("null"),
            Some(reasons) => {
                out.push('[');
                for (i, reason) in reasons.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    let info = reason.info();
                    out.push('{');
                    push_key(&mut out, "code");
                    push_str(&mut out, info.code);
                    out.push(',');
                    push_key(&mut out, "sentence");
                    push_str(&mut out, info.sentence);
                    out.push(',');
                    push_key(&mut out, "action");
                    push_str(&mut out, info.action);
                    out.push('}');
                }
                out.push(']');
            }
        }

        out.push(',');
        push_key(&mut out, "attitude_rad");
        push_opt_opt_vec3(&mut out, self.attitude_rad, 4);

        out.push(',');
        push_key(&mut out, "attitude_note");
        push_opt_str(&mut out, self.attitude_note.as_deref());

        out.push(',');
        push_key(&mut out, "sticks");
        match self.sticks {
            None => out.push_str("null"),
            Some(s) => {
                out.push('{');
                push_key(&mut out, "roll");
                push_opt_f32(&mut out, s.roll, 3);
                out.push(',');
                push_key(&mut out, "pitch");
                push_opt_f32(&mut out, s.pitch, 3);
                out.push(',');
                push_key(&mut out, "yaw");
                push_opt_f32(&mut out, s.yaw, 3);
                out.push(',');
                push_key(&mut out, "throttle");
                push_opt_f32(&mut out, s.throttle, 3);
                out.push(',');
                push_key(&mut out, "arm_switch");
                push_opt_bool(&mut out, s.arm_switch);
                out.push(',');
                push_key(&mut out, "assist_switch");
                push_opt_bool(&mut out, s.assist_switch);
                out.push('}');
            }
        }

        out.push(',');
        push_key(&mut out, "radio");
        match self.radio {
            None => out.push_str("null"),
            Some(r) => {
                out.push('{');
                push_key(&mut out, "ok");
                push_opt_bool(&mut out, r.ok);
                out.push(',');
                push_key(&mut out, "rssi_pct");
                push_opt_f32(&mut out, r.rssi_pct, 1);
                out.push(',');
                push_key(&mut out, "age_ms");
                push_opt_f32(&mut out, r.age_ms, 1);
                out.push('}');
            }
        }

        out.push(',');
        push_key(&mut out, "motors");
        out.push('[');
        for (i, m) in self.motors.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            push_opt_f32(&mut out, *m, 3);
        }
        out.push(']');

        out.push(',');
        push_key(&mut out, "imu_ok");
        push_opt_bool(&mut out, self.imu_ok);

        out.push(',');
        push_key(&mut out, "gyro_rad_s");
        push_opt_vec3(&mut out, self.gyro_rad_s, 3);

        out.push(',');
        push_key(&mut out, "accel_m_s2");
        push_opt_vec3(&mut out, self.accel_m_s2, 2);

        out.push(',');
        push_key(&mut out, "battery_v");
        push_opt_f32(&mut out, self.battery_v, 2);

        out.push(',');
        push_key(&mut out, "altitude_m");
        push_opt_f32(&mut out, self.altitude_m, 2);

        out.push(',');
        push_key(&mut out, "loop_us");
        push_opt_u32(&mut out, self.loop_us);

        out.push(',');
        push_key(&mut out, "loop_max_us");
        push_opt_u32(&mut out, self.loop_max_us);

        out.push(',');
        push_key(&mut out, "loop_target_us");
        push_opt_u32(&mut out, self.loop_target_us);

        out.push(',');
        push_key(&mut out, "lost_imu");
        push_opt_u32(&mut out, self.lost_imu);

        out.push(',');
        push_key(&mut out, "lost_radio");
        push_opt_u32(&mut out, self.lost_radio);

        out.push(',');
        push_key(&mut out, "extra_details");
        out.push('[');
        for (i, (label, value)) in self.extra_details.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            out.push('{');
            push_key(&mut out, "label");
            push_str(&mut out, label);
            out.push(',');
            push_key(&mut out, "value");
            push_str(&mut out, value);
            out.push('}');
        }
        out.push(']');

        out.push('}');
        out
    }
}

fn push_key(out: &mut String, key: &str) {
    push_str(out, key);
    out.push(':');
}

fn push_str(out: &mut String, s: &str) {
    out.push('"');
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

fn push_opt_str(out: &mut String, s: Option<&str>) {
    match s {
        Some(v) => push_str(out, v),
        None => out.push_str("null"),
    }
}

fn push_bool(out: &mut String, v: bool) {
    out.push_str(if v { "true" } else { "false" });
}

fn push_opt_bool(out: &mut String, v: Option<bool>) {
    match v {
        Some(b) => push_bool(out, b),
        None => out.push_str("null"),
    }
}

fn push_opt_u32(out: &mut String, v: Option<u32>) {
    match v {
        Some(n) => {
            let _ = write!(out, "{n}");
        }
        None => out.push_str("null"),
    }
}

fn push_opt_u64(out: &mut String, v: Option<u64>) {
    match v {
        Some(n) => {
            let _ = write!(out, "{n}");
        }
        None => out.push_str("null"),
    }
}

fn push_opt_f32(out: &mut String, v: Option<f32>, prec: usize) {
    match v {
        Some(x) if x.is_finite() => {
            let _ = write!(out, "{x:.prec$}");
        }
        _ => out.push_str("null"),
    }
}

fn push_opt_vec3(out: &mut String, v: Option<[f32; 3]>, prec: usize) {
    match v {
        None => out.push_str("null"),
        Some([a, b, c]) => {
            out.push('[');
            push_opt_f32(out, Some(a), prec);
            out.push(',');
            push_opt_f32(out, Some(b), prec);
            out.push(',');
            push_opt_f32(out, Some(c), prec);
            out.push(']');
        }
    }
}

fn push_opt_opt_vec3(out: &mut String, v: Option<[Option<f32>; 3]>, prec: usize) {
    match v {
        None => out.push_str("null"),
        Some([a, b, c]) => {
            out.push('[');
            push_opt_f32(out, a, prec);
            out.push(',');
            push_opt_f32(out, b, prec);
            out.push(',');
            push_opt_f32(out, c, prec);
            out.push(']');
        }
    }
}
