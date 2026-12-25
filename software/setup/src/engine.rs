use crate::board::{
    parse_list, parse_read, ArmingStatus, Board, Description, LinkError, ParsedList, ParsedRead,
};
use crate::live::{format_reasons, Movement, Reading};
use drivers::arming::Reason;
use settings::{Kind, Shown, COUNT};

const TOTAL_STEPS: usize = 7;

const RADIO_SETTINGS: [&str; 10] = [
    "radio",
    "roll",
    "pitch",
    "yaw",
    "throttle",
    "arm",
    "assist",
    "max_tilt",
    "max_yaw_rate",
    "feel",
];

const SBUS_LOSS: &str = "S-BUS: RadioLink receivers can hold the last stick values when the transmitter is off. Set the throttle failsafe (F/S) on the transmitter, save and restart the board, then type check here and turn the transmitter off. Without failsafe=1, do not fly.";

const SWAP_ROLES: [&str; 6] = ["roll", "pitch", "yaw", "throttle", "arm", "assist"];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    Propellers,
    Connect,
    Sensor,
    Radio,
    Failsafe,
    Motors,
    Summary,
    Confirm,
    Save,
    Disconnected,
    SaveFailed,
    Done,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Screen {
    pub step: Step,
    pub step_number: usize,
    pub total_steps: usize,
    pub title: String,
    pub body: Vec<String>,
    pub warning: Option<String>,
    pub question: Option<String>,
    pub choices: Vec<String>,
    pub finished: bool,
    pub ok: bool,
}

#[derive(Clone, Copy)]
enum ResumeStep {
    Sensor,
    Radio,
    Failsafe,
    Motors,
    Review,
}

enum RadioMode {
    Overview,
    PickSetting,
    EditValue { name: String, details: ParsedRead },
    PickFeel { details: ParsedRead },
    Swap,
}

enum FailsafeMode {
    Overview,
    AskChannel,
    AskLow { channel: String },
    AskHigh { channel: String, low: String },
}

enum Mode {
    Propellers,
    Connect { connected: bool },
    Sensor { editing: bool },
    Radio(RadioMode),
    Failsafe(FailsafeMode),
    Motors { editing: bool },
    Summary,
    Confirm,
    Save,
    Disconnected { resume_to: ResumeStep },
    SaveFailed,
    Done { ok: bool },
}

pub struct Session<B: Board> {
    board: B,
    desc: Description,
    pending: Option<(Movement, Reading)>,
    live_reasons: Option<Vec<Reason>>,
    mode: Mode,
    list: Option<ParsedList>,
    sensor_read: Option<ParsedRead>,
    motor_outputs_read: Option<ParsedRead>,
    motor_dirs_read: Option<ParsedRead>,
    info: Option<String>,
    warning: Option<String>,
}

impl<B: Board> Session<B> {
    pub fn new(board: B) -> Self {
        Self::with_description(board, Description::GENERIC)
    }

    pub fn with_description(board: B, desc: Description) -> Self {
        Self {
            board,
            desc,
            pending: None,
            live_reasons: None,
            mode: Mode::Propellers,
            list: None,
            sensor_read: None,
            motor_outputs_read: None,
            motor_dirs_read: None,
            info: None,
            warning: None,
        }
    }

    pub fn description(&self) -> &Description {
        &self.desc
    }

    pub fn is_done(&self) -> bool {
        matches!(self.mode, Mode::Done { .. })
    }

    pub fn is_ok(&self) -> bool {
        matches!(self.mode, Mode::Done { ok: true })
    }

    pub fn board(&self) -> &B {
        &self.board
    }

    pub fn board_mut(&mut self) -> &mut B {
        &mut self.board
    }

    pub fn view(&self) -> Screen {
        let mut body = Vec::new();
        if let Some(info) = &self.info {
            body.push(info.clone());
        }

        if let Some((movement, _)) = self.pending.as_ref() {
            let (step, step_number) = match self.mode {
                Mode::Sensor { .. } => (Step::Sensor, 3),
                Mode::Radio(_) => (Step::Radio, 4),
                _ => (Step::Failsafe, 5),
            };
            body.push("Propellers and arm switch off. USB power only. Return to the starting position before each movement.".into());
            self.push_live_reasons(&mut body);
            return Screen {
                step,
                step_number,
                total_steps: TOTAL_STEPS,
                title: "Live check".into(),
                body,
                warning: self.warning.clone(),
                question: Some(format!(
                    "{} Hold it there and type sample.",
                    movement.prompt()
                )),
                choices: vec!["sample".into(), "cancel".into(), "quit".into()],
                finished: false,
                ok: false,
            };
        }
        match &self.mode {
            Mode::Propellers => {
                body.push(format!("Board: {}", self.board.label()));
                body.push("Before connecting or changing any setting:".to_string());
                body.push("1. Remove all four propellers.".to_string());
                body.push("2. Unplug the battery (use USB power only).".to_string());
                body.push("3. Keep the drone disarmed.".to_string());
                body.push("This tool never arms the drone and never turns a motor.".to_string());
                Screen {
                    step: Step::Propellers,
                    step_number: 1,
                    total_steps: TOTAL_STEPS,
                    title: "Safety first: remove all propellers".to_string(),
                    body,
                    warning: self.warning.clone(),
                    question: Some(
                        "Have you removed all propellers and unplugged the battery?".to_string(),
                    ),
                    choices: vec!["yes".into(), "no".into(), "quit".into()],
                    finished: false,
                    ok: false,
                }
            }

            Mode::Connect { connected } => {
                body.push(format!("Board: {}", self.board.label()));
                if *connected {
                    if let Some(list) = &self.list {
                        if let Some(note) = &list.start_note {
                            body.push(format!("Memory status: {note}"));
                        } else {
                            body.push("Memory status: Saved settings loaded.".to_string());
                        }
                        body.push(format!("Arming status: {}", describe_arming(&list.arming)));
                    }
                    self.push_live_reasons(&mut body);
                    Screen {
                        step: Step::Connect,
                        step_number: 2,
                        total_steps: TOTAL_STEPS,
                        title: "Board found".to_string(),
                        body,
                        warning: self.warning.clone(),
                        question: Some("Continue to sensor direction?".to_string()),
                        choices: vec!["next".into(), "check".into(), "retry".into(), "quit".into()],
                        finished: false,
                        ok: false,
                    }
                } else {
                    body.push("What to check:".to_string());
                    body.push(
                        "- Use a data USB cable (charge-only cables do not work).".to_string(),
                    );
                    body.push("- Keep the battery unplugged and the drone disarmed.".to_string());
                    body.push("- Make sure the board is not in DFU bootloader mode.".to_string());
                    body.push(
                        "- On Linux, check /dev/ttyACM* and dialout or uucp permissions."
                            .to_string(),
                    );
                    Screen {
                        step: Step::Connect,
                        step_number: 2,
                        total_steps: TOTAL_STEPS,
                        title: "Find the board".to_string(),
                        body,
                        warning: self.warning.clone(),
                        question: Some("Try connecting to the board again?".to_string()),
                        choices: vec!["retry".into(), "quit".into()],
                        finished: false,
                        ok: false,
                    }
                }
            }

            Mode::Sensor { editing } => {
                if let Some(r) = &self.sensor_read {
                    body.push(format!("Current setting: sensor = {}", r.value));
                    if !r.help.is_empty() {
                        body.push(r.help.clone());
                    }
                    if !r.details.is_empty() {
                        body.push(r.details.clone());
                    }
                }
                body.push(
                    "Set the drone level and still. Type check for live tilt. Edits take effect after save and restart."
                        .to_string(),
                );
                let default_sensor = Shown(Kind::Rotation, self.desc.settings.sensor);
                body.push(format!(
                    "Check by hand: confirm how the board sits on the frame (default {default_sensor} is an assumption) and verify tilt signs on the bench before arming ({}, section 2).",
                    self.desc.bench_doc
                ));
                self.push_live_reasons(&mut body);
                let (question, choices) = if *editing {
                    (
                        "Enter 3 chip axes for forward, left, up (example: +x +y +z or -x -y +z), or cancel:",
                        vec!["cancel".into(), "quit".into()],
                    )
                } else {
                    (
                        "Keep this sensor direction, or change it?",
                        vec![
                            "check".into(),
                            "keep".into(),
                            "change".into(),
                            "back".into(),
                            "quit".into(),
                        ],
                    )
                };
                Screen {
                    step: Step::Sensor,
                    step_number: 3,
                    total_steps: TOTAL_STEPS,
                    title: "Sensor direction".to_string(),
                    body,
                    warning: self.warning.clone(),
                    question: Some(question.to_string()),
                    choices,
                    finished: false,
                    ok: false,
                }
            }

            Mode::Radio(sub) => {
                if let Some(list) = &self.list {
                    body.push("Current radio and feel settings:".to_string());
                    for name in RADIO_SETTINGS {
                        if let Some(val) = list.get(name) {
                            let extra = match name {
                                "max_tilt" => " (unit: 0.01 rad; 50 is about 29 deg)",
                                "max_yaw_rate" => " (unit: 0.01 rad/s; 200 is about 115 deg/s)",
                                "radio" => {
                                    " (receiver signal: ibus for FlySky, sbus for RadioLink)"
                                }
                                "feel" => " (calm, normal or lively; same limits for all three)",
                                _ => "",
                            };
                            body.push(format!("  {name} = {val}{extra}"));
                        }
                    }
                }
                body.push(
                    "Center sticks, throttle low, arm off. Type check for live sticks and inspect the switches. Edits apply after restart."
                        .to_string(),
                );
                body.push(if self.sbus() {
                    if self.desc.sbus_needs_inverter {
                        format!(
                            "Check by hand: bind the receiver and select its S-BUS output. The line must be inverted before {}: read software/drivers/RADIO.md, section 6, before wiring. Then verify stick order and directions on the bench ({}, section 3).",
                            self.desc.rx_pad, self.desc.bench_doc
                        )
                    } else {
                        format!(
                            "Check by hand: bind the receiver and select its S-BUS output on {} (this board does not need an external inverter). Read software/drivers/RADIO.md, section 6, and verify stick order and directions on the bench ({}, section 3).",
                            self.desc.rx_pad, self.desc.bench_doc
                        )
                    }
                } else {
                    format!(
                        "Check by hand: bind the receiver on i-BUS ({}, 115200 baud) and verify stick order and directions on the bench (software/drivers/RADIO.md and {}, section 3).",
                        self.desc.rx_pad, self.desc.bench_doc
                    )
                });
                self.push_live_reasons(&mut body);
                let (question, choices) = match sub {
                    RadioMode::Overview => (
                        "Keep these radio settings, change one, or swap two channels?".to_string(),
                        vec![
                            "check".into(), "keep".into(),
                            "change".into(),
                            "swap".into(),
                            "back".into(),
                            "quit".into(),
                        ],
                    ),
                    RadioMode::PickSetting => (
                        "Which setting do you want to change? (radio, roll, pitch, yaw, throttle, arm, assist, max_tilt, max_yaw_rate, feel, or cancel)".to_string(),
                        vec!["cancel".into(), "quit".into()],
                    ),
                    RadioMode::PickFeel { details } => {
                        body.push(format!("Current feel: {}", details.value));
                        if !details.help.is_empty() {
                            body.push(details.help.clone());
                        }
                        if !details.details.is_empty() {
                            body.push(details.details.clone());
                        }
                        (
                            "Choose calm, normal or lively (same limits for all three):"
                                .to_string(),
                            vec![
                                "calm".into(),
                                "normal".into(),
                                "lively".into(),
                                "cancel".into(),
                                "quit".into(),
                            ],
                        )
                    }
                    RadioMode::EditValue { name, details } => {
                        body.push(format!("Editing {name} (current: {})", details.value));
                        if !details.help.is_empty() {
                            body.push(details.help.clone());
                        }
                        if !details.details.is_empty() {
                            body.push(details.details.clone());
                        }
                        if name == "radio" {
                            (
                                "Which signal does your receiver send, ibus (FlySky) or sbus (RadioLink)?".to_string(),
                                vec!["ibus".into(), "sbus".into(), "cancel".into(), "quit".into()],
                            )
                        } else {
                            (
                                format!("Enter new value for {name} (or cancel):"),
                                vec!["cancel".into(), "quit".into()],
                            )
                        }
                    }
                    RadioMode::Swap => (
                        "Enter two radio roles to swap channels, separated by a space (example: roll pitch), or cancel:".to_string(),
                        vec!["cancel".into(), "quit".into()],
                    ),
                };
                Screen {
                    step: Step::Radio,
                    step_number: 4,
                    total_steps: TOTAL_STEPS,
                    title: "Radio sticks and switches".to_string(),
                    body,
                    warning: self.warning.clone(),
                    question: Some(question),
                    choices,
                    finished: false,
                    ok: false,
                }
            }

            Mode::Failsafe(sub) => {
                if let Some(list) = &self.list {
                    body.push("Current failsafe settings:".to_string());
                    for name in ["failsafe_channel", "failsafe_low", "failsafe_high"] {
                        if let Some(val) = list.get(name) {
                            let unit = if name == "failsafe_channel" {
                                ""
                            } else {
                                " us"
                            };
                            body.push(format!("  {name} = {val}{unit}"));
                        }
                    }
                }
                body.push(
                    "Normal sticks are 950 to 2050 us. When your transmitter turns off, the receiver must send a value inside failsafe_low..failsafe_high (default: channel 3 between 0 and 940 us). If the receiver holds the last stick values, the drone can fly away — do not fly."
                        .to_string(),
                );
                if self.sbus() {
                    body.push(SBUS_LOSS.to_string());
                }
                body.push(format!(
                    "Start with the transmitter on, arm off, throttle low and sticks centered. Type check for live failsafe. Edits apply after restart. For manual checks see {} section 4.",
                    self.desc.bench_doc
                ));
                self.push_live_reasons(&mut body);
                let (question, choices) = match sub {
                    FailsafeMode::Overview => (
                        "Keep these failsafe settings, or change them?".to_string(),
                        vec!["check".into(), "keep".into(), "change".into(), "back".into(), "quit".into()],
                    ),
                    FailsafeMode::AskChannel => (
                        "Enter failsafe_channel (1 to 14, or cancel):".to_string(),
                        vec!["cancel".into(), "quit".into()],
                    ),
                    FailsafeMode::AskLow { channel } => (
                        format!(
                            "Channel {channel}: enter failsafe_low in us (0 to 4095, or cancel):"
                        ),
                        vec!["cancel".into(), "quit".into()],
                    ),
                    FailsafeMode::AskHigh { channel, low } => (
                        format!(
                            "Channel {channel}, low {low} us: enter failsafe_high in us (0 to 4095, or cancel):"
                        ),
                        vec!["cancel".into(), "quit".into()],
                    ),
                };
                Screen {
                    step: Step::Failsafe,
                    step_number: 5,
                    total_steps: TOTAL_STEPS,
                    title: "Failsafe (lost radio link)".to_string(),
                    body,
                    warning: self.warning.clone(),
                    question: Some(question),
                    choices,
                    finished: false,
                    ok: false,
                }
            }

            Mode::Motors { editing } => {
                body.push(
                    "Keep all propellers OFF. This tool never arms and never spins a motor."
                        .to_string(),
                );
                if let Some(r) = &self.motor_outputs_read {
                    body.push(format!("Current motor_outputs = {}", r.value));
                    body.push(
                        "Order: rear right (M1), front right (M2), rear left (M3), front left (M4)."
                            .to_string(),
                    );
                }
                if let Some(r) = &self.motor_dirs_read {
                    body.push(format!("Current motor_directions = {}", r.value));
                }
                body.push(
                    "Expected spin seen from above: rear right and front left clockwise; front right and rear left counter-clockwise."
                        .to_string(),
                );
                body.push(format!(
                    "Not supported over USB yet: there is no USB motor test command. To test one motor at a time by hand (propellers off, frame clamped), flash the separate motor-test image ({}; see {} and {}, section 6).",
                    self.desc.motor_test_image, self.desc.readme, self.desc.bench_doc
                ));
                body.push(
                    if self.desc.can_reverse_motors {
                        "Wrong order? Change motor_outputs here. Wrong spin direction? Unplug the battery and swap any two of that motor's three wires, or reverse it in motor_directions."
                    } else {
                        "Wrong order? Change motor_outputs here. Wrong spin direction? Unplug the battery and swap any two of that motor's three wires (this firmware refuses reversed in motor_directions)."
                    }
                    .to_string(),
                );
                let must_fix = !self.desc.can_reverse_motors && self.motor_dirs_reversed();
                let (question, choices) = if *editing {
                    (
                        "Enter 4 board outputs for rear-right, front-right, rear-left, front-left (1 2 3 4 in any order), or cancel:",
                        vec!["cancel".into(), "quit".into()],
                    )
                } else if must_fix {
                    (
                        "motor_directions has a reversed motor. Type fix to reset directions to normal, or keep / change / back / quit:",
                        vec![
                            "fix".into(),
                            "keep".into(),
                            "change".into(),
                            "back".into(),
                            "quit".into(),
                        ],
                    )
                } else {
                    (
                        "Keep these motor settings, or change motor_outputs?",
                        vec!["keep".into(), "change".into(), "back".into(), "quit".into()],
                    )
                };
                Screen {
                    step: Step::Motors,
                    step_number: 6,
                    total_steps: TOTAL_STEPS,
                    title: "Motor order without propellers".to_string(),
                    body,
                    warning: self.warning.clone(),
                    question: Some(question.to_string()),
                    choices,
                    finished: false,
                    ok: false,
                }
            }

            Mode::Summary => {
                self.push_summary_lines(&mut body);
                self.push_live_reasons(&mut body);
                body.push("The board already has these settings confirmed and saved.".to_string());
                Screen {
                    step: Step::Summary,
                    step_number: 7,
                    total_steps: TOTAL_STEPS,
                    title: "Summary".to_string(),
                    body,
                    warning: self.warning.clone(),
                    question: Some("Finish setup now, reset to defaults, or go back?".to_string()),
                    choices: vec![
                        "done".into(),
                        "check".into(),
                        "reset".into(),
                        "back".into(),
                        "quit".into(),
                    ],
                    finished: false,
                    ok: false,
                }
            }

            Mode::Confirm => {
                self.push_summary_lines(&mut body);
                self.push_live_reasons(&mut body);
                if self
                    .list
                    .as_ref()
                    .is_some_and(|l| matches!(l.arming, ArmingStatus::DirectionsBlocked(_)))
                {
                    body.push(
                        "Warning: motor_directions still has a reversed motor. Type back, then fix it before confirming."
                            .to_string(),
                    );
                }
                body.push(
                    "For safety, this tool never types confirm for you. Read every line above carefully."
                        .to_string(),
                );
                Screen {
                    step: Step::Confirm,
                    step_number: 7,
                    total_steps: TOTAL_STEPS,
                    title: "Summary and confirmation".to_string(),
                    body,
                    warning: self.warning.clone(),
                    question: Some(
                        "Type confirm to accept every setting above (or check / back / reset / quit):"
                            .to_string(),
                    ),
                    choices: vec![
                        "confirm".into(),
                        "check".into(),
                        "back".into(),
                        "reset".into(),
                        "quit".into(),
                    ],
                    finished: false,
                    ok: false,
                }
            }

            Mode::Save => {
                body.push("The board accepted your confirmation.".to_string());
                body.push(
                    "Saving writes to internal flash (1-2 seconds) and restarts the board. After restart, this tool will reconnect and verify that list ends with Confirmed and saved."
                        .to_string(),
                );
                Screen {
                    step: Step::Save,
                    step_number: 7,
                    total_steps: TOTAL_STEPS,
                    title: "Save to board memory".to_string(),
                    body,
                    warning: self.warning.clone(),
                    question: Some(
                        "Type save to write settings to flash and restart the board (or back / quit):"
                            .to_string(),
                    ),
                    choices: vec!["save".into(), "back".into(), "quit".into()],
                    finished: false,
                    ok: false,
                }
            }

            Mode::Disconnected { .. } => {
                body.push("The USB connection to the board was lost.".to_string());
                body.push("What to do:".to_string());
                body.push("1. Keep all propellers off and the battery unplugged.".to_string());
                body.push("2. Make sure the drone is disarmed (arm switch off).".to_string());
                body.push("3. Reconnect the data USB cable firmly.".to_string());
                Screen {
                    step: Step::Disconnected,
                    step_number: 2,
                    total_steps: TOTAL_STEPS,
                    title: "Connection lost".to_string(),
                    body,
                    warning: self.warning.clone(),
                    question: Some("Reconnect and check the board now?".to_string()),
                    choices: vec!["retry".into(), "quit".into()],
                    finished: false,
                    ok: false,
                }
            }

            Mode::SaveFailed => {
                body.push("The board did not save your settings cleanly.".to_string());
                if let Some(list) = &self.list {
                    body.push("Settings currently found in board memory:".to_string());
                    for (k, v) in &list.values {
                        body.push(format!("  {k} = {v}"));
                    }
                }
                Screen {
                    step: Step::SaveFailed,
                    step_number: 7,
                    total_steps: TOTAL_STEPS,
                    title: "Save failed".to_string(),
                    body,
                    warning: self.warning.clone(),
                    question: Some(
                        "Retry from board check (redo changes, confirm, save), or quit?"
                            .to_string(),
                    ),
                    choices: vec!["retry".into(), "quit".into()],
                    finished: false,
                    ok: false,
                }
            }

            Mode::Done { ok } => {
                if *ok {
                    body.push("Setup finished: Confirmed and saved.".to_string());
                    self.push_bench_reminders(&mut body);
                } else {
                    body.push("Setup stopped before saving. If this board was already set up, its old saved settings remain and it can still arm: keep the propellers off.".to_string());
                }
                Screen {
                    step: Step::Done,
                    step_number: TOTAL_STEPS,
                    total_steps: TOTAL_STEPS,
                    title: if *ok {
                        "Setup complete".to_string()
                    } else {
                        "Setup stopped".to_string()
                    },
                    body,
                    warning: self.warning.clone(),
                    question: None,
                    choices: Vec::new(),
                    finished: true,
                    ok: *ok,
                }
            }
        }
    }

    pub fn submit(&mut self, input: &str) {
        let trimmed = input.trim();
        self.info = None;
        self.warning = None;

        if let Some((movement, baseline)) = self.pending.take() {
            match trimmed {
                "sample" => self.check_live(movement, Some(baseline)),
                "quit" => self.mode = Mode::Done { ok: false },
                "cancel" => self.warning = Some("Live check canceled.".into()),
                _ => {
                    self.pending = Some((movement, baseline));
                    self.warning = Some("Type sample, cancel or quit.".into());
                }
            }
            return;
        }

        match std::mem::replace(&mut self.mode, Mode::Propellers) {
            Mode::Propellers => match trimmed {
                "yes" => self.enter_connect(),
                "no" => {
                    self.warning = Some(
                        "Stop here. Remove all four propellers and unplug the battery before using this tool."
                            .to_string(),
                    );
                    self.mode = Mode::Propellers;
                }
                "quit" => self.mode = Mode::Done { ok: false },
                _ => {
                    self.warning = Some(
                        "Please type yes (propellers removed and battery unplugged), no, or quit."
                            .to_string(),
                    );
                    self.mode = Mode::Propellers;
                }
            },

            Mode::Connect { connected } => match (connected, trimmed) {
                (true, "next") => self.enter_sensor(),
                (true, "check") => {
                    self.mode = Mode::Connect { connected: true };
                    self.refresh_live_reasons(ResumeStep::Sensor);
                }
                (_, "retry") => self.enter_connect(),
                (_, "quit") => self.mode = Mode::Done { ok: false },
                (true, _) => {
                    self.warning = Some("Type next, check, retry, or quit.".to_string());
                    self.mode = Mode::Connect { connected: true };
                }
                (false, _) => {
                    self.warning = Some(
                        "Board is not connected yet. Check the USB data cable, then type retry or quit."
                            .to_string(),
                    );
                    self.mode = Mode::Connect { connected: false };
                }
            },

            Mode::Sensor { editing: false } => match trimmed {
                "check" => {
                    self.mode = Mode::Sensor { editing: false };
                    self.check_live(Movement::NoseDown, None);
                }
                "keep" => self.enter_radio(),
                "change" => self.mode = Mode::Sensor { editing: true },
                "back" => self.enter_connect(),
                "quit" => self.mode = Mode::Done { ok: false },
                _ => {
                    self.warning = Some("Type check, keep, change, back, or quit.".to_string());
                    self.mode = Mode::Sensor { editing: false };
                }
            },

            Mode::Sensor { editing: true } => match trimmed {
                "cancel" => self.mode = Mode::Sensor { editing: false },
                "quit" => self.mode = Mode::Done { ok: false },
                "" => {
                    self.warning = Some(
                        "Enter 3 chip axes (example: +x +y +z or -x -y +z), or type cancel."
                            .to_string(),
                    );
                    self.mode = Mode::Sensor { editing: true };
                }
                val => {
                    let cmd = format!("write sensor {val}");
                    match self.board.send(&cmd) {
                        Ok(reply) if reply.trim_start().starts_with("Error:") => {
                            self.warning =
                                Some(format!("{} Examples: +x +y +z or -x -y +z.", reply.trim()));
                            self.mode = Mode::Sensor { editing: true };
                        }
                        Ok(_) => {
                            self.enter_sensor();
                            if let Some(r) = &self.sensor_read {
                                self.info = Some(format!(
                                    "Check passed: board reports sensor = {}.",
                                    r.value
                                ));
                            }
                        }
                        Err(e) => self.handle_link_error(
                            e,
                            ResumeStep::Sensor,
                            Mode::Sensor { editing: true },
                        ),
                    }
                }
            },

            Mode::Radio(RadioMode::Overview) => match trimmed {
                "check" => {
                    self.mode = Mode::Radio(RadioMode::Overview);
                    self.check_live(Movement::Roll, None);
                }
                "keep" => self.enter_failsafe(),
                "change" => self.mode = Mode::Radio(RadioMode::PickSetting),
                "swap" => self.mode = Mode::Radio(RadioMode::Swap),
                "back" => self.enter_sensor(),
                "quit" => self.mode = Mode::Done { ok: false },
                _ => {
                    self.warning =
                        Some("Type check, keep, change, swap, back, or quit.".to_string());
                    self.mode = Mode::Radio(RadioMode::Overview);
                }
            },

            Mode::Radio(RadioMode::PickSetting) => match trimmed {
                "cancel" => self.mode = Mode::Radio(RadioMode::Overview),
                "quit" => self.mode = Mode::Done { ok: false },
                "feel" => match self.read_setting("feel") {
                    Ok(details) => self.mode = Mode::Radio(RadioMode::PickFeel { details }),
                    Err(e) => self.handle_link_error(
                        e,
                        ResumeStep::Radio,
                        Mode::Radio(RadioMode::PickSetting),
                    ),
                },
                name if RADIO_SETTINGS.contains(&name) => match self.read_setting(name) {
                    Ok(details) => {
                        self.mode = Mode::Radio(RadioMode::EditValue {
                            name: name.to_string(),
                            details,
                        });
                    }
                    Err(e) => self.handle_link_error(
                        e,
                        ResumeStep::Radio,
                        Mode::Radio(RadioMode::PickSetting),
                    ),
                },
                _ => {
                    self.warning = Some(
                        "Unknown setting. Choose one of: radio, roll, pitch, yaw, throttle, arm, assist, max_tilt, max_yaw_rate, feel (or cancel)."
                            .to_string(),
                    );
                    self.mode = Mode::Radio(RadioMode::PickSetting);
                }
            },

            Mode::Radio(RadioMode::PickFeel { details }) => match trimmed {
                "cancel" => self.mode = Mode::Radio(RadioMode::Overview),
                "quit" => self.mode = Mode::Done { ok: false },
                choice @ ("calm" | "normal" | "lively") => {
                    let cmd = format!("write feel {choice}");
                    match self.board.send(&cmd) {
                        Ok(reply) if reply.trim_start().starts_with("Error:") => {
                            self.warning = Some(reply.trim().to_string());
                            self.mode = Mode::Radio(RadioMode::PickFeel { details });
                        }
                        Ok(_) => {
                            self.enter_radio();
                            if let Some(actual) = self.list.as_ref().and_then(|l| l.get("feel")) {
                                self.info =
                                    Some(format!("Check passed: board reports feel = {actual}."));
                            }
                        }
                        Err(e) => self.handle_link_error(
                            e,
                            ResumeStep::Radio,
                            Mode::Radio(RadioMode::PickFeel { details }),
                        ),
                    }
                }
                _ => {
                    self.warning =
                        Some("Choose calm, normal, or lively, or type cancel.".to_string());
                    self.mode = Mode::Radio(RadioMode::PickFeel { details });
                }
            },

            Mode::Radio(RadioMode::EditValue { name, details }) => match trimmed {
                "cancel" => self.mode = Mode::Radio(RadioMode::Overview),
                "quit" => self.mode = Mode::Done { ok: false },
                "" => {
                    self.warning = Some(format!("Enter a new value for {name}, or type cancel."));
                    self.mode = Mode::Radio(RadioMode::EditValue { name, details });
                }
                val => {
                    let cmd = format!("write {name} {val}");
                    match self.board.send(&cmd) {
                        Ok(reply) if reply.trim_start().starts_with("Error:") => {
                            let mut msg = reply.trim().to_string();
                            if msg.contains("same channel") {
                                msg.push_str(
                                    " Tip: type cancel, then swap to exchange two channels together.",
                                );
                            }
                            self.warning = Some(msg);
                            self.mode = Mode::Radio(RadioMode::EditValue { name, details });
                        }
                        Ok(_) => {
                            self.enter_radio();
                            if let Some(actual) = self.list.as_ref().and_then(|l| l.get(&name)) {
                                self.info =
                                    Some(format!("Check passed: board reports {name} = {actual}."));
                            }
                        }
                        Err(e) => self.handle_link_error(
                            e,
                            ResumeStep::Radio,
                            Mode::Radio(RadioMode::EditValue { name, details }),
                        ),
                    }
                }
            },

            Mode::Radio(RadioMode::Swap) => match trimmed {
                "cancel" => self.mode = Mode::Radio(RadioMode::Overview),
                "quit" => self.mode = Mode::Done { ok: false },
                pair => {
                    let words: Vec<&str> = pair.split_ascii_whitespace().collect();
                    if words.len() != 2
                        || !SWAP_ROLES.contains(&words[0])
                        || !SWAP_ROLES.contains(&words[1])
                        || words[0] == words[1]
                    {
                        self.warning = Some(
                            "Enter two different roles from: roll, pitch, yaw, throttle, arm, assist (example: roll pitch), or cancel."
                                .to_string(),
                        );
                        self.mode = Mode::Radio(RadioMode::Swap);
                    } else if let Some(cmd) = self.build_swap_command(words[0], words[1]) {
                        match self.board.send(&cmd) {
                            Ok(reply) if reply.trim_start().starts_with("Error:") => {
                                self.warning = Some(reply.trim().to_string());
                                self.mode = Mode::Radio(RadioMode::Swap);
                            }
                            Ok(_) => {
                                self.enter_radio();
                                self.info = Some(format!(
                                    "Check passed: swapped channels for {} and {}.",
                                    words[0], words[1]
                                ));
                            }
                            Err(e) => self.handle_link_error(
                                e,
                                ResumeStep::Radio,
                                Mode::Radio(RadioMode::Swap),
                            ),
                        }
                    } else {
                        self.warning = Some(
                            "Could not read current channels for swap. Returning to overview."
                                .to_string(),
                        );
                        self.mode = Mode::Radio(RadioMode::Overview);
                    }
                }
            },

            Mode::Failsafe(FailsafeMode::Overview) => match trimmed {
                "check" => {
                    self.mode = Mode::Failsafe(FailsafeMode::Overview);
                    self.check_live(Movement::Lost, None);
                }
                "keep" => self.enter_motors(),
                "change" => self.mode = Mode::Failsafe(FailsafeMode::AskChannel),
                "back" => self.enter_radio(),
                "quit" => self.mode = Mode::Done { ok: false },
                _ => {
                    self.warning = Some("Type check, keep, change, back, or quit.".to_string());
                    self.mode = Mode::Failsafe(FailsafeMode::Overview);
                }
            },

            Mode::Failsafe(FailsafeMode::AskChannel) => match trimmed {
                "cancel" => self.mode = Mode::Failsafe(FailsafeMode::Overview),
                "quit" => self.mode = Mode::Done { ok: false },
                ch => match parse_u16_in(ch, 1, 14) {
                    Some(n) => {
                        self.mode = Mode::Failsafe(FailsafeMode::AskLow {
                            channel: n.to_string(),
                        });
                    }
                    None => {
                        self.warning =
                            Some("Enter a channel number from 1 to 14, or cancel.".to_string());
                        self.mode = Mode::Failsafe(FailsafeMode::AskChannel);
                    }
                },
            },

            Mode::Failsafe(FailsafeMode::AskLow { channel }) => match trimmed {
                "cancel" => self.mode = Mode::Failsafe(FailsafeMode::Overview),
                "quit" => self.mode = Mode::Done { ok: false },
                low => match parse_u16_in(low, 0, 4095) {
                    Some(n) => {
                        self.mode = Mode::Failsafe(FailsafeMode::AskHigh {
                            channel,
                            low: n.to_string(),
                        });
                    }
                    None => {
                        self.warning =
                            Some("Enter failsafe_low in us from 0 to 4095, or cancel.".to_string());
                        self.mode = Mode::Failsafe(FailsafeMode::AskLow { channel });
                    }
                },
            },

            Mode::Failsafe(FailsafeMode::AskHigh { channel, low }) => match trimmed {
                "cancel" => self.mode = Mode::Failsafe(FailsafeMode::Overview),
                "quit" => self.mode = Mode::Done { ok: false },
                high => match parse_u16_in(high, 0, 4095) {
                    None => {
                        self.warning = Some(
                            "Enter failsafe_high in us from 0 to 4095, or cancel.".to_string(),
                        );
                        self.mode = Mode::Failsafe(FailsafeMode::AskHigh { channel, low });
                    }
                    Some(n) => {
                        let cmd = format!(
                            "write failsafe_channel {channel}, failsafe_low {low}, failsafe_high {n}"
                        );
                        match self.board.send(&cmd) {
                            Ok(reply) if reply.trim_start().starts_with("Error:") => {
                                self.warning = Some(reply.trim().to_string());
                                self.mode = Mode::Failsafe(FailsafeMode::Overview);
                            }
                            Ok(_) => {
                                self.enter_failsafe();
                                self.info = Some(
                                    "Check passed: board updated failsafe settings.".to_string(),
                                );
                            }
                            Err(e) => self.handle_link_error(
                                e,
                                ResumeStep::Failsafe,
                                Mode::Failsafe(FailsafeMode::Overview),
                            ),
                        }
                    }
                },
            },

            Mode::Motors { editing: false } => match trimmed {
                "keep" => self.enter_review(),
                "change" => self.mode = Mode::Motors { editing: true },
                "fix" if !self.desc.can_reverse_motors && self.motor_dirs_reversed() => {
                    match self
                        .board
                        .send("write motor_directions normal normal normal normal")
                    {
                        Ok(reply) if reply.trim_start().starts_with("Error:") => {
                            self.warning = Some(reply.trim().to_string());
                            self.mode = Mode::Motors { editing: false };
                        }
                        Ok(_) => {
                            self.enter_motors();
                            self.info = Some(
                                "Check passed: motor_directions set to normal normal normal normal."
                                    .to_string(),
                            );
                        }
                        Err(e) => self.handle_link_error(
                            e,
                            ResumeStep::Motors,
                            Mode::Motors { editing: false },
                        ),
                    }
                }
                "back" => self.enter_failsafe(),
                "quit" => self.mode = Mode::Done { ok: false },
                _ => {
                    self.warning = Some(
                        if !self.desc.can_reverse_motors && self.motor_dirs_reversed() {
                            "Type fix, keep, change, back, or quit.".to_string()
                        } else {
                            "Type keep, change, back, or quit.".to_string()
                        },
                    );
                    self.mode = Mode::Motors { editing: false };
                }
            },

            Mode::Motors { editing: true } => match trimmed {
                "cancel" => self.mode = Mode::Motors { editing: false },
                "quit" => self.mode = Mode::Done { ok: false },
                "" => {
                    self.warning = Some(
                        "Enter 1 2 3 4 in any order (example: 1 2 3 4), or cancel.".to_string(),
                    );
                    self.mode = Mode::Motors { editing: true };
                }
                val => {
                    let cmd = format!("write motor_outputs {val}");
                    match self.board.send(&cmd) {
                        Ok(reply) if reply.trim_start().starts_with("Error:") => {
                            self.warning = Some(format!(
                                "{} Use 1 2 3 4 in any order, each number once.",
                                reply.trim()
                            ));
                            self.mode = Mode::Motors { editing: true };
                        }
                        Ok(_) => {
                            self.enter_motors();
                            if let Some(r) = &self.motor_outputs_read {
                                self.info = Some(format!(
                                    "Check passed: board reports motor_outputs = {}.",
                                    r.value
                                ));
                            }
                        }
                        Err(e) => self.handle_link_error(
                            e,
                            ResumeStep::Motors,
                            Mode::Motors { editing: true },
                        ),
                    }
                }
            },

            Mode::Summary => match trimmed {
                "done" => self.mode = Mode::Done { ok: true },
                "check" => {
                    self.mode = Mode::Summary;
                    self.refresh_live_reasons(ResumeStep::Review);
                }
                "reset" => self.run_reset(),
                "back" => self.enter_motors(),
                "quit" => self.mode = Mode::Done { ok: false },
                _ => {
                    self.warning = Some("Type done, check, reset, back, or quit.".to_string());
                    self.mode = Mode::Summary;
                }
            },

            Mode::Confirm => match trimmed {
                // Safety rule: only send `confirm` when the human types the exact word `confirm`.
                "confirm" => match self.board.send("confirm") {
                    Ok(reply) if reply.trim_start().starts_with("Error:") => {
                        self.warning = Some(reply.trim().to_string());
                        self.mode = Mode::Confirm;
                    }
                    Ok(reply) if reply.trim_start().starts_with("Confirmed.") => {
                        self.info = Some(reply.trim().to_string());
                        self.mode = Mode::Save;
                    }
                    Ok(reply) => {
                        self.warning = Some(format!("Unexpected board reply: {}", reply.trim()));
                        self.mode = Mode::Confirm;
                    }
                    Err(e) => self.handle_link_error(e, ResumeStep::Review, Mode::Confirm),
                },
                "check" => {
                    self.mode = Mode::Confirm;
                    self.refresh_live_reasons(ResumeStep::Review);
                }
                "reset" => self.run_reset(),
                "back" => self.enter_motors(),
                "quit" => self.mode = Mode::Done { ok: false },
                _ => {
                    self.warning = Some(
                        "For safety, this tool never types confirm for you. Read every line above, then type the exact word confirm (or back / reset / quit)."
                            .to_string(),
                    );
                    self.mode = Mode::Confirm;
                }
            },

            Mode::Save => match trimmed {
                "save" => self.run_save(),
                "back" => self.enter_motors(),
                "quit" => self.mode = Mode::Done { ok: false },
                _ => {
                    self.warning = Some(
                        "Type the exact word save to write to flash and restart the board (or back / quit)."
                            .to_string(),
                    );
                    self.mode = Mode::Save;
                }
            },

            Mode::Disconnected { resume_to } => match trimmed {
                "retry" => match self.reconnect_and_list() {
                    Ok(()) => {
                        self.info = Some(
                            format!(
                                "Reconnected. Board answered with all {COUNT} settings. Check your values if the board restarted."
                            )
                                .to_string(),
                        );
                        self.resume(resume_to);
                    }
                    Err(msg) => {
                        self.warning = Some(msg);
                        self.mode = Mode::Disconnected { resume_to };
                    }
                },
                "quit" => self.mode = Mode::Done { ok: false },
                _ => {
                    self.warning = Some(
                        "Check the USB data cable (battery unplugged, drone disarmed), then type retry or quit."
                            .to_string(),
                    );
                    self.mode = Mode::Disconnected { resume_to };
                }
            },

            Mode::SaveFailed => match trimmed {
                "retry" => self.enter_connect(),
                "quit" => self.mode = Mode::Done { ok: false },
                _ => {
                    self.warning = Some(
                        "Type retry to check the board and try again, or quit. If save fails again, do not fly."
                            .to_string(),
                    );
                    self.mode = Mode::SaveFailed;
                }
            },

            Mode::Done { ok } => self.mode = Mode::Done { ok },
        }
    }

    fn enter_connect(&mut self) {
        self.live_reasons = None;
        match self.reconnect_and_list() {
            Ok(()) => {
                self.info = Some(format!(
                    "Check passed: board answered with all {COUNT} settings."
                ));
                self.mode = Mode::Connect { connected: true };
            }
            Err(msg) => {
                self.warning = Some(msg);
                self.mode = Mode::Connect { connected: false };
            }
        }
    }

    fn reconnect_and_list(&mut self) -> Result<(), String> {
        self.board
            .connect()
            .map_err(|e| format!("Could not connect to board: {e}. Check your USB data cable."))?;
        let reply = self
            .board
            .send("list")
            .map_err(|e| format!("Board did not answer list: {e}. Check your USB data cable."))?;
        let parsed = parse_list(&reply)?;
        self.list = Some(parsed);
        Ok(())
    }

    fn check_live(&mut self, movement: Movement, baseline: Option<Reading>) {
        let reply = match self.board.live(baseline.as_ref().map(|_| movement)) {
            Ok(reply) => reply,
            Err(LinkError::Protocol(_) | LinkError::Timeout) => {
                self.warning = Some("No live reply. Use the manual bench checks.".into());
                return;
            }
            Err(error) => {
                let resume = match self.mode {
                    Mode::Sensor { .. } => ResumeStep::Sensor,
                    Mode::Radio(_) => ResumeStep::Radio,
                    _ => ResumeStep::Failsafe,
                };
                self.handle_link_error(error, resume, Mode::Connect { connected: false });
                return;
            }
        };
        let Some(now) = Reading::parse(&reply) else {
            self.warning =
                Some("Live data unsupported or invalid. Use the manual bench checks.".into());
            return;
        };
        self.live_reasons = Some(now.reasons().to_vec());
        self.info = Some(reply.trim().into());
        if let Some(start) = baseline {
            if let Err(reason) = start.check(movement, now) {
                self.warning = Some(format!(
                    "{reason} Do not fly. Return to the starting position and repeat the check."
                ));
                return;
            }
            self.info = Some(format!(
                "Observed the expected change. Return to the starting position. {}",
                reply.trim()
            ));
            self.pending = movement.next().map(|next| (next, start));
        } else if let Err(reason) = now.baseline(movement) {
            self.warning = Some(reason);
        } else {
            self.pending = Some((movement, now));
        }
    }

    fn refresh_live_reasons(&mut self, resume: ResumeStep) {
        let reply = match self.board.live(None) {
            Ok(reply) => reply,
            Err(LinkError::Protocol(_) | LinkError::Timeout) => {
                self.warning = Some("No live reply. Use the manual bench checks.".into());
                return;
            }
            Err(error) => {
                self.handle_link_error(error, resume, Mode::Connect { connected: false });
                return;
            }
        };
        let Some(now) = Reading::parse(&reply) else {
            self.warning =
                Some("Live data unsupported or invalid. Use the manual bench checks.".into());
            return;
        };
        self.live_reasons = Some(now.reasons().to_vec());
    }

    fn push_live_reasons(&self, body: &mut Vec<String>) {
        if let Some(reasons) = &self.live_reasons {
            body.extend(format_reasons(reasons));
        }
    }

    fn enter_sensor(&mut self) {
        match self.read_setting("sensor") {
            Ok(read) => {
                self.sensor_read = Some(read);
                self.mode = Mode::Sensor { editing: false };
            }
            Err(e) => {
                self.handle_link_error(e, ResumeStep::Sensor, Mode::Connect { connected: false })
            }
        }
    }

    fn enter_radio(&mut self) {
        match self.refresh_list() {
            Ok(()) => self.mode = Mode::Radio(RadioMode::Overview),
            Err(e) => {
                self.handle_link_error(e, ResumeStep::Radio, Mode::Radio(RadioMode::Overview))
            }
        }
    }

    fn enter_failsafe(&mut self) {
        match self.refresh_list() {
            Ok(()) => self.mode = Mode::Failsafe(FailsafeMode::Overview),
            Err(e) => self.handle_link_error(
                e,
                ResumeStep::Failsafe,
                Mode::Failsafe(FailsafeMode::Overview),
            ),
        }
    }

    fn enter_motors(&mut self) {
        let outputs = match self.read_setting("motor_outputs") {
            Ok(r) => r,
            Err(e) => {
                self.handle_link_error(e, ResumeStep::Motors, Mode::Motors { editing: false });
                return;
            }
        };
        let dirs = match self.read_setting("motor_directions") {
            Ok(r) => r,
            Err(e) => {
                self.handle_link_error(e, ResumeStep::Motors, Mode::Motors { editing: false });
                return;
            }
        };
        self.motor_outputs_read = Some(outputs);
        self.motor_dirs_read = Some(dirs);
        if !self.desc.can_reverse_motors && self.motor_dirs_reversed() {
            self.warning = Some(
                "Warning: motor_directions contains reversed. This firmware cannot reverse a motor and refuses arming until all four are normal."
                    .to_string(),
            );
        }
        self.mode = Mode::Motors { editing: false };
    }

    fn enter_review(&mut self) {
        match self.refresh_list() {
            Ok(()) => {
                let saved = self
                    .list
                    .as_ref()
                    .is_some_and(ParsedList::is_confirmed_and_saved);
                self.mode = if saved { Mode::Summary } else { Mode::Confirm };
            }
            Err(e) => self.handle_link_error(e, ResumeStep::Review, Mode::Confirm),
        }
    }

    fn run_reset(&mut self) {
        match self.board.send("reset") {
            Ok(reply) if reply.trim_start().starts_with("Error:") => {
                self.warning = Some(reply.trim().to_string());
                self.mode = Mode::Confirm;
            }
            Ok(reply) => {
                self.enter_review();
                self.info = Some(reply.trim().to_string());
            }
            Err(e) => self.handle_link_error(e, ResumeStep::Review, Mode::Confirm),
        }
    }

    fn run_save(&mut self) {
        let reply = match self.board.send("save") {
            Ok(r) => r,
            Err(e) => {
                self.handle_link_error(e, ResumeStep::Review, Mode::Save);
                return;
            }
        };
        let trimmed = reply.trim();
        if trimmed.starts_with("Error:") {
            let _ = self.board.reconnect_after_restart();
            let _ = self.refresh_list();
            self.warning = Some(format!("{trimmed} If save fails again, do not fly."));
            self.mode = Mode::SaveFailed;
            return;
        }
        if trimmed.starts_with("Saved.") || trimmed.contains("restarts") {
            if let Err(e) = self.board.reconnect_after_restart() {
                self.warning = Some(format!(
                    "The board restarted after save, but did not reconnect: {e}. Check the USB cable and retry to verify list."
                ));
                self.mode = Mode::Disconnected {
                    resume_to: ResumeStep::Review,
                };
                return;
            }
        }
        match self.refresh_list() {
            Ok(()) => {
                if self
                    .list
                    .as_ref()
                    .is_some_and(ParsedList::is_confirmed_and_saved)
                {
                    self.info = Some(
                        "Check passed: board restarted and list reports Confirmed and saved."
                            .to_string(),
                    );
                    self.mode = Mode::Done { ok: true };
                } else {
                    self.warning = Some(
                        "After restart, the board did not report Confirmed and saved. Do not fly until settings save cleanly."
                            .to_string(),
                    );
                    self.mode = Mode::SaveFailed;
                }
            }
            Err(e) => self.handle_link_error(e, ResumeStep::Review, Mode::SaveFailed),
        }
    }

    fn refresh_list(&mut self) -> Result<(), LinkError> {
        let reply = self.board.send("list")?;
        let parsed = parse_list(&reply).map_err(LinkError::Protocol)?;
        self.list = Some(parsed);
        Ok(())
    }

    fn read_setting(&mut self, name: &str) -> Result<ParsedRead, LinkError> {
        let reply = self.board.send(&format!("read {name}"))?;
        parse_read(name, &reply).map_err(LinkError::Protocol)
    }

    fn handle_link_error(&mut self, err: LinkError, resume_to: ResumeStep, stay: Mode) {
        self.live_reasons = None;
        match err {
            LinkError::Protocol(msg) => {
                self.warning = Some(format!("Protocol error: {msg}"));
                self.mode = stay;
            }
            LinkError::Disconnected(msg) | LinkError::NotFound(msg) => {
                self.warning = Some(msg);
                self.mode = Mode::Disconnected { resume_to };
            }
            LinkError::Timeout => {
                self.warning = Some(
                    "The board did not answer in time. Check the USB data cable and keep the drone disarmed."
                        .to_string(),
                );
                self.mode = Mode::Disconnected { resume_to };
            }
        }
    }

    fn resume(&mut self, step: ResumeStep) {
        match step {
            ResumeStep::Sensor => self.enter_sensor(),
            ResumeStep::Radio => self.enter_radio(),
            ResumeStep::Failsafe => self.enter_failsafe(),
            ResumeStep::Motors => self.enter_motors(),
            ResumeStep::Review => self.enter_review(),
        }
    }

    fn build_swap_command(&self, a: &str, b: &str) -> Option<String> {
        let list = self.list.as_ref()?;
        let (chan_a, dir_a) = split_channel_and_dir(list.get(a)?)?;
        let (chan_b, dir_b) = split_channel_and_dir(list.get(b)?)?;
        let next_a = match dir_a {
            Some(dir) => format!("{chan_b} {dir}"),
            None => chan_b.to_string(),
        };
        let next_b = match dir_b {
            Some(dir) => format!("{chan_a} {dir}"),
            None => chan_a.to_string(),
        };
        Some(format!("write {a} {next_a}, {b} {next_b}"))
    }

    fn sbus(&self) -> bool {
        self.list
            .as_ref()
            .is_some_and(|l| l.get("radio") == Some("sbus"))
    }

    fn motor_dirs_reversed(&self) -> bool {
        self.motor_dirs_read
            .as_ref()
            .is_some_and(|r| r.value.contains("reversed"))
    }

    fn push_summary_lines(&self, body: &mut Vec<String>) {
        if let Some(list) = &self.list {
            body.push("Current settings on the board:".to_string());
            for (k, v) in &list.values {
                body.push(format!("  {k} = {v}"));
            }
            if let Some(note) = &list.start_note {
                body.push(format!("Memory note: {note}"));
            }
            body.push(format!("Status: {}", describe_arming(&list.arming)));
        }
        self.push_bench_reminders(body);
    }

    fn push_bench_reminders(&self, body: &mut Vec<String>) {
        body.push("Verify on the bench after restart (propellers OFF, repeat live checks with saved settings):".to_string());
        body.push(format!(
            "- Sensor live tilt direction ({}, section 2)",
            self.desc.bench_doc
        ));
        body.push(format!(
            "- Radio stick order and direction (software/drivers/RADIO.md, {} section 3)",
            self.desc.bench_doc
        ));
        body.push(format!(
            "- Failsafe with transmitter turned off (RADIO.md sections 4-5, {} section 4)",
            self.desc.bench_doc
        ));
        if self.sbus() {
            body.push(format!("- {SBUS_LOSS}"));
        }
        body.push(format!(
            "- Motor order and spin direction with {} ({} section 6)",
            self.desc.motor_test_image, self.desc.bench_doc
        ));
    }
}

fn parse_u16_in(text: &str, min: u16, max: u16) -> Option<u16> {
    if text.is_empty() || !text.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    text.parse::<u16>().ok().filter(|n| (min..=max).contains(n))
}

fn split_channel_and_dir(val: &str) -> Option<(&str, Option<&str>)> {
    let mut parts = val.split_ascii_whitespace();
    let chan = parts.next()?;
    let dir = parts.next();
    Some((chan, dir))
}

fn describe_arming(status: &ArmingStatus) -> String {
    match status {
        ArmingStatus::Allowed => "Confirmed and saved.".to_string(),
        ArmingStatus::NotConfirmed => {
            "Not confirmed yet (arming blocked until confirmed and saved).".to_string()
        }
        ArmingStatus::NotSaved => {
            "Confirmed but not saved yet (arming blocked until saved).".to_string()
        }
        ArmingStatus::DirectionsBlocked(msg) => msg.clone(),
        ArmingStatus::Unknown(msg) => msg.clone(),
    }
}
