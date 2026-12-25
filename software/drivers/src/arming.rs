//! The last gate between the pilot and the motors, and the single table of arming refusal reasons.
//!
//! The kernel guard (`controle::guard`) already waits for a low throttle, stops on a bad sensor,
//! lands then cuts on a radio loss, and stays stopped until the pilot disarms. It has two limits
//! that this gate covers: it starts as soon as the switch is on, even at power up, and it knows
//! nothing about the drivers. The gate only decides if the kernel may see the switch, and if its
//! motor values may leave. It never flies: a radio loss in flight stays with the kernel.
//!
//! [`Lock`] holds the rules in integers, for a board without FPU. [`Gate`] is the same in SI units.
pub use controle::guard::Mode;
use controle::{
    guard::{Request, LOW_THROTTLE},
    START_TILT,
};

/// The radio must be good for this long before arming. Choice.
pub const RADIO_US: u64 = 1_000_000;
/// A frame older than this is not good enough to arm. Assumption: many i-BUS frames.
pub const RADIO_AGE_US: i64 = 100_000;
/// Largest roll or pitch angle to allow arming, in rad. Same constant as `controle::START_TILT`.
pub const MAX_ARM_TILT: f32 = START_TILT;
/// `tan(0.4 rad)^2` in 1e-7, used to check tilt from a resting accelerometer sample without trig or sqrt.
const TAN_MAX_ARM_TILT_SQ_E7: i64 = 1_787_541;
const TAN_MAX_ARM_TILT_SQ: f32 = TAN_MAX_ARM_TILT_SQ_E7 as f32 / 1e7;
const _: () = assert!(TAN_MAX_ARM_TILT_SQ == 0.178_754_1);

/// True when estimated `[roll, pitch, yaw]` (rad) is within `MAX_ARM_TILT`.
pub fn angles_level([roll, pitch, _]: [f32; 3]) -> bool {
    roll.is_finite()
        && pitch.is_finite()
        && roll.abs() <= MAX_ARM_TILT
        && pitch.abs() <= MAX_ARM_TILT
}

/// True when a resting accelerometer sample `[x, y, z]` (m/s^2) shows upright tilt within `MAX_ARM_TILT`.
pub fn accel_level([x, y, z]: [f32; 3]) -> bool {
    x.is_finite()
        && y.is_finite()
        && z.is_finite()
        && z > 0.0
        && (x * x + y * y) <= z * z * TAN_MAX_ARM_TILT_SQ
}

/// Same rule on raw counts, in any unit.
pub fn accel_level_raw(accel: [i16; 3]) -> bool {
    let [x, y, z] = accel.map(i64::from);
    z > 0 && (x * x + y * y) * 10_000_000 <= z * z * TAN_MAX_ARM_TILT_SQ_E7
}

/// Every reason that can refuse arming across all firmware images (`default`, `motors`, `motor-test`),
/// ordered from most important to least important.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Reason {
    /// Settings have not been confirmed yet.
    SettingsNotConfirmed = 0,
    /// Settings are confirmed or changed, or flash is damaged/wrong drone, not saved yet.
    SettingsNotSaved = 1,
    /// One or more motors are set to reversed (not supported in firmware).
    MotorDirections = 2,
    /// Board is waiting for still, level rest calibration before creating the flight controller.
    Calibrating = 3,
    /// Inertial sensor fault (missing, bus error, stale, saturated, or frozen).
    Imu = 4,
    /// Resting battery voltage is below the arming threshold.
    Battery = 5,
    /// Drone is tilted beyond `MAX_ARM_TILT` (0.4 rad).
    Tilt = 6,
    /// Radio link is missing, failsafe, invalid, stale, or steady for less than 1 second.
    Radio = 7,
    /// The arm switch was never seen off since power up or reset.
    SwitchNotOff = 8,
    /// Throttle stick is above `LOW_THROTTLE` (0.05) or invalid.
    Throttle = 9,
    /// The assist switch (CH6) is on.
    Assist = 10,
    /// The flight controller kernel was not idle yet.
    Kernel = 11,
    /// The flight controller stopped, returned to idle alone, or ended a motor test.
    KernelStop = 12,
    /// The kernel cut the motors after a radio loss.
    RadioLost = 13,
    /// Motor value not finite or outside 0 to 1.
    Motors = 14,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReasonInfo {
    pub reason: Reason,
    pub code: &'static str,
    pub sentence: &'static str,
    pub action: &'static str,
}

/// Single canonical table of all arming refusal reasons, most important first.
/// Used by both the firmware (`live` protocol) and the setup tool.
pub const REASONS: [ReasonInfo; 15] = [
    ReasonInfo {
        reason: Reason::SettingsNotConfirmed,
        code: "unconfirmed",
        sentence: "Settings are not confirmed.",
        action: "Review every setting, then confirm and save them.",
    },
    ReasonInfo {
        reason: Reason::SettingsNotSaved,
        code: "unsaved",
        sentence: "Settings are not saved to the board.",
        action: "Save the confirmed settings and let the board restart.",
    },
    ReasonInfo {
        reason: Reason::MotorDirections,
        code: "directions",
        sentence: "One or more motors are set to reversed.",
        action: "Set all motor_directions to normal and swap two motor wires instead.",
    },
    ReasonInfo {
        reason: Reason::Calibrating,
        code: "calibrating",
        sentence: "The board is calibrating on the ground.",
        action: "Set the drone flat and still until calibration finishes.",
    },
    ReasonInfo {
        reason: Reason::Imu,
        code: "imu",
        sentence: "The inertial sensor is not healthy.",
        action: "Keep the drone still, check the sensor, and turn the arm switch off then on.",
    },
    ReasonInfo {
        reason: Reason::Battery,
        code: "battery",
        sentence: "The battery voltage is too low to arm.",
        action: "Charge or replace the battery.",
    },
    ReasonInfo {
        reason: Reason::Tilt,
        code: "tilt",
        sentence: "The drone is tilted too much.",
        action: "Set the drone on a level surface and turn the arm switch off then on.",
    },
    ReasonInfo {
        reason: Reason::Radio,
        code: "radio",
        sentence: "The radio link is missing or not steady for 1 second.",
        action: "Turn on the transmitter, check the receiver link, and wait 1 second with the arm switch off.",
    },
    ReasonInfo {
        reason: Reason::SwitchNotOff,
        code: "switch-not-off",
        sentence: "The arm switch was already on at startup.",
        action: "Turn the arm switch off first.",
    },
    ReasonInfo {
        reason: Reason::Throttle,
        code: "throttle",
        sentence: "The throttle stick is too high.",
        action: "Lower the throttle stick.",
    },
    ReasonInfo {
        reason: Reason::Assist,
        code: "assist",
        sentence: "The assist switch is on.",
        action: "Turn the assist switch off and turn the arm switch off then on.",
    },
    ReasonInfo {
        reason: Reason::Kernel,
        code: "kernel",
        sentence: "The flight controller is not ready to arm.",
        action: "Wait a moment with the arm switch off, then try again.",
    },
    ReasonInfo {
        reason: Reason::KernelStop,
        code: "kernel-stop",
        sentence: "The flight controller stopped the motors.",
        action: "Check the sensor and radio, then turn the arm switch off before arming again.",
    },
    ReasonInfo {
        reason: Reason::RadioLost,
        code: "radio-lost",
        sentence: "The motors were cut after a radio loss.",
        action: "Restore the radio link and turn the arm switch off before arming again.",
    },
    ReasonInfo {
        reason: Reason::Motors,
        code: "motors",
        sentence: "A motor command was out of range.",
        action: "Do not fly; inspect the firmware and turn the arm switch off.",
    },
];

impl Reason {
    pub const fn info(self) -> &'static ReasonInfo {
        match self {
            Self::SettingsNotConfirmed => &REASONS[0],
            Self::SettingsNotSaved => &REASONS[1],
            Self::MotorDirections => &REASONS[2],
            Self::Calibrating => &REASONS[3],
            Self::Imu => &REASONS[4],
            Self::Battery => &REASONS[5],
            Self::Tilt => &REASONS[6],
            Self::Radio => &REASONS[7],
            Self::SwitchNotOff => &REASONS[8],
            Self::Throttle => &REASONS[9],
            Self::Assist => &REASONS[10],
            Self::Kernel => &REASONS[11],
            Self::KernelStop => &REASONS[12],
            Self::RadioLost => &REASONS[13],
            Self::Motors => &REASONS[14],
        }
    }

    pub const fn code(self) -> &'static str {
        self.info().code
    }

    pub const fn sentence(self) -> &'static str {
        self.info().sentence
    }

    pub const fn action(self) -> &'static str {
        self.info().action
    }

    pub fn from_code(code: &str) -> Option<Self> {
        REASONS.iter().find(|r| r.code == code).map(|r| r.reason)
    }

    const fn bit(self) -> u32 {
        1u32 << (self as u8)
    }
}

/// Bitset of active arming refusal reasons, iterated in `REASONS` priority order (most important first).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ReasonSet(u32);

impl ReasonSet {
    pub const EMPTY: Self = Self(0);

    pub fn add(&mut self, reason: Reason) {
        self.0 |= reason.bit();
    }

    pub fn contains(self, reason: Reason) -> bool {
        self.0 & reason.bit() != 0
    }

    pub fn is_empty(self) -> bool {
        self.0 == 0
    }

    pub fn first(self) -> Option<Reason> {
        self.iter().next()
    }

    pub fn iter(self) -> ReasonIter {
        ReasonIter {
            bits: self.0,
            index: 0,
        }
    }
}

pub struct ReasonIter {
    bits: u32,
    index: usize,
}

impl Iterator for ReasonIter {
    type Item = Reason;

    fn next(&mut self) -> Option<Self::Item> {
        while self.index < REASONS.len() {
            let reason = REASONS[self.index].reason;
            self.index += 1;
            if self.bits & reason.bit() != 0 {
                return Some(reason);
            }
        }
        None
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Disarmed,
    Armed,
    /// Motors stopped until a fresh frame shows the switch off.
    Blocked(Reason),
}

/// What the rules need from a radio request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Switch {
    pub age_us: i64,
    pub enabled: bool,
    /// The throttle is valid and not above `LOW_THROTTLE`.
    pub low_throttle: bool,
}

impl Switch {
    fn fresh(self) -> Option<Self> {
        (0..=RADIO_AGE_US).contains(&self.age_us).then_some(self)
    }
}

impl From<Request> for Switch {
    fn from(r: Request) -> Self {
        Self {
            age_us: r.age_us,
            enabled: r.enabled,
            low_throttle: (0.0..=LOW_THROTTLE).contains(&r.throttle),
        }
    }
}

/// The arming rules, the only place that decides them.
pub struct Lock {
    state: State,
    /// Start of the current period of good radio.
    radio_since: Option<u64>,
    kernel_idle: bool,
}

impl Default for Lock {
    fn default() -> Self {
        Self {
            state: State::Blocked(Reason::SwitchNotOff),
            radio_since: None,
            kernel_idle: false,
        }
    }
}

impl Lock {
    pub fn state(&self) -> State {
        self.state
    }

    fn radio_ok(&self, now_us: u64) -> bool {
        self.radio_since
            .is_some_and(|t| now_us.saturating_sub(t) >= RADIO_US)
    }

    /// Call before the kernel. True: the kernel may see the switch on.
    /// `tilt_ok` is checked on every arming attempt, never while already armed.
    /// `assist_on` is the assist switch: it may turn on only after the start.
    pub fn update(
        &mut self,
        now_us: u64,
        radio: Option<Switch>,
        imu_ok: bool,
        tilt_ok: bool,
        assist_on: bool,
    ) -> bool {
        let fresh = radio.and_then(Switch::fresh);
        self.radio_since = fresh.map(|_| self.radio_since.unwrap_or(now_us));
        let radio_ok = self.radio_ok(now_us);
        match (self.state, fresh) {
            (State::Armed, _) if radio.is_some_and(|r| !r.enabled) => self.state = State::Disarmed,
            (State::Armed, _) if !imu_ok => self.state = State::Blocked(Reason::Imu),
            (State::Blocked(_), Some(r)) if !r.enabled => self.state = State::Disarmed,
            (State::Disarmed, Some(r)) if r.enabled => {
                self.state = if !imu_ok {
                    State::Blocked(Reason::Imu)
                } else if !tilt_ok {
                    State::Blocked(Reason::Tilt)
                } else if !radio_ok {
                    State::Blocked(Reason::Radio)
                } else if !r.low_throttle {
                    State::Blocked(Reason::Throttle)
                } else if assist_on {
                    State::Blocked(Reason::Assist)
                } else if !self.kernel_idle {
                    State::Blocked(Reason::Kernel)
                } else {
                    State::Armed
                }
            }
            _ => {}
        }
        self.state == State::Armed
    }

    /// Call with every mode of the kernel. `in_range`: every motor value is valid.
    /// False: the motors must be stopped.
    pub fn motors(&mut self, mode: Mode, in_range: bool) -> bool {
        self.kernel_idle = mode == Mode::Idle;
        if self.state != State::Armed {
            return false;
        }
        let fault = match mode {
            Mode::Stop | Mode::Idle => Reason::KernelStop,
            Mode::Cut => Reason::RadioLost,
            Mode::Pilot | Mode::Descent if in_range => return true,
            Mode::Pilot | Mode::Descent => Reason::Motors,
        };
        self.state = State::Blocked(fault);
        false
    }
}

/// [`Lock`] with the requests and the motor values of the kernel in SI units.
#[derive(Default)]
pub struct Gate(Lock);

impl Gate {
    pub fn state(&self) -> State {
        self.0.state()
    }

    /// Call before the kernel. Gives the request that the kernel may see.
    /// See [`Lock::update`].
    pub fn update(
        &mut self,
        now_us: u64,
        radio: Option<Request>,
        imu_ok: bool,
        tilt_ok: bool,
        assist_on: bool,
    ) -> Option<Request> {
        let armed = self
            .0
            .update(now_us, radio.map(Switch::from), imu_ok, tilt_ok, assist_on);
        radio.map(|r| Request {
            enabled: r.enabled && armed,
            ..r
        })
    }

    /// All gate-level reasons that currently refuse arming, in priority order.
    pub fn reasons(
        &self,
        now_us: u64,
        radio: Option<Request>,
        imu_ok: bool,
        tilt_ok: bool,
        assist_on: bool,
    ) -> ReasonSet {
        let mut set = ReasonSet::EMPTY;
        if self.state() == State::Armed {
            return set;
        }
        if let State::Blocked(reason) = self.state() {
            set.add(reason);
        }
        if !imu_ok {
            set.add(Reason::Imu);
        }
        if !tilt_ok {
            set.add(Reason::Tilt);
        }
        let fresh = radio.map(Switch::from).and_then(Switch::fresh);
        if fresh.is_none() || !self.0.radio_ok(now_us) {
            set.add(Reason::Radio);
        }
        if let Some(r) = fresh {
            if !r.low_throttle {
                set.add(Reason::Throttle);
            }
            if assist_on {
                set.add(Reason::Assist);
            }
        }
        if !self.0.kernel_idle {
            set.add(Reason::Kernel);
        }
        set
    }

    /// Call after the kernel. Gives the motor values from 0 to 1, or `None` for stopped motors.
    pub fn motors(&mut self, mode: Mode, motors: [f32; 4]) -> Option<[f32; 4]> {
        let in_range = motors.iter().all(|m| (0.0..=1.0).contains(m));
        self.0.motors(mode, in_range).then_some(motors)
    }
}
