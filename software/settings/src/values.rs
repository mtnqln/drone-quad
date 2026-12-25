//! One full set of values, always checked, and the errors shown to the user.
use crate::table::*;
use core::fmt;
use drivers::{
    icm42688::Rotation,
    radio::{Axis, Feel, Mapping, Protocol, Signature},
};

/// Normal channel values in µs: the private `RANGE` of `drivers::radio`. A test compares them.
const STICKS: [u16; 2] = [950, 2050];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Armed,
    Text,
    Command,
    Name,
    /// The value has a wrong form or is out of limits.
    Value(&'static Setting),
    /// The same setting appears twice in one line.
    Twice(&'static Setting),
    SameChannel(&'static Setting, &'static Setting),
    FailsafeOrder,
    FailsafeInSticks,
    NotConfirmed,
    NotSaved,
    Memory,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str(match self {
            Self::Value(s) => return write!(f, "{} accepts {}.", s.name, s.kind),
            Self::Twice(s) => return write!(f, "{} is twice in this line.", s.name),
            Self::SameChannel(a, b) => {
                return write!(
                    f,
                    "{} and {} use the same channel. To swap them, change both in one line, with a comma between.",
                    a.name, b.name
                )
            }
            Self::Armed => "The drone is armed. Turn the arm switch off first.",
            Self::Text => "This line is not plain text.",
            Self::Command => "Unknown command. Use: list, read NAME, write NAME VALUE, confirm, save, reset.",
            Self::Name => "Unknown setting. Type list to see the names.",
            Self::FailsafeOrder => "failsafe_low must not be above failsafe_high.",
            Self::FailsafeInSticks => {
                "A lost link would look like a normal stick. Keep failsafe_low and failsafe_high both below 950 or both above 2050, or use a free channel."
            }
            Self::NotConfirmed => "The settings must be checked. Type list, read every line, then type confirm.",
            Self::NotSaved => "The settings are not saved. Type save.",
            Self::Memory => "The memory did not save the settings. Type save to try again. If it fails again, do not fly.",
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Values([u16; COUNT]);

impl Default for Values {
    fn default() -> Self {
        Self(core::array::from_fn(|i| TABLE[i].default))
    }
}

impl Values {
    /// Defaults for one board, checked through `new`.
    pub fn defaults_for(board: Board) -> Result<Self, Error> {
        let mut raw = Self::default().raw();
        raw[SENSOR] = board.sensor;
        raw[MOTOR_OUTPUTS] = board.motor_outputs;
        raw[MOTOR_DIRECTIONS] = board.motor_directions;
        raw[RADIO] = board.radio;
        Self::new(raw)
    }

    /// The only way to make a set of values, so a bad one cannot exist.
    pub fn new(raw: [u16; COUNT]) -> Result<Self, Error> {
        for (setting, raw) in TABLE.iter().zip(raw) {
            if !setting.kind.accepts(raw) {
                return Err(Error::Value(setting));
            }
        }
        let used = [ROLL, PITCH, YAW, THROTTLE, ARM, ASSIST];
        let channel = |i: usize| stick(raw[i]).0;
        for (n, &b) in used.iter().enumerate() {
            if let Some(&a) = used[..n].iter().find(|a| channel(**a) == channel(b)) {
                return Err(Error::SameChannel(&TABLE[a], &TABLE[b]));
            }
        }
        let (low, high) = (raw[FAILSAFE_LOW], raw[FAILSAFE_HIGH]);
        if low > high {
            return Err(Error::FailsafeOrder);
        }
        let outside = high < STICKS[0] || low > STICKS[1];
        if !outside && used.iter().any(|i| channel(*i) == raw[FAILSAFE_CHANNEL]) {
            return Err(Error::FailsafeInSticks);
        }
        Ok(Self(raw))
    }

    /// In the order of `TABLE`.
    pub fn raw(&self) -> [u16; COUNT] {
        self.0
    }

    pub fn mapping(&self) -> Mapping {
        let index = |i: usize| usize::from(stick(self.0[i]).0) - 1;
        let axis = |i: usize| Axis {
            channel: index(i),
            reversed: stick(self.0[i]).1,
        };
        let hundredths = |i: usize| f32::from(self.0[i]) / 100.;
        Mapping {
            protocol: Protocol::from_raw(self.0[RADIO]).unwrap_or(Protocol::Ibus),
            roll: axis(ROLL),
            pitch: axis(PITCH),
            yaw: axis(YAW),
            throttle: index(THROTTLE),
            arm: index(ARM),
            assist: index(ASSIST),
            max_tilt: hundredths(MAX_TILT),
            max_yaw_rate: hundredths(MAX_YAW_RATE),
            feel: Feel::from_raw(self.0[FEEL]).unwrap_or(Feel::Calm),
            failsafe: Signature {
                channel: index(FAILSAFE_CHANNEL),
                low: self.0[FAILSAFE_LOW],
                high: self.0[FAILSAFE_HIGH],
            },
            // Dead band and switch level are fixed.
            ..Mapping::ASSUMED
        }
    }

    /// Always `Some`, because `new` checked it.
    pub fn rotation(&self) -> Option<Rotation> {
        rotation(self.0[SENSOR])
    }

    /// Board output, from 0, for M1 to M4 of the kernel.
    pub fn motor_outputs(&self) -> [usize; 4] {
        outputs(self.0[MOTOR_OUTPUTS]).map(|n| n - 1)
    }

    /// For M1 to M4 of the kernel.
    pub fn motors_reversed(&self) -> [bool; 4] {
        [0, 1, 2, 3].map(|i| self.0[MOTOR_DIRECTIONS] >> i & 1 != 0)
    }
}
