//! The table of all settings, and the text form of each kind of value.
use core::fmt;
use drivers::{
    ibus::CHANNELS,
    icm42688::Rotation,
    radio::{Feel as StickFeel, Protocol},
};

pub const COUNT: usize = 16;
pub(crate) const ROLL: usize = 0;
pub(crate) const PITCH: usize = 1;
pub(crate) const YAW: usize = 2;
pub(crate) const THROTTLE: usize = 3;
pub(crate) const ARM: usize = 4;
pub(crate) const ASSIST: usize = 5;
pub(crate) const FAILSAFE_CHANNEL: usize = 6;
pub(crate) const FAILSAFE_LOW: usize = 7;
pub(crate) const FAILSAFE_HIGH: usize = 8;
pub(crate) const MAX_TILT: usize = 9;
pub(crate) const MAX_YAW_RATE: usize = 10;
pub(crate) const SENSOR: usize = 11;
pub(crate) const MOTOR_OUTPUTS: usize = 12;
pub(crate) const MOTOR_DIRECTIONS: usize = 13;
pub(crate) const FEEL: usize = 14;
pub(crate) const RADIO: usize = 15;

/// Added to the channel of a reversed stick.
const REVERSED: u16 = 0x100;
/// Marks a negative chip axis.
const NEGATIVE: u16 = 8;

/// Every value is kept in 16 bits. The kind gives its meaning and its limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Channel from 1, as written on the transmitter.
    Channel,
    /// A channel, plus `REVERSED`.
    Stick,
    Number {
        min: u16,
        max: u16,
    },
    /// Chip axis for forward, left and up: 4 bits each, 0 to 2 for x to z, plus `NEGATIVE`.
    Rotation,
    /// Board output of M1 to M4: 4 bits each, from 1.
    Outputs,
    /// One bit per motor, M1 in bit 0.
    Directions,
    /// Calm, normal or lively.
    Feel,
    /// What the receiver sends.
    Radio,
}

#[derive(Debug, PartialEq, Eq)]
pub struct Setting {
    pub name: &'static str,
    pub unit: &'static str,
    pub kind: Kind,
    pub default: u16,
    pub help: &'static str,
}

const fn row(
    name: &'static str,
    unit: &'static str,
    kind: Kind,
    default: u16,
    help: &'static str,
) -> Setting {
    Setting {
        name,
        unit,
        kind,
        default,
        help,
    }
}

/// i-BUS channels have 12 bits.
const RAW: Kind = Kind::Number { min: 0, max: 4095 };

/// Hardware defaults of one board. Generic code never names a board.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Board {
    /// Default `sensor` rotation (`Kind::Rotation`), e.g. `0x012` for `+x +y +z`.
    pub sensor: u16,
    /// Default `motor_outputs` (`Kind::Outputs`), e.g. `0x1234` for `1 2 3 4`.
    pub motor_outputs: u16,
    /// Default `motor_directions` (`Kind::Directions`), `0` for all normal.
    pub motor_directions: u16,
    /// Default `radio` protocol (`Kind::Radio`), `0` for `ibus`, `1` for `sbus`.
    pub radio: u16,
}

impl Board {
    pub const GENERIC: Self = Self {
        sensor: 0x012,
        motor_outputs: 0x1234,
        motor_directions: 0,
        radio: Protocol::Ibus as u16,
    };
}

/// **The defaults are assumptions.** The radio ones equal `Mapping::ASSUMED`, and hardware
/// fields use `Board::GENERIC` unless the board passes its own `Board` to `Settings::load_with`.
/// Nothing was measured.
/// The upper limits of tilt and yaw rate come from the kernel. The lower ones are choices.
/// A change here needs a new `VERSION`, and `store` must still refuse or read the older ones.
#[rustfmt::skip]
pub static TABLE: [Setting; COUNT] = [
    row("roll", "channel and direction", Kind::Stick, 1,
        "Stick that leans the drone left and right."),
    row("pitch", "channel and direction", Kind::Stick, 2,
        "Stick that leans the drone forward and back."),
    row("yaw", "channel and direction", Kind::Stick, 4 | REVERSED,
        "Stick that turns the drone on itself."),
    row("throttle", "channel", Kind::Channel, 3,
        "Stick that gives the motor power, never reversed."),
    row("arm", "channel", Kind::Channel, 5,
        "Switch that allows the motors to turn."),
    row("assist", "channel", Kind::Channel, 6,
        "Switch that lets the onboard computer help."),
    row("failsafe_channel", "channel", Kind::Channel, 3,
        "Channel that shows that the radio link is lost."),
    row("failsafe_low", "us", RAW, 0,
        "The link is lost from this channel value; check it with the transmitter off."),
    row("failsafe_high", "us", RAW, 940,
        "The link is lost up to this channel value."),
    row("max_tilt", "0.01 rad", Kind::Number { min: 10, max: 65 }, 50,
        "How far the drone leans at full stick; 50 is about 29 degrees."),
    row("max_yaw_rate", "0.01 rad/s", Kind::Number { min: 50, max: 450 }, 200,
        "How fast the drone turns at full stick; 200 is about 115 degrees per second."),
    row("sensor", "chip axes", Kind::Rotation, 0x012,
        "Chip axes that point forward, left and up; a wrong value flips the drone."),
    row("motor_outputs", "board outputs", Kind::Outputs, 0x1234,
        "Outputs wired to the rear right, front right, rear left and front left motors."),
    row("motor_directions", "direction", Kind::Directions, 0,
        "In the same order, reversed makes a motor turn the other way."),
    row("feel", "stick response", Kind::Feel, StickFeel::Calm as u16,
        "Stick response near the centre; all three reach the same limits."),
    row("radio", "receiver signal", Kind::Radio, Protocol::Ibus as u16,
        "Signal from the receiver: ibus for FlySky, sbus for RadioLink; sbus needs an inverted line."),
];

fn nibbles<const N: usize>(raw: u16) -> [u16; N] {
    core::array::from_fn(|i| raw >> (4 * (N - 1 - i)) & 15)
}

pub(crate) fn outputs(raw: u16) -> [usize; 4] {
    nibbles(raw).map(usize::from)
}

/// Channel from 1, and whether the stick is reversed.
pub(crate) fn stick(raw: u16) -> (u16, bool) {
    (raw & !REVERSED, raw & REVERSED != 0)
}

pub(crate) fn rotation(raw: u16) -> Option<Rotation> {
    let row = |n: u16| {
        let mut row = [0; 3];
        *row.get_mut(usize::from(n & !NEGATIVE))? = if n & NEGATIVE != 0 { -1 } else { 1 };
        Some(row)
    };
    let [forward, left, up] = nibbles(raw);
    let known = raw >> 12 == 0;
    Rotation::new([row(forward)?, row(left)?, row(up)?]).filter(|_| known)
}

fn channel(n: u16) -> bool {
    (1..=CHANNELS).contains(&usize::from(n))
}

fn number(word: &str) -> Option<u16> {
    let digits = word.bytes().all(|b| b.is_ascii_digit());
    word.parse().ok().filter(|_| digits)
}

fn direction(word: &str) -> Option<bool> {
    match word {
        "normal" => Some(false),
        "reversed" => Some(true),
        _ => None,
    }
}

impl Kind {
    pub fn accepts(self, raw: u16) -> bool {
        match self {
            Self::Channel => channel(raw),
            Self::Stick => channel(stick(raw).0),
            Self::Number { min, max } => (min..=max).contains(&raw),
            Self::Rotation => rotation(raw).is_some(),
            Self::Outputs => (1..=4).all(|n| outputs(raw).contains(&n)),
            Self::Directions => raw < 16,
            Self::Feel => StickFeel::from_raw(raw).is_some(),
            Self::Radio => Protocol::from_raw(raw).is_some(),
        }
    }

    /// Reads the words typed by the user. `None` for a wrong form or a refused value.
    pub fn parse<'a>(self, mut words: impl Iterator<Item = &'a str>) -> Option<u16> {
        let raw = match self {
            Self::Channel | Self::Number { .. } => number(words.next()?)?,
            Self::Stick => {
                let channel = number(words.next()?).filter(|n| channel(*n))?;
                channel | (u16::from(direction(words.next()?)?) * REVERSED)
            }
            Self::Rotation => (0..3).try_fold(0, |raw, _| {
                let axis = match words.next()? {
                    "+x" => 0,
                    "+y" => 1,
                    "+z" => 2,
                    "-x" => NEGATIVE,
                    "-y" => NEGATIVE | 1,
                    "-z" => NEGATIVE | 2,
                    _ => return None,
                };
                Some(raw << 4 | axis)
            })?,
            Self::Outputs => (0..4).try_fold(0, |raw, _| {
                let output = number(words.next()?).filter(|n| *n < 16)?;
                Some(raw << 4 | output)
            })?,
            Self::Directions => (0..4).try_fold(0, |raw, i| {
                Some(raw | u16::from(direction(words.next()?)?) << i)
            })?,
            Self::Feel => match words.next()? {
                "calm" => StickFeel::Calm as u16,
                "normal" => StickFeel::Normal as u16,
                "lively" => StickFeel::Lively as u16,
                _ => return None,
            },
            Self::Radio => match words.next()? {
                "ibus" => Protocol::Ibus as u16,
                "sbus" => Protocol::Sbus as u16,
                _ => return None,
            },
        };
        (words.next().is_none() && self.accepts(raw)).then_some(raw)
    }
}

/// The allowed values, in words.
impl fmt::Display for Kind {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Self::Channel => write!(f, "1 to {CHANNELS}"),
            Self::Stick => write!(f, "1 to {CHANNELS}, then normal or reversed"),
            Self::Number { min, max } => write!(f, "{min} to {max}"),
            Self::Rotation => f.write_str("a real chip position, such as +x +y +z or -x -y +z"),
            Self::Outputs => f.write_str("1 2 3 4 in any order, each one once"),
            Self::Directions => f.write_str("normal or reversed, four times"),
            Self::Feel => f.write_str("calm, normal or lively"),
            Self::Radio => f.write_str("ibus or sbus"),
        }
    }
}

/// A value as the user types it.
pub struct Shown(pub Kind, pub u16);

impl fmt::Display for Shown {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        let word = |reversed| if reversed { "reversed" } else { "normal" };
        let raw = self.1;
        match self.0 {
            Kind::Channel | Kind::Number { .. } => write!(f, "{raw}"),
            Kind::Stick => {
                let (channel, reversed) = stick(raw);
                write!(f, "{channel} {}", word(reversed))
            }
            Kind::Rotation => {
                let [a, b, c] = nibbles(raw).map(|n: u16| match n {
                    0 => "+x",
                    1 => "+y",
                    2 => "+z",
                    8 => "-x",
                    9 => "-y",
                    10 => "-z",
                    _ => "?",
                });
                write!(f, "{a} {b} {c}")
            }
            Kind::Outputs => {
                let [a, b, c, d] = outputs(raw);
                write!(f, "{a} {b} {c} {d}")
            }
            Kind::Directions => {
                let [a, b, c, d] = [0, 1, 2, 3].map(|i| word(raw >> i & 1 != 0));
                write!(f, "{a} {b} {c} {d}")
            }
            Kind::Feel => f.write_str(StickFeel::from_raw(raw).map_or("?", StickFeel::name)),
            Kind::Radio => f.write_str(Protocol::from_raw(raw).map_or("?", Protocol::name)),
        }
    }
}
