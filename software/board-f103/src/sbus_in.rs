//! S-BUS input built on `drivers::sbus::Decoder`, producing integer `Command`s (no `f32`).
//!
//! **Hardware requirement (STM32F103):** S-BUS is an inverted 100,000 baud 8E2 serial signal
//! (idle LOW on the receiver wire). The STM32F103 USART peripheral has **no** hardware RX
//! signal inversion (`RXINV` does not exist in ST RM0008 §27.6). An external inverter is
//! required between the receiver and `PA3` (`USART2_RX`):
//! - one NPN transistor (e.g. 2N3904 / BC547) with a 10 kΩ base resistor and a 4.7 kΩ–10 kΩ
//!   collector pull-up to 3.3 V, OR
//! - a 3.3 V Schmitt-trigger inverter gate (e.g. 74LVC1G04 / 74HC14 powered from 3.3 V), OR
//! - a ready-made S-BUS inverter cable.
//!
//! Before powering the receiver on the board, confirm with a multimeter/scope that `PA3` idles
//! HIGH (~3.3 V) between frames. Without inversion no frame decodes and the board stays disarmed.

use crate::kernel::Command;
use drivers::{ibus::CHANNELS, sbus};

/// Normal valid channel range in µs (same assumption as `drivers::radio`).
const RANGE_MIN: u16 = 950;
const RANGE_MAX: u16 = 2050;
const LOW: u16 = 1000;
const HIGH: u16 = 2000;
const CENTRE: u16 = 1500;
const DEADBAND: u16 = 8;
/// Assumed arm switch threshold in µs. Not verified on real transmitter.
const SWITCH_ON: u16 = 1700;
/// Assumed throttle failsafe ceiling in µs (CH3 <= 940 µs -> link lost). Not verified.
const FAILSAFE_THROTTLE_MAX: u16 = 940;
/// S-BUS has no checksum: a jump > 300 µs on a used channel needs two agreeing frames.
const JUMP_MAX: u16 = 300;
/// Maximum command age before link counts as lost (0.5 s).
pub const MAX_AGE_US: u64 = 500_000;

/// Channel indices (0-based): CH1 roll, CH2 pitch, CH3 throttle, CH4 yaw, CH5 arm.
const CH_ROLL: usize = 0;
const CH_PITCH: usize = 1;
const CH_THROTTLE: usize = 2;
const CH_YAW: usize = 3;
const CH_ARM: usize = 4;
const USED: [usize; 5] = [CH_ROLL, CH_PITCH, CH_YAW, CH_THROTTLE, CH_ARM];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkState {
    Waiting,
    Good,
    OutOfRange,
    Failsafe,
}

pub struct SbusInput {
    decoder: sbus::Decoder,
    before: Option<[u16; CHANNELS]>,
    last: Option<(u64, Command)>,
    link: LinkState,
}

impl Default for SbusInput {
    fn default() -> Self {
        Self::new()
    }
}

impl SbusInput {
    pub fn new() -> Self {
        Self {
            decoder: sbus::Decoder::default(),
            before: None,
            last: None,
            link: LinkState::Waiting,
        }
    }

    /// Push one received byte and its hardware error flag (PE/FE/NE/ORE).
    pub fn push(&mut self, byte: u8, damaged: bool, now_us: u64) {
        self.decoder.push(byte, damaged, now_us);
    }

    /// Call every loop after draining the serial RX queue so a 1 ms silence closes a frame.
    pub fn quiet(&mut self, now_us: u64) {
        let Some((frame, date_us)) = self.decoder.quiet(now_us) else {
            return;
        };
        if frame.failsafe || frame.channels[CH_THROTTLE] <= FAILSAFE_THROTTLE_MAX {
            self.before = None;
            self.last = None;
            self.link = LinkState::Failsafe;
            return;
        }
        if frame.lost {
            return;
        }
        let steady = self.before.replace(frame.channels).is_some_and(|prev| {
            USED.iter()
                .all(|&c| prev[c].abs_diff(frame.channels[c]) <= JUMP_MAX)
        });
        if !steady {
            return;
        }
        let in_range = |c: usize| (RANGE_MIN..=RANGE_MAX).contains(&frame.channels[c]);
        if !USED.iter().all(|&c| in_range(c)) {
            if in_range(CH_ARM) && frame.channels[CH_ARM] < SWITCH_ON {
                if let Some((_, cmd)) = &mut self.last {
                    cmd.arm = false;
                }
            }
            self.link = LinkState::OutOfRange;
            return;
        }
        let cmd = Command {
            roll: stick(frame.channels[CH_ROLL], false),
            pitch: stick(frame.channels[CH_PITCH], false),
            yaw: stick(frame.channels[CH_YAW], true),
            throttle: frame.channels[CH_THROTTLE].clamp(LOW, HIGH) - LOW,
            arm: frame.channels[CH_ARM] >= SWITCH_ON,
            age_us: 0,
        };
        self.last = Some((date_us, cmd));
        self.link = LinkState::Good;
    }

    /// Current command with age in µs, or `None` on failsafe, no frame yet, or timeout > 0.5 s.
    pub fn command(&self, now_us: u64) -> Option<Command> {
        let (date_us, cmd) = self.last?;
        let age = now_us.checked_sub(date_us)?;
        if age > MAX_AGE_US {
            return None;
        }
        Some(Command {
            age_us: age as u32,
            ..cmd
        })
    }

    pub fn link(&self) -> LinkState {
        self.link
    }

    pub fn rejected(&self) -> u32 {
        self.decoder.rejected()
    }
}

/// Maps 1000..=2000 µs to -1000..=1000 with deadband around 1500 µs (pure integer).
fn stick(us: u16, reversed: bool) -> i16 {
    let v = us.clamp(LOW, HIGH);
    let dist = v.abs_diff(CENTRE).saturating_sub(DEADBAND);
    let span = HIGH - CENTRE - DEADBAND;
    let mag = ((u32::from(dist) * 1000 + u32::from(span) / 2) / u32::from(span)) as i16;
    let mag = mag.min(1000);
    if (v < CENTRE) != reversed {
        -mag
    } else {
        mag
    }
}
