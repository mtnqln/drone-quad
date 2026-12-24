//! DShot motor frames and bidirectional telemetry.
//!
//! Sources: brushlesswhoop.com "DShot and bidirectional DShot" (frame, checksum, bit times, GCR
//! table, line code, extended telemetry) and Betaflight `src/main/drivers/dshot.c` (stopped motor
//! 0xfff, period = mantissa << exponent in µs, pole count).
//!
//! In bidirectional mode the checksum is inverted here, and the board must also invert the line:
//! it rests high and a bit starts with a low level.

/// The 16-bit word: value (11), telemetry request (1), checksum (4), high bit first.
/// Refuses 1 to 47, which are ESC commands, and more than 2047.
pub fn frame(value: u16, telemetry: bool, inverted: bool) -> Option<u16> {
    if !matches!(value, 0 | 48..=2047) {
        return None;
    }
    let data = value << 1 | u16::from(telemetry);
    let sum = data ^ data >> 4 ^ data >> 8;
    Some(data << 4 | (if inverted { !sum } else { sum } & 15))
}

/// Motor command from 0 to 1, or `None` when disarmed. Gives 48 to 2047.
/// Disarmed, not finite or out of range gives 0, the stop value.
/// The telemetry bit asks for data on a separate wire: it stays at 0.
pub fn encode(throttle: Option<f32>, inverted: bool) -> u16 {
    let value = match throttle {
        Some(t) if (0.0..=1.0).contains(&t) => 48 + (t * 1999. + 0.5) as u16,
        _ => 0,
    };
    frame(value, false, inverted).unwrap_or(if inverted { 15 } else { 0 })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rate {
    Dshot300 = 300_000,
    Dshot600 = 600_000,
}

/// Timer ticks per bit, and high time of a 1 (3/4 of the bit) and of a 0 (3/8).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// The timer reload register takes this value minus 1.
    pub bit: u16,
    pub one: u16,
    pub zero: u16,
}

impl Timing {
    /// Refuses a clock that misses the bit rate by more than 1 %, or with less than 16 ticks
    /// per bit. Both limits are choices.
    pub fn new(clock_hz: u32, rate: Rate) -> Option<Self> {
        let (clock, rate) = (u64::from(clock_hz), rate as u64);
        let bit = u16::try_from((clock + rate / 2) / rate).ok()?;
        let error = (u64::from(bit) * rate).abs_diff(clock);
        (bit >= 16 && error <= clock / 100).then_some(Self {
            bit,
            one: ((u32::from(bit) * 3 + 2) / 4) as u16,
            zero: ((u32::from(bit) * 3 + 4) / 8) as u16,
        })
    }

    /// Compare counts for the timer, then a 0 that leaves the line at rest.
    pub fn buffer(&self, word: u16) -> [u16; 17] {
        core::array::from_fn(|i| match i {
            16 => 0,
            _ if word & (0x8000 >> i) != 0 => self.one,
            _ => self.zero,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Telemetry {
    /// Duration of one electrical turn in µs.
    Period(u32),
    Stopped,
    /// Extended telemetry (temperature, voltage...). Never requested by this crate.
    Extended {
        kind: u8,
        value: u8,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TelemetryError {
    /// The first of the 21 bits must be 0.
    Start,
    /// A group of 5 bits is not in the table.
    Code,
    Checksum,
    /// A period of 0.
    Period,
}

impl Telemetry {
    /// Mechanical rpm. `poles` counts the magnets of the motor (even number), not the pairs.
    pub fn rpm(&self, poles: u8) -> Option<f32> {
        if poles == 0 || !poles.is_multiple_of(2) {
            return None;
        }
        match *self {
            Self::Period(us) => Some(120e6 / (us as f32 * f32::from(poles))),
            Self::Stopped => Some(0.),
            Self::Extended { .. } => None,
        }
    }
}

/// 5 bits to 4 bits, 0xff for a forbidden group.
const NIBBLE: [u8; 32] = {
    let codes = [
        0x19, 0x1b, 0x12, 0x13, 0x1d, 0x15, 0x16, 0x17, 0x1a, 0x09, 0x0a, 0x0b, 0x1e, 0x0d, 0x0e,
        0x0f,
    ];
    let mut table = [0xff; 32];
    let mut i = 0;
    while i < 16 {
        table[codes[i] as usize] = i as u8;
        i += 1;
    }
    table
};

/// The 21 levels read on the line, first one in bit 20. A level change means 1.
/// The checksum of the answer is inverted, in Bluejay `src/Modules/DShot.asm` ("inverted xor
/// checksum"). brushlesswhoop.com says the opposite, but Bluejay is the ESC side.
pub fn decode(line: u32) -> Result<Telemetry, TelemetryError> {
    if line >> 20 != 0 {
        return Err(TelemetryError::Start);
    }
    let code = line ^ line >> 1;
    let mut word = 0u16;
    for shift in [15, 10, 5, 0] {
        let nibble = NIBBLE[(code >> shift & 31) as usize];
        if nibble > 15 {
            return Err(TelemetryError::Code);
        }
        word = word << 4 | u16::from(nibble);
    }
    if (word ^ word >> 4 ^ word >> 8 ^ word >> 12) & 15 != 15 {
        return Err(TelemetryError::Checksum);
    }
    let data = word >> 4;
    let (exponent, mantissa) = (data >> 9, data & 511);
    match data {
        0xfff => Ok(Telemetry::Stopped),
        _ if exponent > 0 && mantissa < 256 => Ok(Telemetry::Extended {
            kind: (data >> 8) as u8,
            value: data as u8,
        }),
        0 => Err(TelemetryError::Period),
        _ => Ok(Telemetry::Period(u32::from(mantissa) << exponent)),
    }
}
