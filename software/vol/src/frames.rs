//! Decode complete frames offline for tests.
//! See vol/README.md for formats and limits. No bus access.

/// Read 14 raw 12-bit channels. Ignore extended channels in the upper nibbles.
/// The checksum verifies neither calibration nor freshness.
pub fn ibus_ia6b(frame: &[u8]) -> Option<[u16; 14]> {
    if frame.len() != 32 || frame[..2] != [0x20, 0x40] {
        return None;
    }
    let sum = frame[..30].iter().copied().map(u16::from).sum::<u16>();
    if u16::from_le_bytes([frame[30], frame[31]]) != !sum {
        return None;
    }
    Some(core::array::from_fn(|i| {
        u16::from_le_bytes([frame[2 + 2 * i], frame[3 + 2 * i]]) & 0x0fff
    }))
}

/// Split the outbound word into a raw value and a telemetry request.
/// Check whether the checksum is inverted before replay.
pub fn dshot(word: u16, inverted: bool) -> Option<(u16, bool)> {
    let parity = (word ^ (word >> 4) ^ (word >> 8) ^ (word >> 12)) & 15;
    (parity == if inverted { 15 } else { 0 }).then_some((word >> 5, word & 16 != 0))
}

/// Outbound frame in transmission order, high byte first.
pub fn dshot_bytes(bytes: &[u8], inverted: bool) -> Option<(u16, bool)> {
    dshot(u16::from_be_bytes(bytes.try_into().ok()?), inverted)
}
