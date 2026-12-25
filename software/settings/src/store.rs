//! Two slots in flash. A save erases and writes the older slot, never the one in use.
//! Record, low byte first: version (2), length of the values (2), counter (4), values,
//! zero padding to a multiple of 4, CRC (4).
use crate::{
    table::{COUNT, RADIO},
    values::Values,
};

/// Change it with every change of `TABLE` or of the record.
pub const VERSION: u16 = 3;
/// Same record without the last value, `radio`: zero padding was in its place, and 0 is i-BUS,
/// the only receiver that this version could read.
const BEFORE_RADIO: u16 = 2;
const HEAD: usize = 8;
const LENGTH: usize = 2 * COUNT;
/// Bytes used in each slot, a multiple of 4. Padding before the CRC keeps it aligned.
const CRC_AT: usize = (HEAD + LENGTH + 3) & !3;
pub const RECORD: usize = CRC_AT + 4;

/// Slots 0 and 1 are two separate flash sectors. `None` means that the operation failed.
pub trait Flash {
    /// From the start of the slot.
    fn read(&mut self, slot: usize, out: &mut [u8]) -> Option<()>;
    /// Sets the whole slot to 0xff.
    fn erase(&mut self, slot: usize) -> Option<()>;
    /// From the start of an erased slot.
    fn program(&mut self, slot: usize, bytes: &[u8]) -> Option<()>;
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Slot {
    Unreadable,
    Blank,
    /// Damaged, unfinished or unknown version.
    Bad,
    Good(u32, Values),
}

pub(crate) enum Loaded {
    Empty,
    Latest(Values),
    /// The other slot is not usable: an unfinished save, or damage to newer settings.
    /// Nobody can tell which one, so the user must check.
    Older(Values),
    Damaged,
}

/// CRC-32 of Ethernet and zip.
fn crc32(bytes: &[u8]) -> u32 {
    !bytes.iter().fold(!0, |crc, b| {
        (0..8).fold(crc ^ u32::from(*b), |c, _| {
            c >> 1 ^ if c & 1 != 0 { 0xedb8_8320 } else { 0 }
        })
    })
}

fn encode(counter: u32, values: &Values) -> [u8; RECORD] {
    let mut out = [0; RECORD];
    out[..2].copy_from_slice(&VERSION.to_le_bytes());
    out[2..4].copy_from_slice(&(LENGTH as u16).to_le_bytes());
    out[4..HEAD].copy_from_slice(&counter.to_le_bytes());
    for (pair, v) in out[HEAD..HEAD + LENGTH]
        .as_chunks_mut()
        .0
        .iter_mut()
        .zip(values.raw())
    {
        *pair = v.to_le_bytes();
    }
    let crc = crc32(&out[..CRC_AT]);
    out[CRC_AT..].copy_from_slice(&crc.to_le_bytes());
    out
}

fn decode(bytes: &[u8; RECORD]) -> Option<(u32, Values)> {
    let pair = |i: usize| u16::from_le_bytes([bytes[i], bytes[i + 1]]);
    let word = |i: usize| u32::from(pair(i)) | u32::from(pair(i + 2)) << 16;
    if word(CRC_AT) != crc32(&bytes[..CRC_AT])
        || !match (pair(0), usize::from(pair(2))) {
            (VERSION, LENGTH) => true,
            (BEFORE_RADIO, length) => length == LENGTH - 2 && pair(HEAD + 2 * RADIO) == 0,
            _ => false,
        }
    {
        return None;
    }
    let values = Values::new(core::array::from_fn(|i| pair(HEAD + 2 * i))).ok()?;
    Some((word(4), values))
}

fn slots(flash: &mut impl Flash) -> [Slot; 2] {
    [0, 1].map(|slot| {
        let mut bytes = [0; RECORD];
        if flash.read(slot, &mut bytes).is_none() {
            return Slot::Unreadable;
        }
        if bytes == [0xff; RECORD] {
            return Slot::Blank;
        }
        decode(&bytes).map_or(Slot::Bad, |(counter, values)| Slot::Good(counter, values))
    })
}

pub(crate) fn load(flash: &mut impl Flash) -> Loaded {
    match slots(flash) {
        [Slot::Blank, Slot::Blank] => Loaded::Empty,
        // Two saves in a row always differ by 1, also when the counter wraps.
        [Slot::Good(a, new), Slot::Good(b, _)] if a == b.wrapping_add(1) => Loaded::Latest(new),
        [Slot::Good(a, _), Slot::Good(b, new)] if b == a.wrapping_add(1) => Loaded::Latest(new),
        [Slot::Good(..), Slot::Good(..)] => Loaded::Damaged,
        [Slot::Good(_, v), Slot::Blank] | [Slot::Blank, Slot::Good(_, v)] => Loaded::Latest(v),
        [Slot::Good(_, v), _] | [_, Slot::Good(_, v)] => Loaded::Older(v),
        _ => Loaded::Damaged,
    }
}

pub(crate) fn save(flash: &mut impl Flash, values: &Values) -> Option<()> {
    let (slot, counter, clean_other) = match slots(flash) {
        // The slot in use may be the one that did not answer: do not erase anything.
        [Slot::Unreadable, _] | [_, Slot::Unreadable] => return None,
        [Slot::Good(a, _), Slot::Good(b, _)] if b == a.wrapping_add(1) => {
            (0, b.wrapping_add(1), false)
        }
        [Slot::Good(a, _), _] => (1, a.wrapping_add(1), false),
        [_, Slot::Good(b, _)] => (0, b.wrapping_add(1), false),
        [Slot::Blank, Slot::Bad] => (1, 0, false),
        [Slot::Bad, Slot::Bad] => (0, 0, true),
        _ => (0, 0, false),
    };
    flash.erase(slot)?;
    flash.program(slot, &encode(counter, values))?;
    if slots(flash)[slot] != Slot::Good(counter, *values) {
        return None;
    }
    if clean_other {
        let other = 1 - slot;
        flash.erase(other)?;
        if slots(flash)[other] != Slot::Blank {
            return None;
        }
    }
    Some(())
}

#[cfg(test)]
mod tests {
    #[test]
    fn crc_matches_the_published_check_value() {
        assert_eq!(super::crc32(b"123456789"), 0xcbf4_3926);
    }
}
