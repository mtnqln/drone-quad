//! Random records with a valid CRC and hostile headers, counters and values.
use drivers::radio::{Protocol, Radio};
use settings::{Error, Settings, Start, Values, COUNT, RECORD, TABLE};
mod common;
use common::{put, tilt, Rng, SimFlash};

/// Independent CRC-32 of zlib, as documented for a settings record.
fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in bytes {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

fn bytes_record(version: u16, length: u16, counter: u32, payload: &[u8; 32]) -> [u8; RECORD] {
    let mut bytes = [0u8; RECORD];
    bytes[..2].copy_from_slice(&version.to_le_bytes());
    bytes[2..4].copy_from_slice(&length.to_le_bytes());
    bytes[4..8].copy_from_slice(&counter.to_le_bytes());
    bytes[8..40].copy_from_slice(payload);
    let crc = crc32(&bytes[..40]);
    bytes[40..].copy_from_slice(&crc.to_le_bytes());
    bytes
}

fn u16_at(bytes: &[u8; RECORD], at: usize) -> u16 {
    u16::from_le_bytes([bytes[at], bytes[at + 1]])
}

fn u32_at(bytes: &[u8; RECORD], at: usize) -> u32 {
    u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
}

/// Independent model of one slot: blank, bad, or a checked set of values.
#[derive(Clone)]
enum Slot {
    Blank,
    Bad,
    Good(u32, Values),
}

fn decode(bytes: &[u8; RECORD]) -> Option<(u32, Values)> {
    if u32_at(bytes, 40) != crc32(&bytes[..40]) {
        return None;
    }
    let mut raw = [0u16; COUNT];
    match (u16_at(bytes, 0), u16_at(bytes, 2)) {
        (3, 32) => {
            for (i, v) in raw.iter_mut().enumerate() {
                *v = u16_at(bytes, 8 + 2 * i);
            }
        }
        (2, 30) if bytes[38..40] == [0, 0] => {
            for (i, v) in raw.iter_mut().enumerate().take(COUNT - 1) {
                *v = u16_at(bytes, 8 + 2 * i);
            }
        }
        _ => return None,
    }
    let values = Values::new(raw).ok()?;
    Some((u32_at(bytes, 4), values))
}

fn slot(bytes: &[u8; RECORD]) -> Slot {
    if bytes.iter().all(|&b| b == 0xff) {
        Slot::Blank
    } else {
        decode(bytes).map_or(Slot::Bad, |(counter, values)| Slot::Good(counter, values))
    }
}

/// Expected result of loading two slots, as the store documentation says.
fn expected(a: &Slot, b: &Slot) -> (Start, Values) {
    let defaults = Values::default();
    match (a, b) {
        (Slot::Blank, Slot::Blank) => (Start::Empty, defaults),
        (Slot::Good(x, v), Slot::Good(y, _)) if *x == y.wrapping_add(1) => (Start::Saved, *v),
        (Slot::Good(x, _), Slot::Good(y, v)) if *y == x.wrapping_add(1) => (Start::Saved, *v),
        (Slot::Good(..), Slot::Good(..)) => (Start::Damaged, defaults),
        (Slot::Good(_, v), Slot::Blank) | (Slot::Blank, Slot::Good(_, v)) => (Start::Saved, *v),
        (Slot::Good(_, v), _) | (_, Slot::Good(_, v)) => (Start::Older, *v),
        _ => (Start::Damaged, defaults),
    }
}

fn payload_from(raw: &[u16; COUNT]) -> [u8; 32] {
    let mut payload = [0u8; 32];
    for (i, v) in raw.iter().enumerate() {
        payload[2 * i..2 * i + 2].copy_from_slice(&v.to_le_bytes());
    }
    payload
}

fn valid_mutation(rng: &mut Rng, raw: &mut [u16; COUNT], radio: usize) {
    match rng.below(6) {
        0 => raw[9] = 10 + rng.below(56) as u16,
        1 => raw[10] = 50 + rng.below(401) as u16,
        2 => raw[14] = rng.below(3) as u16,
        3 => raw[13] = rng.below(16) as u16,
        4 => raw[radio] = rng.below(2) as u16,
        _ => {}
    }
}

fn sample(rng: &mut Rng, radio: usize) -> [u8; RECORD] {
    let mut raw = Values::default().raw();
    let counter = match rng.below(8) {
        0 => 0,
        1 => u32::MAX,
        2 => u32::MAX - 1,
        _ => rng.below(1000) as u32,
    };
    match rng.below(4) {
        0 | 1 => {
            // Mostly valid values, so the accepted deep path is exercised too.
            for _ in 0..rng.below(5) {
                valid_mutation(rng, &mut raw, radio);
            }
            let payload = payload_from(&raw);
            if rng.below(2) == 0 {
                bytes_record(3, 32, counter, &payload)
            } else {
                bytes_record(2, 30, counter, &payload)
            }
        }
        2 => {
            // A payload derived from the defaults, then any field made hostile.
            let mut payload = payload_from(&raw);
            for _ in 0..rng.below(4) {
                let i = rng.below(16);
                let v = match rng.below(5) {
                    0 => 0,
                    1 => 1,
                    2 => 65,
                    3 => 66,
                    _ => rng.below(0x10000) as u16,
                };
                payload[2 * i..2 * i + 2].copy_from_slice(&v.to_le_bytes());
            }
            let version = [2, 3, 3, 1, 4, 0, 0xffff][rng.below(7)];
            let length = [32, 30, 28, 31, 33, 0, 0xffff][rng.below(7)];
            bytes_record(version, length, counter, &payload)
        }
        _ => {
            let mut payload = [0u8; 32];
            for b in &mut payload {
                *b = rng.below(256) as u8;
            }
            let version = [2, 3, 0, 1, 4, rng.below(0x10000) as u16][rng.below(6)];
            let length = [30, 32, 28, 31, 33, rng.below(0x10000) as u16][rng.below(6)];
            bytes_record(version, length, counter, &payload)
        }
    }
}

#[test]
fn random_valid_crc_slots_follow_the_store_rules_without_a_panic() {
    // Find the table index of `radio` without assuming its position.
    let radio = TABLE.iter().position(|s| s.name == "radio").unwrap();
    let mut rng = Rng(0x0334_5E77_0001);
    let mut good = 0;
    let mut saved = 0;

    for _ in 0..8_000 {
        let first = sample(&mut rng, radio);
        let second = sample(&mut rng, radio);
        let mut flash = SimFlash::default();
        put(&mut flash, 0, first);
        put(&mut flash, 1, second);
        let (start, values) = expected(&slot(&first), &slot(&second));
        if matches!(slot(&first), Slot::Good(..)) || matches!(slot(&second), Slot::Good(..)) {
            good += 1;
        }
        if start == Start::Saved {
            saved += 1;
        }
        let s = Settings::load(&mut flash);
        assert_eq!((s.start(), s.values().raw()), (start, values.raw()));
        assert_eq!(s.arming_allowed() == Ok(()), start == Start::Saved);
        // No loaded set can bypass the checks of `Values::new`.
        assert!(Values::new(s.values().raw()).is_ok());
        assert!(Radio::new(s.values().mapping()).is_some());
        assert!(s.values().rotation().is_some());
        assert_eq!(
            s.values().mapping().protocol == Protocol::Sbus,
            s.values().raw()[radio] == 1
        );
    }
    assert!(good > 500, "only {good} good records");
    assert!(saved > 100, "only {saved} saved loads");

    // A single hostile slot next to a blank one has the same rules.
    for _ in 0..4_000 {
        let bytes = sample(&mut rng, radio);
        for slot_index in [0, 1] {
            let mut flash = SimFlash::default();
            put(&mut flash, slot_index, bytes);
            let blank = [0xff; RECORD];
            let pair = if slot_index == 0 {
                (&slot(&bytes), &slot(&blank))
            } else {
                (&slot(&blank), &slot(&bytes))
            };
            let (start, values) = expected(pair.0, pair.1);
            let s = Settings::load(&mut flash);
            assert_eq!((s.start(), s.values().raw()), (start, values.raw()));
            assert_eq!(s.arming_allowed() == Ok(()), start == Start::Saved);
        }
    }
}

#[test]
fn a_v2_record_accepts_padding_only_when_it_is_zero() {
    let mut raw = Values::default().raw();
    raw[9] = 30;
    let mut payload = payload_from(&raw);
    let mut flash = SimFlash::default();
    put(&mut flash, 0, bytes_record(2, 30, 7, &payload));
    let s = Settings::load(&mut flash);
    assert_eq!((s.start(), tilt(&s)), (Start::Saved, 30));
    for padding in [1u16, 0x100, 0xffff] {
        payload[30..32].copy_from_slice(&padding.to_le_bytes());
        let mut flash = SimFlash::default();
        put(&mut flash, 0, bytes_record(2, 30, 7, &payload));
        let s = Settings::load(&mut flash);
        assert_eq!((s.start(), tilt(&s)), (Start::Damaged, 50), "{padding:#x}");
        assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed));
    }
}

#[test]
fn a_corrupted_crc_or_body_byte_makes_a_record_bad() {
    let mut raw = Values::default().raw();
    raw[9] = 30;
    let payload = payload_from(&raw);
    let good = bytes_record(3, 32, 7, &payload);
    let mut flash = SimFlash::default();
    put(&mut flash, 0, good);
    let s = Settings::load(&mut flash);
    assert_eq!((s.start(), tilt(&s)), (Start::Saved, 30));

    for at in [4usize, 26, 40, 41, 42, 43] {
        let mut bad = good;
        bad[at] ^= 0x01;
        let mut flash = SimFlash::default();
        put(&mut flash, 0, bad);
        let s = Settings::load(&mut flash);
        assert_eq!((s.start(), tilt(&s)), (Start::Damaged, 50), "byte {at}");
        assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed), "byte {at}");
    }
}
