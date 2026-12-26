//! Tests for finding F22 and the infinity line of F24 of build/holes.md
//! (issue 304). Every block is built by hand here, with an independent
//! CRC-32: the crate's own crc is never called.

use flight_log::{
    Block, Record, Writer, BLOCK_BYTES, HEADER_BYTES, RECORDS_PER_BLOCK, RECORD_BYTES,
};

/// Independent bitwise CRC-32 of zlib (reflected poly 0xEDB88320, init and
/// final xor 0xFFFFFFFF), as named in the README. The crate uses a table.
fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in data {
        crc ^= u32::from(b);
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

const BODY: usize = BLOCK_BYTES - HEADER_BYTES;

/// Builds one block by hand: FLOG, version 1, count, flight, number, body,
/// then the CRC-32 of the body followed by bytes 0 to 11, as the README says.
fn block(count: u8, flight: u16, number: u32, body: &[u8; BODY]) -> [u8; BLOCK_BYTES] {
    let mut b = [0; BLOCK_BYTES];
    b[..4].copy_from_slice(b"FLOG");
    b[4] = 1;
    b[5] = count;
    b[6..8].copy_from_slice(&flight.to_le_bytes());
    b[8..12].copy_from_slice(&number.to_le_bytes());
    b[HEADER_BYTES..].copy_from_slice(body);
    let mut covered = Vec::with_capacity(BODY + 12);
    covered.extend_from_slice(body);
    covered.extend_from_slice(&b[..12]);
    b[12..16].copy_from_slice(&crc32(&covered).to_le_bytes());
    b
}

/// The same record as tests/log.rs: every field survives encode and decode.
const PLAIN: Record = Record {
    date_us: 1_000_000,
    gyro: [1., -1., 0.5],
    accel: [0., 0., 9.8],
    angles: [0.1, -0.1, 3.],
    axes: [0.25, -0.25, 1.],
    throttle: 0.5,
    motors: [0.2, 0.4, 0.6, 1.],
    mode: 1,
    battery: 2048,
    load: 0.25,
    dropped: 0,
};

#[test]
fn hand_built_block_matches_the_writer_byte_for_byte() {
    // Standard check value of CRC-32/zlib: this independent CRC is right.
    assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    // A hand-built block must equal the Writer output byte for byte, and
    // Block::parse must accept it: this proves that the CRC and the layout
    // used by the other tests of this file are right.
    let r0 = Record {
        date_us: 1,
        ..PLAIN
    };
    let r1 = Record {
        date_us: 2,
        ..PLAIN
    };
    let mut body = [0; BODY];
    body[..RECORD_BYTES].copy_from_slice(&r0.encode());
    body[RECORD_BYTES..2 * RECORD_BYTES].copy_from_slice(&r1.encode());
    let mine = block(2, 7, 0, &body);
    let mut w = Writer::<1>::new(7);
    assert!(w.push(&r0) && w.push(&r1));
    w.flush();
    assert_eq!(mine, *w.ready().expect("one sealed block"));
    let parsed = Block::parse(&mine).expect("a hand-built block with a valid CRC");
    assert_eq!((parsed.flight, parsed.number), (7, 0));
    assert_eq!(parsed.records().collect::<Vec<_>>(), [r0, r1]);
}

#[test]
fn f22_count_above_the_max_is_refused_even_with_a_valid_crc() {
    // Finding F22: reader.rs refuses a count outside 1..=RECORDS_PER_BLOCK.
    // The blocks below have a correct CRC, so only this check can refuse
    // them. Without it, count 7 would slice body[..7 * 40] out of 240 bytes
    // and panic inside Block::parse, which would fail this test.
    let body = [0; BODY];
    let max = RECORDS_PER_BLOCK as u8;
    // Control: the boundary count is accepted, so the CRC above is right.
    assert!(Block::parse(&block(max, 7, 0, &body)).is_some());
    for count in [max + 1, u8::MAX] {
        assert!(
            Block::parse(&block(count, 7, 0, &body)).is_none(),
            "count {count} must be refused"
        );
    }
}

#[test]
fn f22_count_zero_is_refused_even_with_a_valid_crc() {
    // Finding F22: count 0 is outside 1..=RECORDS_PER_BLOCK, so it is
    // refused even with a correct CRC. Without the check it would be
    // silently accepted with zero records.
    let body = [0; BODY];
    // Control: count 1 is accepted, so the CRC above is right.
    assert!(Block::parse(&block(1, 7, 0, &body)).is_some());
    assert!(Block::parse(&block(0, 7, 0, &body)).is_none());
}

#[test]
fn f24_infinity_through_level_decodes_as_nan() {
    // Finding F24, infinity line: record.rs level() maps every non-finite
    // value to 255, which decodes as NaN (README: "For u8, 255 is NaN or
    // infinity"). Existing tests try NaN and large finite values through
    // level(), never infinity: without the is_finite guard, +inf would
    // encode as 254 and decode as 1.016, looking like full throttle.
    let read = |throttle: f32, motors: [f32; 4]| {
        Record::decode(
            &Record {
                throttle,
                motors,
                ..PLAIN
            }
            .encode(),
        )
    };
    let r = read(
        f32::INFINITY,
        [f32::INFINITY, f32::NEG_INFINITY, 0.5, f32::NAN],
    );
    assert!(r.throttle.is_nan());
    assert!(r.motors[0].is_nan());
    assert!(r.motors[1].is_nan());
    assert_eq!(r.motors[2], 0.5);
    assert!(r.motors[3].is_nan());
    assert!(read(f32::NEG_INFINITY, [0.; 4]).throttle.is_nan());
    // Control: a finite value above the range still saturates at 1.016.
    let r = read(2.0, [2.0; 4]);
    assert_eq!(r.throttle, 1.016);
    assert_eq!(r.motors, [1.016; 4]);
}
