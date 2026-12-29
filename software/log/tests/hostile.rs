//! Hostile headers, bodies and streams with independent CRC-32 and decoders.
use flight_log::{
    Block, Event, Fast, Reader, Record, BLOCK_BYTES, HEADER_BYTES, MAGIC, RECORDS_PER_BLOCK,
    RECORD_BYTES,
};

struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        Self(seed)
    }
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn u32(&mut self) -> u32 {
        self.next_u64() as u32
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next_u64() % n as u64) as usize
    }
    fn byte(&mut self) -> u8 {
        self.next_u64() as u8
    }
}

/// Independent bitwise CRC-32/zlib over the bytes in the documented order.
fn crc32(body: &[u8], head: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in body.iter().chain(head) {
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

fn block(
    magic: [u8; 4],
    version: u8,
    count: u8,
    flight: u16,
    number: u32,
    body: &[u8; 240],
) -> [u8; BLOCK_BYTES] {
    let mut out = [0u8; BLOCK_BYTES];
    out[..4].copy_from_slice(&magic);
    out[4] = version;
    out[5] = count;
    out[6..8].copy_from_slice(&flight.to_le_bytes());
    out[8..12].copy_from_slice(&number.to_le_bytes());
    out[HEADER_BYTES..].copy_from_slice(body);
    let crc = crc32(body, &out[..12]);
    out[12..16].copy_from_slice(&crc.to_le_bytes());
    out
}

fn decode_signed(lo: u8, hi: u8, scale: f32) -> f32 {
    let code = i16::from_le_bytes([lo, hi]);
    if code == i16::MIN {
        f32::NAN
    } else if code == i16::MIN + 1 {
        f32::NEG_INFINITY
    } else if code == i16::MAX {
        f32::INFINITY
    } else {
        f32::from(code) / scale
    }
}

fn same(a: f32, b: f32) -> bool {
    a.to_bits() == b.to_bits() || (a.is_nan() && b.is_nan())
}

fn same_record(a: &Record, b: &Record) -> bool {
    a.date_us == b.date_us
        && a.mode == b.mode
        && a.battery == b.battery
        && a.dropped == b.dropped
        && a.gyro.iter().zip(b.gyro).all(|(x, y)| same(*x, y))
        && a.accel.iter().zip(b.accel).all(|(x, y)| same(*x, y))
        && a.angles.iter().zip(b.angles).all(|(x, y)| same(*x, y))
        && a.axes.iter().zip(b.axes).all(|(x, y)| same(*x, y))
        && same(a.throttle, b.throttle)
        && a.motors.iter().zip(b.motors).all(|(x, y)| same(*x, y))
        && same(a.load, b.load)
}

fn expected_record(b: &[u8; RECORD_BYTES]) -> Record {
    let signed = |at: usize, scale: f32| decode_signed(b[at], b[at + 1], scale);
    let three = |at: usize, scale: f32| [0, 2, 4].map(|i| signed(at + i, scale));
    let level = |code: u8| {
        if code == 255 {
            f32::NAN
        } else {
            f32::from(code) / 250.
        }
    };
    Record {
        date_us: u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
        gyro: three(4, 900.),
        accel: three(10, 200.),
        angles: three(16, 10_000.),
        axes: three(22, 1000.),
        throttle: level(b[28]),
        motors: [29, 30, 31, 32].map(|i| level(b[i])),
        mode: b[33],
        battery: u16::from_le_bytes([b[34], b[35]]),
        load: signed(36, 1000.),
        dropped: u16::from_le_bytes([b[38], b[39]]),
    }
}

#[test]
fn hostile_valid_crc_headers_follow_the_documented_rule() {
    let mut rng = Rng::new(0xF10C_0334_0001);
    let mut normal = 0;
    let mut fast_blocks = 0;
    let mut refused = 0;
    for _ in 0..20_000 {
        let magic = match rng.below(10) {
            0..=8 => MAGIC,
            _ => [rng.byte(), rng.byte(), rng.byte(), rng.byte()],
        };
        let version = match rng.below(8) {
            0 => 1,
            1 => 2,
            2 => 0,
            3 => 3,
            4 => 255,
            _ => rng.byte(),
        };
        let count = match rng.below(8) {
            0 => 1,
            1 => 6,
            2 => 0,
            3 => 7,
            4 => 38,
            5 => 39,
            6 => 255,
            _ => rng.byte(),
        };
        let flight = match rng.below(8) {
            0 => 0,
            1 => u16::MAX,
            _ => rng.next_u64() as u16,
        };
        let number = match rng.below(8) {
            0 => 0,
            1 => u32::MAX,
            _ => rng.u32(),
        };
        let mut body = [0u8; 240];
        for chunk in body.as_chunks_mut::<3>().0 {
            let code = match rng.below(6) {
                0 => i16::MIN,
                1 => i16::MIN + 1,
                2 => i16::MAX,
                3 => i16::MIN + 2,
                4 => i16::MAX - 1,
                _ => rng.u32() as i16,
            };
            chunk[0] = code as u8;
            chunk[1] = (code >> 8) as u8;
            chunk[2] = rng.byte();
        }
        let bytes = block(magic, version, count, flight, number, &body);
        let expected = magic == MAGIC
            && ((version == 1 && (1..=RECORDS_PER_BLOCK as u8).contains(&count))
                || (version == 2 && count == 38));
        let got = Block::parse(&bytes);
        assert_eq!(got.is_some(), expected, "version {version} count {count}");
        let Some(parsed) = got else {
            refused += 1;
            continue;
        };
        assert_eq!((parsed.flight, parsed.number), (flight, number));
        if version == 2 {
            assert_eq!(parsed.records().count(), 0);
            let fast: Fast = parsed.fast().unwrap();
            fast_blocks += 1;
            assert_eq!(
                fast.date_us,
                u32::from_le_bytes(body[..4].try_into().unwrap())
            );
            let rpm: [u16; 4] =
                std::array::from_fn(|i| u16::from_le_bytes([body[4 + 2 * i], body[5 + 2 * i]]));
            assert_eq!(fast.rpm, rpm);
            for sample in 0..38 {
                for axis in 0..3 {
                    let at = 12 + sample * 6 + axis * 2;
                    let expected = decode_signed(body[at], body[at + 1], 900.);
                    assert!(same(fast.gyro[sample][axis], expected));
                }
            }
        } else {
            normal += 1;
            assert!(parsed.fast().is_none());
            assert_eq!(parsed.records().count(), usize::from(count));
            for (i, record) in parsed.records().enumerate() {
                let raw: &[u8; RECORD_BYTES] = body[i * RECORD_BYTES..(i + 1) * RECORD_BYTES]
                    .try_into()
                    .unwrap();
                let expected = expected_record(raw);
                assert!(same_record(&record, &expected), "record {i}");
            }
        }
    }
    assert!(
        normal > 300 && fast_blocks > 100 && refused > 1_000,
        "{normal} {fast_blocks} {refused}"
    );
}

#[test]
fn every_random_record_decodes_and_reencodes_to_the_same_values() {
    let mut rng = Rng::new(0x0334_EC0D_0002);
    for _ in 0..100_000 {
        let mut bytes = [0u8; RECORD_BYTES];
        for b in &mut bytes {
            *b = rng.byte();
        }
        if rng.below(3) == 0 {
            for at in (4..28).step_by(2) {
                let code = match rng.below(8) {
                    0 => i16::MIN,
                    1 => i16::MIN + 1,
                    2 => i16::MAX,
                    3 => 0,
                    4 => -1,
                    5 => 1,
                    _ => rng.u32() as i16,
                };
                bytes[at..at + 2].copy_from_slice(&code.to_le_bytes());
            }
        }
        if rng.below(2) == 0 {
            for at in [28, 29, 30, 31, 32] {
                bytes[at] = [0, 1, 127, 128, 253, 254, 255][rng.below(7)];
            }
        }
        let decoded = Record::decode(&bytes);
        let expected = expected_record(&bytes);
        assert!(same_record(&decoded, &expected));
        let encoded = decoded.encode();
        let again = Record::decode(&encoded);
        assert!(same_record(&decoded, &again));
        // The fields outside the floating codes are exact bytes.
        assert_eq!(
            (again.date_us, again.mode, again.battery, again.dropped),
            (
                decoded.date_us,
                decoded.mode,
                decoded.battery,
                decoded.dropped
            )
        );
    }
}

#[test]
fn reader_reports_every_byte_of_random_noise_and_valid_blocks_once() {
    let mut rng = Rng::new(0x0334_5EA4_0003);
    let mut data = Vec::new();
    let mut inserted: Vec<(u16, u32, bool)> = Vec::new();
    let mut noise_bytes = 0usize;

    for _ in 0..400 {
        // Noise without 0x46 ('F') cannot accidentally contain the FLOG magic.
        let len = rng.below(400);
        noise_bytes += len;
        data.extend((0..len).map(|_| {
            let b = rng.byte();
            if b == b'F' {
                b'G'
            } else {
                b
            }
        }));
        let is_fast = rng.below(5) == 0;
        let flight = if rng.below(4) == 0 {
            rng.next_u64() as u16
        } else {
            rng.below(4) as u16
        };
        let number = if rng.below(4) == 0 {
            rng.u32()
        } else {
            rng.below(8) as u32
        };
        let mut body = [0u8; 240];
        for b in &mut body {
            *b = rng.byte();
        }
        let (version, count) = if is_fast {
            (2, 38)
        } else {
            (1, 1 + rng.below(RECORDS_PER_BLOCK) as u8)
        };
        data.extend(block(MAGIC, version, count, flight, number, &body));
        inserted.push((flight, number, is_fast));
    }
    let len = rng.below(400);
    noise_bytes += len;
    data.extend((0..len).map(|_| {
        let b = rng.byte();
        if b == b'F' {
            b'G'
        } else {
            b
        }
    }));

    let mut events = Vec::new();
    for event in Reader::new(&data) {
        events.push(event);
    }
    let mut blocks = Vec::new();
    let mut skipped = 0usize;
    let mut gaps = 0usize;
    let mut last: Option<(u16, u32)> = None;
    let mut pending_gap: Option<(u16, u32, u32)> = None;
    for event in events {
        match event {
            Event::Skipped { offset, bytes } => {
                assert!(bytes > 0 && offset + bytes <= data.len());
                skipped += bytes;
            }
            Event::Gap {
                flight,
                expected,
                found,
            } => {
                assert!(pending_gap.is_none());
                let want = match last {
                    Some((f, n)) if f == flight => n.wrapping_add(1),
                    _ => 0,
                };
                assert_eq!(expected, want);
                pending_gap = Some((flight, expected, found));
                gaps += 1;
            }
            Event::Block(block) => {
                let (flight, number, is_fast) = inserted[blocks.len()];
                assert_eq!((block.flight, block.number), (flight, number));
                assert_eq!(block.fast().is_some(), is_fast);
                if is_fast {
                    assert_eq!(block.records().count(), 0);
                } else {
                    assert!((1..=RECORDS_PER_BLOCK).contains(&block.records().count()));
                }
                let expected = match last {
                    Some((f, n)) if f == flight => n.wrapping_add(1),
                    _ => 0,
                };
                if number == expected {
                    assert!(pending_gap.is_none());
                } else {
                    assert_eq!(pending_gap, Some((flight, expected, number)));
                    pending_gap = None;
                }
                last = Some((flight, number));
                blocks.push(block);
            }
        }
    }
    assert!(pending_gap.is_none());
    assert_eq!(blocks.len(), inserted.len());
    assert_eq!(skipped, noise_bytes);
    assert_eq!(skipped + BLOCK_BYTES * blocks.len(), data.len());
    assert!(gaps > 0);
}

#[test]
fn a_corrupted_crc_header_or_body_and_a_body_only_crc_are_refused() {
    let mut body = [0u8; 240];
    for (i, b) in body.iter_mut().enumerate() {
        *b = i as u8;
    }
    let good = block(MAGIC, 1, 2, 7, 3, &body);
    let parsed = Block::parse(&good).unwrap();
    assert_eq!((parsed.flight, parsed.number), (7, 3));

    for at in [6usize, 7, 12, 13, 14, 15, 16, 50, 255] {
        let mut bad = good;
        bad[at] ^= 0x01;
        assert!(Block::parse(&bad).is_none(), "byte {at}");
    }

    let mut body_only = good;
    let crc = crc32(&body, &[]);
    body_only[12..16].copy_from_slice(&crc.to_le_bytes());
    assert!(
        Block::parse(&body_only).is_none(),
        "a body-only CRC must not be accepted"
    );

    let mut header_only = good;
    let crc = crc32(&[], &good[..12]);
    header_only[12..16].copy_from_slice(&crc.to_le_bytes());
    assert!(
        Block::parse(&header_only).is_none(),
        "a header-only CRC must not be accepted"
    );

    let mut bad = good;
    bad[50] ^= 0x01;
    assert!(!Reader::new(&bad).any(|event| matches!(event, Event::Block(_))));
    assert_eq!(Reader::new(&bad).count(), 1);
    assert_eq!(
        Reader::new(&good)
            .filter(|e| matches!(e, Event::Block(_)))
            .count(),
        1
    );
}
