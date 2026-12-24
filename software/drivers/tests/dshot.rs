use controle::frames::dshot as read;
use drivers::dshot::{decode, encode, frame, Rate, Telemetry, TelemetryError, Timing};

#[test]
fn known_frames() {
    // Worked example of brushlesswhoop.com: value 1046, no telemetry.
    assert_eq!(frame(1046, false, false), Some(0b1000_0010_1100_0110));
    assert_eq!(frame(1046, false, true), Some(0b1000_0010_1100_1001));
}

#[test]
fn all_values() {
    for value in 0..=u16::MAX {
        for (telemetry, inverted) in [(false, false), (false, true), (true, false), (true, true)] {
            let f = frame(value, telemetry, inverted);
            if (1..=47).contains(&value) || value > 2047 {
                assert_eq!(f, None, "{value} is a command or too large");
            } else {
                // The reader of the kernel crate is independent.
                assert_eq!(read(f.unwrap(), inverted), Some((value, telemetry)));
                assert_eq!(read(f.unwrap(), !inverted), None);
            }
        }
    }
}

#[test]
fn throttle_never_gives_a_command() {
    let value = |t| read(encode(Some(t), false), false).unwrap().0;
    assert_eq!(
        (value(0.), value(-0.), value(1.), value(0.5)),
        (48, 48, 2047, 1048)
    );
    for bad in [
        f32::NAN,
        f32::INFINITY,
        -f32::INFINITY,
        -1e-6,
        1.000001,
        1e30,
    ] {
        assert_eq!(value(bad), 0, "{bad}");
    }
    assert_eq!(encode(None, false), 0);
    assert_eq!(encode(None, true), 0x000f);
    // Every f32 pattern in steps of a prime number.
    for bits in (0..=u32::MAX).step_by(9973) {
        let v = value(f32::from_bits(bits));
        assert!(v == 0 || v >= 48);
    }
    let mut last = 48;
    let mut seen = 0;
    for i in 0..=20_000 {
        let v = value(i as f32 / 20_000.);
        assert!(v == last || v == last + 1);
        seen += u32::from(v != last);
        last = v;
    }
    assert_eq!(seen, 1999);
}

#[test]
fn bit_times() {
    // 168 MHz: 560 ticks per bit at 300 kbit/s and 280 at 600 kbit/s. High 3/4 or 3/8.
    for (rate, bit, one, zero) in [
        (Rate::Dshot300, 560, 420, 210),
        (Rate::Dshot600, 280, 210, 105),
    ] {
        let t = Timing::new(168_000_000, rate).unwrap();
        assert_eq!((t.bit, t.one, t.zero), (bit, one, zero));
        for word in [0, 0xffff, 0x82c6, 1, 0x8000] {
            let b = t.buffer(word);
            for (i, c) in b[..16].iter().enumerate() {
                assert_eq!(*c, if word >> (15 - i) & 1 == 1 { one } else { zero });
            }
            assert_eq!(b[16], 0, "the line must rest after the frame");
        }
    }
}

#[test]
fn clocks_that_cannot_make_the_rate_are_refused() {
    for clock in [0, 600_000, 4_000_000] {
        assert!(Timing::new(clock, Rate::Dshot600).is_none(), "{clock}");
    }
    assert!(Timing::new(84_000_000, Rate::Dshot600).is_some());
    assert!(
        Timing::new(u32::MAX, Rate::Dshot300).is_some(),
        "no overflow"
    );
    // 13 MHz gives 21.67 ticks per bit, 1.5 % too long.
    assert!(Timing::new(13_000_000, Rate::Dshot600).is_none());
}

/// Independent sender: nibble table, then one line change for each bit at 1.
fn line(word: u16) -> u32 {
    const GCR: [u32; 16] = [
        0x19, 0x1b, 0x12, 0x13, 0x1d, 0x15, 0x16, 0x17, 0x1a, 0x09, 0x0a, 0x0b, 0x1e, 0x0d, 0x0e,
        0x0f,
    ];
    let code = (0..4).fold(0, |a, i| {
        a << 5 | GCR[usize::from(word >> (12 - 4 * i) & 15)]
    });
    let (mut level, mut out) = (0, 0);
    for i in (0..20).rev() {
        level ^= code >> i & 1;
        out = out << 1 | level;
    }
    out
}
fn with_checksum(data: u16) -> u16 {
    data << 4 | (!(data ^ data >> 4 ^ data >> 8) & 15)
}

#[test]
fn known_telemetry() {
    // Line example of brushlesswhoop.com: 0x82c6 becomes 11010100101111010110 before the line.
    let l = line(0x82c6);
    assert_eq!((l ^ l >> 1) & 0xfffff, 0b1101_0100_1011_1101_0110);
    // 1000 µs per electrical turn: 60 000 eRPM, so 8571 rpm with 14 poles.
    let t = decode(line(with_checksum(1 << 9 | 500))).unwrap();
    assert_eq!(t, Telemetry::Period(1000));
    assert!((t.rpm(14).unwrap() - 8_571.429).abs() < 0.01);
    assert!((t.rpm(2).unwrap() - 60_000.).abs() < 0.01);
    for poles in [0, 1, 13] {
        assert_eq!(t.rpm(poles), None);
    }
    assert_eq!(decode(line(with_checksum(0xfff))), Ok(Telemetry::Stopped));
    assert_eq!(Telemetry::Stopped.rpm(14), Some(0.));
}

#[test]
fn all_telemetry_values() {
    for data in 0..4096 {
        let (exponent, mantissa) = (data >> 9, data & 511);
        let expected = match data {
            0xfff => Ok(Telemetry::Stopped),
            // A short form with the high mantissa bit at 0 is never an eRPM.
            _ if exponent > 0 && mantissa < 256 => Ok(Telemetry::Extended {
                kind: (data >> 8) as u8,
                value: data as u8,
            }),
            0 => Err(TelemetryError::Period),
            _ => Ok(Telemetry::Period(
                u32::from(mantissa) * 2u32.pow(exponent.into()),
            )),
        };
        assert_eq!(decode(line(with_checksum(data))), expected, "{data:03x}");
        if let Ok(Telemetry::Extended { .. }) = expected {
            assert_eq!(expected.unwrap().rpm(14), None);
        }
    }
}

#[test]
fn all_lines() {
    // Every 21-bit word: only the 4096 words of the sender are accepted.
    let mut good = vec![false; 1 << 21];
    for data in 0..4096 {
        good[line(with_checksum(data)) as usize] = true;
    }
    for word in 0..1 << 21 {
        let accepted = !matches!(
            decode(word),
            Err(TelemetryError::Start | TelemetryError::Code | TelemetryError::Checksum)
        );
        assert_eq!(accepted, good[word as usize], "{word:06x}");
    }
    assert_eq!(
        decode(1 << 20 | line(with_checksum(0xfff))),
        Err(TelemetryError::Start)
    );
    assert_eq!(
        decode(1 << 21 | line(with_checksum(0xfff))),
        Err(TelemetryError::Start)
    );
    assert_eq!(decode(0), Err(TelemetryError::Code));
    assert_eq!(
        decode(line(with_checksum(0x3ff) ^ 1)),
        Err(TelemetryError::Checksum)
    );
}
