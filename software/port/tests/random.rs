use port::{trame, Port, BUDGET};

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
    fn next_u32(&mut self) -> u32 {
        self.next_u64() as u32
    }
    fn byte(&mut self) -> u8 {
        self.next_u64() as u8
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next_u64() % n as u64) as usize
    }
}

const DATA: [u8; 16] = [0, 0, 0, 62, 0, 0, 0, 190, 0, 0, 128, 63, 0, 0, 0, 63];

fn send(p: &mut Port, t: u64, b: &[u8]) {
    for c in b.chunks(BUDGET) {
        assert_eq!(p.pas(t, c), c.len());
    }
}

fn frame_ttl(k: u8, s: u32, ms: u16, d: &[u8]) -> Vec<u8> {
    trame(k, s, ms, d).unwrap().octets().to_vec()
}

fn frame(k: u8, s: u32, d: &[u8]) -> Vec<u8> {
    frame_ttl(k, s, 100, d)
}

// Independent bitwise CRC-16/CCITT-FALSE.
fn crc16(data: &[u8]) -> u16 {
    let mut crc = 0xFFFFu16;
    for &b in data {
        crc ^= u16::from(b) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

fn valid_frame_at(b: &[u8], start: usize) -> bool {
    if b.len() < start + 13 {
        return false;
    }
    if b[start] != 0xAA || b[start + 1] != 0x55 || b[start + 2] >> 4 != 1 {
        return false;
    }
    let len = usize::from(b[start + 10]);
    if len > 32 || b.len() < start + 13 + len {
        return false;
    }
    let ttl_ms = u16::from_le_bytes([b[start + 8], b[start + 9]]);
    if ttl_ms == 0 {
        return false;
    }
    let body_end = start + 11 + len;
    let got = u16::from_le_bytes([b[body_end], b[body_end + 1]]);
    if crc16(&b[start + 2..body_end]) != got {
        return false;
    }
    let content = &b[start + 11..body_end];
    match b[start + 3] {
        1 => {
            len == 16
                && content
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .all(|c| f32::from_le_bytes(*c).is_finite())
        }
        2 | 3 => len == 0,
        _ => false,
    }
}

fn contains_valid_frame(b: &[u8]) -> bool {
    (0..b.len()).any(|i| valid_frame_at(b, i))
}

#[test]
fn random_messages() {
    // README examples: CRC check against independent values.
    assert_eq!(crc16(&[0x10, 0x03, 0x03, 0, 0, 0, 0x64, 0, 0]), 0x1CD0);
    assert_eq!(
        crc16(&[
            0x10, 0x01, 0x01, 0, 0, 0, 0x64, 0, 0x10, 0, 0, 0, 0x3E, 0, 0, 0, 0xBE, 0, 0, 0x80,
            0x3F, 0, 0, 0, 0x3F
        ]),
        0xC57C
    );
    let mut rng = Rng::new(0x5EED_0001);
    // The largest legal frame is 13 + 32 = 45 bytes.
    for len in 0..=90usize {
        for _ in 0..128 {
            let msg: Vec<u8> = (0..len).map(|_| rng.byte()).collect();
            let mut p = Port::default();
            if msg.is_empty() {
                assert_eq!(p.pas(0, &[]), 0);
            }
            let mut at = 0;
            while at < msg.len() {
                let step = 1 + rng.below(BUDGET);
                let end = (at + step).min(msg.len());
                assert_eq!(p.pas(0, &msg[at..end]), end - at);
                at = end;
            }
            let accepted = p.derniere().is_some();
            assert!(
                !accepted || contains_valid_frame(&msg),
                "accepted invalid random message of length {len}"
            );
            p.fin();
            assert_eq!(p.derniere().is_some(), accepted);
        }
    }
}

#[test]
fn one_changed_bit_refused() {
    let frames = [frame(1, 1, &DATA), frame(2, 1, &[]), frame(3, 1, &[])];
    for good in frames {
        for bit in 0..good.len() * 8 {
            let mut bad = good.clone();
            bad[bit / 8] ^= 1 << (bit % 8);
            let mut p = Port::default();
            send(&mut p, 0, &bad);
            p.fin();
            assert!(p.derniere().is_none());
            assert!(p.aide(0).is_none());
            assert!(p.refus() > 0);
        }
    }
}

#[test]
fn bad_messages_and_order() {
    let good = frame(1, 1, &DATA);
    // Cut messages are refused and counted.
    for cut in 1..good.len() {
        let mut p = Port::default();
        send(&mut p, 0, &good[..cut]);
        let before = p.refus();
        p.fin();
        assert_eq!(p.refus(), before + 1);
        assert!(p.derniere().is_none() && p.aide(0).is_none());
    }
    // Repeated message is refused.
    let mut p = Port::default();
    send(&mut p, 0, &good);
    assert!(p.aide(0).is_some());
    let before = p.refus();
    send(&mut p, 0, &good);
    assert_eq!(p.refus(), before + 1);
    // Swapped order: older sequence after a newer one is refused.
    let mut p = Port::default();
    send(&mut p, 0, &frame(1, 2, &DATA));
    assert_eq!(p.derniere(), Some(2));
    let before = p.refus();
    send(&mut p, 0, &frame(1, 1, &DATA));
    assert_eq!(p.refus(), before + 1);
    assert_eq!(p.derniere(), Some(2));
    // Old or repeated sequences before 1 s of silence are refused.
    let mut p = Port::default();
    send(&mut p, 0, &frame(1, 10, &DATA));
    for old in [10u32, 9, 0, u32::MAX] {
        let before = p.refus();
        send(&mut p, 500_000, &frame(1, old, &DATA));
        assert_eq!(p.refus(), before + 1);
    }
    send(&mut p, 500_000, &frame(1, 11, &DATA));
    assert_eq!(p.derniere(), Some(11));
    let before = p.refus();
    send(&mut p, 1_499_999, &frame(1, 0, &DATA));
    assert_eq!(p.refus(), before + 1);
    // After 1 s without an accepted message, the sequence may restart at 0.
    send(&mut p, 1_500_000, &frame(1, 0, &DATA));
    assert_eq!(p.derniere(), Some(0));
    assert!(p.aide(1_500_000).is_some());
    // Expiry: zero validity, past validity, and the 200 ms cap.
    let mut p = Port::default();
    send(&mut p, 0, &frame_ttl(1, 1, 0, &DATA));
    assert_eq!(p.refus(), 1);
    assert!(p.derniere().is_none());
    let b = frame(1, 1, &DATA);
    let mut p = Port::default();
    assert_eq!(p.pas(0, &b[..1]), 1);
    send(&mut p, 100_001, &b[1..]);
    assert!(p.refus() > 0);
    assert!(p.derniere().is_none());
    let mut p = Port::default();
    assert_eq!(p.pas(0, &b[..1]), 1);
    send(&mut p, 100_000, &b[1..]);
    assert_eq!(p.derniere(), Some(1));
    let long = frame_ttl(1, 1, 65_535, &DATA);
    let mut p = Port::default();
    assert_eq!(p.pas(0, &long[..1]), 1);
    send(&mut p, 200_000, &long[1..]);
    assert_eq!(p.derniere(), Some(1));
    assert!(p.aide(200_000).is_some());
    let mut p = Port::default();
    assert_eq!(p.pas(0, &long[..1]), 1);
    send(&mut p, 200_001, &long[1..]);
    assert!(p.refus() > 0);
    assert!(p.derniere().is_none());
}

fn check_float_command(p: &mut Port, seq: u32, bits: [u32; 4]) {
    let mut data = [0u8; 16];
    for (i, x) in bits.iter().enumerate() {
        data[4 * i..4 * i + 4].copy_from_slice(&x.to_le_bytes());
    }
    let v = bits.map(f32::from_bits);
    let good = v.iter().all(|x| x.is_finite()) && v[3] >= 0. && v[3] <= 1.;
    let before = p.refus();
    send(p, 0, &frame(1, seq, &data));
    assert_eq!(p.refus() == before, good, "{v:?}");
    if good {
        assert_eq!(p.derniere(), Some(seq));
        let r = p.aide(0).expect("accepted type 1 must give a request");
        assert!(r.axes.iter().all(|v| v.is_finite()) && r.throttle.is_finite());
        assert!(
            (0.0..=1.0).contains(&r.throttle),
            "accepted throttle {} outside 0..=1",
            r.throttle
        );
    }
}

#[test]
fn random_float_patterns() {
    let base = [0x3E00_0000u32, 0xBE00_0000, 0x3F80_0000, 0x3F00_0000];
    let specials = [
        0x0000_0000, // 0.0
        0x8000_0000, // -0.0
        0x3F00_0000, // 0.5
        0x3F80_0000, // 1.0
        0xBF80_0000, // -1.0
        0x4000_0000, // 2.0
        0x7F80_0000, // +inf
        0xFF80_0000, // -inf
        0x7FC0_0000, // quiet NaN
        0x7F80_0001, // signaling NaN
        0x7F7F_FFFF, // max finite
        0xFF7F_FFFF, // -max finite
        0x0000_0001, // smallest subnormal
        0x8000_0001, // negative smallest subnormal
    ];
    let mut p = Port::default();
    let mut seq = 0u32;
    for pos in 0..4 {
        for pat in specials {
            let mut bits = base;
            bits[pos] = pat;
            check_float_command(&mut p, seq, bits);
            seq += 1;
        }
    }
    let mut rng = Rng::new(0xF10A_7001);
    for _ in 0..1000 {
        let bits = [
            rng.next_u32(),
            rng.next_u32(),
            rng.next_u32(),
            rng.next_u32(),
        ];
        check_float_command(&mut p, seq, bits);
        seq += 1;
    }
}

#[test]
fn good_message_after_many_bad_ones() {
    let mut rng = Rng::new(0xBAD0_0001);
    // A good sequence continues after a short burst of damaged messages.
    let good = frame(1, 100, &DATA);
    let mut p = Port::default();
    send(&mut p, 0, &good);
    assert_eq!(p.derniere(), Some(100));
    for i in 0..10_000u64 {
        let t = 1 + i * 49;
        let mut bad = good.clone();
        let bit = rng.below(bad.len() * 8);
        bad[bit / 8] ^= 1 << (bit % 8);
        let before = p.refus();
        send(&mut p, t, &bad);
        p.fin();
        assert!(p.refus() > before);
        assert_eq!(p.derniere(), Some(100));
    }
    let t = 500_000;
    send(&mut p, t, &frame(1, 101, &DATA));
    assert_eq!(p.derniere(), Some(101));
    assert!(p.aide(t).is_some());
    // After more than 1 s of bad messages, sequence 0 is accepted again.
    let base = frame(1, 500, &DATA);
    let mut p = Port::default();
    send(&mut p, 0, &base);
    assert_eq!(p.derniere(), Some(500));
    for i in 0..10_000u32 {
        let t = 1_000 + u64::from(i) * 150;
        let before = p.refus();
        match i % 3 {
            0 => {
                let mut bad = base.clone();
                let bit = rng.below(bad.len() * 8);
                bad[bit / 8] ^= 1 << (bit % 8);
                send(&mut p, t, &bad);
                p.fin();
            }
            1 => send(&mut p, t, &frame(99, i, &[])),
            _ => send(&mut p, t, &frame_ttl(1, i, 0, &DATA)),
        }
        assert!(p.refus() > before);
        assert_eq!(p.derniere(), Some(500));
    }
    let t = 2_000_000;
    send(&mut p, t, &frame(1, 0, &DATA));
    assert_eq!(p.derniere(), Some(0));
    assert!(p.aide(t).is_some());
}
