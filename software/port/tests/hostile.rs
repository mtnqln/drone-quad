//! Random frames with valid CRC and hostile headers, dates and sequences.
//! Independent bitwise CRC-16; the port never sees this code.
use controle::{guard::Mode, Sortie};
use port::{trame, Port, BUDGET};
use std::collections::VecDeque;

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

fn raw_frame(version: u8, kind: u8, seq: u32, ms: u16, data: &[u8]) -> Vec<u8> {
    let mut b = vec![0xAA, 0x55, version, kind];
    b.extend_from_slice(&seq.to_le_bytes());
    b.extend_from_slice(&ms.to_le_bytes());
    b.push(data.len() as u8);
    b.extend_from_slice(data);
    let crc = crc16(&b[2..]);
    b.extend_from_slice(&crc.to_le_bytes());
    b
}

/// Independent meaning of a well-formed frame: the four floats of a type 1 command.
fn legal_content(kind: u8, data: &[u8]) -> Option<[f32; 4]> {
    match kind {
        1 if data.len() == 16 => {
            let mut v = [0.0f32; 4];
            for (out, bytes) in v.iter_mut().zip(data.as_chunks::<4>().0) {
                *out = f32::from_le_bytes(*bytes);
                if !out.is_finite() {
                    return None;
                }
            }
            (0.0..=1.0).contains(&v[3]).then_some(v)
        }
        2 | 3 if data.is_empty() => Some([0.0; 4]),
        _ => None,
    }
}

/// Whether one whole valid frame starts at `start`. Mirrors the README only.
fn valid_at(bytes: &[u8], start: usize) -> bool {
    if bytes.len() < start + 13 || bytes[start] != 0xAA || bytes[start + 1] != 0x55 {
        return false;
    }
    if bytes[start + 2] >> 4 != 1 {
        return false;
    }
    let len = usize::from(bytes[start + 10]);
    if len > 32 || bytes.len() < start + 13 + len {
        return false;
    }
    if u16::from_le_bytes([bytes[start + 8], bytes[start + 9]]) == 0 {
        return false;
    }
    let end = start + 11 + len;
    let stored = u16::from_le_bytes([bytes[end], bytes[end + 1]]);
    if crc16(&bytes[start + 2..end]) != stored {
        return false;
    }
    legal_content(bytes[start + 3], &bytes[start + 11..end]).is_some()
}

fn contains_valid(bytes: &[u8]) -> bool {
    (0..bytes.len()).any(|at| valid_at(bytes, at))
}

fn random_floats(rng: &mut Rng) -> [u8; 16] {
    let mut data = [0u8; 16];
    for chunk in data.as_chunks_mut::<4>().0 {
        let bits = match rng.below(6) {
            0 => rng.next_u32(),
            1 => [
                0,
                0x3f00_0000,
                0x3f80_0000,
                0x4000_0000,
                0x7f80_0000,
                0xff80_0000,
                0x7fc0_0000,
                0x0000_0001,
            ][rng.below(8)],
            _ => {
                // A finite value whose throttle stays inside 0..=1 often enough.
                let x = (rng.next_u32() % 3_000_000) as f32 / 1_000_000.0 - 0.5;
                if rng.below(4) == 0 {
                    0.5f32.to_bits()
                } else {
                    x.to_bits()
                }
            }
        };
        chunk.copy_from_slice(&bits.to_le_bytes());
    }
    data
}

#[test]
fn hostile_valid_crc_frames_are_accepted_exactly_when_legal() {
    let mut rng = Rng::new(0xF022_0334);
    let mut accepted = 0;
    for _ in 0..30_000 {
        let version = match rng.below(4) {
            0 => 0x10 | (rng.byte() & 0x0f),
            1 => rng.byte(),
            _ => 0x10,
        };
        let kind = match rng.below(5) {
            0 => 1,
            1 => 2,
            2 => 3,
            3 => rng.byte(),
            _ => [0, 4, 127, 131, 250, 255][rng.below(6)],
        };
        let seq = rng.next_u32();
        let ms = match rng.below(5) {
            0 => 0,
            1 => 1 + rng.below(200) as u16,
            2 => 200,
            3 => [199, 201, 65_535][rng.below(3)],
            _ => rng.next_u64() as u16,
        };
        let data = match rng.below(5) {
            0 => random_floats(&mut rng).to_vec(),
            1 => {
                let mut d = random_floats(&mut rng).to_vec();
                d.truncate(rng.below(17));
                d
            }
            2 => vec![0; [0, 1, 15, 16, 17, 32][rng.below(6)]],
            _ => (0..rng.below(33)).map(|_| rng.byte()).collect(),
        };
        let raw = raw_frame(version, kind, seq, ms, &data);
        let mut p = Port::default();
        let mut at = 0;
        while at < raw.len() {
            let step = 1 + rng.below(BUDGET);
            let end = (at + step).min(raw.len());
            assert_eq!(p.pas(0, &raw[at..end]), end - at);
            at = end;
        }
        p.fin();
        let want = contains_valid(&raw);
        assert_eq!(
            p.derniere().is_some(),
            want,
            "version {version:#04x} kind {kind} ms {ms} data {} bytes",
            data.len()
        );
        if want {
            accepted += 1;
            if valid_at(&raw, 0) {
                assert_eq!(p.derniere(), Some(seq));
            }
            if let Some(r) = p.aide(0) {
                assert!(r.axes.iter().all(|v| v.is_finite()));
                assert!(r.throttle.is_finite() && (0.0..=1.0).contains(&r.throttle));
                assert_eq!(r.age_us, 0);
            }
        } else {
            assert!(p.refus() > 0, "a bad frame must be refused and counted");
            assert!(p.aide(0).is_none());
        }
    }
    assert!(accepted > 500, "{accepted} legal frames");
}

#[test]
fn random_mixed_streams_with_hostile_dates_and_queues_stay_bounded() {
    let mut rng = Rng::new(0x0334_A1B2);
    let mut p = Port::default();
    let mut now = 0u64;
    let mut refus = p.refus();
    let mut checked_requests = 0u32;
    let mut queue: VecDeque<u8> = VecDeque::new();

    for _step in 0..40_000u32 {
        now = match rng.below(8) {
            0 => 0,
            1 => u64::MAX,
            2 => u64::from(rng.next_u32()),
            3 => now.saturating_sub(u64::from(rng.below(300_000) as u32)),
            4 => now.wrapping_add(u64::from(rng.below(100_000) as u32)),
            _ => now.saturating_add(u64::from(rng.below(100_000) as u32)),
        };
        match rng.below(10) {
            // Legal frames, sometimes sent in bursts larger than one longest frame.
            0..=4 => {
                let seq = rng.next_u32();
                let ms = [1, 100, 200, 65_535][rng.below(4)];
                let kind = [1, 1, 1, 2, 3][rng.below(5)];
                let data = if kind == 1 {
                    random_floats(&mut rng).to_vec()
                } else {
                    vec![]
                };
                queue.extend(raw_frame(0x10, kind, seq, ms, &data));
            }
            // Structured hostile frames (valid CRC, illegal version/type or content).
            5..=6 => {
                let version = [0x00, 0x20, 0xf0, 0x11, 0x1f][rng.below(5)];
                let kind = [0, 1, 2, 3, 4, 250, 255][rng.below(7)];
                let len = [0, 15, 16, 32][rng.below(4)];
                let mut data = vec![0; len];
                data.iter_mut().for_each(|b| *b = rng.byte());
                queue.extend(raw_frame(version, kind, rng.next_u32(), 100, &data));
            }
            // Pure noise, sometimes long enough to overflow the queue.
            7..=8 => {
                let len = rng.below(120);
                for _ in 0..len {
                    queue.push_back(rng.byte());
                }
            }
            _ => {
                // Partial frame, then `fin`.
                if rng.below(2) == 0 {
                    queue.extend(raw_frame(0x10, 1, 7, 100, &random_floats(&mut rng)));
                    let keep = rng.below(11);
                    queue.truncate(queue.len().saturating_sub(keep));
                }
            }
        }
        // Sometimes drain only one slice per call, sometimes the whole queue.
        let rounds = 1 + rng.below(4);
        for _ in 0..rounds {
            let used = p.pas(now, queue.make_contiguous());
            assert!(used <= queue.len());
            queue.drain(..used);
            if rng.below(10) == 0 {
                p.fin();
            }
            let r = p.aide(now);
            if let Some(r) = r {
                checked_requests += 1;
                assert!(r.axes.iter().all(|v| v.is_finite()));
                assert!(r.throttle.is_finite() && (0.0..=1.0).contains(&r.throttle));
                assert!((0..=200_000).contains(&r.age_us), "{}", r.age_us);
                assert!(p.derniere().is_some());
            }
            if rng.below(100) == 0 {
                // A request far after its date must never be handed out.
                let late = p.aide(now.wrapping_add(200_001));
                assert!(late.is_none());
            }
            assert!(p.refus() >= refus);
            refus = p.refus();
            if rng.below(1000) == 0 {
                let s = Sortie {
                    moteurs: [0.0; 4],
                    angles: [0.0; 3],
                    gyro: [0.0; 3],
                    mode: Mode::Idle,
                    assisted: false,
                    regime_suivi: false,
                };
                let t = p.etat(&s).unwrap();
                assert_eq!(t.octets().len(), 13 + 28);
            }
        }
        // Keep the queue bounded so the test stays fast, while still overflowing sometimes.
        if queue.len() > 500 {
            queue.clear();
        }
    }
    assert!(checked_requests > 100, "{checked_requests}");
}

#[test]
fn state_frames_with_random_values_are_well_formed_bytes() {
    let mut rng = Rng::new(0x0334_E7A7);
    let modes = [
        Mode::Idle,
        Mode::Pilot,
        Mode::Descent,
        Mode::Cut,
        Mode::Stop,
    ];
    for _ in 0..5_000 {
        let mut angles = [0.0f32; 3];
        let mut gyro = [0.0f32; 3];
        for v in angles.iter_mut().chain(gyro.iter_mut()) {
            *v = if rng.below(4) == 0 {
                f32::from_bits(rng.next_u32())
            } else {
                (rng.next_u32() as f32 / 1e6) - 2000.0
            };
        }
        let s = Sortie {
            moteurs: [0.0; 4],
            angles,
            gyro,
            mode: modes[rng.below(5)],
            assisted: rng.below(2) == 0,
            regime_suivi: false,
        };
        let p = Port::default();
        let t = p.etat(&s).unwrap();
        let o = t.octets();
        assert_eq!(o.len(), 13 + 28);
        assert_eq!(&o[..4], &[0xAA, 0x55, 0x10, 128]);
        assert_eq!(u16::from_le_bytes([o[8], o[9]]), 100);
        assert_eq!(o[10], 28);
        let end = 11 + 28;
        assert_eq!(u16::from_le_bytes([o[end], o[end + 1]]), crc16(&o[2..end]));
        let body = &o[11..39];
        assert_eq!(
            body[0],
            match s.mode {
                Mode::Idle => 0,
                Mode::Pilot => 1,
                Mode::Descent => 2,
                Mode::Cut => 3,
                Mode::Stop => 4,
            }
        );
        let source = match s.mode {
            Mode::Pilot => 1 + u8::from(s.assisted),
            Mode::Descent => 3,
            _ => 0,
        };
        assert_eq!(body[1], source);
        let mut decoded = [0.0f32; 6];
        for (v, b) in decoded.iter_mut().zip(body[4..].as_chunks::<4>().0) {
            *v = f32::from_le_bytes(*b);
        }
        assert_eq!(
            decoded.map(f32::to_bits),
            [angles[0], angles[1], angles[2], gyro[0], gyro[1], gyro[2]].map(f32::to_bits)
        );
    }
}

fn feed(p: &mut Port, t: u64, bytes: &[u8]) {
    for chunk in bytes.chunks(BUDGET) {
        assert_eq!(p.pas(t, chunk), chunk.len());
    }
}

fn legal_data() -> Vec<u8> {
    [0.25f32, -0.25, 0.5, 0.5]
        .into_iter()
        .flat_map(f32::to_le_bytes)
        .collect()
}

fn error_code(p: &Port) -> u8 {
    let state = Sortie {
        moteurs: [0.0; 4],
        angles: [0.0; 3],
        gyro: [0.0; 3],
        mode: Mode::Idle,
        assisted: false,
        regime_suivi: false,
    };
    p.etat(&state).unwrap().octets()[14]
}

#[test]
fn corrupted_crc_in_either_byte_or_body_is_refused() {
    let data = legal_data();
    let good = raw_frame(0x10, 1, 7, 100, &data);
    let mut p = Port::default();
    feed(&mut p, 0, &good);
    assert_eq!(p.derniere(), Some(7));
    assert!(p.aide(0).is_some());
    assert_eq!(p.refus(), 0);

    for at in [11, good.len() - 2, good.len() - 1] {
        let mut bad = good.clone();
        bad[at] ^= 0x01;
        let mut p = Port::default();
        feed(&mut p, 0, &bad);
        p.fin();
        assert_eq!(p.derniere(), None, "byte {at}");
        assert!(p.aide(0).is_none(), "byte {at}");
        assert_eq!(p.refus(), 1, "byte {at}");
        assert_eq!(error_code(&p), 4, "byte {at}");
    }
}

#[test]
fn sequence_replay_and_the_silence_boundary_follow_the_rule() {
    let data = legal_data();
    let frame = |seq| raw_frame(0x10, 1, seq, 100, &data);

    let mut p = Port::default();
    feed(&mut p, 0, &frame(10));
    assert_eq!(p.derniere(), Some(10));
    assert_eq!(p.aide(0).unwrap().age_us, 0);

    let before = p.refus();
    feed(&mut p, 1_000, &frame(10));
    assert_eq!(p.refus(), before + 1, "replayed sequence");
    assert_eq!(p.derniere(), Some(10));
    assert_eq!(p.aide(1_000).unwrap().age_us, 1_000, "replay refreshed");

    let before = p.refus();
    feed(&mut p, 2_000, &frame(9));
    assert_eq!(p.refus(), before + 1, "older sequence");
    assert_eq!(p.derniere(), Some(10));
    assert_eq!(p.aide(2_000).unwrap().age_us, 2_000);

    feed(&mut p, 3_000, &frame(11));
    assert_eq!(p.derniere(), Some(11));
    assert_eq!(p.aide(3_000).unwrap().age_us, 0);

    let mut w = Port::default();
    feed(&mut w, 0, &frame(u32::MAX - 1));
    feed(&mut w, 1_000, &frame(u32::MAX));
    assert_eq!(w.derniere(), Some(u32::MAX));
    feed(&mut w, 2_000, &frame(0));
    assert_eq!(w.derniere(), Some(0), "wrapping sequence must advance");

    let mut q = Port::default();
    feed(&mut q, 0, &frame(5));
    let before = q.refus();
    feed(&mut q, 999_999, &frame(0));
    assert_eq!(q.refus(), before + 1, "before one second of silence");
    assert_eq!(q.derniere(), Some(5));
    feed(&mut q, 1_000_000, &frame(0));
    assert_eq!(q.derniere(), Some(0), "at exactly one second of silence");
    assert!(q.aide(1_000_000).is_some());
}

#[test]
fn commands_received_after_their_validity_or_a_long_partial_wait_are_refused() {
    let data = legal_data();
    let frame = raw_frame(0x10, 1, 1, 100, &data);

    let mut p = Port::default();
    assert_eq!(p.pas(0, &frame[..1]), 1);
    feed(&mut p, 100_001, &frame[1..]);
    assert!(p.derniere().is_none());
    assert!(p.aide(100_001).is_none());
    assert_eq!(p.refus(), 1);
    assert_eq!(error_code(&p), 5, "expired at receive");

    let mut exact = Port::default();
    assert_eq!(exact.pas(0, &frame[..1]), 1);
    feed(&mut exact, 100_000, &frame[1..]);
    assert_eq!(exact.derniere(), Some(1), "exactly at its validity");
    assert!(exact.aide(100_000).is_some());

    let data = legal_data();
    let long_ttl = raw_frame(0x10, 1, 2, 65_535, &data);
    let mut stale = Port::default();
    assert_eq!(stale.pas(0, &long_ttl[..1]), 1);
    feed(&mut stale, 200_001, &long_ttl[1..]);
    stale.fin();
    assert!(stale.derniere().is_none());
    assert!(stale.aide(200_001).is_none());
    assert!(
        stale.refus() > 1,
        "stale partial header must be reset first"
    );
}

#[test]
fn queue_overflow_drops_the_oldest_bytes_and_keeps_only_the_newest() {
    let data = legal_data();
    let good = raw_frame(0x10, 1, 7, 100, &data);

    let mut over = vec![0u8; 17];
    over.extend(&good);
    assert_eq!(over.len(), 46);
    let mut p = Port::default();
    let mut consumed = p.pas(0, &over);
    assert_eq!(consumed, 1 + BUDGET);
    assert!(p.refus() >= 1, "a drop must be counted");
    while consumed < over.len() {
        let used = p.pas(0, &over[consumed..]);
        if used == 0 {
            break;
        }
        consumed += used;
    }
    assert_eq!(p.derniere(), Some(7));

    let mut dropped_command = good.clone();
    dropped_command.extend(vec![0u8; 17]);
    let mut q = Port::default();
    let mut consumed = q.pas(0, &dropped_command);
    assert_eq!(consumed, 1 + BUDGET);
    while consumed < dropped_command.len() {
        let used = q.pas(0, &dropped_command[consumed..]);
        if used == 0 {
            break;
        }
        consumed += used;
    }
    assert!(
        q.derniere().is_none(),
        "a dropped command must not be accepted"
    );
    assert!(q.aide(0).is_none());
}

#[test]
fn overlong_frames_are_refused_at_their_length_byte() {
    assert!(trame(1, 1, 100, &[0; 32]).is_some());
    assert!(trame(1, 1, 100, &[0; 33]).is_none());

    let frame = raw_frame(0x10, 1, 1, 100, &[0; 33]);
    let mut p = Port::default();
    feed(&mut p, 0, &frame[..11]);
    p.fin();
    assert_eq!(p.refus(), 1);
    assert_eq!(error_code(&p), 3, "length above MAX is a header error");
    assert!(p.aide(0).is_none());

    let mut q = Port::default();
    feed(&mut q, 0, &frame);
    q.fin();
    assert!(q.derniere().is_none());
    assert!(q.aide(0).is_none());
    assert!(q.refus() > 0);
}
