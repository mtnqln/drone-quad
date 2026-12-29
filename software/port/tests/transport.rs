//! Tests for the generic, `no_std` COBS serial byte-stream transport.
//! Covers nominal round-trip, boundary lengths, byte loss, random noise,
//! resynchronization, buffer overflow, UART line errors, freshness under burst,
//! TX draining, and safety invariants (the port never arms or commands motors).

use controle::{
    guard::{Mode, Request},
    Mesures, Profil, Sortie, Vol,
};
use port::trame;
use port::transport::{
    cobs_decode, cobs_encode, SerialLink, DELIMITER, MAX_ENCODED, MAX_RAW, MAX_WIRE,
};

const ASSIST_DATA: [u8; 16] = [
    0x00, 0x00, 0x00, 0x3E, // 0.125
    0x00, 0x00, 0x00, 0xBE, // -0.125
    0x00, 0x00, 0x80, 0x3F, // 1.0
    0x00, 0x00, 0x00, 0x3F, // 0.5
];

fn wire_frame(kind: u8, seq: u32, ttl_ms: u16, data: &[u8]) -> Vec<u8> {
    let raw = trame(kind, seq, ttl_ms, data).expect("valid port frame");
    let mut out = [0u8; MAX_WIRE];
    let n = cobs_encode(raw.octets(), &mut out).expect("COBS encode");
    out[..n].to_vec()
}

fn step_until_drained(link: &mut SerialLink, mut t: u64, dt: u64, steps: usize) -> Option<Request> {
    let mut last = None;
    for _ in 0..steps {
        last = link.step(t);
        t += dt;
    }
    last
}

#[test]
fn cobs_roundtrip_nominal_and_boundaries() {
    let mut enc = [0u8; MAX_WIRE];
    let mut dec = [0u8; MAX_RAW];

    // Reject empty and oversized inputs, and undersized output buffers.
    assert_eq!(cobs_encode(&[], &mut enc), None);
    assert_eq!(cobs_encode(&[1u8; MAX_RAW + 1], &mut enc), None);
    assert_eq!(cobs_encode(&[1, 2, 3], &mut enc[..4]), None);

    // Every length 1..=MAX_RAW with all-zero, all-0xFF, and mixed payloads.
    for len in 1..=MAX_RAW {
        for pattern in [0x00u8, 0xFF, 0xAA] {
            let input: Vec<u8> = (0..len)
                .map(|i| {
                    if pattern == 0xAA && i % 3 == 0 {
                        0
                    } else {
                        pattern ^ (i as u8)
                    }
                })
                .collect();
            let n = cobs_encode(&input, &mut enc).expect("encode");
            assert_eq!(n, len + 2);
            assert_eq!(enc[n - 1], DELIMITER);
            assert!(
                !enc[..n - 1].contains(&DELIMITER),
                "no zero inside COBS body"
            );
            let m = cobs_decode(&enc[..n - 1], &mut dec).expect("decode");
            assert_eq!(&dec[..m], input.as_slice());
        }
    }
}

#[test]
fn cobs_decode_rejects_malformed_inputs() {
    let mut out = [0u8; MAX_RAW];
    // Empty
    assert_eq!(cobs_decode(&[], &mut out), None);
    // Embedded zero
    assert_eq!(cobs_decode(&[0x02, 0x00], &mut out), None);
    // Code byte pointing past end of slice
    assert_eq!(cobs_decode(&[0x05, 0x01, 0x02], &mut out), None);
    // Zero code byte
    assert_eq!(cobs_decode(&[0x00, 0x01], &mut out), None);
    // Output buffer too small
    assert_eq!(cobs_decode(&[0x04, 0x01, 0x02, 0x03], &mut out[..2]), None);
    // Encoded longer than MAX_ENCODED
    let too_long = [0x02u8; MAX_ENCODED + 2];
    assert_eq!(cobs_decode(&too_long, &mut out), None);
}

#[test]
fn byte_by_byte_stream_delivers_assist_and_capabilities() {
    let mut link = SerialLink::new();
    let f1 = wire_frame(1, 1, 100, &ASSIST_DATA);
    for &b in &f1 {
        link.push_rx(0, &[b]);
    }
    assert_eq!(link.stats().rx_frames, 1);
    let req = step_until_drained(&mut link, 0, 125, 6).expect("assist accepted");
    assert_eq!(req.axes, [0.125, -0.125, 1.0]);
    assert_eq!(req.throttle, 0.5);
    assert_eq!(link.port().derniere(), Some(1));
    assert_eq!(link.port().refus(), 0);

    // Capabilities request -> TX reply framed in COBS.
    let f3 = wire_frame(3, 2, 100, &[]);
    link.push_rx(1000, &f3);
    step_until_drained(&mut link, 1000, 125, 4);
    let reply = link.port_mut().reponse().expect("capabilities reply");
    assert!(link.queue_tx(&reply));
    assert!(link.tx_pending());
    // Queueing while busy drops cleanly.
    assert!(!link.queue_tx(&reply));
    assert_eq!(link.stats().tx_dropped, 1);

    // Drain TX 3 bytes at a time and decode back.
    let mut wire = Vec::new();
    let mut chunk = [0u8; 3];
    while link.tx_pending() {
        let n = link.poll_tx(&mut chunk);
        assert!(n > 0 && n <= 3);
        wire.extend_from_slice(&chunk[..n]);
    }
    assert_eq!(*wire.last().unwrap(), DELIMITER);
    let mut decoded = [0u8; MAX_RAW];
    let n = cobs_decode(&wire[..wire.len() - 1], &mut decoded).expect("valid TX COBS");
    assert_eq!(&decoded[..n], reply.octets());
    assert_eq!(link.stats().tx_frames, 1);
}

#[test]
fn single_byte_loss_and_bit_flip_then_clean_resync() {
    let f1 = wire_frame(1, 1, 100, &ASSIST_DATA);
    let f2 = wire_frame(1, 2, 100, &ASSIST_DATA);

    // Dropping any single byte of f1 must never accept f1, and f2 right after must resync.
    for drop_idx in 0..f1.len() {
        let mut link = SerialLink::new();
        let mut stream = Vec::new();
        stream.extend_from_slice(&f1[..drop_idx]);
        stream.extend_from_slice(&f1[drop_idx + 1..]);
        // Send a leading delimiter before f2 (or rely on f1's delimiter when not dropped).
        if drop_idx == f1.len() - 1 {
            stream.push(DELIMITER);
        }
        stream.extend_from_slice(&f2);

        // Feed byte by byte and step every byte so f1 is processed before f2 arrives.
        let mut t = 0u64;
        for &b in &stream[..f1.len() - 1] {
            link.push_rx(t, &[b]);
            link.step(t);
            t += 125;
        }
        for _ in 0..6 {
            assert!(
                link.step(t).is_none(),
                "corrupted f1 accepted at drop_idx={drop_idx}"
            );
            t += 125;
        }
        // Now deliver f2.
        link.push_rx(t, &stream[f1.len() - 1..]);
        let req = step_until_drained(&mut link, t, 125, 8)
            .unwrap_or_else(|| panic!("failed to resync on f2 after drop_idx={drop_idx}"));
        assert_eq!(req.throttle, 0.5);
        assert_eq!(link.port().derniere(), Some(2));
    }

    // Flipping any single bit in f1 body must never accept f1, and f2 right after must resync.
    for byte_idx in 0..f1.len() - 1 {
        let mut link = SerialLink::new();
        let mut bad = f1.clone();
        bad[byte_idx] ^= 0x01;
        link.push_rx(0, &bad);
        assert!(step_until_drained(&mut link, 0, 125, 8).is_none());
        link.push_rx(2000, &f2);
        let req = step_until_drained(&mut link, 2000, 125, 8)
            .unwrap_or_else(|| panic!("failed to resync after bit flip at {byte_idx}"));
        assert_eq!(req.throttle, 0.5);
        assert_eq!(link.port().derniere(), Some(2));
    }
}

#[test]
fn random_noise_never_accepted_and_resyncs_immediately() {
    let mut link = SerialLink::new();
    let mut x = 0x1234_5678u32;
    let mut t = 0u64;
    // 100,000 random bytes including zeros and false AA 55 sequences.
    for _ in 0..12_500 {
        let mut buf = [0u8; 8];
        for b in &mut buf {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            *b = x as u8;
        }
        link.push_rx(t, &buf);
        assert!(link.step(t).is_none());
        t += 125;
    }
    assert_eq!(link.port().derniere(), None);

    // Leading 0x00 flushes any trailing non-zero noise, then a valid frame is accepted at once.
    link.push_rx(t, &[DELIMITER]);
    link.push_rx(t, &wire_frame(1, 1, 100, &ASSIST_DATA));
    let req = step_until_drained(&mut link, t, 125, 8).expect("resync after noise");
    assert_eq!(req.throttle, 0.5);
    assert_eq!(link.port().derniere(), Some(1));
}

#[test]
fn false_aa55_in_noise_cannot_swallow_following_frame() {
    // Even if noise contains a valid-looking port header `AA 55 10 01 ... len=32`,
    // COBS framing isolates it at the 0x00 delimiter so the next frame is never swallowed.
    let mut link = SerialLink::new();
    let fake_header = [0xAA, 0x55, 0x10, 0x01, 1, 0, 0, 0, 100, 0, 32, 0x11, 0x22];
    let mut enc = [0u8; MAX_WIRE];
    let n = cobs_encode(&fake_header, &mut enc).unwrap();
    link.push_rx(0, &enc[..n]);
    // Feed one tick so Port starts reading the fake frame.
    link.step(0);
    // Now a real frame arrives right after.
    link.push_rx(125, &wire_frame(1, 5, 100, &ASSIST_DATA));
    let req = step_until_drained(&mut link, 125, 125, 8).expect("real frame not swallowed");
    assert_eq!(req.throttle, 0.5);
    assert_eq!(link.port().derniere(), Some(5));
}

#[test]
fn long_nonzero_run_overflows_cleanly_and_resyncs() {
    let mut link = SerialLink::new();
    // 500 non-zero bytes without delimiter.
    link.push_rx(0, &[0x55u8; 500]);
    assert_eq!(link.stats().rx_overflow, 1);
    assert!(step_until_drained(&mut link, 0, 125, 4).is_none());

    // Delimiter ends the overflowed run, next valid frame is accepted.
    link.push_rx(1000, &[DELIMITER]);
    link.push_rx(1000, &wire_frame(1, 1, 100, &ASSIST_DATA));
    let req = step_until_drained(&mut link, 1000, 125, 8).expect("resync after overflow");
    assert_eq!(req.throttle, 0.5);
}

#[test]
fn line_error_discards_partial_frame_and_resyncs() {
    let mut link = SerialLink::new();
    let f1 = wire_frame(1, 1, 100, &ASSIST_DATA);
    link.push_rx(0, &f1[..10]);
    link.on_line_error();
    assert_eq!(link.stats().rx_line_errors, 1);
    // Remaining bytes of f1 must not form a valid frame.
    link.push_rx(100, &f1[10..]);
    assert!(step_until_drained(&mut link, 0, 125, 8).is_none());

    // Next clean frame works.
    let f2 = wire_frame(1, 2, 100, &ASSIST_DATA);
    link.push_rx(2000, &f2);
    let req = step_until_drained(&mut link, 2000, 125, 8).expect("resync after line error");
    assert_eq!(req.throttle, 0.5);
    assert_eq!(link.port().derniere(), Some(2));
}

#[test]
fn burst_keeps_only_newest_frame() {
    let mut link = SerialLink::new();
    for seq in 1..=10u32 {
        let mut data = ASSIST_DATA;
        data[0..4].copy_from_slice(&(seq as f32).to_le_bytes());
        link.push_rx(0, &wire_frame(1, seq, 100, &data));
    }
    assert_eq!(link.stats().rx_frames, 10);
    assert_eq!(link.stats().rx_replaced, 9);
    let req = step_until_drained(&mut link, 0, 125, 8).expect("newest accepted");
    assert_eq!(req.axes[0], 10.0);
    assert_eq!(link.port().derniere(), Some(10));
}

#[test]
fn safety_port_never_arms_or_commands_motors_when_pilot_disarmed() {
    // Even under continuous valid serial assist frames with high throttle,
    // the flight kernel stays in Idle with zero motors when the pilot is disarmed.
    let mut link = SerialLink::new();
    let mut vol = Vol::<8000>::initialiser(Profil {
        gaz_descente: 0.25,
        drag: 0.13,
        angles: [0.0; 3],
        frequence: 68.0,
        bande: None,
    })
    .unwrap();
    let mut high_throttle = ASSIST_DATA;
    high_throttle[12..16].copy_from_slice(&0.9f32.to_le_bytes());

    for i in 0..4000u32 {
        let t = u64::from(i) * 125;
        if i % 160 == 0 {
            link.push_rx(t, &wire_frame(1, i + 1, 100, &high_throttle));
        }
        let assist = link.step(t);
        let m = Mesures {
            temps_us: t,
            imu_us: t,
            gyro: [0.0, 0.0, (i % 2) as f32 * 0.001],
            accel: [0.0, 0.0, 9.81],
            rpm: None,
            aide_demandee: true,
        };
        // Pilot disarmed: radio enabled = false.
        let radio = Some(Request {
            age_us: 0,
            enabled: false,
            axes: [0.0; 3],
            throttle: 0.0,
        });
        let s: Sortie = vol.pas(m, radio, assist);
        assert_eq!(s.mode, Mode::Idle);
        assert!(!s.assisted);
        assert_eq!(s.moteurs, [0.0; 4]);
    }
    assert!(link.port().derniere().is_some());
}

#[test]
fn staged_frame_expires_when_step_runs_later() {
    // Point 1: a frame staged 10 s before step must NOT be accepted with a fresh TTL.
    let mut link = SerialLink::new();
    link.push_rx(0, &wire_frame(1, 1, 100, &ASSIST_DATA));
    // 10 seconds elapse before step runs.
    let req = step_until_drained(&mut link, 10_000_000, 125, 8);
    assert!(req.is_none(), "10 s old staged frame must not be accepted");
    assert_eq!(link.port().derniere(), None);
    assert_eq!(link.stats().rx_expired, 1);

    // Also verify a frame exceeding its own shorter TTL (50 ms) but below the 200 ms hard limit.
    let mut link2 = SerialLink::new();
    link2.push_rx(0, &wire_frame(1, 1, 50, &ASSIST_DATA));
    let req2 = step_until_drained(&mut link2, 60_000, 125, 8);
    assert!(req2.is_none(), "60 ms old frame with 50 ms TTL must expire");
    assert_eq!(link2.port().derniere(), None);

    // A frame staged 30 ms before step with 100 ms TTL keeps its true age (>= 30 ms) and expires at 100 ms.
    let mut link3 = SerialLink::new();
    link3.push_rx(0, &wire_frame(1, 1, 100, &ASSIST_DATA));
    let req3 = step_until_drained(&mut link3, 30_000, 125, 4).expect("still within 100 ms TTL");
    assert!(req3.age_us >= 30_000, "age_us must include staging delay");
    assert!(
        link3.step(100_001).is_none(),
        "frame must expire 100 ms after arrival, not 100 ms after step"
    );
}

#[test]
fn remove_then_capabilities_before_step_does_not_lose_remove() {
    // Point 2a: remove then capabilities before a step must remove assistance AND reply.
    let mut link = SerialLink::new();
    link.push_rx(0, &wire_frame(1, 1, 100, &ASSIST_DATA));
    let req = step_until_drained(&mut link, 0, 125, 6);
    assert!(req.is_some(), "initial assist active");

    // Both remove and capabilities arrive before the next step.
    link.push_rx(1000, &wire_frame(2, 2, 100, &[]));
    link.push_rx(1000, &wire_frame(3, 3, 100, &[]));
    let req = step_until_drained(&mut link, 1000, 125, 10);
    assert!(
        req.is_none(),
        "remove must take effect even when followed by capabilities"
    );
    assert!(
        link.port_mut().reponse().is_some(),
        "capabilities reply must also be produced"
    );
    assert_eq!(link.port().derniere(), Some(3));
}

#[test]
fn good_assist_followed_by_junk_cobs_is_still_applied() {
    // Point 2b: a good assist followed by valid COBS junk (02 41 00) before step must still apply.
    let mut link = SerialLink::new();
    link.push_rx(0, &wire_frame(1, 1, 100, &ASSIST_DATA));
    link.push_rx(0, &[0x02, 0x41, 0x00]); // decodes to [0x41], not a valid Port frame
    let req = step_until_drained(&mut link, 0, 125, 8)
        .expect("good assist must not be overwritten by junk COBS frame");
    assert_eq!(req.throttle, 0.5);
    assert_eq!(link.port().derniere(), Some(1));
    assert_eq!(link.stats().rx_bad_framing, 1);
}

#[test]
fn back_to_back_assist_at_115200_does_not_starve_at_1khz_or_500hz() {
    // Point 3: back-to-back assist frames at 115200 baud (~11,520 B/s, 31 B/frame = ~371 frames/s)
    // must be accepted cleanly at both 1 kHz (1000 us) and 500 Hz (2000 us) control ticks.
    for tick_us in [1000u64, 2000u64] {
        let mut link = SerialLink::new();
        let mut stream = Vec::new();
        for seq in 1..=371u32 {
            stream.extend_from_slice(&wire_frame(1, seq, 100, &ASSIST_DATA));
        }
        // 115200 baud 8N1 = 11520 bytes/s -> ~86.8 us/byte.
        // At 1 kHz: ~11.52 bytes/tick; at 500 Hz: ~23.04 bytes/tick.
        let mut byte_idx = 0usize;
        let mut accepted_seqs = 0u32;
        let mut last_seq = None;
        let mut t = 0u64;
        while byte_idx < stream.len() {
            let next_byte_idx = (((t + tick_us) as u128 * 11_520) / 1_000_000) as usize;
            let end = next_byte_idx.min(stream.len());
            if end > byte_idx {
                link.push_rx(t, &stream[byte_idx..end]);
                byte_idx = end;
            }
            let _ = link.step(t);
            let cur = link.port().derniere();
            if cur != last_seq && cur.is_some() {
                accepted_seqs += 1;
                last_seq = cur;
            }
            t += tick_us;
        }
        // Drain final staged frame(s).
        for _ in 0..8 {
            let _ = link.step(t);
            let cur = link.port().derniere();
            if cur != last_seq && cur.is_some() {
                accepted_seqs += 1;
                last_seq = cur;
            }
            t += tick_us;
        }
        assert!(
            accepted_seqs >= 100,
            "starvation at tick_us={tick_us}: only {accepted_seqs} of 371 frames accepted"
        );
    }
}

#[test]
fn line_error_while_idle_does_not_discard_next_good_frame() {
    // Minor: a line error while idle must not discard the next clean frame.
    let mut link = SerialLink::new();
    link.on_line_error();
    assert_eq!(link.stats().rx_line_errors, 1);
    link.push_rx(0, &wire_frame(1, 1, 100, &ASSIST_DATA));
    let req = step_until_drained(&mut link, 0, 125, 8)
        .expect("line error while idle must not discard next good frame");
    assert_eq!(req.throttle, 0.5);
    assert_eq!(link.port().derniere(), Some(1));
}

#[test]
fn remove_followed_by_four_frames_before_draining_is_not_evicted() {
    // Issue #355 (1): with a full receive queue (RX_QUEUE_CAP = 4), a remove followed by
    // 4 frames before draining must never be evicted.
    let mut link = SerialLink::new();
    link.push_rx(0, &wire_frame(1, 1, 100, &ASSIST_DATA));
    let req = step_until_drained(&mut link, 0, 125, 6);
    assert!(req.is_some(), "initial assist active");

    // Queue remove(2) followed by 4 capabilities frames (3..=6) before draining.
    link.push_rx(1000, &wire_frame(2, 2, 100, &[]));
    for seq in 3..=6u32 {
        link.push_rx(1000, &wire_frame(3, seq, 100, &[]));
    }

    let req = step_until_drained(&mut link, 1000, 125, 20);
    assert!(
        req.is_none(),
        "remove must not be evicted when followed by 4 capabilities frames"
    );
    assert_eq!(link.port().derniere(), Some(6));
    assert!(link.port_mut().reponse().is_some());
}

#[test]
fn remove_preserved_when_queue_already_has_frames_and_mixed_burst() {
    // Issue #355 (1): remove survives even when preceded and followed by other frames.
    let mut link = SerialLink::new();
    link.push_rx(0, &wire_frame(1, 1, 100, &ASSIST_DATA));
    assert!(step_until_drained(&mut link, 0, 125, 6).is_some());

    // Queue cap(2), remove(3), cap(4), cap(5), cap(6), cap(7) before draining.
    link.push_rx(1000, &wire_frame(3, 2, 100, &[]));
    link.push_rx(1000, &wire_frame(2, 3, 100, &[]));
    for seq in 4..=7u32 {
        link.push_rx(1000, &wire_frame(3, seq, 100, &[]));
    }

    let req = step_until_drained(&mut link, 1000, 125, 24);
    assert!(req.is_none(), "remove must survive mixed overflow burst");
    assert_eq!(link.port().derniere(), Some(7));
}

#[test]
fn time_ordering_rule_rejects_future_and_old_frames_handles_wrap() {
    // Issue #355 (2): callers must pass arrival_us <= step_t (with u64 wrapping).
    // A push_rx time slightly after step_t fails closed as expired (never accepted).
    let mut link = SerialLink::new();
    link.push_rx(1005, &wire_frame(1, 1, 100, &ASSIST_DATA));
    let req = step_until_drained(&mut link, 1000, 125, 8);
    assert!(
        req.is_none(),
        "frame with arrival_us > step_t must fail closed as expired"
    );
    assert_eq!(link.stats().rx_expired, 1);
    assert_eq!(link.port().derniere(), None);

    // Equal timestamps (arrival_us == step_t) are accepted.
    let mut link_eq = SerialLink::new();
    link_eq.push_rx(1000, &wire_frame(1, 1, 100, &ASSIST_DATA));
    let req = step_until_drained(&mut link_eq, 1000, 125, 8);
    assert!(req.is_some(), "equal timestamps must be accepted");

    // u64 wraparound within TTL is accepted.
    let mut link_wrap = SerialLink::new();
    let t_start = u64::MAX - 50;
    link_wrap.push_rx(t_start, &wire_frame(1, 1, 100, &ASSIST_DATA));
    let mut req = None;
    let mut t = 50u64;
    for _ in 0..8 {
        req = link_wrap.step(t);
        t += 125;
    }
    assert!(req.is_some(), "u64 wraparound within TTL must be accepted");

    // u64 wraparound past TTL limit is rejected.
    let mut link_wrap_old = SerialLink::new();
    link_wrap_old.push_rx(t_start, &wire_frame(1, 1, 200, &ASSIST_DATA));
    let req = step_until_drained(&mut link_wrap_old, 200_000, 125, 8);
    assert!(
        req.is_none(),
        "u64 wraparound past TTL limit must be rejected"
    );
    assert_eq!(link_wrap_old.stats().rx_expired, 1);
}
