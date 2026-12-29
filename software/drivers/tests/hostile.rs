//! Random radio mappings and hostile frames for both protocols.
use drivers::ibus::SILENCE_US;
use drivers::radio::{Axis, Feel, Link, Mapping, Protocol, Radio, Received, Signature};
use drivers::sbus::QUIET_US;
mod common;
use common::{ibus_frame, sbus_frame, Rng};

fn valid_random_mapping(rng: &mut Rng) -> Mapping {
    let mut channels: [usize; 14] = std::array::from_fn(|i| i);
    for i in (1..channels.len()).rev() {
        let j = rng.below((i + 1) as u32) as usize;
        channels.swap(i, j);
    }
    let reversed = [rng.below(2) == 0, rng.below(2) == 0, rng.below(2) == 0];
    let axis = |i: usize| Axis {
        channel: channels[i],
        reversed: reversed[i],
    };
    Mapping {
        protocol: if rng.below(2) == 0 {
            Protocol::Ibus
        } else {
            Protocol::Sbus
        },
        roll: axis(0),
        pitch: axis(1),
        yaw: axis(2),
        throttle: channels[3],
        arm: channels[4],
        assist: channels[5],
        max_tilt: 0.01 + (rng.below(65) as f32) / 100.,
        max_yaw_rate: 0.1 + (rng.below(441) as f32) / 100.,
        feel: Feel::ALL[rng.below(3) as usize],
        deadband: rng.below(500) as u16,
        switch_on: 1501 + rng.below(500) as u16,
        failsafe: Signature {
            channel: channels[6],
            low: 0,
            high: rng.below(950) as u16,
        },
    }
}

fn mapping_fields(m: &Mapping) -> impl PartialEq + std::fmt::Debug {
    let f = m.failsafe;
    (
        m.protocol,
        [m.roll, m.pitch, m.yaw].map(|a| (a.channel, a.reversed)),
        [m.throttle, m.arm, m.assist, f.channel],
        [m.max_tilt, m.max_yaw_rate],
        m.feel,
        [m.deadband, m.switch_on, f.low, f.high],
    )
}

fn with(changes: &[(usize, u16)]) -> [u16; 14] {
    let mut channels = [1500u16; 14];
    for &(i, v) in changes {
        channels[i] = v;
    }
    channels
}

fn sbus_mapping() -> Mapping {
    Mapping {
        protocol: Protocol::Sbus,
        ..Mapping::ASSUMED
    }
}

/// Sends one i-BUS frame byte by byte, 87 µs apart.
fn push_ibus(radio: &mut Radio, now: &mut u64, bytes: &[u8]) {
    for &byte in bytes {
        *now = now.saturating_add(87);
        radio.push(byte, *now);
    }
}

/// Sends one S-BUS frame between two silences, starting `gap` µs after `now`.
fn push_sbus(radio: &mut Radio, now: &mut u64, bytes: &[u8], damaged: Option<usize>, gap: u64) {
    let end = now.saturating_add(gap);
    for (i, &byte) in bytes.iter().enumerate() {
        *now = now.saturating_add(120);
        radio.quiet(*now);
        radio.push(
            Received {
                byte,
                damaged: damaged == Some(i),
            },
            *now,
        );
    }
    while *now < end {
        *now = now.saturating_add(125);
        radio.quiet(*now);
    }
}

fn sbus_frame_at(radio: &mut Radio, now: &mut u64, bytes: &[u8], damaged: Option<usize>) {
    push_sbus(radio, now, bytes, damaged, 7000);
}

#[test]
fn mapping_boundaries_match_the_documented_rules() {
    let base = Mapping::ASSUMED;
    assert!(Radio::new(base).is_some());
    let check = |change: &dyn Fn(&mut Mapping), ok: bool| {
        let mut m = base;
        m.failsafe = Signature {
            channel: 6,
            low: 0,
            high: 940,
        };
        change(&mut m);
        assert_eq!(Radio::new(m).is_some(), ok, "{:?}", mapping_fields(&m));
    };

    // Tilt and yaw limits, including non-finite values and one step past the limit.
    for (value, ok) in [
        (0.0, false),
        (-0.1, false),
        (f32::NAN, false),
        (f32::INFINITY, false),
        (f32::NEG_INFINITY, false),
        (0.65, true),
        (f32::from_bits(0.65f32.to_bits() + 1), false),
    ] {
        check(&|m| m.max_tilt = value, ok);
    }
    for (value, ok) in [
        (0.0, false),
        (-0.1, false),
        (f32::NAN, false),
        (f32::INFINITY, false),
        (4.5, true),
        (f32::from_bits(4.5f32.to_bits() + 1), false),
    ] {
        check(&|m| m.max_yaw_rate = value, ok);
    }
    for (value, ok) in [(0, true), (499, true), (500, false), (u16::MAX, false)] {
        check(&|m| m.deadband = value, ok);
    }
    for (value, ok) in [
        (0, false),
        (1500, false),
        (1501, true),
        (2000, true),
        (2001, false),
    ] {
        check(&|m| m.switch_on = value, ok);
    }
    for (change, ok) in [
        (0usize, false),
        (8usize, true),
        (14usize, false),
        (15usize, false),
    ] {
        check(&|m| m.assist = change, ok);
    }
    check(&|m| m.roll.channel = 1, false);
    check(&|m| m.roll.channel = base.pitch.channel, false);
    check(&|m| m.failsafe.channel = 14, false);
    check(
        &|m| {
            m.failsafe = Signature {
                channel: 2,
                low: 950,
                high: 950,
            }
        },
        false,
    );
    check(
        &|m| {
            m.failsafe = Signature {
                channel: 2,
                low: 0,
                high: 949,
            }
        },
        true,
    );
    check(
        &|m| {
            m.failsafe = Signature {
                channel: 2,
                low: 2051,
                high: 4095,
            }
        },
        true,
    );
    check(
        &|m| {
            m.failsafe = Signature {
                channel: 2,
                low: 10,
                high: 5,
            }
        },
        false,
    );
    // The dead band and switch limits leave a positive span.
    let mut m = base;
    m.deadband = 499;
    assert!(Radio::new(m).unwrap().request(0).is_none());
    assert_eq!(m.span(), 1);
}

#[test]
fn ibus_bad_checksums_are_refused_and_counted() {
    let channels = with(&[(0, 1700), (2, 1600), (4, 2000)]);
    let good = ibus_frame(channels);
    for at in [2, 10, 30, 31] {
        let mut bad = good;
        bad[at] ^= 0x01;
        let mut radio = Radio::new(Mapping::ASSUMED).unwrap();
        let mut now = 1_000_000u64;
        push_ibus(&mut radio, &mut now, &bad);
        assert_eq!(radio.rejected_frames(), 1, "bad byte {at}");
        assert_eq!(radio.link(), Link::Waiting, "bad byte {at}");
        assert!(radio.request(now).is_none(), "bad byte {at}");
        now += SILENCE_US;
        push_ibus(&mut radio, &mut now, &good);
        assert!(radio.request(now).is_some(), "recovery after byte {at}");
    }
}

#[test]
fn ibus_range_check_and_clamp_keep_requests_bounded() {
    let mapping = Mapping::ASSUMED;
    for channel in 0..6 {
        let values: &[u16] = if channel == 2 {
            &[945, 2051, 4095]
        } else {
            &[0, 949, 2051, 4095]
        };
        for &value in values {
            let mut radio = Radio::new(mapping).unwrap();
            let mut now = 1_000u64;
            push_ibus(&mut radio, &mut now, &ibus_frame(with(&[(channel, value)])));
            assert_eq!(radio.link(), Link::OutOfRange, "{channel} {value}");
            assert!(radio.request(now).is_none(), "{channel} {value}");
        }
    }

    let mut radio = Radio::new(mapping).unwrap();
    let mut now = 10_000u64;
    push_ibus(
        &mut radio,
        &mut now,
        &ibus_frame(with(&[(0, 1700), (2, 1600), (4, 2000)])),
    );
    let last_ok = now;
    let old = radio.request(now).unwrap();
    assert!(old.enabled && old.throttle == 0.6);
    push_ibus(
        &mut radio,
        &mut now,
        &ibus_frame(with(&[(0, 2000), (1, 949), (2, 1600), (4, 2000)])),
    );
    assert_eq!(radio.link(), Link::OutOfRange);
    let aged = radio.request(now).unwrap();
    assert_eq!(aged.age_us, now.wrapping_sub(last_ok) as i64);
    assert_eq!(aged.throttle, old.throttle);
    assert_eq!(aged.axes, old.axes);

    for (value, want) in [(950, 0.0f32), (1000, 0.0), (2000, 1.0), (2050, 1.0)] {
        let mut radio = Radio::new(mapping).unwrap();
        let mut now = 100u64;
        push_ibus(&mut radio, &mut now, &ibus_frame(with(&[(2, value)])));
        let request = radio.request(now).unwrap();
        assert_eq!(request.throttle, want, "throttle at {value}");
        assert_eq!(request.axes, [0.0; 3]);
    }
    for (channel, value, want) in [
        (0, 950, -0.5f32),
        (0, 1000, -0.5),
        (0, 2000, 0.5),
        (0, 2050, 0.5),
        (1, 950, -0.5),
        (1, 2050, 0.5),
        (3, 950, 2.0),
        (3, 2050, -2.0),
    ] {
        let mut radio = Radio::new(mapping).unwrap();
        let mut now = 100u64;
        push_ibus(&mut radio, &mut now, &ibus_frame(with(&[(channel, value)])));
        let request = radio.request(now).unwrap();
        let axis = match channel {
            0 => request.axes[0],
            1 => request.axes[1],
            _ => request.axes[2],
        };
        assert!((axis - want).abs() < 1e-6, "{channel} at {value}: {axis}");
        assert!(request.axes.iter().all(|v| v.is_finite()));
        assert!((0.0..=1.0).contains(&request.throttle));
    }
}

#[test]
fn failsafe_signature_clears_the_request_even_inside_the_stick_range() {
    let mapping = Mapping {
        failsafe: Signature {
            channel: 9,
            low: 1000,
            high: 1400,
        },
        ..Mapping::ASSUMED
    };
    let hold = with(&[(0, 1700), (2, 1600), (4, 2000), (5, 2000)]);
    let mut radio = Radio::new(mapping).unwrap();
    let mut now = 1_000u64;
    push_ibus(&mut radio, &mut now, &ibus_frame(hold));
    assert!(radio.request(now).is_some());
    assert!(radio.assist_requested());

    for value in [1000, 1200, 1400] {
        let mut channels = hold;
        channels[9] = value;
        push_ibus(&mut radio, &mut now, &ibus_frame(channels));
        assert_eq!(radio.link(), Link::Failsafe, "{value}");
        assert!(radio.request(now).is_none(), "{value}");
        assert!(!radio.assist_requested(), "{value}");
        assert!(radio.request_for_gate(now).is_none(), "{value}");
        now += 100;
        push_ibus(&mut radio, &mut now, &ibus_frame(hold));
        assert!(radio.request(now).is_some(), "recovery after {value}");
    }

    let sbus = Mapping {
        protocol: Protocol::Sbus,
        ..mapping
    };
    let mut radio = Radio::new(sbus).unwrap();
    let mut now = 10_000u64;
    sbus_frame_at(&mut radio, &mut now, &sbus_frame(hold, 0), None);
    sbus_frame_at(&mut radio, &mut now, &sbus_frame(hold, 0), None);
    assert!(radio.request(now).is_some());
    let mut channels = hold;
    channels[9] = 1200;
    sbus_frame_at(&mut radio, &mut now, &sbus_frame(channels, 0), None);
    assert_eq!(radio.link(), Link::Failsafe);
    assert!(radio.request(now).is_none());
}

#[test]
fn sbus_needs_two_steady_frames_and_refuses_bad_fields() {
    let channels = with(&[(0, 1700), (2, 1400), (4, 2000)]);
    let frame = sbus_frame(channels, 0);

    let mut radio = Radio::new(sbus_mapping()).unwrap();
    let mut now = 10_000u64;
    sbus_frame_at(&mut radio, &mut now, &frame, None);
    assert_eq!(radio.link(), Link::Waiting, "one frame is not trusted");
    assert!(radio.request(now).is_none(), "one frame is not trusted");
    sbus_frame_at(&mut radio, &mut now, &frame, None);
    assert_eq!(radio.link(), Link::Good);
    let request = radio.request(now).unwrap();
    assert!(request.enabled);
    assert_eq!(request.throttle, 0.4);
    assert!(request.age_us >= 0);

    let mut bad_footer = sbus_frame(channels, 0);
    bad_footer[24] = 1;
    let mut bad_header = sbus_frame(channels, 0);
    bad_header[0] = 0x1f;
    let mut cases: Vec<(&str, [u8; 25], Option<usize>)> = vec![
        ("footer", bad_footer, None),
        ("high flags", sbus_frame(channels, 0x10), None),
        ("header", bad_header, None),
    ];
    for i in [0, 12, 24] {
        cases.push(("damaged byte", frame, Some(i)));
    }
    for (label, bytes, damaged) in cases {
        let mut radio = Radio::new(sbus_mapping()).unwrap();
        let mut now = 10_000u64;
        for _ in 0..2 {
            sbus_frame_at(&mut radio, &mut now, &bytes, damaged);
        }
        assert_eq!(radio.rejected_frames(), 2, "{label}");
        assert_eq!(radio.link(), Link::Waiting, "{label}");
        assert!(radio.request(now).is_none(), "{label}");
        assert!(radio.sbus_channels().is_none(), "{label}");
        sbus_frame_at(&mut radio, &mut now, &frame, None);
        assert!(radio.request(now).is_none(), "{label}: first good frame");
        sbus_frame_at(&mut radio, &mut now, &frame, None);
        assert_eq!(radio.link(), Link::Good, "{label}: recovery");
    }
}

#[test]
fn random_valid_mappings_and_hostile_frames_keep_requests_bounded() {
    let mut rng = Rng(0x0334_3A81);
    let mut checked = 0u32;
    let mut sent = 0u32;
    let mut bad_checksums = 0u32;
    for _ in 0..400 {
        let mapping = valid_random_mapping(&mut rng);
        assert!(mapping.span() >= 1);
        let mut radio = Radio::new(mapping).unwrap();
        // Pick values inside the documented range; the failsafe channel is free and centred.
        let mut channels = [1500u16; 14];
        let used = [
            mapping.roll.channel,
            mapping.pitch.channel,
            mapping.yaw.channel,
            mapping.throttle,
            mapping.arm,
            mapping.assist,
        ];
        for &c in &used {
            channels[c] = 1000 + rng.below(1001) as u16;
        }
        // Force both switch states across cases.
        if rng.below(2) == 0 {
            channels[mapping.arm] = 1000 + rng.below(u32::from(mapping.switch_on - 1000)) as u16;
        } else {
            channels[mapping.arm] =
                mapping.switch_on + rng.below(u32::from(2000 - mapping.switch_on) + 1) as u16;
        }
        let mut now = 100_000u64;
        match mapping.protocol {
            Protocol::Ibus => {
                for byte in ibus_frame(channels) {
                    now += 87;
                    radio.push(byte, now);
                }
            }
            Protocol::Sbus => {
                // One steady frame is not trusted; two frames are.
                for _ in 0..2 {
                    for byte in sbus_frame(channels, 0) {
                        now += 120;
                        radio.quiet(now);
                        radio.push(byte, now);
                    }
                    now += QUIET_US + 1000;
                    radio.quiet(now);
                }
            }
        }
        let request = radio.request(now).unwrap_or_else(|| {
            panic!(
                "{:?}: no request for {:?}",
                mapping.protocol,
                mapping_fields(&mapping)
            )
        });
        sent += 1;
        assert_eq!(request.enabled, channels[mapping.arm] >= mapping.switch_on);
        assert!(request.age_us >= 0);
        assert!(request.axes[0].abs() <= mapping.max_tilt + 1e-6);
        assert!(request.axes[1].abs() <= mapping.max_tilt + 1e-6);
        assert!(request.axes[2].abs() <= mapping.max_yaw_rate + 1e-6);
        assert!(request.axes.iter().all(|v| v.is_finite()));
        assert!(request.throttle.is_finite() && (0.0..=1.0).contains(&request.throttle));
        assert_eq!(radio.link(), Link::Good);

        // Structured frames: a real header and checksum, then one field corrupted.
        for _ in 0..40 {
            let mut c = channels;
            if rng.below(2) == 0 {
                let at = used[rng.below(6) as usize];
                c[at] = 1000 + rng.below(1001) as u16;
            }
            let kind = rng.below(7);
            now = match rng.below(8) {
                0 => 0,
                1 => u64::MAX,
                2 => u64::from(rng.next()),
                3 => now.saturating_sub(u64::from(rng.below(10_000))),
                4 => now.saturating_add(SILENCE_US + u64::from(rng.below(1000))),
                _ => now.saturating_add(u64::from(rng.below(300))),
            };
            match mapping.protocol {
                Protocol::Ibus => {
                    let mut bytes = ibus_frame(c);
                    match kind {
                        0 => {}
                        1 => {
                            let at = used[rng.below(6) as usize];
                            c[at] = if rng.below(2) == 0 { 0 } else { 4095 };
                            bytes = ibus_frame(c);
                        }
                        2 | 3 => {
                            let at = if kind == 2 { 30 } else { 31 };
                            bytes[at] ^= 1 << rng.below(8);
                            bad_checksums += 1;
                        }
                        4 => {
                            let at = rng.below(32) as usize;
                            bytes[at] ^= 0x01;
                            bad_checksums += 1;
                        }
                        5 => bytes[0] = 0x21,
                        _ => {
                            let at = 2 + 2 * rng.below(14) as usize;
                            bytes[at] ^= 0x01;
                            bad_checksums += 1;
                        }
                    }
                    push_ibus(&mut radio, &mut now, &bytes);
                    if rng.below(4) == 0 {
                        radio.quiet(now.saturating_add(QUIET_US + u64::from(rng.below(100))));
                    }
                }
                Protocol::Sbus => {
                    let (bytes, damaged) = match kind {
                        0 => (sbus_frame(c, 0), None),
                        1 => {
                            let at = used[rng.below(6) as usize];
                            c[at] = if rng.below(2) == 0 { 900 } else { 2150 };
                            (sbus_frame(c, 0), None)
                        }
                        2 => {
                            let mut b = sbus_frame(c, 0);
                            b[23] |= 0x10;
                            (b, None)
                        }
                        3 => {
                            let mut b = sbus_frame(c, 0);
                            b[24] = 1 + rng.below(255) as u8;
                            (b, None)
                        }
                        4 => {
                            let mut b = sbus_frame(c, 0);
                            b[0] = 0x1f;
                            (b, None)
                        }
                        5 => (sbus_frame(c, 0), Some(rng.below(25) as usize)),
                        _ => (sbus_frame(c, rng.below(4) as u8), None),
                    };
                    // A real S-BUS frame is only trusted after two frames.
                    for _ in 0..2 {
                        sbus_frame_at(&mut radio, &mut now, &bytes, damaged);
                    }
                }
            }
            if let Some(r) = radio.request(now) {
                checked += 1;
                assert!(r.age_us >= 0);
                assert!(r.axes.iter().all(|v| v.is_finite()));
                assert!(r.axes[0].abs() <= mapping.max_tilt && r.axes[1].abs() <= mapping.max_tilt);
                assert!(r.axes[2].abs() <= mapping.max_yaw_rate);
                assert!(r.throttle.is_finite() && (0.0..=1.0).contains(&r.throttle));
            }
            if let Some(r) = radio.request_for_gate(now) {
                checked += 1;
                assert!(r.axes.iter().all(|v| v.is_finite()));
                assert!(r.axes[0].abs() <= mapping.max_tilt && r.axes[1].abs() <= mapping.max_tilt);
                assert!(r.axes[2].abs() <= mapping.max_yaw_rate);
                assert!(r.throttle.is_finite() && (0.0..=1.0).contains(&r.throttle));
            }
            if let Some(age) = radio.switch_off_age(now) {
                assert!(age >= 0);
            }
            if let Some(c) = radio.sbus_channels() {
                assert_eq!(c.len(), 14);
            }
            let _ = (radio.assist_requested(), radio.link());
        }
    }
    assert_eq!(sent, 400);
    assert!(bad_checksums > 20, "{bad_checksums}");
    assert!(checked > 100, "{checked}");
}
