//! Random radio mappings and hostile frames for both protocols.
use drivers::ibus::SILENCE_US;
use drivers::radio::{Axis, Feel, Link, Mapping, Protocol, Radio, Signature};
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
fn random_valid_mappings_and_hostile_frames_keep_requests_bounded() {
    let mut rng = Rng(0x0334_3A81);
    let mut checked = 0u32;
    let mut sent = 0u32;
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

        // Hostile frames, damaged bytes, random clocks, and every query surface.
        for _ in 0..200 {
            let damaged = rng.below(8) == 0;
            let byte = rng.next() as u8;
            now = match rng.below(8) {
                0 => 0,
                1 => u64::MAX,
                2 => u64::from(rng.next()),
                3 => now.saturating_sub(u64::from(rng.below(10_000))),
                4 => now.saturating_add(SILENCE_US + u64::from(rng.below(1000))),
                _ => now.saturating_add(u64::from(rng.below(300))),
            };
            radio.push(drivers::radio::Received { byte, damaged }, now);
            if rng.below(4) == 0 {
                radio.quiet(now.saturating_add(QUIET_US + u64::from(rng.below(100))));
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
    assert!(checked > 100, "{checked}");
}
