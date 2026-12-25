use drivers::radio::{Axis, Feel, Link, Mapping, Radio, Signature};
mod common;
use common::ibus_frame;

const MID: [u16; 14] = [1500; 14];
fn radio() -> Radio {
    Radio::new(Mapping::ASSUMED).unwrap()
}
fn send(r: &mut Radio, channels: [u16; 14], now: u64) {
    for b in ibus_frame(channels) {
        r.push(b, now);
    }
}
fn with(changes: &[(usize, u16)]) -> [u16; 14] {
    let mut c = MID;
    for (i, v) in changes {
        c[*i] = *v;
    }
    c
}
fn radio_with(feel: Feel) -> Radio {
    Radio::new(Mapping {
        feel,
        ..Mapping::ASSUMED
    })
    .unwrap()
}

#[test]
fn all_feels_reach_the_same_limits_and_keep_the_order() {
    let full = with(&[
        (0, 2000),
        (1, 2000),
        (2, 2000),
        (3, 2000),
        (4, 2000),
        (5, 2000),
    ]);
    let centre = with(&[(2, 1000)]);
    let half = with(&[(0, 1750), (1, 1750), (2, 1250), (3, 1750)]);
    let mut half_axes = Vec::new();
    for feel in Feel::ALL {
        let mut r = radio_with(feel);
        send(&mut r, full, 100);
        let q = r.request(100).unwrap();
        assert_eq!(q.axes, [0.5, 0.5, -2.0], "{feel:?}");
        assert_eq!(
            (q.throttle, q.enabled, r.assist_requested()),
            (1.0, true, true),
            "{feel:?}"
        );
        send(&mut r, centre, 200);
        let q = r.request(200).unwrap();
        assert_eq!(q.axes, [0.0; 3], "{feel:?}");
        assert_eq!((q.throttle, q.enabled), (0.0, false), "{feel:?}");
        send(&mut r, half, 300);
        let q = r.request(300).unwrap();
        assert_eq!(q.throttle, 0.25, "{feel:?}");
        assert!(!q.enabled, "{feel:?}");
        assert!(q.axes[0] > 0.0 && q.axes[1] > 0.0, "{feel:?}: {:?}", q.axes);
        assert!(q.axes[2] < 0.0, "{feel:?}: {:?}", q.axes);
        assert!(q.axes[0] <= 0.5 && q.axes[1] <= 0.5 && q.axes[2].abs() <= 2.0);
        half_axes.push(q.axes);
    }
    // Same physical stick: calm is gentler, lively is quicker on every axis.
    let [calm, normal, lively] = [half_axes[0], half_axes[1], half_axes[2]];
    for ((a, b), c) in calm.into_iter().zip(normal).zip(lively) {
        assert!(a.abs() < b.abs() && b.abs() < c.abs());
    }
    // A small stick move still turns the drone in every feel.
    assert!(Feel::ALL
        .iter()
        .all(|f| f.shape(0.1) >= 0.04 && f.shape(1.0) == 1.0));
    assert_eq!(Feel::from_raw(0), Some(Feel::Calm));
    assert_eq!(Feel::from_raw(3), None);
}

#[test]
fn every_feel_is_bounded_monotonic_and_centred() {
    for feel in Feel::ALL {
        let mut r = radio_with(feel);
        let mut last = [-1.0f32; 2];
        for v in 950..=2050 {
            send(&mut r, with(&[(0, v), (3, v)]), 0);
            let q = r.request(0).unwrap();
            assert!(q.axes[0].abs() <= 0.5 && (0.0..=1.0).contains(&q.throttle));
            assert!(q.axes[0] >= last[0] && q.throttle >= last[1]);
            assert_eq!(q.axes[0] == 0.0, (1492..=1508).contains(&v), "{feel:?} {v}");
            last = [q.axes[0], q.throttle];
        }
    }
}

#[test]
fn sticks_become_a_request_in_body_axes() {
    let mut r = radio();
    assert!(r.request(0).is_none());
    assert_eq!(r.link(), Link::Waiting);
    // Right, forward, full throttle, yaw right, both switches on.
    send(
        &mut r,
        with(&[
            (0, 2000),
            (1, 2000),
            (2, 2000),
            (3, 2000),
            (4, 2000),
            (5, 2000),
        ]),
        100,
    );
    let q = r.request(350).unwrap();
    // Forward, left, up axes: roll right and nose down are positive, yaw right is negative.
    assert_eq!(q.axes, [0.5, 0.5, -2.0]);
    assert_eq!((q.throttle, q.enabled, q.age_us), (1.0, true, 250));
    assert!(r.assist_requested());
    send(
        &mut r,
        with(&[
            (0, 1000),
            (1, 1000),
            (2, 1000),
            (3, 1000),
            (4, 1000),
            (5, 1000),
        ]),
        400,
    );
    let q = r.request(400).unwrap();
    assert_eq!(q.axes, [-0.5, -0.5, 2.0]);
    assert_eq!((q.throttle, q.enabled, q.age_us), (0.0, false, 0));
    assert!(!r.assist_requested());
}

#[test]
fn all_stick_positions_are_bounded_monotonic_and_centred() {
    let mut r = radio();
    let mut last = [-1.0f32; 2];
    for v in 950..=2050 {
        send(&mut r, with(&[(0, v), (2, v)]), 0);
        let q = r.request(0).unwrap();
        assert!(q.axes[0].abs() <= 0.5 && (0.0..=1.0).contains(&q.throttle));
        assert!(q.axes[0] >= last[0] && q.throttle >= last[1]);
        assert_eq!(q.axes[0] == 0.0, (1492..=1508).contains(&v), "{v}");
        last = [q.axes[0], q.throttle];
    }
}

#[test]
fn switches_need_a_clear_on_position() {
    let mut r = radio();
    for v in 950..=2050 {
        send(&mut r, with(&[(4, v), (5, 3000 - v)]), 0);
        assert_eq!(r.request(0).unwrap().enabled, v >= 1700);
        assert_eq!(r.assist_requested(), 3000 - v >= 1700);
    }
}

#[test]
fn a_used_channel_out_of_range_does_not_refresh_the_request() {
    for channel in 0..6 {
        for value in [0, 949, 2051, 4095] {
            // The assumed failsafe signature is a low throttle.
            if channel == 2 && value < 950 {
                continue;
            }
            let mut r = radio();
            send(&mut r, MID, 1000);
            send(&mut r, with(&[(channel, value)]), 8000);
            assert_eq!(r.request(9000).unwrap().age_us, 8000);
            assert_eq!(r.link(), Link::OutOfRange);
        }
    }
    let mut r = radio();
    send(&mut r, with(&[(9, 0)]), 1000);
    assert!(r.request(1000).is_some(), "unused channels are free");
}

#[test]
fn failsafe_frames_remove_the_request_at_once() {
    let mut r = radio();
    for value in [0, 900, 940] {
        send(&mut r, with(&[(4, 2000), (5, 2000)]), 1000);
        assert!(r.request(1000).is_some());
        send(&mut r, with(&[(2, value), (4, 2000), (5, 2000)]), 8000);
        assert!(r.request(8000).is_none() && !r.assist_requested());
        assert_eq!(r.link(), Link::Failsafe);
    }
    // Between the signature and the range: neither a failsafe nor a good frame.
    send(&mut r, with(&[(2, 945)]), 9000);
    assert!(r.request(9000).is_none());
    assert_eq!(r.link(), Link::OutOfRange);
    send(&mut r, MID, 10_000);
    assert!(r.request(10_000).is_some());
}

#[test]
fn the_age_grows_without_frames_and_a_date_in_the_future_is_refused() {
    let mut r = radio();
    send(&mut r, MID, 1000);
    assert_eq!(r.request(2_001_000).unwrap().age_us, 2_000_000);
    assert!(r.request(999).is_none());
}

#[test]
fn wrong_mappings_are_refused() {
    let ok = Mapping::ASSUMED;
    let signature = |channel, low, high| Signature { channel, low, high };
    let bad = [
        Mapping { throttle: 14, ..ok },
        Mapping { arm: 2, ..ok },
        Mapping {
            roll: Axis {
                channel: 5,
                reversed: false,
            },
            ..ok
        },
        Mapping {
            max_tilt: 0.66,
            ..ok
        },
        Mapping {
            max_tilt: f32::NAN,
            ..ok
        },
        Mapping { max_tilt: 0., ..ok },
        Mapping {
            max_yaw_rate: 4.6,
            ..ok
        },
        Mapping {
            deadband: 500,
            ..ok
        },
        Mapping {
            switch_on: 1500,
            ..ok
        },
        Mapping {
            switch_on: 2001,
            ..ok
        },
        // A real stick position must never look like a failsafe.
        Mapping {
            failsafe: signature(2, 900, 950),
            ..ok
        },
        Mapping {
            failsafe: signature(2, 2050, 2100),
            ..ok
        },
        Mapping {
            failsafe: signature(2, 940, 900),
            ..ok
        },
        Mapping {
            failsafe: signature(14, 0, 940),
            ..ok
        },
    ];
    for (i, m) in bad.into_iter().enumerate() {
        assert!(Radio::new(m).is_none(), "{i}");
    }
    // A spare channel may use any value.
    assert!(Radio::new(Mapping {
        failsafe: signature(9, 1000, 1100),
        ..ok
    })
    .is_some());
}
