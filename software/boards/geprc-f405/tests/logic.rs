mod common;
use common::ready;
use drivers::icm42688::Sample;
use firmware::{board::*, *};
#[test]
fn resources() {
    for (i, p) in PINS.iter().enumerate() {
        assert!(!PINS[..i].contains(p))
    }
    assert_ne!(BANKS[0].stream, BANKS[1].stream);
    assert_eq!(
        BANKS.map(|b| (b.timer, b.stream, b.channel)),
        [(1, 5, 6), (8, 1, 7)]
    );
    assert_eq!(&PINS[..4], &[(0, 8), (0, 9), (0, 10), (2, 8)]);
}
#[test]
fn clocks() {
    assert_eq!(
        (CPU, APB1, PSC, PERIOD, BRR, BIT),
        (168000000, 42000000, 83, 125, 365, 560)
    );
}
#[test]
fn time() {
    let mut t = Time::default();
    assert_eq!(t.read(u32::MAX - 5), 4294967290);
    assert_eq!(t.read(10), 4294967306);
    assert_eq!(slot(124), 0);
    assert_eq!(slot(126), 125);
    assert!(healthy(125, 249, 20999));
    assert!(!healthy(125, 250, 1));
    assert!(!healthy(125, 126, 21000));
}
#[test]
fn fifo() {
    let mut q = Ring::new();
    for i in 0..65 {
        q.push(i)
    }
    assert_eq!(q.lost, 1);
    for i in 0..64 {
        assert_eq!(q.pop(), Some(i));
        q.push(100 + i)
    }
    for i in 100..164 {
        assert_eq!(q.pop(), Some(i))
    }
    assert_eq!(q.pop(), None);
}
#[test]
fn pulses() {
    let rows = burst([0x8000, 1, 0xffff]);
    assert_eq!(rows[0], [420, 210, 420]);
    assert_eq!(rows[15], [210, 420, 420]);
    assert_eq!(&rows[16..], &[[0; 3]; 2]);
}
#[test]
fn load() {
    let mut l = Load::default();
    l.record(4200);
    l.record(10500);
    assert_eq!((l.max, l.mean), (10500, 7350));
}
fn sample(i: u64) -> Sample {
    Sample {
        date_us: i * 125,
        gyro: [0.; 3],
        accel: [-0.98, 0.98, 9.71],
    }
}
#[test]
fn tilt() {
    let mut r = Rest::default();
    for i in 0..799 {
        assert!(r.add(sample(i)).is_none());
        assert!(r.add(sample(i)).is_none())
    }
    let a = r.add(sample(799)).unwrap();
    for x in &a[..2] {
        assert!((*x - 0.1).abs() < 0.002)
    }
    assert_eq!(a[2], 0.);
}
#[test]
fn motion() {
    for bad in [
        Sample {
            gyro: [0.1; 3],
            ..sample(799)
        },
        Sample {
            accel: [0., 0., 9.81],
            ..sample(799)
        },
        Sample {
            accel: [0., 0., -9.81],
            ..sample(799)
        },
        Sample {
            accel: [f32::NAN; 3],
            ..sample(799)
        },
    ] {
        let mut r = Rest::default();
        for i in 0..799 {
            r.add(sample(i));
        }
        assert!(r.add(bad).is_none());
        assert!(r.add(sample(800)).is_none());
    }
}

#[test]
fn routes_and_completion() {
    assert_eq!(BANKS[0].outputs, [Some(0), Some(1), Some(2)]);
    assert_eq!(BANKS[1].outputs, [None, None, Some(3)]);
    assert_eq!(BANKS.map(|b| b.af), [1, 3]);
    assert_eq!(ADC, [((2, 1), 11), ((2, 0), 10)]);
    assert!(complete(0xc00, 0, 0));
    for bit in [6, 8, 9] {
        assert!(!complete(0x800 | 1 << bit, 0, 0))
    }
    assert!(!complete(0, 0, 0));
    assert!(!complete(0x800, 1, 0));
    assert!(!complete(0x800, 0, 1));
}
#[test]
fn controller_restart() {
    use drivers::arming::State;
    let mut fc = Controller::new([0.; 3], ready()).unwrap();
    assert!(matches!(fc.state(), State::Blocked(_)));
    for i in 1..=10 {
        assert!(fc.step(i * 125, sample(i - 1)).unwrap().is_none());
    }
    assert!(fc.step(4250, sample(33)).is_none());
    assert!(fc.step(4375, sample(34)).is_none());
    assert!(matches!(
        Controller::new([0.; 3], ready()).unwrap().state(),
        State::Blocked(_)
    ));
}

#[test]
fn reserve_frame_time() {
    assert!(can_launch(60));
    assert!(!can_launch(61));
    assert!(!can_launch(125));
}
fn frame(on: bool) -> [u8; 32] {
    let mut bytes = [0; 32];
    bytes[..2].copy_from_slice(&[32, 64]);
    for (i, pair) in bytes[2..30].as_chunks_mut::<2>().0.iter_mut().enumerate() {
        let v: u16 = match i {
            2 => 1000,
            4 if on => 2000,
            _ => 1500,
        };
        pair.copy_from_slice(&v.to_le_bytes());
    }
    let checksum = bytes[..30].iter().fold(65535u16, |a, b| a - u16::from(*b));
    bytes[30..].copy_from_slice(&checksum.to_le_bytes());
    bytes
}
#[test]
fn switch_high_at_boot_cannot_arm() {
    let mut fc = Controller::new([0.; 3], ready()).unwrap();
    for i in 1..=8301 {
        let now = i * 125;
        if i % 40 == 1 || i >= 8300 {
            for b in frame(i != 8300) {
                fc.radio.push(b, now)
            }
        }
        // A real gyro always moves a little. A frozen one blocks the start.
        let sample = Sample {
            gyro: [(i % 7) as f32 * 0.001; 3],
            ..sample(i - 1)
        };
        let output = fc.step(now, sample).unwrap();
        assert_eq!(output.is_some(), i == 8301);
    }
}

/// USART status bits: 32 = byte ready, 1 parity, 2 framing, 4 noise, 8 overrun.
#[test]
fn a_damaged_radio_byte_costs_one_frame_and_never_stops_the_run() {
    use drivers::radio::Link;
    for error in [1, 2, 4, 8] {
        let mut fc = Controller::new([0.; 3], ready()).unwrap();
        let mut line = Ring::new();
        let mut now = 125;
        let mut play = |line: &mut Ring, bytes: &[u8], damaged: Option<usize>| {
            for (i, b) in bytes.iter().enumerate() {
                if damaged == Some(i) {
                    line.receive(32 | error, b ^ 0x10)
                } else {
                    line.receive(32, *b)
                }
            }
            fc.read_radio(now, || line.pop());
            assert!(fc.step(now, sample(now / 125 - 1)).is_some());
            now += 125;
            (fc.radio.link(), fc.radio.request(now).map(|r| r.age_us))
        };
        // The receiver was already talking when the board started.
        assert_eq!(
            play(&mut line, &frame(false)[13..], Some(0)).0,
            Link::Waiting
        );
        assert_eq!(
            play(&mut line, &frame(false), None),
            (Link::Good, Some(125))
        );
        // The damaged frame is refused, the previous request keeps ageing.
        assert_eq!(play(&mut line, &frame(false), Some(9)).1, Some(250));
        assert_eq!(play(&mut line, &frame(false), None).1, Some(125));
        assert_eq!(line.lost, 2);
    }
}
#[test]
fn an_error_without_a_byte_is_only_counted() {
    let mut line = Ring::new();
    line.receive(8, 0x20);
    assert_eq!((line.pop(), line.lost), (None, 1));
}

fn pilot(fc: &mut Supervisor, t: u64, on: bool, high: bool) {
    let mut bytes = frame(on);
    if high {
        bytes[6..8].copy_from_slice(&1500u16.to_le_bytes());
        let sum = bytes[..30].iter().fold(65535u16, |a, b| a - u16::from(*b));
        bytes[30..].copy_from_slice(&sum.to_le_bytes());
    }
    let mut input = bytes.into_iter();
    fc.read_radio(t, || input.next());
}
fn reading(t: u64) -> Sample {
    Sample {
        gyro: [(t % 7) as f32 * 0.001; 3],
        ..sample(t / 125 - 1)
    }
}
#[test]
fn fault_matrix() {
    // Calibration, idle, rising edge, armed idle, flight, descent, cut.
    for phase in 0..7 {
        for fault in 0..5 {
            let mut fc = Supervisor::new(ready());
            let mut t = 0;
            let mut step = |on, high| {
                t += PERIOD;
                pilot(&mut fc, t, on, high);
                fc.tick(t, Some(reading(t)), false).motors
            };
            for _ in 0..if phase == 0 { 799 } else { 9000 } {
                assert!(step(false, false).is_none());
            }
            if phase >= 3 {
                assert!(step(true, false).is_some());
            }
            if phase >= 4 {
                assert!(step(true, true).is_some());
            }
            if phase >= 5 {
                for i in 1..=if phase == 5 { 4001 } else { 28001 } {
                    t += PERIOD;
                    let result = fc.tick(t, Some(reading(t)), false);
                    assert_eq!(result.motors.is_some(), i < 28001);
                }
            }
            t += match fault {
                0 => 250,
                1 => 2750,
                _ => 125,
            };
            if phase < 5 {
                pilot(&mut fc, t, phase >= 2, phase == 4);
            }
            let mut s = reading(t);
            if fault == 2 {
                s = reading(t - PERIOD);
            }
            if fault == 4 {
                s.date_us = t + 1;
            }
            let out = fc.tick(t, Some(s), fault == 2);
            let flying = matches!(phase, 4 | 5);
            let expected = match fault {
                0 | 2 => flying,
                3 => (2..=5).contains(&phase),
                _ => false,
            };
            assert_eq!(
                out.motors.is_some(),
                expected,
                "phase {phase} fault {fault}"
            );
            if fault == 3 {
                assert_eq!(battery(None), [65535; 2]);
            } else if phase != 6 {
                assert!(!out.feed);
            }
            if !expected && fault != 3 {
                for _ in 0..9000 {
                    t += PERIOD;
                    pilot(&mut fc, t, true, false);
                    assert!(fc.tick(t, Some(reading(t)), false).motors.is_none());
                }
                t += PERIOD;
                pilot(&mut fc, t, false, false);
                assert!(fc.tick(t, Some(reading(t)), false).motors.is_none());
                t += PERIOD;
                pilot(&mut fc, t, true, false);
                assert!(fc.tick(t, Some(reading(t)), false).motors.is_some());
            }
        }
    }
}

#[test]
fn launch_deadline_is_bounded_even_when_kernel_keeps_running() {
    let mut frames = Frames::default();
    frames.sent(125);
    assert!(frames.expired(2751));
    assert!(!frames.expired(2750));
    assert_eq!(battery(Some([123, 456])), [123, 456]);
}

#[test]
fn flight_limits_and_watchdog() {
    for (gap, age, allowed) in [
        (2625, 125, true),
        (2626, 125, false),
        (2500, 2500, true),
        (2501, 2501, false),
    ] {
        let mut fc = Supervisor::new(ready());
        for i in 1..=9002 {
            let t = i * 125;
            pilot(&mut fc, t, i >= 9001, i == 9002);
            let out = fc.tick(t, Some(reading(t)), false);
            assert!(out.can_feed(true, false));
            assert!(!out.can_feed(false, false));
            assert!(!out.can_feed(true, true));
        }
        let last = 9002 * 125;
        let t = last + gap;
        let s = if age == 125 {
            reading(t)
        } else {
            Sample {
                date_us: t - age,
                ..reading(t)
            }
        };
        let out = fc.tick(t, Some(s), age != 125);
        assert_eq!(out.motors.is_some(), allowed);
        assert!(!out.can_feed(true, false));
        assert!(fc.tick(t + 125, None, true).motors.is_none());
    }
}

#[test]
fn kernel_stop_and_late_launch_require_a_new_edge_on_ground() {
    for flying in [false, true] {
        let mut fc = Supervisor::new(ready());
        for i in 1..=9002 {
            let t = i * 125;
            pilot(&mut fc, t, i >= 9001, flying && i == 9002);
            fc.tick(t, Some(reading(t)), false);
        }
        fc.overrun();
        let t = 9003 * 125;
        pilot(&mut fc, t, true, false);
        assert_eq!(fc.tick(t, Some(reading(t)), false).motors.is_some(), flying);
        let mut changed = reading(t);
        changed.gyro[0] = 1.;
        let out = fc.tick(t + 125, Some(changed), false);
        assert!(out.motors.is_none());
        if flying {
            assert!(!out.feed);
        }
        for i in 2..9100 {
            let now = t + i * 125;
            pilot(&mut fc, now, true, false);
            assert!(fc.tick(now, Some(reading(now)), false).motors.is_none());
        }
    }
}

#[test]
fn held_sample_is_never_a_healthy_watchdog_tick() {
    let mut fc = Supervisor::new(ready());
    assert!(fc.tick(125, Some(reading(125)), false).feed);
    assert!(!fc.tick(250, Some(reading(125)), false).feed);
}

#[cfg(feature = "motors")]
#[test]
fn current_profile_keeps_commands_through_reply_loss() {
    let mut baseline = Supervisor::new(ready());
    let mut bench = Supervisor::new(ready());
    for i in 1..=9100 {
        let now = i * PERIOD;
        for fc in [&mut baseline, &mut bench] {
            pilot(fc, now, i >= 9001, i >= 9002);
        }
        let expected = baseline.tick(now, Some(reading(now)), false);
        let speed = (i % 3 == 0).then_some((now, 3600.));
        let out = bench.tick_with_speed(now, Some(reading(now)), false, speed);
        assert_eq!(out.feed, expected.feed);
        assert_eq!(out.motors, expected.motors);
        assert_eq!(out.motors.is_some(), i >= 9001);
    }
}

#[test]
fn tx_fifo_is_counted_once_per_stream() {
    let mut count = u32::MAX - 2;
    for flags in [0x840, 0xc40, 0x840] {
        assert!(tx_ok(flags, 0, 0, true, &mut count));
    }
    assert_eq!(count, u32::MAX);
    for (flags, en, left) in [
        (0x940, 0, 0),
        (0xa40, 0, 0),
        (0x40, 0, 0),
        (0x840, 1, 0),
        (0x840, 0, 1),
    ] {
        assert!(!tx_ok(flags, en, left, true, &mut count));
        assert_eq!(tx_ok(flags, en, left, false, &mut count), flags == 0x40);
    }
}

#[test]
fn continued_flight_progress_feeds_even_after_overruns() {
    let mut fc = Supervisor::new(ready());
    for i in 1..=9080 {
        let t = i * 125;
        pilot(&mut fc, t, i >= 9001, i >= 9002);
        let out = fc.tick(t, Some(reading(t)), false);
        if i >= 9002 {
            fc.overrun();
            assert!(out.watchdog(false, false, 126));
            assert!(!out.watchdog(false, false, 2626));
        } else {
            assert!(!out.watchdog(false, false, 126));
        }
    }
    let t = 9080 * 125 + 250;
    assert!(fc
        .tick(t, Some(reading(t)), false)
        .watchdog(false, true, 125));
    assert!(!fc
        .tick(t + 125, Some(reading(t)), true)
        .watchdog(false, false, 126));
    assert!(!fc.tick(t + 250, None, true).watchdog(false, false, 126));
    const _: () = assert!(WATCHDOG_RELOAD * 4 * 1000 > 47 * (2625 + 125));
    const _: () = assert!((WATCHDOG_RELOAD - 1) * 4 * 1000 <= 47 * (2625 + 125));
}
