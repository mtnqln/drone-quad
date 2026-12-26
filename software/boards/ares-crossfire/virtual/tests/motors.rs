//! The image with motors: arming, pulses, and the pads after each kind of stop.
mod common;
use common::*;
use virtual_board::{chip::PADS, pins::Drive, *};

const OFF: u16 = 1000;
const ON: u16 = 2000;

/// Frames every 14 ms: throttle and switch at a date.
fn fly(b: &mut Board, from: u64, to: u64, throttle: u16, switch: u16) {
    for ms in (from..to).step_by(14) {
        let mut us = [1500; 16];
        (us[2], us[4], us[5]) = (throttle, switch, OFF);
        b.radio(ms * MS, sbus(channels(us), 0));
    }
}
/// Armed at 1.9 s, then half throttle until 3 s.
fn pilot(b: &mut Board) {
    fly(b, 300, 1900, 1000, OFF);
    fly(b, 1900, 2100, 1000, ON);
    fly(b, 2100, 3000, 1500, ON);
}
fn start(file: &[u8], config: Config) -> Board {
    let mut b = Board::new(file, config).unwrap();
    pilot(&mut b);
    b
}

/// Pulses of the four motors that start after a date.
fn after(b: &Board, at: Ps) -> Vec<(usize, Ps, Ps)> {
    b.pulses().into_iter().filter(|p| p.1 >= at).collect()
}

#[test]
fn arms_and_sends_one_pulse_per_loop() {
    let Some(file) = file(MOTORS) else { return };
    // With and without a byte more on the bus of the sensor.
    for (pace, clocks_after_nack) in [(0., false), (1., false), (0., true), (1., true)] {
        let mut b = start(
            &file,
            Config {
                pace,
                clocks_after_nack,
                ..Config::default()
            },
        );
        b.run(2500 * MS, |_| false).unwrap();
        let s = b.status().unwrap();
        assert_eq!(
            (s.arm.as_str(), s.link.as_str(), s.hz),
            ("armed", "good", 2000),
            "{s:?}"
        );
        assert_eq!((s.channels[2], s.channels[4]), (1500, 2000));
        assert_eq!((s.lost, s.damaged), (0, 0));
        clean(&b);
        // Four pads together, once per loop, 125 to 250 µs, then low. The other two never move.
        let pulses = after(&b, 2200 * MS);
        assert!(pulses.iter().all(|p| p.0 < 4));
        for group in pulses.as_chunks::<4>().0 {
            let ends = group.iter().map(|p| p.1 + p.2);
            let spread = ends.clone().max().unwrap() - ends.min().unwrap();
            // They end together: TIM1 and TIM4 start some cycles apart.
            assert!(spread < US, "{group:?}");
        }
        assert!(pulses.iter().any(|p| p.2 > 135 * US));
        let good = |x: Ps| (124_900_000..=250_100_000).contains(&x);
        assert!(b.pulses().iter().all(|p| good(p.2)), "{:?}", b.pulses());
        // A gyro that follows an acceleration can be 60 µs late (README of the board, "One loop").
        let ends: Vec<_> = pulses
            .iter()
            .filter(|p| p.0 == 0)
            .map(|p| p.1 + p.2)
            .collect();
        // With a byte more before the STOP, 25 µs later.
        let jitter = if clocks_after_nack { 105 } else { 80 } * US;
        for pair in ends.windows(2) {
            assert!(
                (500 * US - jitter..500 * US + jitter).contains(&(pair[1] - pair[0])),
                "{pair:?}"
            );
        }
        // Before the switch, only stop pulses.
        assert!(b
            .pulses()
            .iter()
            .all(|p| p.1 > 1900 * MS || p.2 < 125_100_000));
    }
}

#[test]
fn silence_and_switch_off() {
    let Some(file) = file(MOTORS) else { return };
    let mut b = start(
        &file,
        Config {
            pace: 0.,
            ..Config::default()
        },
    );
    // The frames end at 3 s: descent, then cut.
    b.run(7000 * MS, |_| false).unwrap();
    assert_eq!(b.status().unwrap().link, "silent");
    assert!(b.resets.is_empty());
    assert!(after(&b, 6900 * MS).iter().all(|p| p.2 < 125_100_000));
    let mut b = start(
        &file,
        Config {
            pace: 0.,
            ..Config::default()
        },
    );
    // Between two frames.
    b.run(2895 * MS, |_| false).unwrap();
    b.chip_mut().radio.radio.clear();
    fly(&mut b, 2900, 3400, 1500, OFF);
    b.run(3400 * MS, |_| false).unwrap();
    assert_ne!(b.status().unwrap().arm, "armed");
    let turning = after(&b, 2900 * MS);
    let last = turning
        .iter()
        .filter(|p| p.2 > 125_100_000)
        .map(|p| p.1)
        .max()
        .unwrap();
    assert!(last < 2920 * MS, "{last}");
}

/// After a stop of the program all pads fall at once and stay low.
fn stop(file: &[u8], what: &str, pace: f64, act: impl Fn(&mut Board)) {
    let mut armed = start(
        file,
        Config {
            pace,
            ..Config::default()
        },
    );
    armed.run(2499 * MS, |_| false).unwrap();
    let mut worst = 0;
    for i in 0..24 {
        let at = 2500 * MS + i * 21 * US;
        let mut b = armed.clone();
        b.run(at, |_| false).unwrap();
        act(&mut b);
        b.run(at + 40 * MS, |_| false).unwrap();
        let end = b.resets.first().copied().expect("no watchdog");
        assert!(end < at + 15 * MS, "{what}: {end}");
        let pulses = after(&b, at - MS);
        worst = worst.max(pulses.iter().map(|p| p.2).max().unwrap());
        // Then stop pulses at most.
        let turning = pulses.iter().filter(|p| p.2 > 125_100_000);
        assert!(turning.map(|p| p.1).max().unwrap() < at + 4 * MS, "{what}");
        assert!(after(&b, end).is_empty());
        for &(date, pad, drive) in b.chip().pads.iter().filter(|p| p.0 > at && p.0 < end) {
            assert!(
                matches!(drive, Drive::Low | Drive::High),
                "{what}: {} {drive:?} at {date}",
                PADS[pad].0
            );
        }
        if what == "processor" {
            assert!(after(&b, at + MS).is_empty(), "{:?}", after(&b, at + MS));
            assert_eq!(b.stops()[0].1, what, "step {i}");
        }
    }
    assert!(worst <= 251 * US, "{what}: {worst}");
}

#[test]
fn pads_after_a_stop() {
    let Some(file) = file(MOTORS) else { return };
    for pace in BOUNDS {
        for name in ["Slow8slow_ref", "Board3fly", "TIM3_IRQ"] {
            stop(&file, "processor", pace, |b| b.trap(name).unwrap());
        }
        stop(&file, "sensor", pace, |b| b.chip_mut().sensor.silent = true);
    }
}

/// README of the board: the last pulse grows by the time of the clock monitor and 6 to 12 µs.
#[test]
fn pads_after_the_crystal_stops() {
    let Some(file) = file(MOTORS) else { return };
    for pace in BOUNDS {
        let mut armed = start(
            &file,
            Config {
                pace,
                ..Config::default()
            },
        );
        armed.run(2499 * MS, |_| false).unwrap();
        let mut worst = 0;
        for i in 0..90 {
            let (at, monitor) = (
                2500 * MS + i * 7 * US,
                [US, 10 * US, 100 * US][i as usize % 3],
            );
            let mut b = armed.clone();
            let clocks = &mut b.chip_mut().clocks;
            clocks.crystal.stop = at;
            clocks.monitor = monitor;
            clocks.coast_hz = [8e6, 40e6, 72e6][i as usize / 3 % 3];
            b.chip_mut().dirty = true;
            b.run(at + 20 * MS, |_| false).unwrap();
            assert_eq!(b.stops()[0].1, "crystal-stopped", "{:?}", b.lines().last());
            let end = after(&b, at - MS).iter().map(|p| p.1 + p.2).max().unwrap();
            worst = worst.max(end.saturating_sub(at + monitor));
        }
        println!(
            "pace {pace}: pads low {:.1} us after the alarm at most",
            worst as f64 / 1e6
        );
        assert!(worst < 15 * US, "{worst}");
    }
}
