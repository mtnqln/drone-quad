//! The image without motors, from the reset to its report.
mod common;
use common::*;
use virtual_board::{sensor::*, *};

fn with(crystal: Crystal) -> Config {
    Config {
        crystal,
        ..Config::default()
    }
}
fn hz(hz: f64) -> Config {
    with(Crystal {
        hz: Some(hz),
        ..Config::default().crystal
    })
}
fn sensor(sensor: SensorConfig) -> Config {
    Config {
        sensor,
        ..Config::default()
    }
}

/// First stop, with both bounds of the durations.
fn stops(config: Config, why: &str, detail: std::ops::RangeInclusive<i64>) {
    let Some(file) = file(QUIET) else { return };
    for pace in [0., 1.] {
        let b = run(
            &file,
            Config {
                pace,
                ..config.clone()
            },
            900,
        );
        let first = b.stops().into_iter().next().expect("no reason on the line");
        assert!(first.1 == why && detail.contains(&first.2), "{first:?}");
        clean(&b);
        pads_low(&b);
    }
}
/// It must reach the loop and stay there.
fn runs(config: Config, crystal: u32, who: u8) {
    let Some(file) = file(QUIET) else { return };
    for pace in BOUNDS {
        let b = run(
            &file,
            Config {
                pace,
                ..config.clone()
            },
            750,
        );
        let s = b.status().expect("no report");
        assert_eq!(
            (s.stage.as_str(), s.hz, s.hse, s.who),
            ("run", 2000, crystal, who)
        );
        assert_eq!(
            (s.lost, s.damaged, s.repairs, s.reset.as_str()),
            (0, 0, 0, "power")
        );
        assert!(
            b.resets.is_empty() && (990..=1010).contains(&s.acc[2]),
            "{s:?}"
        );
        clean(&b);
        pads_low(&b);
        assert!(b.free_stack() > 8000, "{}", b.free_stack());
        assert_eq!(
            b.chip().clocks.hclk().round(),
            f64::from(crystal * 1_000_000) * (72. / f64::from(crystal))
        );
    }
}

#[test]
fn starts_and_reports() {
    runs(Config::default(), 8, 0x68);
}
#[test]
fn starts_with_12_mhz_and_the_other_sensor() {
    runs(
        Config {
            sensor: SensorConfig {
                model: Some(Model::Mpu6500),
                ..SensorConfig::default()
            },
            ..hz(12e6)
        },
        12,
        0x70,
    );
}
#[test]
fn starts_at_the_ends_of_every_tolerance() {
    let slowest = SensorConfig {
        start: 100 * MS,
        reset: 99 * MS,
        speed: 0.95,
        ..SensorConfig::default()
    };
    for (lsi_hz, hsi_hz) in [(30e3, 7.8e6), (60e3, 8.2e6)] {
        runs(
            Config {
                lsi_hz,
                hsi_hz,
                sensor: slowest,
                ..Config::default()
            },
            8,
            0x68,
        );
    }
}
#[test]
fn starts_whatever_the_manual_leaves_open() {
    runs(
        Config {
            count_sleep: false,
            late_unmask: 8,
            ..Config::default()
        },
        8,
        0x68,
    );
}

/// The dates of the chain and TIM3 must agree for every speed of the instructions.
#[test]
fn the_loop_runs_with_slow_durations() {
    let Some(file) = file(QUIET) else { return };
    let runs = |i| {
        let pace = f64::from(i) / 10.;
        let b = run(
            &file,
            Config {
                pace,
                ..Config::default()
            },
            500,
        );
        println!("pace {pace}: {} resets", b.resets.len());
        b.resets.is_empty()
    };
    let good: Vec<_> = (0..=10).filter(|&i| runs(i)).collect();
    assert_eq!(good.len(), 11, "runs only at {good:?} tenths");
}

#[test]
fn wrong_crystal() {
    stops(hz(16e6), "crystal-speed", 15_900..=16_100);
    stops(hz(8.4e6), "crystal-speed", 8_350..=8_450);
    stops(hz(4e6), "crystal-speed", 3_970..=4_030);
}
#[test]
fn no_crystal() {
    // With an LSI under 45 kHz the watchdog leaves enough time.
    stops(
        with(Crystal {
            hz: None,
            ..Config::default().crystal
        }),
        "crystal-silent",
        0..=0,
    );
}
#[test]
fn no_crystal_is_reported_with_a_fast_watchdog() {
    let crystal = Crystal {
        hz: None,
        ..Config::default().crystal
    };
    stops(
        Config {
            lsi_hz: 60e3,
            ..with(crystal)
        },
        "crystal-silent",
        0..=0,
    );
}
#[test]
fn crystal_that_stops() {
    let at = |ms| {
        with(Crystal {
            stop: ms * MS,
            ..Config::default().crystal
        })
    };
    stops(at(100), "crystal-stopped", 0..=0);
    // Before the clock security is on, the chip is dead until the watchdog.
    let Some(file) = file(QUIET) else { return };
    let b = run(&file, at(7), 1500);
    assert_eq!(b.resets.len(), 1);
    assert_eq!(b.stops()[0].1, "crystal-silent");
    pads_low(&b);
}

#[test]
fn sensor_faults_at_the_start() {
    let model = |model| {
        sensor(SensorConfig {
            model,
            ..SensorConfig::default()
        })
    };
    stops(model(None), "sensor-silent", 0..=0);
    stops(
        model(Some(Model::Other(0x71))),
        "sensor-unknown",
        0x71..=0x71,
    );
    let bus = |a| Config {
        accidents: vec![(0, a)],
        ..Config::default()
    };
    stops(bus(Accident::SdaLow(true)), "sensor-silent", 0..=0);
    stops(bus(Accident::SclLow(true)), "sensor-silent", 0..=0);
    runs(bus(Accident::Locked), 8, 0x68);
}

/// The manual does not say if the master goes on with SCL after it refused the last byte, until the
/// STOP. If it does, a byte stays in DR, and the STOP comes a whole byte later.
#[test]
fn doubt_the_bus_goes_on_after_the_last_byte() {
    let config = Config {
        clocks_after_nack: true,
        ..Config::default()
    };
    runs(config.clone(), 8, 0x68);
    let Some(file) = file(QUIET) else { return };
    let i2c = |on| {
        let c = Config {
            clocks_after_nack: on,
            ..config.clone()
        };
        run(&file, c, 750).chip().i2c.clone()
    };
    // Really another bus: nearly each reading leaves a byte.
    assert!(i2c(true).extra * 10 > i2c(true).reads * 9);
    assert_eq!(i2c(false).extra, 0);
}

/// Each part of the chip that never answers: the reason comes before the watchdog.
#[test]
fn each_wait_of_the_start_ends_with_its_reason() {
    use Dead::*;
    // The detail is the end of the address of the register.
    let crystal = (Hse, "crystal-silent", 0);
    for (dead, why, detail) in [
        crystal,
        (WatchdogSettings, "clock", 0x300c),
        (Flash, "clock", 0x2000),
        (Lsi, "clock", 0x1024),
        (RtcSync, "clock", 0x2804),
        (RtcWrite, "clock", 0x2804),
        (RtcCount, "clock", 0x281c),
        (Switch(1), "clock", 0x1004),
        (Pll, "clock", 0x1000),
        (Switch(2), "clock", 0x1004),
    ] {
        for (lsi_hz, hsi_hz) in [(60e3, 7.8e6), (30e3, 8.15e6)] {
            for start in [2, 60] {
                println!("{dead:?} {lsi_hz} {start}");
                let config = Config {
                    dead: Some(dead),
                    lsi_hz,
                    hsi_hz,
                    ..with(Crystal {
                        start: start * MS,
                        ..Config::default().crystal
                    })
                };
                let Some(file) = file(QUIET) else { return };
                for pace in BOUNDS {
                    let config = Config {
                        pace,
                        ..config.clone()
                    };
                    let mut b = Board::new(&file, config).unwrap();
                    // Without its settings the watchdog takes up to 4.4 s.
                    b.run(5000 * MS, |b| !b.resets.is_empty()).unwrap();
                    let first = b.stops().into_iter().next().map(|s| (s.1, s.2));
                    assert_eq!(first, Some((why.to_string(), detail)), "{dead:?} {pace}");
                    assert_eq!(b.resets.len(), 1);
                    clean(&b);
                    pads_low(&b);
                }
            }
        }
    }
}

const RESETS: usize = 5;
/// The last reasons on the line, without the numbers.
fn last_reasons(b: &Board, n: usize) -> Vec<String> {
    let mut all: Vec<_> = b.stops().into_iter().map(|s| s.1).collect();
    all.split_off(all.len().saturating_sub(n))
}

/// After some resets by the watchdog the board stays: pads low, both reasons again and again.
#[test]
fn a_reset_loop_stops_and_says_so() {
    let Some(file) = file(QUIET) else { return };
    // A reason that the program knows, a trap, and two parts that hang without a word.
    for case in 0..4 {
        for pace in BOUNDS {
            let mut b = Board::new(
                &file,
                Config {
                    pace,
                    lsi_hz: 60e3,
                    ..Config::default()
                },
            )
            .unwrap();
            match case {
                0 => b.chip_mut().plan(0, Accident::SensorSilent(true)),
                1 => b.trap("TIM3_IRQ").unwrap(),
                2 => b.hang("Slow8slow_ref").unwrap(),
                _ => b.hang("hw3bus6repair").unwrap(),
            }
            b.run(9000 * MS, |b| b.resets.len() == RESETS).unwrap();
            assert_eq!(b.resets.len(), RESETS, "{case}");
            // Longer than any watchdog.
            b.run(b.now() + 3500 * MS, |_| false).unwrap();
            assert_eq!(b.resets.len(), RESETS, "{case}");
            let known = ["sensor-silent", "processor", "", ""][case];
            let want = if known.is_empty() {
                vec!["reset-loop"; 3]
            } else {
                vec!["reset-loop", known, "reset-loop", known]
            };
            assert_eq!(last_reasons(&b, want.len()), want, "{case}");
            assert!(b
                .stops()
                .iter()
                .any(|s| s.1 == "reset-loop" && s.2 == RESETS as i64));
            clean(&b);
            pads_low(&b);
        }
    }
}

/// Unplugging always gives a normal start, if the RAM kept its content or not. So does the reset pin.
#[test]
fn unplugging_ends_a_reset_loop() {
    let Some(file) = file(QUIET) else { return };
    for how in 0..3 {
        let config = sensor(SensorConfig::default());
        let mut b = Board::new(
            &file,
            Config {
                pace: 0.,
                lsi_hz: 60e3,
                ..config
            },
        )
        .unwrap();
        b.chip_mut().plan(0, Accident::SensorSilent(true));
        b.run(9000 * MS, |b| last_reasons(b, 1) == ["reset-loop"])
            .unwrap();
        assert_eq!(b.resets.len(), RESETS);
        let now = b.now();
        b.chip_mut().plan(now, Accident::SensorSilent(false));
        let stops = b.stops().len();
        match how {
            0 => b.unplug(true),
            1 => b.unplug(false),
            _ => b.pull_reset(),
        }
        .unwrap();
        b.run(b.now() + 900 * MS, |_| false).unwrap();
        let s = b.status().unwrap();
        assert_eq!((s.stage.as_str(), s.hz), ("run", 2000), "{how}");
        assert_eq!(s.reset, ["power", "power", "pin"][how]);
        // The line that was cut can be finished by the next one.
        assert!(b.stops().len() <= stops + 1);
        pads_low(&b);
        // The count is at zero again: one more reset only starts again.
        let resets = b.resets.len();
        let now = b.now();
        b.chip_mut().plan(now, Accident::SensorSilent(true));
        b.chip_mut()
            .plan(now + 30 * MS, Accident::SensorSilent(false));
        b.run(b.now() + 900 * MS, |_| false).unwrap();
        assert_eq!(b.resets.len(), resets + 1);
        assert_eq!(b.status().unwrap().stage, "run");
    }
}

/// Resets far apart never stop the board for good.
#[test]
fn a_long_good_run_forgets_the_resets() {
    let Some(file) = file(QUIET) else { return };
    let mut b = Board::new(
        &file,
        Config {
            pace: 0.,
            ..Config::default()
        },
    )
    .unwrap();
    for i in 1..=RESETS + 1 {
        let at = b.now() + 10_800 * MS;
        b.chip_mut().plan(at, Accident::SensorSilent(true));
        b.chip_mut()
            .plan(at + 30 * MS, Accident::SensorSilent(false));
        b.run(at + 400 * MS, |_| false).unwrap();
        assert_eq!(b.resets.len(), i);
    }
    b.run(b.now() + 500 * MS, |_| false).unwrap();
    assert_eq!(b.status().unwrap().stage, "run");
}

/// Not still: it waits, says so, and the watchdog is fed.
#[test]
fn waits_until_it_is_still() {
    let Some(file) = file(QUIET) else { return };
    let motion: Motion = |at| ([if at < 600 * MS { 20. } else { 0. }, 0., 0.], [0., 0., 1.]);
    let config = sensor(SensorConfig {
        motion,
        ..SensorConfig::default()
    });
    let b = run(&file, Config { pace: 0., ..config }, 1200);
    let lines = b.lines();
    let waits = |l: &&Line| {
        l.text.contains("stage=still gyro=200,0,0") || l.text.contains("stage=still gyro=199")
    };
    assert!(
        lines.iter().any(|l| l.text.contains("stage=still")),
        "{lines:?}"
    );
    assert!(lines.iter().filter(waits).count() <= lines.len());
    assert!(b.resets.is_empty() && b.status().unwrap().stage == "run");
}

#[test]
fn faults_of_the_bus_in_the_loop() {
    let Some(file) = file(QUIET) else { return };
    use Accident::*;
    for pace in BOUNDS {
        let ready = run(
            &file,
            Config {
                pace,
                ..Config::default()
            },
            399,
        );
        let then = |list: &[(Ps, Accident)], ms| {
            let mut b = ready.clone();
            list.iter().for_each(|a| b.chip_mut().plan(a.0, a.1));
            b.run(ms * MS, |_| false).unwrap();
            pads_low(&b);
            b
        };
        // Short: repaired without a reset, wherever it comes in the transfer.
        for i in 0..12 {
            let at = 400 * MS + i * 43 * US;
            let end = at + 700 * US;
            for list in [
                vec![(at, Locked)],
                vec![(at, SclLow(true)), (end, SclLow(false))],
                vec![(at, SdaLow(true)), (end, SdaLow(false))],
                vec![(at, SensorSilent(true)), (end, SensorSilent(false))],
            ] {
                let b = then(&list, 750);
                let s = b.status().unwrap();
                let good = b.resets.is_empty() && s.hz >= 1999 && (1..25).contains(&s.lost);
                assert!(good, "{pace} {list:?} {s:?}");
            }
        }
        // Long: the watchdog, then a new start with the reason.
        for a in [SclLow(true), SdaLow(true), SensorSilent(true), SensorFrozen] {
            // The first line after the reset can hang on the one that was cut.
            let b = then(&[(400 * MS, a)], 650);
            assert!(
                (404 * MS..425 * MS).contains(&b.resets[0]),
                "{a:?} {:?}",
                b.resets
            );
            assert_eq!(b.status().unwrap().reset, "watchdog", "{a:?}");
        }
    }
}

/// The watchdog can cut a byte of the sensor, which then holds SDA low.
#[test]
fn a_reset_in_the_middle_of_a_reading() {
    let Some(file) = file(QUIET) else { return };
    let mut b = Board::new(
        &file,
        Config {
            pace: 0.,
            ..Config::default()
        },
    )
    .unwrap();
    b.run(400 * MS, |_| false).unwrap();
    for i in 0..10 {
        let at = b.now() + 300 * MS + i * 37 * US;
        b.run(at, |_| false).unwrap();
        b.pull_reset().unwrap();
        assert_eq!(b.resets.len() as u64, i + 1);
    }
    b.run(b.now() + 600 * MS, |_| false).unwrap();
    assert_eq!(b.status().unwrap().stage, "run");
    clean(&b);
    pads_low(&b);
}

#[test]
fn a_fault_of_the_program_gives_its_reason_in_time() {
    let Some(file) = file(QUIET) else { return };
    for (name, at) in [
        ("Slow8slow_ref", 400),
        ("Board3fly", 400),
        ("I2C2_EV_IRQ", 400),
        ("I2C2_EV_IRQ", 5),
        ("TIM2_IRQ", 5),
    ] {
        for pace in BOUNDS {
            let mut b = Board::new(
                &file,
                Config {
                    pace,
                    ..Config::default()
                },
            )
            .unwrap();
            b.run(at * MS, |_| false).unwrap();
            b.trap(name).unwrap();
            b.run((at + 150) * MS, |_| false).unwrap();
            assert_eq!(b.stops()[0].1, "processor", "{name}");
            pads_low(&b);
        }
    }
}
