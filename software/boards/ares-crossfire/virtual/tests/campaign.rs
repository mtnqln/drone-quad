//! Long: random boards with random short accidents. Each case is given by its number.
mod common;
use common::*;
use virtual_board::{sensor::*, *};

#[test]
#[ignore = "long campaign: cargo test --release -p virtual --test campaign -- --ignored"]
fn random_boards_start_and_survive() {
    let Some(file) = file(QUIET) else { return };
    let count = std::env::var("CASES").map_or(400, |n| n.parse().unwrap());
    let next = std::sync::atomic::AtomicU64::new(0);
    std::thread::scope(|scope| {
        for _ in 0..4 {
            scope.spawn(|| loop {
                let case = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                if case >= count {
                    return;
                }
                one(&file, case);
            });
        }
    });
    println!("{count} boards");
}

fn one(file: &[u8], case: u64) {
    let mut state = case.wrapping_mul(0x9e37_79b9_7f4a_7c15) + 1;
    let mut random = |low: f64, high: f64| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        low + (high - low) * (state >> 11) as f64 / (1u64 << 53) as f64
    };
    let mega = if random(0., 1.) < 0.7 { 8e6 } else { 12e6 };
    let model = if random(0., 1.) < 0.6 {
        Model::Mpu6050
    } else {
        Model::Mpu6500
    };
    let mut config = Config {
        crystal: Crystal {
            hz: Some(mega * random(0.9999, 1.0001)),
            start: (random(0.5, 10.) * MS as f64) as Ps,
            stop: NEVER,
        },
        hsi_hz: 8e6 * random(0.975, 1.025),
        lsi_hz: random(30e3, 60e3),
        sensor: SensorConfig {
            model: Some(model),
            start: (random(0., 100.) * MS as f64) as Ps,
            reset: (random(1., 100.) * MS as f64) as Ps,
            speed: random(0.95, 1.05),
            ..SensorConfig::default()
        },
        pace: random(0., 1.),
        count_sleep: random(0., 1.) < 0.5,
        late_unmask: random(0., 5.) as u32,
        clocks_after_nack: case % 2 == 1,
        ..Config::default()
    };
    if let Ok(pace) = std::env::var("PACE") {
        config.pace = pace.parse().unwrap(); // the other values stay the same
    }
    let mut b = Board::new(file, config.clone()).unwrap();
    b.run(480 * MS, |_| false).unwrap();
    let what = format!("case {case}, {:?} {}", config.sensor.model, config.pace);
    assert!(b.resets.is_empty(), "{what}: {:?}", b.resets);
    let mut long = false;
    for i in 0..4 {
        let at = 500 * MS + i * 60 * MS + (random(0., 1000.) * US as f64) as Ps;
        // Up to 1 ms: repaired. Longer: perhaps the watchdog, then a new start.
        let time = if random(0., 1.) < 0.8 {
            random(1., 1000.)
        } else {
            random(1000., 30_000.)
        };
        let end = at + (time * US as f64) as Ps;
        long |= time > 1000.;
        use Accident::*;
        let kind = [SdaLow, SclLow, SensorSilent][random(0., 3.) as usize];
        b.chip_mut().plan(at, kind(true));
        b.chip_mut().plan(end, kind(false));
    }
    b.run(1500 * MS, |_| false).unwrap();
    assert!(long || b.resets.is_empty(), "{what}: {:?}", b.resets);
    let s = b.status().unwrap();
    assert_eq!(
        (s.stage.as_str(), s.who),
        ("run", [0x68, 0x70][usize::from(model == Model::Mpu6500)]),
        "{what}: {s:?}"
    );
    clean(&b);
    pads_low(&b);
}
