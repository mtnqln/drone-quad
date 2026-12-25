use diagnostic::{analyze_log, render};
use flight_log::{Record, Writer};
use std::f64::consts::TAU;
use std::fs;
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};

fn write_records(records: &[Record]) -> Vec<u8> {
    let mut writer = Writer::<4>::new(1);
    let mut out = Vec::new();
    for record in records {
        assert!(writer.push(record));
        while let Some(block) = writer.ready() {
            out.extend_from_slice(block);
            writer.release();
        }
    }
    writer.flush();
    while let Some(block) = writer.ready() {
        out.extend_from_slice(block);
        writer.release();
    }
    out
}

fn build_log(fs: u32, seconds: f64, mut gyro: impl FnMut(usize, f64) -> [f32; 3]) -> Vec<u8> {
    let count = (f64::from(fs) * seconds).round() as usize;
    let mut records = Vec::with_capacity(count);
    for i in 0..count {
        let t = i as f64 / f64::from(fs);
        let date_us = (t * 1_000_000.0).round() as u32;
        records.push(Record {
            date_us,
            gyro: gyro(i, t),
            accel: [0.0, 0.0, 9.81],
            angles: [0.0; 3],
            axes: [0.0; 3],
            throttle: 0.5,
            motors: [0.31, 0.32, 0.30, 0.31],
            mode: 1,
            battery: 2100,
            load: 0.2,
            dropped: 0,
        });
    }
    write_records(&records)
}

fn small_noise(i: usize) -> f32 {
    let mut x = (i as u32)
        .wrapping_mul(747_796_405)
        .wrapping_add(2_891_336_453);
    x ^= x >> 16;
    ((x & 0xFFFF) as f32 / 32768.0 - 1.0) * 0.002
}

fn clean_gyro(t: f64, noise: f32) -> [f32; 3] {
    let phase = TAU * 68.0 * t;
    let slow_roll = 0.03 * (TAU * 0.4 * t).sin();
    [
        (slow_roll + 0.15 * phase.sin()) as f32 + noise,
        (0.15 * 0.85 * (phase + 0.7).sin()) as f32 + noise,
        (0.15 * 0.35 * (phase + 1.4).sin()) as f32 + noise,
    ]
}

fn clean_log() -> Vec<u8> {
    build_log(400, 4.0, |i, t| clean_gyro(t, small_noise(i)))
}

fn bad_motor_log() -> Vec<u8> {
    build_log(1000, 3.0, |i, t| {
        let mut g = [
            clean_gyro(t, small_noise(i))[0],
            clean_gyro(t, small_noise(i + 7))[1],
            clean_gyro(t, small_noise(i + 13))[2],
        ];
        let tone = (0.80 * (TAU * 150.0 * t).sin()) as f32;
        let harmonic = (0.25 * (TAU * 300.0 * t + 0.4).sin()) as f32;
        g[0] += tone + harmonic;
        g[1] += 0.55 * tone + 0.5 * harmonic;
        g
    })
}

fn frame_resonance_log() -> Vec<u8> {
    build_log(400, 4.0, |i, t| {
        let noise = small_noise(i);
        let strong = (0.90 * (TAU * 68.0 * t).sin()) as f32;
        let slow = (0.03 * (TAU * 0.4 * t).sin()) as f32;
        [
            strong + slow + noise,
            0.85 * strong + noise,
            0.35 * strong + noise,
        ]
    })
}

#[test]
fn clean_flight_has_no_false_alarm() {
    let report = analyze_log(&clean_log());
    assert_eq!(report.flights.len(), 1);
    let fl = &report.flights[0];
    assert!(fl.not_enough.is_none());
    assert!(
        fl.problems.is_empty(),
        "unexpected problem: {:?}",
        fl.problems
    );
    assert!(fl.peaks.iter().any(|p| (p.frequency_hz - 68.0).abs() < 1.0));
    let text = render(&report);
    assert!(
        text.contains("no significant vibration problem found"),
        "{text}"
    );
    assert!(!text.contains("Vibration problem"), "{text}");
    assert!(text.contains("not enough data"), "{text}");
    assert!(text.contains("cannot name one motor"), "{text}");
}

#[test]
fn one_bad_motor_is_found_with_harmonic_and_checks() {
    let report = analyze_log(&bad_motor_log());
    let fl = &report.flights[0];
    assert_eq!(fl.problems.len(), 1, "{:?}", fl.problems);
    let p = &fl.problems[0];
    assert!((p.frequency_hz - 150.0).abs() < 2.0, "{}", p.frequency_hz);
    assert!(p.amplitude > 0.6, "{}", p.amplitude);
    assert!(
        p.harmonic,
        "2x harmonic at 300 Hz should be seen: {:?}",
        fl.peaks
    );
    let text = render(&report);
    assert!(text.contains("Vibration problem"), "{text}");
    assert!(text.contains("150.0 Hz"), "{text}");
    assert!(text.contains("2x harmonic"), "{text}");
    assert!(text.contains("propeller"), "{text}");
    assert!(text.contains("screw"), "{text}");
    assert!(text.contains("bearing"), "{text}");
    assert!(text.contains("loose"), "{text}");
    assert!(text.contains("not enough data"), "{text}");
    assert!(text.contains("cannot say which motor"), "{text}");
}

#[test]
fn frame_resonance_is_found_without_harmonic() {
    let report = analyze_log(&frame_resonance_log());
    let fl = &report.flights[0];
    assert_eq!(fl.problems.len(), 1, "{:?}", fl.problems);
    let p = &fl.problems[0];
    assert!((p.frequency_hz - 68.0).abs() < 1.0, "{}", p.frequency_hz);
    assert!(!p.harmonic, "{:?}", fl.peaks);
    let text = render(&report);
    assert!(text.contains("Vibration problem"), "{text}");
    assert!(text.contains("frame resonance"), "{text}");
    assert!(text.contains("loose frame"), "{text}");
    assert!(text.contains("propeller"), "{text}");
    assert!(text.contains("bearing"), "{text}");
}

#[test]
fn truncated_file_still_uses_good_blocks_and_reports_skipped_bytes() {
    let full = bad_motor_log();
    let cut = &full[..full.len() - 100];
    let report = analyze_log(cut);
    assert!(report.skipped_bytes > 0);
    assert!(report.good_blocks > 0);
    let fl = &report.flights[0];
    assert_eq!(fl.problems.len(), 1, "{:?}", fl.problems);
    assert!((fl.problems[0].frequency_hz - 150.0).abs() < 2.0);
    let text = render(&report);
    assert!(text.contains("damaged/truncated data skipped"), "{text}");
    assert!(text.contains("150.0 Hz"), "{text}");
}

#[test]
fn tiny_truncated_file_says_not_enough_data() {
    let full = bad_motor_log();
    let report = analyze_log(&full[..50]);
    assert_eq!(report.good_blocks, 0);
    assert!(report.skipped_bytes > 0);
    let text = render(&report);
    assert!(text.contains("not enough data"), "{text}");
    assert!(!text.contains("Vibration problem"), "{text}");
}

#[test]
fn damaged_file_skips_bad_blocks_and_garbage() {
    let full = bad_motor_log();
    let mut damaged = vec![0xAA; 77];
    let mut bytes = full.clone();
    for b in &mut bytes[3 * 256..4 * 256] {
        *b = 0x55;
    }
    damaged.extend_from_slice(&bytes);
    damaged.extend_from_slice(&[0xFF; 41]);
    let report = analyze_log(&damaged);
    assert!(report.skipped_bytes >= 256 + 77 + 41);
    assert!(report.gaps >= 1);
    assert_eq!(report.flights.len(), 1);
    let fl = &report.flights[0];
    assert_eq!(fl.problems.len(), 1, "{:?}", fl.problems);
    assert!((fl.problems[0].frequency_hz - 150.0).abs() < 2.0);
    let text = render(&report);
    assert!(text.contains("damaged/truncated data skipped"), "{text}");
    assert!(text.contains("150.0 Hz"), "{text}");
}

#[test]
fn random_bytes_and_short_logs_never_panic() {
    let mut random = Vec::new();
    let mut x = 42_u32;
    for _ in 0..500 {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        random.push(x as u8);
    }
    let report = analyze_log(&random);
    assert_eq!(report.good_blocks, 0);
    assert!(render(&report).contains("not enough data"));

    let short = write_records(
        &(0..10)
            .map(|i| Record {
                date_us: i * 2500,
                gyro: [0.1, 0.0, 0.0],
                accel: [0.0, 0.0, 9.81],
                angles: [0.0; 3],
                axes: [0.0; 3],
                throttle: 0.5,
                motors: [0.3; 4],
                mode: 1,
                battery: 2100,
                load: 0.2,
                dropped: 0,
            })
            .collect::<Vec<_>>(),
    );
    let report = analyze_log(&short);
    assert_eq!(report.flights.len(), 1);
    assert!(report.flights[0].not_enough.is_some());
    let text = render(&report);
    assert!(text.contains("not enough data"));
    assert!(!text.contains("Vibration problem"));
}

#[test]
fn command_line_prints_report() {
    static NEXT: AtomicUsize = AtomicUsize::new(0);
    let dir = std::env::temp_dir().join(format!(
        "diagnostic-test-{}-{}",
        std::process::id(),
        NEXT.fetch_add(1, Ordering::Relaxed)
    ));
    fs::create_dir_all(&dir).unwrap();
    let path: PathBuf = dir.join("bad.bin");
    fs::write(&path, bad_motor_log()).unwrap();
    let output = Command::new(env!("CARGO_BIN_EXE_diagnostic"))
        .arg(&path)
        .output()
        .unwrap();
    let _ = fs::remove_dir_all(&dir);
    assert!(output.status.success());
    let text = String::from_utf8(output.stdout).unwrap();
    assert!(text.contains("Flight 1:"), "{text}");
    assert!(text.contains("Vibration problem"), "{text}");
    assert!(text.contains("150.0 Hz"), "{text}");
}

/// The board logs at 200 Hz: a 150 Hz motor vibration appears at 50 Hz.
#[test]
fn slow_log_never_names_a_folded_frequency_as_the_real_one() {
    let log = build_log(200, 10.0, |i, t| {
        let mut g = clean_gyro(t, small_noise(i));
        g[0] += (0.8 * (TAU * 150.0 * t).sin()) as f32;
        g
    });
    let text = render(&analyze_log(&log));
    assert!(text.contains("Vibration problem"), "{text}");
    assert!(text.contains("could also be 150 Hz"), "{text}");
    assert!(!text.contains("harmonic"), "{text}");
}

/// The motor speed changes in flight: the tone slides from 60 to 90 Hz in one minute.
#[test]
fn sliding_or_short_vibration_is_found() {
    let slide = build_log(200, 60.0, |i, t| {
        let mut g = clean_gyro(t, small_noise(i));
        g[0] += (0.8 * (TAU * (60.0 * t + 0.25 * t * t)).sin()) as f32;
        g
    });
    let short = build_log(200, 60.0, |i, t| {
        let mut g = clean_gyro(t, small_noise(i));
        if t > 55.0 {
            g[0] += (0.8 * (TAU * 80.0 * t).sin()) as f32;
        }
        g
    });
    for log in [slide, short] {
        let text = render(&analyze_log(&log));
        assert!(text.contains("Vibration problem"), "{text}");
    }
}

/// Fast stick moves are not vibrations: 4 rad/s, changed every 0.4 s, 30 ms to follow.
#[test]
fn fast_stick_moves_give_no_alarm() {
    let mut rate = 0.0;
    let log = build_log(200, 30.0, |i, t| {
        let target = if ((t / 0.4) as usize).is_multiple_of(2) {
            4.0
        } else {
            -4.0
        };
        rate += (target - rate) * (0.005 / 0.030);
        let mut g = clean_gyro(t, small_noise(i));
        g[0] += rate as f32;
        g
    });
    let text = render(&analyze_log(&log));
    assert!(!text.contains("Vibration problem"), "{text}");
}
