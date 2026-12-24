use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::atomic::{AtomicUsize, Ordering};

use flight_log::{
    Event, Reader, Record, Writer, BLOCK_BYTES, HEADER_BYTES, MAGIC, RECORDS_PER_BLOCK,
    RECORD_BYTES,
};

const EXPECTED_HEADER: &str = "flight,block,date_us,gyro_x,gyro_y,gyro_z,accel_x,accel_y,accel_z,\
roll,pitch,yaw,pilot_roll,pilot_pitch,pilot_yaw_rate,pilot_throttle,\
motor_1,motor_2,motor_3,motor_4,mode,battery_raw,load,dropped";

struct TempDir(PathBuf);

impl TempDir {
    fn new(name: &str) -> Self {
        static NEXT: AtomicUsize = AtomicUsize::new(0);
        let id = NEXT.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "flight-log-test-{}-{}-{name}",
            std::process::id(),
            id
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }

    fn path(&self, name: &str) -> PathBuf {
        self.0.join(name)
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn run_tool(args: &[&Path]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_flight-log"))
        .args(args)
        .output()
        .expect("failed to run flight-log binary")
}

fn write_flight(flight: u16, records: &[Record]) -> Vec<u8> {
    let mut writer = Writer::<2>::new(flight);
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

/// Builds a block that looks valid except for its version byte (CRC is valid for v1 layout).
fn unknown_version_block(version: u8, flight: u16, number: u32) -> [u8; BLOCK_BYTES] {
    let mut block = [0u8; BLOCK_BYTES];
    block[..4].copy_from_slice(&MAGIC);
    block[4] = version;
    block[5] = 1;
    block[6..8].copy_from_slice(&flight.to_le_bytes());
    block[8..12].copy_from_slice(&number.to_le_bytes());
    // Compute standard zlib CRC-32 over body then header[..12], matching the v1 format.
    let crc = crc32_zlib(&block[HEADER_BYTES..], &block[..12]);
    block[12..16].copy_from_slice(&crc.to_le_bytes());
    block
}

fn crc32_zlib(first: &[u8], second: &[u8]) -> u32 {
    let mut crc = u32::MAX;
    for &byte in first.iter().chain(second.iter()) {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            crc = if crc & 1 == 1 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

fn sample_record(date_us: u32) -> Record {
    Record {
        date_us,
        gyro: [0.123, -1.456, 2.789],
        accel: [0.5, -0.25, 9.81],
        angles: [0.1, -0.2, 1.5],
        axes: [0.05, -0.05, 0.3],
        throttle: 0.52,
        motors: [0.4, 0.45, 0.5, 0.55],
        mode: 1,
        battery: 2100,
        load: 0.31,
        dropped: 0,
    }
}

fn assert_f32_bits(actual: f32, expected: f32, field: &str) {
    if expected.is_nan() {
        assert!(actual.is_nan(), "{field}: expected NaN, got {actual}");
    } else {
        assert_eq!(
            actual.to_bits(),
            expected.to_bits(),
            "{field}: expected {expected} ({:#010x}), got {actual} ({:#010x})",
            expected.to_bits(),
            actual.to_bits()
        );
    }
}

/// Checks every CSV row against every record decoded by `flight_log::Reader`, with bit-identical floats.
fn assert_csv_matches_log(csv_text: &str, log_bytes: &[u8]) {
    let mut lines = csv_text.lines();
    assert_eq!(lines.next(), Some(EXPECTED_HEADER));

    let mut expected_rows = Vec::new();
    let mut last_date: std::collections::HashMap<u16, (u32, i64)> =
        std::collections::HashMap::new();
    for event in Reader::new(log_bytes) {
        if let Event::Block(block) = event {
            for r in block.records() {
                let unwrapped = match last_date.get(&block.flight).copied() {
                    None => i64::from(r.date_us),
                    Some((prev_raw, prev_unwrapped)) => {
                        let step = i64::from(r.date_us.wrapping_sub(prev_raw) as i32);
                        prev_unwrapped + step
                    }
                };
                last_date.insert(block.flight, (r.date_us, unwrapped));
                expected_rows.push((block.flight, block.number, unwrapped, r));
            }
        }
    }

    let mut row_count = 0usize;
    for (idx, line) in lines.enumerate() {
        let cols: Vec<&str> = line.split(',').collect();
        assert_eq!(cols.len(), 24, "row {idx} column count");
        let (exp_flight, exp_block, exp_date, exp) = expected_rows[idx];
        assert_eq!(cols[0].parse::<u16>().unwrap(), exp_flight);
        assert_eq!(cols[1].parse::<u32>().unwrap(), exp_block);
        let parsed_date: i64 = cols[2].parse().unwrap();
        assert_eq!(parsed_date, exp_date);
        assert_eq!(parsed_date as u32, exp.date_us);

        let f = |i: usize| cols[i].parse::<f32>().unwrap();
        for i in 0..3 {
            assert_f32_bits(f(3 + i), exp.gyro[i], "gyro");
            assert_f32_bits(f(6 + i), exp.accel[i], "accel");
            assert_f32_bits(f(9 + i), exp.angles[i], "angles");
            assert_f32_bits(f(12 + i), exp.axes[i], "axes");
        }
        assert_f32_bits(f(15), exp.throttle, "throttle");
        for i in 0..4 {
            assert_f32_bits(f(16 + i), exp.motors[i], "motors");
        }
        assert_eq!(cols[20].parse::<u8>().unwrap(), exp.mode);
        assert_eq!(cols[21].parse::<u16>().unwrap(), exp.battery);
        assert_f32_bits(f(22), exp.load, "load");
        assert_eq!(cols[23].parse::<u16>().unwrap(), exp.dropped);
        row_count += 1;
    }
    assert_eq!(row_count, expected_rows.len());
}

#[test]
fn nominal_round_trip_and_summary() {
    let dir = TempDir::new("nominal");
    let log_path = dir.path("flight.bin");
    let csv_path = dir.path("flight.csv");

    // Build a realistic log with clock wrap, tilt, motor limits, and mode changes.
    let records = vec![
        // Idle on ground: motors at 0 should NOT count as low-limit in flight.
        Record {
            date_us: u32::MAX - 10_000,
            angles: [0.0, 0.0, 0.5],
            motors: [0.0; 4],
            mode: 0,
            ..sample_record(0)
        },
        // Pilot flight crossing u32::MAX clock wrap, hitting high motor limit once.
        Record {
            date_us: u32::MAX - 5_000,
            angles: [0.3, 0.4, 1.0],
            motors: [0.5, 0.6, 0.7, 1.0],
            mode: 1,
            ..sample_record(0)
        },
        // Pilot flight hitting low motor limit (0.0) in flight.
        Record {
            date_us: 990_000,
            angles: [-0.2, 0.1, -1.0],
            motors: [0.0, 0.5, 0.5, 0.5],
            mode: 1,
            ..sample_record(0)
        },
        // Descent with non-finite values and high motor saturation (> 1.0 -> 1.016).
        Record {
            date_us: 1_990_000,
            gyro: [f32::NAN, f32::INFINITY, f32::NEG_INFINITY],
            angles: [f32::NAN, 0.1, 0.0],
            axes: [f32::NAN; 3],
            throttle: f32::NAN,
            motors: [2.0, 0.5, f32::NAN, 0.5],
            mode: 2,
            battery: u16::MAX,
            load: f32::NAN,
            ..sample_record(0)
        },
        // Cut mode on landing.
        Record {
            date_us: 2_990_000,
            angles: [0.05, -0.05, 0.0],
            motors: [0.0; 4],
            mode: 3,
            ..sample_record(0)
        },
    ];

    let mut log = write_flight(7, &records);
    // Add a second flight to verify multi-flight handling.
    let flight2 = vec![
        sample_record(100_000),
        Record {
            mode: 4,
            motors: [0.0; 4],
            ..sample_record(600_000)
        },
    ];
    log.extend_from_slice(&write_flight(8, &flight2));
    fs::write(&log_path, &log).unwrap();

    let out = run_tool(&[&log_path, &csv_path]);
    assert!(
        out.status.success(),
        "stderr: {}",
        String::from_utf8_lossy(&out.stderr)
    );

    let csv_text = fs::read_to_string(&csv_path).unwrap();
    assert_csv_matches_log(&csv_text, &log);

    let stdout = String::from_utf8(out.stdout).unwrap();
    // Flight 7 duration: (2_990_000 + 10_001) us = 3.000 s.
    assert!(stdout.contains("Flight 7"), "stdout:\n{stdout}");
    assert!(stdout.contains("3.000 s"), "stdout:\n{stdout}");
    // Max tilt for [0.3, 0.4] is acos(cos(0.3)*cos(0.4)) ~= 0.495 rad (28.4 deg).
    assert!(stdout.contains("0.495 rad"), "stdout:\n{stdout}");
    // Motor limits: 2 high records, 1 low record in flight.
    assert!(stdout.contains("high (>=1.0): 2"), "stdout:\n{stdout}");
    assert!(
        stdout.contains("low (<=0.0 in flight): 1"),
        "stdout:\n{stdout}"
    );
    // Cut mode counted under errors.
    assert!(stdout.contains("1 cut"), "stdout:\n{stdout}");
    // Flight 8 duration: 0.500 s, 1 stop.
    assert!(stdout.contains("Flight 8"), "stdout:\n{stdout}");
    assert!(stdout.contains("0.500 s"), "stdout:\n{stdout}");
    assert!(stdout.contains("1 stop"), "stdout:\n{stdout}");
    // No damaged bytes.
    assert!(stdout.contains("0 bytes in 0 regions"), "stdout:\n{stdout}");
}

#[test]
fn exhaustive_codes_round_trip_bit_identical_and_multi_chunk() {
    let dir = TempDir::new("exhaustive");
    let log_path = dir.path("all_codes.bin");
    let csv_path = dir.path("all_codes.csv");

    // Encode every possible i16 code (65,536 records, ~2.8 MB > 64 KiB chunk buffer)
    // and every possible u8 code so both bit-identical floats and streaming are verified.
    let mut writer = Writer::<2>::new(1);
    let mut log = Vec::with_capacity(11_000 * BLOCK_BYTES);
    for raw in 0..=u16::MAX {
        let code = raw as i16;
        let bytes = code.to_le_bytes();
        let u = (raw & 0xFF) as u8;
        let mut raw_rec = [0u8; RECORD_BYTES];
        raw_rec[0..4].copy_from_slice(&(u32::from(raw) * 125).to_le_bytes());
        for off in (4..28).step_by(2) {
            raw_rec[off..off + 2].copy_from_slice(&bytes);
        }
        raw_rec[28] = u;
        raw_rec[29] = u;
        raw_rec[30] = u.wrapping_add(1);
        raw_rec[31] = u.wrapping_add(2);
        raw_rec[32] = u.wrapping_add(3);
        raw_rec[33] = u % 5;
        raw_rec[34..36].copy_from_slice(&raw.to_le_bytes());
        raw_rec[36..38].copy_from_slice(&bytes);
        let decoded = Record::decode(&raw_rec);
        assert!(writer.push(&decoded));
        while let Some(block) = writer.ready() {
            log.extend_from_slice(block);
            writer.release();
        }
    }
    writer.flush();
    while let Some(block) = writer.ready() {
        log.extend_from_slice(block);
        writer.release();
    }
    assert!(log.len() > 2 * 1024 * 1024);
    fs::write(&log_path, &log).unwrap();

    let out = run_tool(&[&log_path, &csv_path]);
    assert!(
        out.status.success(),
        "stderr: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let csv_text = fs::read_to_string(&csv_path).unwrap();
    assert_csv_matches_log(&csv_text, &log);
}

#[test]
fn empty_file_produces_header_and_summary() {
    let dir = TempDir::new("empty");
    let log_path = dir.path("empty.bin");
    let csv_path = dir.path("empty.csv");
    fs::write(&log_path, []).unwrap();

    let out = run_tool(&[&log_path, &csv_path]);
    assert!(
        out.status.success(),
        "stderr: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let csv_text = fs::read_to_string(&csv_path).unwrap();
    assert_eq!(csv_text.lines().collect::<Vec<_>>(), [EXPECTED_HEADER]);
    let stdout = String::from_utf8(out.stdout).unwrap();
    assert!(
        stdout.contains("No valid flight blocks"),
        "stdout:\n{stdout}"
    );
    assert!(stdout.contains("0 bytes in 0 regions"), "stdout:\n{stdout}");
}

#[test]
fn cut_in_the_middle_recovers_good_blocks() {
    let dir = TempDir::new("cut");
    let records: Vec<Record> = (0..4 * RECORDS_PER_BLOCK)
        .map(|i| sample_record(i as u32 * 5_000))
        .collect();
    let full = write_flight(3, &records);

    // Case 1: truncated in the middle of block 2.
    let trunc_path = dir.path("trunc.bin");
    let trunc_csv = dir.path("trunc.csv");
    let truncated = &full[..2 * BLOCK_BYTES + 100];
    fs::write(&trunc_path, truncated).unwrap();
    let out = run_tool(&[&trunc_path, &trunc_csv]);
    assert!(out.status.success());
    let csv_text = fs::read_to_string(&trunc_csv).unwrap();
    assert_csv_matches_log(&csv_text, truncated);
    assert_eq!(csv_text.lines().count(), 1 + 2 * RECORDS_PER_BLOCK);
    let stdout = String::from_utf8(out.stdout).unwrap();
    assert!(
        stdout.contains("100 bytes in 1 region"),
        "stdout:\n{stdout}"
    );

    // Case 2: 50 bytes missing inside block 1, shifting blocks 2 and 3 off 256-byte alignment.
    let shifted_path = dir.path("shifted.bin");
    let shifted_csv = dir.path("shifted.csv");
    let mut shifted = Vec::new();
    shifted.extend_from_slice(&full[..BLOCK_BYTES + 80]);
    shifted.extend_from_slice(&full[BLOCK_BYTES + 130..]);
    fs::write(&shifted_path, &shifted).unwrap();
    let out = run_tool(&[&shifted_path, &shifted_csv]);
    assert!(out.status.success());
    let csv_text = fs::read_to_string(&shifted_csv).unwrap();
    assert_csv_matches_log(&csv_text, &shifted);
    assert_eq!(csv_text.lines().count(), 1 + 3 * RECORDS_PER_BLOCK);
    let stdout = String::from_utf8(out.stdout).unwrap();
    assert!(
        stdout.contains("206 bytes in 1 region"),
        "stdout:\n{stdout}"
    );
    assert!(stdout.contains("1 block gap"), "stdout:\n{stdout}");
}

#[test]
fn flipped_bytes_are_skipped_and_reported() {
    let dir = TempDir::new("flipped");
    let log_path = dir.path("flipped.bin");
    let csv_path = dir.path("flipped.csv");

    let records: Vec<Record> = (0..4 * RECORDS_PER_BLOCK)
        .map(|i| sample_record(i as u32 * 5_000))
        .collect();
    let mut data = write_flight(4, &records);
    // Flip a byte inside block 1's payload and a byte inside block 2's CRC.
    data[BLOCK_BYTES + 42] ^= 0x55;
    data[2 * BLOCK_BYTES + 14] ^= 0x01;
    fs::write(&log_path, &data).unwrap();

    let out = run_tool(&[&log_path, &csv_path]);
    assert!(out.status.success());
    let csv_text = fs::read_to_string(&csv_path).unwrap();
    assert_csv_matches_log(&csv_text, &data);
    assert_eq!(csv_text.lines().count(), 1 + 2 * RECORDS_PER_BLOCK);
    let stdout = String::from_utf8(out.stdout).unwrap();
    assert!(
        stdout.contains("512 bytes in 1 region"),
        "stdout:\n{stdout}"
    );
    assert!(stdout.contains("1 block gap"), "stdout:\n{stdout}");
}

#[test]
fn unknown_version_is_skipped_and_reported() {
    let dir = TempDir::new("version");
    let log_path = dir.path("unknown_ver.bin");
    let csv_path = dir.path("unknown_ver.csv");

    let records: Vec<Record> = (0..2 * RECORDS_PER_BLOCK)
        .map(|i| sample_record(i as u32 * 5_000))
        .collect();
    let good = write_flight(5, &records);
    let v2 = unknown_version_block(2, 5, 1);
    let mut mixed = Vec::new();
    mixed.extend_from_slice(&good[..BLOCK_BYTES]);
    mixed.extend_from_slice(&v2);
    mixed.extend_from_slice(&good[BLOCK_BYTES..]);
    fs::write(&log_path, &mixed).unwrap();

    let out = run_tool(&[&log_path, &csv_path]);
    assert!(out.status.success());
    let csv_text = fs::read_to_string(&csv_path).unwrap();
    assert_csv_matches_log(&csv_text, &mixed);
    assert_eq!(csv_text.lines().count(), 1 + 2 * RECORDS_PER_BLOCK);
    let stdout = String::from_utf8(out.stdout).unwrap();
    assert!(
        stdout.contains("256 bytes in 1 region"),
        "stdout:\n{stdout}"
    );
    assert!(
        stdout.contains("unknown version headers: 1"),
        "stdout:\n{stdout}"
    );
}

#[test]
fn blocks_straddling_chunk_boundary_are_recovered() {
    let dir = TempDir::new("boundary");
    let log_path = dir.path("boundary.bin");
    let csv_path = dir.path("boundary.csv");

    let records: Vec<Record> = (0..4 * RECORDS_PER_BLOCK)
        .map(|i| sample_record(i as u32 * 5_000))
        .collect();
    let good = write_flight(9, &records);

    // Put 65,436 bytes of 0xFF (erased flash) so the first valid block straddles 65,536 (64 KiB).
    let mut data = vec![0xFFu8; 65_536 - 100];
    data.extend_from_slice(&good);
    // Add more erased flash straddling the next 64 KiB boundary, then another copy shifted.
    data.extend(std::iter::repeat_n(0xAAu8, 65_536 - 50));
    data.extend_from_slice(&good[..BLOCK_BYTES]);
    fs::write(&log_path, &data).unwrap();

    let out = run_tool(&[&log_path, &csv_path]);
    assert!(out.status.success());
    let csv_text = fs::read_to_string(&csv_path).unwrap();
    assert_csv_matches_log(&csv_text, &data);
    let stdout = String::from_utf8(out.stdout).unwrap();
    let expected_skipped = (65_536 - 100) + (65_536 - 50);
    assert!(
        stdout.contains(&format!("{expected_skipped} bytes in 2 regions")),
        "stdout:\n{stdout}"
    );
}

#[test]
fn refuses_to_overwrite_existing_csv() {
    let dir = TempDir::new("no_overwrite");
    let log_path = dir.path("in.bin");
    let csv_path = dir.path("out.csv");

    fs::write(&log_path, write_flight(1, &[sample_record(1_000)])).unwrap();
    fs::write(&csv_path, "existing data\n").unwrap();

    let out = run_tool(&[&log_path, &csv_path]);
    assert!(!out.status.success());
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(stderr.to_lowercase().contains("exists"), "stderr: {stderr}");
    assert_eq!(fs::read_to_string(&csv_path).unwrap(), "existing data\n");
}

#[test]
fn missing_input_does_not_create_csv() {
    let dir = TempDir::new("missing_in");
    let log_path = dir.path("does_not_exist.bin");
    let csv_path = dir.path("out.csv");

    let out = run_tool(&[&log_path, &csv_path]);
    assert!(!out.status.success());
    assert!(!out.stderr.is_empty());
    assert!(!csv_path.exists());
}

#[test]
fn bad_arguments_fail_with_usage() {
    let out = run_tool(&[]);
    assert!(!out.status.success());
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(stderr.to_lowercase().contains("usage"), "stderr: {stderr}");
}

#[test]
fn unknown_version_only_and_random_noise_never_panic() {
    let dir = TempDir::new("damage_only");

    // File with only an unknown-version block.
    let v2_path = dir.path("v2_only.bin");
    let v2_csv = dir.path("v2_only.csv");
    fs::write(&v2_path, unknown_version_block(2, 1, 0)).unwrap();
    let out = run_tool(&[&v2_path, &v2_csv]);
    assert!(out.status.success());
    assert_eq!(
        fs::read_to_string(&v2_csv)
            .unwrap()
            .lines()
            .collect::<Vec<_>>(),
        [EXPECTED_HEADER]
    );
    let stdout = String::from_utf8(out.stdout).unwrap();
    assert!(
        stdout.contains("No valid flight blocks"),
        "stdout:\n{stdout}"
    );
    assert!(
        stdout.contains("256 bytes in 1 region"),
        "stdout:\n{stdout}"
    );
    assert!(
        stdout.contains("unknown version headers: 1"),
        "stdout:\n{stdout}"
    );

    // File with deterministic pseudo-random garbage.
    let noise_path = dir.path("noise.bin");
    let noise_csv = dir.path("noise.csv");
    let mut x = 123_456_789_u32;
    let noise: Vec<u8> = (0..5_000)
        .map(|_| {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            x as u8
        })
        .collect();
    fs::write(&noise_path, &noise).unwrap();
    let out = run_tool(&[&noise_path, &noise_csv]);
    assert!(out.status.success());
    assert_eq!(
        fs::read_to_string(&noise_csv)
            .unwrap()
            .lines()
            .collect::<Vec<_>>(),
        [EXPECTED_HEADER]
    );
    let stdout = String::from_utf8(out.stdout).unwrap();
    assert!(
        stdout.contains("5000 bytes in 1 region"),
        "stdout:\n{stdout}"
    );
}

#[test]
fn dropped_records_unknown_mode_and_nan_tilt_reported() {
    let dir = TempDir::new("dropped");
    let log_path = dir.path("dropped.bin");
    let csv_path = dir.path("dropped.csv");

    let mut writer = Writer::<1>::new(12);
    let nan_rec = Record {
        angles: [f32::NAN; 3],
        mode: 9,
        ..sample_record(10_000)
    };
    for _ in 0..RECORDS_PER_BLOCK {
        assert!(writer.push(&nan_rec));
    }
    // Overflow the single-block buffer so 3 records are dropped.
    for _ in 0..3 {
        assert!(!writer.push(&nan_rec));
    }
    let mut log = writer.ready().unwrap().to_vec();
    writer.release();
    assert!(writer.push(&Record {
        date_us: 20_000,
        ..nan_rec
    }));
    writer.flush();
    log.extend_from_slice(writer.ready().unwrap());
    writer.release();
    fs::write(&log_path, &log).unwrap();

    let out = run_tool(&[&log_path, &csv_path]);
    assert!(out.status.success());
    let csv_text = fs::read_to_string(&csv_path).unwrap();
    assert_csv_matches_log(&csv_text, &log);
    let stdout = String::from_utf8(out.stdout).unwrap();
    assert!(stdout.contains("Max tilt: none"), "stdout:\n{stdout}");
    assert!(stdout.contains("3 dropped records"), "stdout:\n{stdout}");
    assert!(stdout.contains("7 unknown mode"), "stdout:\n{stdout}");
}
