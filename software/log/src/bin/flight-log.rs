//! PC tool to turn a flight log into a CSV file and print a short summary.
#![forbid(unsafe_code)]

use std::collections::HashMap;
use std::env;
use std::fmt::{self, Display};
use std::fs::{File, OpenOptions};
use std::io::{self, BufWriter, ErrorKind, Read, Write};
use std::path::Path;
use std::process::ExitCode;

use flight_log::{Event, Reader, Record, BLOCK_BYTES, MAGIC, VERSION};

const CHUNK_BYTES: usize = 64 * 1024;
const CSV_HEADER: &str = "flight,block,date_us,gyro_x,gyro_y,gyro_z,accel_x,accel_y,accel_z,\
roll,pitch,yaw,pilot_roll,pilot_pitch,pilot_yaw_rate,pilot_throttle,\
motor_1,motor_2,motor_3,motor_4,mode,battery_raw,load,dropped";

struct FlightStats {
    flight: u16,
    blocks: u64,
    records: u64,
    gaps: u64,
    dropped: u16,
    last_raw_date: Option<u32>,
    last_date_us: i64,
    min_date_us: i64,
    max_date_us: i64,
    max_tilt_rad: Option<f64>,
    motor_high: u64,
    motor_low: u64,
    cut: u64,
    stop: u64,
    unknown_mode: u64,
}

impl FlightStats {
    fn new(flight: u16) -> Self {
        Self {
            flight,
            blocks: 0,
            records: 0,
            gaps: 0,
            dropped: 0,
            last_raw_date: None,
            last_date_us: 0,
            min_date_us: i64::MAX,
            max_date_us: i64::MIN,
            max_tilt_rad: None,
            motor_high: 0,
            motor_low: 0,
            cut: 0,
            stop: 0,
            unknown_mode: 0,
        }
    }

    /// Unwraps the 32-bit microsecond clock and updates flight statistics.
    fn add_record(&mut self, r: &Record) -> i64 {
        let date_us = match self.last_raw_date {
            None => i64::from(r.date_us),
            Some(prev_raw) => {
                // Signed delta handles wraparound across 71.6 minutes and out-of-order blocks.
                let step = i64::from(r.date_us.wrapping_sub(prev_raw) as i32);
                self.last_date_us.saturating_add(step)
            }
        };
        self.last_raw_date = Some(r.date_us);
        self.last_date_us = date_us;
        self.min_date_us = self.min_date_us.min(date_us);
        self.max_date_us = self.max_date_us.max(date_us);
        self.records += 1;
        self.dropped = self.dropped.max(r.dropped);

        if let Some(tilt) = tilt_rad(r.angles[0], r.angles[1]) {
            self.max_tilt_rad = Some(self.max_tilt_rad.map_or(tilt, |m| m.max(tilt)));
        }
        if r.motors.iter().any(|&m| m >= 1.0) {
            self.motor_high += 1;
        }
        // Only count zero motor commands during active flight modes (pilot or descent).
        if matches!(r.mode, 1 | 2) && r.motors.iter().any(|&m| m <= 0.0) {
            self.motor_low += 1;
        }
        match r.mode {
            0..=2 => {}
            3 => self.cut += 1,
            4 => self.stop += 1,
            _ => self.unknown_mode += 1,
        }
        date_us
    }

    fn duration_s(&self) -> f64 {
        if self.records == 0 {
            0.0
        } else {
            (i128::from(self.max_date_us) - i128::from(self.min_date_us)) as f64 / 1_000_000.0
        }
    }
}

struct Summary {
    flights: Vec<FlightStats>,
    flight_index: HashMap<u16, usize>,
    skipped_bytes: u64,
    skipped_regions: u64,
    unknown_version: u64,
}

impl Summary {
    fn new() -> Self {
        Self {
            flights: Vec::new(),
            flight_index: HashMap::new(),
            skipped_bytes: 0,
            skipped_regions: 0,
            unknown_version: 0,
        }
    }

    fn flight_mut(&mut self, flight: u16) -> &mut FlightStats {
        let idx = *self.flight_index.entry(flight).or_insert_with(|| {
            let idx = self.flights.len();
            self.flights.push(FlightStats::new(flight));
            idx
        });
        &mut self.flights[idx]
    }
}

impl Display for Summary {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.flights.is_empty() {
            writeln!(f, "No valid flight blocks found.")?;
        }
        for fl in &self.flights {
            writeln!(
                f,
                "Flight {}: {} {} in {} {}",
                fl.flight,
                fl.records,
                plural(fl.records, "record", "records"),
                fl.blocks,
                plural(fl.blocks, "block", "blocks"),
            )?;
            writeln!(f, "  Duration: {:.3} s", fl.duration_s())?;
            match fl.max_tilt_rad {
                Some(rad) => writeln!(
                    f,
                    "  Max tilt: {:.3} rad ({:.1} deg)",
                    rad,
                    rad.to_degrees()
                )?,
                None => writeln!(f, "  Max tilt: none")?,
            }
            writeln!(
                f,
                "  Motor limits: high (>=1.0): {}, low (<=0.0 in flight): {}",
                fl.motor_high, fl.motor_low
            )?;
            writeln!(
                f,
                "  Errors: {} {}, {} dropped {}, {} cut, {} stop, {} unknown mode",
                fl.gaps,
                plural(fl.gaps, "block gap", "block gaps"),
                fl.dropped,
                plural(u64::from(fl.dropped), "record", "records"),
                fl.cut,
                fl.stop,
                fl.unknown_mode,
            )?;
        }
        write!(
            f,
            "Damaged/skipped data: {} {} in {} {}",
            self.skipped_bytes,
            plural(self.skipped_bytes, "byte", "bytes"),
            self.skipped_regions,
            plural(self.skipped_regions, "region", "regions"),
        )?;
        if self.unknown_version > 0 {
            write!(f, " (unknown version headers: {})", self.unknown_version)?;
        }
        writeln!(f)
    }
}

fn plural<'a>(n: u64, one: &'a str, many: &'a str) -> &'a str {
    if n == 1 {
        one
    } else {
        many
    }
}

/// Angle from vertical in radians for ZYX roll and pitch angles.
fn tilt_rad(roll: f32, pitch: f32) -> Option<f64> {
    if !roll.is_finite() || !pitch.is_finite() {
        return None;
    }
    let cos_tilt = (f64::from(roll).cos() * f64::from(pitch).cos()).clamp(-1.0, 1.0);
    Some(cos_tilt.acos())
}

fn write_csv_row<W: Write>(
    out: &mut W,
    flight: u16,
    block: u32,
    date_us: i64,
    r: &Record,
) -> io::Result<()> {
    // Default f32 Display uses shortest round-trip formatting (bit-identical on parse).
    writeln!(
        out,
        "{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
        flight,
        block,
        date_us,
        r.gyro[0],
        r.gyro[1],
        r.gyro[2],
        r.accel[0],
        r.accel[1],
        r.accel[2],
        r.angles[0],
        r.angles[1],
        r.angles[2],
        r.axes[0],
        r.axes[1],
        r.axes[2],
        r.throttle,
        r.motors[0],
        r.motors[1],
        r.motors[2],
        r.motors[3],
        r.mode,
        r.battery,
        r.load,
        r.dropped,
    )
}

/// Streams a binary log through `flight_log::Reader` with bounded memory and writes CSV rows.
fn convert<R: Read, W: Write>(mut input: R, output: W, chunk_bytes: usize) -> io::Result<Summary> {
    assert!(chunk_bytes >= BLOCK_BYTES);
    let mut out = BufWriter::new(output);
    writeln!(out, "{CSV_HEADER}")?;

    let mut summary = Summary::new();
    let mut buf = vec![0u8; chunk_bytes];
    let mut carry = 0usize;
    let mut last_block: Option<(u16, u32)> = None;
    let mut in_skipped = false;

    loop {
        let mut filled = carry;
        let mut eof = false;
        while filled < buf.len() {
            match input.read(&mut buf[filled..]) {
                Ok(0) => {
                    eof = true;
                    break;
                }
                Ok(n) => filled += n,
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(e) => return Err(e),
            }
        }
        if filled == 0 {
            break;
        }

        let mut next_carry = 0usize;
        for event in Reader::new(&buf[..filled]) {
            match event {
                Event::Block(block) => {
                    in_skipped = false;
                    let expected = match last_block {
                        Some((flight, number)) if flight == block.flight => number.wrapping_add(1),
                        _ => 0,
                    };
                    last_block = Some((block.flight, block.number));
                    let stats = summary.flight_mut(block.flight);
                    if block.number != expected {
                        stats.gaps += 1;
                    }
                    stats.blocks += 1;
                    for record in block.records() {
                        let date_us = stats.add_record(&record);
                        write_csv_row(&mut out, block.flight, block.number, date_us, &record)?;
                    }
                }
                // Gaps are tracked stream-wide above so chunk boundaries never add false gaps.
                Event::Gap { .. } => {}
                Event::Skipped { offset, bytes } => {
                    let is_trailing = offset + bytes == filled && !eof;
                    let keep = if is_trailing {
                        bytes.min(BLOCK_BYTES - 1)
                    } else {
                        0
                    };
                    let definite = bytes - keep;
                    if definite > 0 {
                        summary.skipped_bytes += definite as u64;
                        if !in_skipped {
                            summary.skipped_regions += 1;
                            in_skipped = true;
                        }
                        // Each definitely skipped byte is visited once across the stream.
                        let limit = offset + bytes;
                        for pos in offset..offset + definite {
                            if pos + 5 <= limit
                                && buf[pos..pos + 4] == MAGIC
                                && buf[pos + 4] != VERSION
                            {
                                summary.unknown_version += 1;
                            }
                        }
                    }
                    if is_trailing {
                        next_carry = keep;
                    }
                }
            }
        }

        if eof {
            break;
        }
        if next_carry > 0 {
            buf.copy_within(filled - next_carry..filled, 0);
        }
        carry = next_carry;
    }

    out.flush()?;
    Ok(summary)
}

fn run_paths(in_path: &Path, out_path: &Path) -> Result<Summary, String> {
    let input = File::open(in_path)
        .map_err(|e| format!("cannot open input '{}': {e}", in_path.display()))?;
    // Atomically refuse to overwrite an existing CSV file.
    let output = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(out_path)
        .map_err(|e| {
            if e.kind() == ErrorKind::AlreadyExists {
                format!(
                    "output file already exists (will not overwrite): '{}'",
                    out_path.display()
                )
            } else {
                format!("cannot create output '{}': {e}", out_path.display())
            }
        })?;
    convert(input, output, CHUNK_BYTES).map_err(|e| format!("conversion failed: {e}"))
}

fn main() -> ExitCode {
    let args: Vec<_> = env::args_os().collect();
    if args.len() == 2 && (args[1] == "-h" || args[1] == "--help") {
        println!("Usage: flight-log <INPUT.bin> <OUTPUT.csv>");
        println!("Turns a binary flight log into a CSV file and prints a short summary.");
        return ExitCode::SUCCESS;
    }
    if args.len() != 3 {
        eprintln!("Usage: flight-log <INPUT.bin> <OUTPUT.csv>");
        return ExitCode::from(2);
    }
    match run_paths(Path::new(&args[1]), Path::new(&args[2])) {
        Ok(summary) => {
            print!("{summary}");
            ExitCode::SUCCESS
        }
        Err(msg) => {
            eprintln!("Error: {msg}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use flight_log::{Writer, RECORDS_PER_BLOCK};

    fn make_blocks(flight: u16, blocks: usize) -> Vec<u8> {
        let mut writer = Writer::<2>::new(flight);
        let mut out = Vec::new();
        let base = Record::decode(&[0; flight_log::RECORD_BYTES]);
        for i in 0..blocks * RECORDS_PER_BLOCK {
            writer.push(&Record {
                date_us: i as u32 * 5_000,
                ..base
            });
            while let Some(b) = writer.ready() {
                out.extend_from_slice(b);
                writer.release();
            }
        }
        out
    }

    #[test]
    fn streaming_matches_full_reader_across_small_chunk_sizes() {
        let good = make_blocks(1, 5);
        let mut v2 = [0u8; BLOCK_BYTES];
        v2[..4].copy_from_slice(&MAGIC);
        v2[4] = 9;
        let mut data = Vec::new();
        data.extend_from_slice(&[0xFF; 37]);
        data.extend_from_slice(&good[..2 * BLOCK_BYTES]);
        data.extend_from_slice(&v2);
        data.extend_from_slice(&[0xAA; 111]);
        data.extend_from_slice(&good[3 * BLOCK_BYTES..]);
        data.extend_from_slice(&[0x55; 90]);

        let mut expected_csv = Vec::new();
        let expected = convert(&data[..], &mut expected_csv, data.len().max(BLOCK_BYTES)).unwrap();

        for chunk in [256, 257, 300, 512, 513, 1024] {
            let mut csv = Vec::new();
            let got = convert(&data[..], &mut csv, chunk).unwrap();
            assert_eq!(csv, expected_csv, "csv mismatch for chunk={chunk}");
            assert_eq!(
                got.to_string(),
                expected.to_string(),
                "summary mismatch for chunk={chunk}"
            );
            assert_eq!(got.unknown_version, 1, "chunk={chunk}");
        }
    }

    #[test]
    fn tilt_handles_finite_and_non_finite() {
        assert_eq!(tilt_rad(0.0, 0.0), Some(0.0));
        assert!((tilt_rad(0.5, 0.0).unwrap() - 0.5).abs() < 1e-6);
        assert!((tilt_rad(0.0, -0.5).unwrap() - 0.5).abs() < 1e-6);
        assert_eq!(tilt_rad(f32::NAN, 0.2), None);
        assert_eq!(tilt_rad(0.2, f32::INFINITY), None);
    }
}
