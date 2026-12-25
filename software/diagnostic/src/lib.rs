//! Read a flight log and look for vibration peaks in the gyro.
//! PC analysis only: thresholds are estimates, not measured on a real drone.
#![forbid(unsafe_code)]

use flight_log::{Event, Fast, Reader, Record};
use std::collections::HashMap;
use std::f64::consts::TAU;

/// First alarm threshold, in rad/s. Estimate: nominal simulated chassis vibration is about 0.15 rad/s.
pub const PROBLEM_AMPLITUDE_RAD_S: f64 = 0.40;
/// A peak must stand this many times above the median spectrum.
pub const MIN_RATIO: f64 = 4.0;

/// Lower frequencies are mostly the pilot's moves.
const F_MIN_HZ: f64 = 15.0;
/// Highest vibration that a small propeller or motor is expected to give. Assumption.
const F_MAX_HZ: f64 = 600.0;
/// Short windows: the motor speed changes during a flight.
const WINDOW_S: f64 = 2.0;
const MIN_REPORT_AMPLITUDE: f64 = 0.02;
const MIN_SAMPLES: usize = 64;
const MIN_DURATION_S: f64 = 0.1;
const MAX_SAMPLES: usize = 8192;
const MAX_PEAKS: usize = 8;
const REPORT_PEAKS: usize = 3;

/// One vibration frequency found in the gyro spectrum.
#[derive(Clone, Debug, PartialEq)]
pub struct Peak {
    pub frequency_hz: f64,
    /// Largest of the three gyro axes, in rad/s.
    pub amplitude: f64,
    /// x (roll), y (pitch), z (yaw) amplitudes at this frequency, in rad/s.
    pub axes: [f64; 3],
    pub ratio: f64,
    /// A clear peak near twice this frequency is also present.
    pub harmonic: bool,
    /// One-based motor number with a unique rotation frequency match.
    pub motor: Option<usize>,
}

#[derive(Clone, Debug)]
pub struct FlightReport {
    pub flight: u16,
    pub blocks: u64,
    pub records: usize,
    pub fast: bool,
    pub duration_s: f64,
    pub sample_rate_hz: Option<f64>,
    pub used_samples: usize,
    pub used_duration_s: f64,
    pub peaks: Vec<Peak>,
    pub problems: Vec<Peak>,
    pub not_enough: Option<String>,
}

#[derive(Clone, Debug, Default)]
pub struct LogReport {
    pub flights: Vec<FlightReport>,
    pub good_blocks: u64,
    pub gaps: u64,
    pub skipped_bytes: u64,
    pub skipped_regions: u64,
}

struct RawFlight {
    flight: u16,
    blocks: u64,
    records: Vec<(i64, Record)>,
    fast: Vec<Fast>,
    last_raw: Option<u32>,
    last_unwrapped: i64,
}

/// Reads all good blocks with `flight_log::Reader`, then finds vibration peaks per flight.
pub fn analyze_log(data: &[u8]) -> LogReport {
    let mut report = LogReport::default();
    let mut flights: Vec<RawFlight> = Vec::new();
    let mut index: HashMap<u16, usize> = HashMap::new();

    for event in Reader::new(data) {
        match event {
            Event::Block(block) => {
                report.good_blocks += 1;
                let pos = *index.entry(block.flight).or_insert_with(|| {
                    let pos = flights.len();
                    flights.push(RawFlight {
                        flight: block.flight,
                        blocks: 0,
                        records: Vec::new(),
                        fast: Vec::new(),
                        last_raw: None,
                        last_unwrapped: 0,
                    });
                    pos
                });
                let fl = &mut flights[pos];
                fl.blocks += 1;
                if let Some(page) = block.fast() {
                    fl.fast.push(page);
                }
                for record in block.records() {
                    let date = match fl.last_raw {
                        None => i64::from(record.date_us),
                        Some(prev) => {
                            let step = i64::from(record.date_us.wrapping_sub(prev) as i32);
                            fl.last_unwrapped.saturating_add(step)
                        }
                    };
                    fl.last_raw = Some(record.date_us);
                    fl.last_unwrapped = date;
                    fl.records.push((date, record));
                }
            }
            Event::Gap { .. } => report.gaps += 1,
            Event::Skipped { bytes, .. } => {
                report.skipped_bytes += bytes as u64;
                report.skipped_regions += 1;
            }
        }
    }

    for fl in &flights {
        report.flights.push(analyze_flight(fl));
    }
    report
}

fn median(values: &mut [f64]) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    values.sort_by(f64::total_cmp);
    let n = values.len();
    0.5 * (values[(n - 1) / 2] + values[n / 2])
}

fn analyze_flight(raw: &RawFlight) -> FlightReport {
    let mut out = FlightReport {
        flight: raw.flight,
        blocks: raw.blocks,
        records: raw.records.len(),
        fast: false,
        duration_s: 0.0,
        sample_rate_hz: None,
        used_samples: 0,
        used_duration_s: 0.0,
        peaks: Vec::new(),
        problems: Vec::new(),
        not_enough: None,
    };
    let dates = raw.records.iter().map(|(t, _)| *t);
    if let (Some(first), Some(last)) = (dates.clone().min(), dates.max()) {
        out.duration_s = (last - first) as f64 / 1_000_000.0;
    }
    if let (Some(first), Some(last)) = (raw.fast.first(), raw.fast.last()) {
        let span = last.date_us.wrapping_sub(first.date_us) as i32;
        let end = f64::from(span) + (last.gyro.len() - 1) as f64 * 500.;
        out.duration_s = out.duration_s.max(end / 1_000_000.);
        analyze_bursts(&raw.fast, &mut out);
        if out.fast {
            return out;
        }
    }
    if raw.records.is_empty() {
        out.not_enough = Some("not enough data: no usable stretch in this flight".into());
        return out;
    }

    let mut samples: Vec<(i64, [f64; 3])> = Vec::new();
    let mut diffs: Vec<f64> = Vec::new();
    let mut previous: Option<(i64, [f64; 3])> = None;
    for (t, record) in &raw.records {
        if record.gyro.iter().all(|v| v.is_finite()) {
            let g = [
                f64::from(record.gyro[0]),
                f64::from(record.gyro[1]),
                f64::from(record.gyro[2]),
            ];
            if let Some((pt, _)) = previous {
                let dt = t - pt;
                if dt > 0 && dt <= 2_000_000 {
                    diffs.push(dt as f64);
                }
            }
            samples.push((*t, g));
            previous = Some((*t, g));
        } else {
            previous = None;
        }
    }
    if samples.len() < MIN_SAMPLES || diffs.is_empty() {
        out.not_enough = Some(format!(
            "not enough data: need at least {MIN_SAMPLES} finite gyro samples with regular dates"
        ));
        return out;
    }
    let dt_us = median(&mut diffs);
    if dt_us <= 0.0 {
        out.not_enough = Some("not enough data: timestamps do not advance".into());
        return out;
    }
    let fs = 1_000_000.0 / dt_us;
    if !(20.0..=20_000.0).contains(&fs) {
        out.not_enough = Some(format!(
            "not enough data: inferred sample rate {fs:.1} Hz is not usable"
        ));
        return out;
    }
    out.sample_rate_hz = Some(fs);

    let tolerance = (dt_us * 0.125).max(1.0);
    let mut segments: Vec<Vec<[f64; 3]>> = Vec::new();
    let mut current: Vec<[f64; 3]> = Vec::new();
    let mut last_t: Option<i64> = None;
    for (t, g) in &samples {
        let keep_going = match last_t {
            None => true,
            Some(pt) => {
                let step = (*t - pt) as f64;
                step > 0.0 && (step - dt_us).abs() <= tolerance
            }
        };
        if !keep_going {
            if current.len() >= MIN_SAMPLES {
                segments.push(std::mem::take(&mut current));
            } else {
                current.clear();
            }
        }
        current.push(*g);
        last_t = Some(*t);
    }
    if current.len() >= MIN_SAMPLES {
        segments.push(current);
    }

    let longest = segments.iter().map(Vec::len).max().unwrap_or(0);
    if longest == 0 {
        out.not_enough = Some("not enough data: no regular stretch of gyro samples".into());
        return out;
    }
    let used_s = longest as f64 / fs;
    if used_s < MIN_DURATION_S {
        out.not_enough = Some(format!(
            "not enough data: longest regular stretch is {used_s:.2} s (need {MIN_DURATION_S:.1} s)"
        ));
        return out;
    }

    // Keep the window with the strongest peak. Windows overlap by half.
    let window = ((WINDOW_S * fs) as usize).clamp(MIN_SAMPLES, MAX_SAMPLES);
    let mut peaks: Vec<Peak> = Vec::new();
    for segment in &segments {
        out.used_samples += segment.len();
        let n = window.min(segment.len());
        let last = segment.len() - n;
        for start in (0..last).step_by((n / 2).max(1)).chain([last]) {
            let (bins, df) = spectrum(&segment[start..start + n], fs);
            let found = find_peaks(&bins, df);
            let top = |p: &[Peak]| p.first().map_or(0.0, |p| p.amplitude);
            if top(&found) > top(&peaks) {
                peaks = found;
            }
        }
    }
    out.used_duration_s = out.used_samples as f64 / fs;

    finish_peaks(&mut out, peaks);
    out
}

fn motor_match(pages: &[Fast], hz: f64, tolerance: f64) -> Option<usize> {
    let mut candidate = None;
    for page in pages {
        if page.rpm.contains(&0) {
            return None;
        }
        let mut matches = page
            .rpm
            .iter()
            .enumerate()
            .filter(|(_, rpm)| (f64::from(**rpm) / 60. - hz).abs() <= tolerance);
        let id = matches.next()?.0 + 1;
        if matches.next().is_some() || candidate.is_some_and(|prev| prev != id) {
            return None;
        }
        candidate = Some(id);
    }
    candidate
}

fn analyze_bursts(pages: &[Fast], out: &mut FlightReport) {
    const FS: f64 = 2000.;
    let mut peaks = Vec::new();
    for stretch in
        pages.chunk_by(|a, b| b.date_us.wrapping_sub(a.date_us) == a.gyro.len() as u32 * 500)
    {
        for burst in stretch.chunks(10) {
            let samples: Vec<_> = burst
                .iter()
                .flat_map(|p| p.gyro.iter())
                .map(|g| g.map(f64::from))
                .collect();
            let duration = samples.len() as f64 / FS;
            if duration < MIN_DURATION_S || !samples.iter().flatten().all(|v| v.is_finite()) {
                continue;
            }
            out.fast = true;
            out.sample_rate_hz = Some(FS);
            out.used_samples += samples.len();
            out.used_duration_s += duration;
            let (bins, df) = spectrum(&samples, FS);
            let mut found = find_peaks(&bins, df);
            if found.first().is_some_and(|p| {
                peaks
                    .first()
                    .is_none_or(|best: &Peak| best.amplitude < p.amplitude)
            }) {
                for peak in &mut found {
                    peak.motor = motor_match(burst, peak.frequency_hz, 1. / duration);
                }
                peaks = found;
            }
        }
    }
    if out.fast {
        finish_peaks(out, peaks);
    }
}

fn finish_peaks(out: &mut FlightReport, mut peaks: Vec<Peak>) {
    let harmonic: Vec<bool> = peaks
        .iter()
        .map(|peak| {
            let target = 2.0 * peak.frequency_hz;
            let tolerance_hz = (0.05 * target).max(2.0);
            peaks.iter().any(|other| {
                other.frequency_hz > peak.frequency_hz * 1.5
                    && (other.frequency_hz - target).abs() <= tolerance_hz
                    && other.amplitude >= 0.2 * peak.amplitude
            })
        })
        .collect();
    for (peak, has_harmonic) in peaks.iter_mut().zip(harmonic) {
        peak.harmonic = has_harmonic;
    }
    out.problems = peaks
        .iter()
        .filter(|p| p.amplitude >= PROBLEM_AMPLITUDE_RAD_S && p.ratio >= MIN_RATIO)
        .cloned()
        .collect();
    out.peaks = peaks;
}

/// Amplitude spectrum of a short window, per axis, from 0 to Nyquist.
pub fn spectrum(samples: &[[f64; 3]], fs: f64) -> (Vec<[f64; 3]>, f64) {
    let n = samples.len();
    assert!(n >= 2);
    let size = n.next_power_of_two();
    let hann: Vec<f64> = (0..n)
        .map(|i| 0.5 - 0.5 * (TAU * i as f64 / (n - 1) as f64).cos())
        .collect();
    let window_sum: f64 = hann.iter().sum();
    let mut bins = vec![[0.0; 3]; size / 2 + 1];
    for axis in 0..3 {
        let mean = samples.iter().map(|s| s[axis]).sum::<f64>() / n as f64;
        let mut re = vec![0.0; size];
        let mut im = vec![0.0; size];
        for i in 0..n {
            re[i] = (samples[i][axis] - mean) * hann[i];
        }
        fft(&mut re, &mut im);
        for k in 0..=size / 2 {
            bins[k][axis] = 2.0 * re[k].hypot(im[k]) / window_sum;
        }
    }
    (bins, fs / size as f64)
}

/// In-place radix-2 FFT. Length must be a power of two.
pub fn fft(re: &mut [f64], im: &mut [f64]) {
    let n = re.len();
    assert_eq!(n, im.len());
    assert!(n.is_power_of_two());
    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let angle = -TAU / len as f64;
        let (wi, wr) = angle.sin_cos();
        for start in (0..n).step_by(len) {
            let (mut cr, mut ci) = (1.0, 0.0);
            for k in 0..len / 2 {
                let a = start + k;
                let b = a + len / 2;
                let tr = re[b] * cr - im[b] * ci;
                let ti = re[b] * ci + im[b] * cr;
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
                let next = cr * wr - ci * wi;
                ci = cr * wi + ci * wr;
                cr = next;
            }
        }
        len <<= 1;
    }
}

fn find_peaks(bins: &[[f64; 3]], df: f64) -> Vec<Peak> {
    let n = bins.len();
    let mags: Vec<f64> = bins.iter().map(|a| a[0].max(a[1]).max(a[2])).collect();
    let first = ((F_MIN_HZ / df).ceil() as usize).max(1);
    if n < first + 3 {
        return Vec::new();
    }
    let mut floor_values: Vec<f64> = mags[first..n - 1].to_vec();
    let floor = median(&mut floor_values).max(1e-12);
    let mut found: Vec<Peak> = Vec::new();
    for k in first..n - 1 {
        let v = mags[k];
        if v < MIN_REPORT_AMPLITUDE || v < mags[k - 1] || v < mags[k + 1] {
            continue;
        }
        let ratio = v / floor;
        if ratio < MIN_RATIO {
            continue;
        }
        let left = mags[k - 1];
        let right = mags[k + 1];
        let denom = left - 2.0 * v + right;
        let delta = if denom < 0.0 {
            (0.5 * (left - right) / denom).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        let (amplitude, scale) = if denom < 0.0 {
            let top = (v - (left - right).powi(2) / (8.0 * denom)).max(v);
            (top, top / v)
        } else {
            (v, 1.0)
        };
        found.push(Peak {
            frequency_hz: (k as f64 + delta) * df,
            amplitude,
            axes: bins[k].map(|a| a * scale),
            ratio,
            harmonic: false,
            motor: None,
        });
    }
    found.sort_by(|a, b| b.amplitude.total_cmp(&a.amplitude));
    let separation = (2.5 * df).max(1.0);
    let mut kept: Vec<Peak> = Vec::new();
    for peak in found {
        if kept
            .iter()
            .any(|p| (p.frequency_hz - peak.frequency_hz).abs() < separation)
        {
            continue;
        }
        kept.push(peak);
        if kept.len() == MAX_PEAKS {
            break;
        }
    }
    kept
}

fn axis_name(index: usize) -> &'static str {
    match index {
        0 => "x (roll)",
        1 => "y (pitch)",
        _ => "z (yaw)",
    }
}

/// Real frequencies that a log at `fs` shows at `f`, up to `F_MAX_HZ`.
fn folded(f: f64, fs: f64) -> Vec<f64> {
    (1..)
        .flat_map(|k| [k as f64 * fs - f, k as f64 * fs + f])
        .take_while(|&real| real <= F_MAX_HZ)
        .collect()
}

/// Short plain-English report.
pub fn render(report: &LogReport) -> String {
    let mut out = String::new();
    out.push_str(&format!(
        "Blocks: {} good, {} gaps, damaged/truncated data skipped: {} bytes in {} places\n",
        report.good_blocks, report.gaps, report.skipped_bytes, report.skipped_regions
    ));
    if report.flights.is_empty() {
        out.push_str("Result: not enough data: no valid log blocks found.\n");
        return out;
    }
    for fl in &report.flights {
        out.push_str(&format!(
            "Flight {}: {} records in {} blocks, {:.3} s",
            fl.flight, fl.records, fl.blocks, fl.duration_s
        ));
        if let Some(fs) = fl.sample_rate_hz {
            let source = if fl.fast { "bursts" } else { "from timestamps" };
            out.push_str(&format!(
                ", {fs:.0} Hz {source}, {} samples ({:.2} s) analysed\n",
                fl.used_samples, fl.used_duration_s
            ));
        } else {
            out.push('\n');
        }
        let fs = fl.sample_rate_hz.unwrap_or(0.0);
        // Above half the log rate, a frequency appears at a wrong place.
        let slow = fs < 2.0 * F_MAX_HZ;
        if let Some(reason) = &fl.not_enough {
            out.push_str(&format!("  Result: {reason}\n"));
            out.push_str("  Motor speed: not enough data (no usable speed data for this window); cannot name one motor.\n");
            continue;
        }
        if fl.peaks.is_empty() {
            out.push_str("  Gyro peaks: none above the noise floor.\n");
        } else {
            out.push_str("  Gyro peaks:\n");
            for peak in fl.peaks.iter().take(REPORT_PEAKS) {
                let main_axis = (0..3)
                    .max_by(|&a, &b| peak.axes[a].total_cmp(&peak.axes[b]))
                    .unwrap_or(0);
                let parts: Vec<String> = (0..3)
                    .map(|i| format!("{}={:.2}", axis_name(i), peak.axes[i]))
                    .collect();
                out.push_str(&format!(
                    "    {:.1} Hz: {:.2} rad/s on {}{} ({})\n",
                    peak.frequency_hz,
                    peak.amplitude,
                    axis_name(main_axis),
                    if peak.harmonic && folded(peak.frequency_hz, fs).is_empty() {
                        ", 2x harmonic present"
                    } else {
                        ""
                    },
                    parts.join(", ")
                ));
                if let Some(id) = peak.motor {
                    out.push_str(&format!("      Speed matches motor {id}.\n"));
                }
            }
        }
        if fl.problems.is_empty() {
            out.push_str(&format!(
                "  Result: no significant vibration problem found (alarm threshold {PROBLEM_AMPLITUDE_RAD_S:.2} rad/s, estimate).\n"
            ));
        } else {
            for peak in &fl.problems {
                out.push_str(&format!(
                    "  Vibration problem: {:.1} Hz at {:.2} rad/s.\n",
                    peak.frequency_hz, peak.amplitude
                ));
                if let Some(id) = peak.motor {
                    out.push_str(&format!(
                        "    Check the propeller and bearings of motor {id}.\n"
                    ));
                    continue;
                }
                let others = folded(peak.frequency_hz, fs);
                if !others.is_empty() {
                    let list: Vec<String> = others.iter().map(|f| format!("{f:.0} Hz")).collect();
                    out.push_str(&format!(
                        "    The log is too slow to be sure of the frequency: it could also be {}.\n",
                        list.join(", ")
                    ));
                    out.push_str("    Check the propellers (balance and damage), screws and motor bearings, then frame resonance (loose frame, arm or board screws).\n");
                } else if peak.harmonic {
                    out.push_str(&format!(
                        "    A 2x harmonic near {:.0} Hz is present: likely a motor, propeller or bearing.\n",
                        2.0 * peak.frequency_hz
                    ));
                    out.push_str("    Check the propeller (balance and damage), screws and motor bearings, and the frame for loose parts.\n");
                } else {
                    out.push_str("    No clear 2x harmonic: check for frame resonance (loose frame, arm or board screws).\n");
                    out.push_str(
                        "    Also check the propeller, screw and bearing of the motors.\n",
                    );
                }
            }
            if !fl.fast {
                out.push_str("  Motor speed: not enough data (no usable speed data for this window); cannot say which motor.\n");
            } else if fl.problems.iter().any(|p| p.motor.is_none()) {
                out.push_str("  Some peaks have no unique, consistent motor speed match.\n");
            }
        }
        if fl.fast {
            out.push_str("  Short events between bursts may be missed. Frequencies above 1000 Hz can appear lower. A speed match suggests a motor to inspect.\n");
        }
        if slow {
            out.push_str(&format!(
                "  Limit: at {fs:.0} Hz, a vibration above {:.0} Hz appears at a lower frequency, and is missed if it lands under {F_MIN_HZ:.0} Hz.\n",
                fs / 2.0
            ));
        }
        if !fl.fast && fl.problems.is_empty() {
            out.push_str("  Motor speed: not enough data (no usable speed data for this window); cannot name one motor.\n");
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_sines_give_frequency_and_amplitude() {
        for &(fs, f, amp, n) in &[
            (400.0, 68.0, 0.50, 1600),
            (400.0, 123.4, 0.25, 1600),
            (1000.0, 150.0, 1.00, 3000),
        ] {
            let samples: Vec<[f64; 3]> = (0..n)
                .map(|i| {
                    let t = i as f64 / fs;
                    let s = amp * (TAU * f * t + 0.3).sin();
                    [s, 0.0, 0.0]
                })
                .collect();
            let (bins, df) = spectrum(&samples, fs);
            let peaks = find_peaks(&bins, df);
            assert!(!peaks.is_empty(), "no peak for {f} Hz");
            let p = &peaks[0];
            assert!(
                (p.frequency_hz - f).abs() <= (2.0 * df).max(0.5),
                "wanted {f} Hz, got {} Hz",
                p.frequency_hz
            );
            assert!(
                (p.amplitude - amp).abs() <= 0.03 * amp + 0.01,
                "wanted amplitude {amp}, got {}",
                p.amplitude
            );
        }
    }

    #[test]
    fn fft_matches_direct_dft() {
        let x = [0.0, 1.0, 0.0, -1.5, 0.25, 0.5, -0.75, 0.1];
        let mut re = x.to_vec();
        let mut im = vec![0.0; x.len()];
        fft(&mut re, &mut im);
        for k in 0..x.len() {
            let mut dr = 0.0;
            let mut di = 0.0;
            for (i, &v) in x.iter().enumerate() {
                let angle = -TAU * (k * i) as f64 / x.len() as f64;
                dr += v * angle.cos();
                di += v * angle.sin();
            }
            assert!((re[k] - dr).abs() < 1e-9);
            assert!((im[k] - di).abs() < 1e-9);
        }
    }
}
