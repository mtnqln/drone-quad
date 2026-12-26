//! Equal-budget CLI tuning parameters, deterministic R-sequence sampler, and TSV persistence.

use std::fs;
use std::io;
use std::path::Path;

pub const DIM: usize = 11;
pub const N_QUASI: usize = 48;
pub const N_REFINE: usize = 48;
pub const TOP_K_CHOOSE: usize = 7; // + default = 8 configs evaluated on CHOOSE_BASE

/// Disjoint pre-registered seed bases (`README.md`).
pub const TRAIN_BASE: u64 = 0xD100_0000;
pub const CHOOSE_BASE: u64 = 0xD101_0000;
pub const FINAL_BASE: u64 = 0xD102_0000;
pub const ATTACK_BASE: u64 = 0xD103_0000;

/// 11-dimensional Betaflight CLI tuning vector (PID, feedforward, filters).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BfParams {
    pub angle_p_gain: u16,
    pub angle_feedforward: u16,
    pub p_rp: u16,
    pub i_rp: u16,
    pub d_rp: u16,
    pub f_rp: u16,
    pub p_yaw: u16,
    pub i_yaw: u16,
    pub gyro_lpf1_hz: u16,
    pub dterm_lpf1_hz: u16,
    pub gyro_notch1_hz: u16,
}

fn lerp_u16(lo: f64, hi: f64, u: f64) -> u16 {
    let t = u.clamp(0.0, 1.0);
    (lo + (hi - lo) * t).round() as u16
}

impl BfParams {
    /// Decode a unit vector `u` in `[0, 1]^11` into concrete CLI integer parameters.
    pub fn from_unit(u: &[f64]) -> Self {
        assert!(u.len() >= DIM, "expected at least {DIM} coordinates");
        let notch = if u[10] < 0.25 {
            0
        } else {
            lerp_u16(35.0, 110.0, (u[10] - 0.25) / 0.75)
        };
        Self {
            angle_p_gain: lerp_u16(25.0, 160.0, u[0]),
            angle_feedforward: lerp_u16(0.0, 150.0, u[1]),
            p_rp: lerp_u16(20.0, 130.0, u[2]),
            i_rp: lerp_u16(20.0, 180.0, u[3]),
            d_rp: lerp_u16(10.0, 85.0, u[4]),
            f_rp: lerp_u16(0.0, 220.0, u[5]),
            p_yaw: lerp_u16(20.0, 130.0, u[6]),
            i_yaw: lerp_u16(20.0, 180.0, u[7]),
            gyro_lpf1_hz: lerp_u16(60.0, 350.0, u[8]),
            dterm_lpf1_hz: lerp_u16(30.0, 150.0, u[9]),
            gyro_notch1_hz: notch,
        }
    }

    /// Format CLI lines to override Betaflight defaults via `--config`.
    pub fn to_cli(self) -> String {
        let cutoff = if self.gyro_notch1_hz > 0 {
            ((u32::from(self.gyro_notch1_hz) * 7) / 10).max(20) as u16
        } else {
            0
        };
        format!(
            "set simplified_pids_mode = OFF\n\
             set simplified_gyro_filter = OFF\n\
             set simplified_dterm_filter = OFF\n\
             set angle_p_gain = {}\n\
             set angle_feedforward = {}\n\
             set p_roll = {}\n\
             set p_pitch = {}\n\
             set i_roll = {}\n\
             set i_pitch = {}\n\
             set d_roll = {}\n\
             set d_pitch = {}\n\
             set d_max_roll = {}\n\
             set d_max_pitch = {}\n\
             set f_roll = {}\n\
             set f_pitch = {}\n\
             set p_yaw = {}\n\
             set i_yaw = {}\n\
             set gyro_lpf1_dyn_min_hz = 0\n\
             set gyro_lpf1_static_hz = {}\n\
             set dterm_lpf1_dyn_min_hz = 0\n\
             set dterm_lpf1_static_hz = {}\n\
             set gyro_notch1_hz = {}\n\
             set gyro_notch1_cutoff = {}\n",
            self.angle_p_gain,
            self.angle_feedforward,
            self.p_rp,
            self.p_rp,
            self.i_rp,
            self.i_rp,
            self.d_rp,
            self.d_rp,
            self.d_rp,
            self.d_rp,
            self.f_rp,
            self.f_rp,
            self.p_yaw,
            self.i_yaw,
            self.gyro_lpf1_hz,
            self.dterm_lpf1_hz,
            self.gyro_notch1_hz,
            cutoff,
        )
    }

    /// Compact comma-separated representation for CLI arguments and logs.
    pub fn to_csv(self) -> String {
        format!(
            "{},{},{},{},{},{},{},{},{},{},{}",
            self.angle_p_gain,
            self.angle_feedforward,
            self.p_rp,
            self.i_rp,
            self.d_rp,
            self.f_rp,
            self.p_yaw,
            self.i_yaw,
            self.gyro_lpf1_hz,
            self.dterm_lpf1_hz,
            self.gyro_notch1_hz,
        )
    }

    /// Parse from the 11-field comma-separated form produced by [`Self::to_csv`].
    pub fn from_csv(s: &str) -> Option<Self> {
        let vals: Vec<u16> = s
            .trim()
            .split(',')
            .map(|x| x.trim().parse().ok())
            .collect::<Option<_>>()?;
        if vals.len() != DIM {
            return None;
        }
        Some(Self {
            angle_p_gain: vals[0],
            angle_feedforward: vals[1],
            p_rp: vals[2],
            i_rp: vals[3],
            d_rp: vals[4],
            f_rp: vals[5],
            p_yaw: vals[6],
            i_yaw: vals[7],
            gyro_lpf1_hz: vals[8],
            dterm_lpf1_hz: vals[9],
            gyro_notch1_hz: vals[10],
        })
    }
}

/// Deterministic R-sequence (generalized golden ratio) sample in `[0, 1)^dim`.
pub fn quasi_sample(dim: usize, idx: usize) -> Vec<f64> {
    let d = dim.max(1) as i32;
    let mut g = 1.5_f64;
    for _ in 0..30 {
        let f = g.powi(d + 1) - g - 1.0;
        let df = f64::from(d + 1) * g.powi(d) - 1.0;
        g -= f / df;
    }
    let n = (idx + 1) as f64;
    (0..dim)
        .map(|j| (0.5 + n * g.powi(-(j as i32 + 1))).fract())
        .collect()
}

/// One persisted tuning evaluation record.
#[derive(Clone, Debug)]
pub struct TrialRecord {
    pub stage: String,
    pub idx: usize,
    pub u: Vec<f64>,
    pub loss: f64,
    pub crashed: bool,
    pub angle_err_deg: f64,
    pub delay_ms: f64,
    pub overshoot_pct: f64,
    pub motor_act_du_ms: f64,
}

impl TrialRecord {
    pub fn to_tsv_line(&self) -> String {
        let u_str = self
            .u
            .iter()
            .map(|x| format!("{x:.6}"))
            .collect::<Vec<_>>()
            .join(",");
        let csv = BfParams::from_unit(&self.u).to_csv();
        format!(
            "{}\t{}\t{:.6}\t{}\t{:.4}\t{:.3}\t{:.3}\t{:.3}\t{}\t{}\n",
            self.stage,
            self.idx,
            self.loss,
            u8::from(self.crashed),
            self.angle_err_deg,
            self.delay_ms,
            self.overshoot_pct,
            self.motor_act_du_ms,
            u_str,
            csv
        )
    }

    pub fn from_tsv_line(line: &str) -> Option<Self> {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            return None;
        }
        let cols: Vec<&str> = line.split('\t').collect();
        if cols.len() < 9 {
            return None;
        }
        let u: Vec<f64> = cols[8]
            .split(',')
            .map(|x| x.parse::<f64>().ok())
            .collect::<Option<_>>()?;
        if u.len() != DIM {
            return None;
        }
        Some(Self {
            stage: cols[0].to_string(),
            idx: cols[1].parse().ok()?,
            loss: cols[2].parse().ok()?,
            crashed: cols[3] == "1",
            angle_err_deg: cols[4].parse().ok()?,
            delay_ms: cols[5].parse().ok()?,
            overshoot_pct: cols[6].parse().ok()?,
            motor_act_du_ms: cols[7].parse().ok()?,
            u,
        })
    }
}

/// Load previously recorded trials from a TSV file (returns empty if missing).
pub fn load_trials(path: &Path) -> io::Result<Vec<TrialRecord>> {
    if !path.is_file() {
        return Ok(Vec::new());
    }
    let text = fs::read_to_string(path)?;
    Ok(text
        .lines()
        .filter_map(TrialRecord::from_tsv_line)
        .collect())
}

/// Append one trial record to a TSV file (creating parent directories if needed).
pub fn append_trial(path: &Path, rec: &TrialRecord) -> io::Result<()> {
    use std::io::Write;
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    let mut f = fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(path)?;
    f.write_all(rec.to_tsv_line().as_bytes())?;
    f.flush()
}

/// Quantize decoded parameters to deduplicate identical CLI candidates before `choose`.
pub fn param_key(u: &[f64]) -> String {
    BfParams::from_unit(u).to_csv()
}

/// Select the top `k` distinct candidates ordered by ascending loss.
pub fn top_distinct(records: &[TrialRecord], k: usize) -> Vec<TrialRecord> {
    let mut sorted = records.to_vec();
    sorted.sort_unstable_by(|a, b| a.loss.total_cmp(&b.loss));
    let mut out: Vec<TrialRecord> = Vec::new();
    for r in sorted {
        let key = param_key(&r.u);
        if !out.iter().any(|prev| param_key(&prev.u) == key) {
            out.push(r);
            if out.len() >= k {
                break;
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bf_params_bounds_and_csv_roundtrip() {
        let p_lo = BfParams::from_unit(&[0.0; DIM]);
        assert_eq!(p_lo.angle_p_gain, 25);
        assert_eq!(p_lo.gyro_notch1_hz, 0);
        assert_eq!(BfParams::from_csv(&p_lo.to_csv()), Some(p_lo));

        let p_hi = BfParams::from_unit(&[1.0; DIM]);
        assert_eq!(p_hi.angle_p_gain, 160);
        assert_eq!(p_hi.gyro_notch1_hz, 110);
        assert!(p_hi.to_cli().contains("set gyro_notch1_cutoff = 77"));
        assert!(p_hi.to_cli().contains("set simplified_pids_mode = OFF"));
        assert_eq!(BfParams::from_csv(&p_hi.to_csv()), Some(p_hi));
    }

    #[test]
    fn tsv_roundtrip_and_dedup() {
        let u = quasi_sample(DIM, 3);
        let rec = TrialRecord {
            stage: "quasi".to_string(),
            idx: 3,
            u: u.clone(),
            loss: 0.85,
            crashed: false,
            angle_err_deg: 6.5,
            delay_ms: 48.0,
            overshoot_pct: 2.1,
            motor_act_du_ms: 31.2,
        };
        let line = rec.to_tsv_line();
        let back = TrialRecord::from_tsv_line(&line).expect("parse tsv");
        assert_eq!(back.stage, "quasi");
        assert_eq!(back.idx, 3);
        assert!(!back.crashed);
        assert_eq!(param_key(&back.u), param_key(&u));

        let mut worse = rec.clone();
        worse.loss = 1.2;
        let top = top_distinct(&[worse, rec], 5);
        assert_eq!(top.len(), 1);
        assert!((top[0].loss - 0.85).abs() < 1e-6);
    }
}
