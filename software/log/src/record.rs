use crate::RECORD_BYTES;

// Codes per unit.
pub(crate) const GYRO: f32 = 900.;
const ACCEL: f32 = 200.;
const ANGLE: f32 = 10_000.;
const AXIS: f32 = 1000.;
const LOAD: f32 = 1000.;
const LEVEL: f32 = 250.;

const NAN: i16 = i16::MIN;
const MINUS_INF: i16 = i16::MIN + 1;
const PLUS_INF: i16 = i16::MAX;
const LIMIT: i16 = i16::MAX - 1;
const LEVEL_LIMIT: u8 = 254;
const LEVEL_INVALID: u8 = 255;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Record {
    /// Low 32 bits of the clock in µs. Wraps after about 71.6 minutes.
    pub date_us: u32,
    /// Raw gyro in rad/s.
    pub gyro: [f32; 3],
    /// Raw accelerometer in m/s².
    pub accel: [f32; 3],
    /// Estimated roll, pitch and yaw in rad.
    pub angles: [f32; 3],
    /// Pilot request in rad, rad and rad/s. NaN without a radio frame.
    pub axes: [f32; 3],
    /// Pilot throttle, 0 to 1. NaN without a radio frame.
    pub throttle: f32,
    /// Motor commands, 0 to 1.
    pub motors: [f32; 4],
    /// 0 idle, 1 pilot, 2 descent, 3 cut, 4 stop.
    pub mode: u8,
    /// Raw voltage channel of the converter, 65535 when missing.
    pub battery: u16,
    /// Work time divided by the loop period.
    pub load: f32,
    /// Records lost since the start of the flight. The writer fills it.
    pub dropped: u16,
}

pub(crate) fn signed(v: f32, scale: f32) -> [u8; 2] {
    let x = v * scale;
    let code = if x.abs() <= f32::from(LIMIT) {
        (x + if x < 0. { -0.5 } else { 0.5 }) as i16
    } else if v.is_nan() {
        NAN
    } else if v.is_infinite() {
        if v > 0. {
            PLUS_INF
        } else {
            MINUS_INF
        }
    } else if v > 0. {
        LIMIT
    } else {
        -LIMIT
    };
    code.to_le_bytes()
}

fn level(v: f32) -> u8 {
    if !v.is_finite() {
        return LEVEL_INVALID;
    }
    // The cast turns negative values into 0.
    ((v * LEVEL + 0.5) as u8).min(LEVEL_LIMIT)
}

fn from_level(code: u8) -> f32 {
    if code == LEVEL_INVALID {
        f32::NAN
    } else {
        f32::from(code) / LEVEL
    }
}

impl Record {
    #[inline]
    pub fn encode(&self) -> [u8; RECORD_BYTES] {
        let mut b = [0; RECORD_BYTES];
        b[..4].copy_from_slice(&self.date_us.to_le_bytes());
        for i in 0..3 {
            b[4 + 2 * i..][..2].copy_from_slice(&signed(self.gyro[i], GYRO));
            b[10 + 2 * i..][..2].copy_from_slice(&signed(self.accel[i], ACCEL));
            b[16 + 2 * i..][..2].copy_from_slice(&signed(self.angles[i], ANGLE));
            b[22 + 2 * i..][..2].copy_from_slice(&signed(self.axes[i], AXIS));
        }
        b[28] = level(self.throttle);
        for i in 0..4 {
            b[29 + i] = level(self.motors[i]);
        }
        b[33] = self.mode;
        b[34..36].copy_from_slice(&self.battery.to_le_bytes());
        b[36..38].copy_from_slice(&signed(self.load, LOAD));
        b[38..].copy_from_slice(&self.dropped.to_le_bytes());
        b
    }

    pub fn decode(b: &[u8; RECORD_BYTES]) -> Self {
        let signed = |at: usize, scale: f32| decode_signed([b[at], b[at + 1]], scale);
        let three = |at: usize, scale| [0, 2, 4].map(|i| signed(at + i, scale));
        Self {
            date_us: u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            gyro: three(4, GYRO),
            accel: three(10, ACCEL),
            angles: three(16, ANGLE),
            axes: three(22, AXIS),
            throttle: from_level(b[28]),
            motors: [29, 30, 31, 32].map(|i| from_level(b[i])),
            mode: b[33],
            battery: u16::from_le_bytes([b[34], b[35]]),
            load: signed(36, LOAD),
            dropped: u16::from_le_bytes([b[38], b[39]]),
        }
    }
}

pub(crate) fn decode_signed(bytes: [u8; 2], scale: f32) -> f32 {
    match i16::from_le_bytes(bytes) {
        NAN => f32::NAN,
        MINUS_INF => f32::NEG_INFINITY,
        PLUS_INF => f32::INFINITY,
        code => f32::from(code) / scale,
    }
}
