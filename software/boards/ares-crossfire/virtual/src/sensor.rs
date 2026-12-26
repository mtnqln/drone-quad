//! MPU-6050 and MPU-6500 on the I2C bus. Registers from RM-MPU-6000A-00 (rev 4.0 read here), times
//! from PS-MPU-6000A. What differs in the MPU-6500 (identity 0x70, PWR_MGMT_1 = 1 after a reset)
//! comes from its driver in `drivers`, not from its manual: *not verified*.
use crate::{Ps, MS, NEVER, US};

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Model {
    Mpu6050,
    Mpu6500,
    /// Another identity, the registers of an MPU-6050.
    Other(u8),
}

/// deg/s and g at a date.
pub type Motion = fn(Ps) -> ([f64; 3], [f64; 3]);
pub fn at_rest(_: Ps) -> ([f64; 3], [f64; 3]) {
    ([0.; 3], [0., 0., 1.])
}

#[derive(Clone, Copy)]
pub struct SensorConfig {
    pub model: Option<Model>,
    /// Without an answer after the power and after a DEVICE_RESET.
    pub start: Ps,
    pub reset: Ps,
    /// Its own clock, 1 is right.
    pub speed: f64,
    pub motion: Motion,
    /// Random part of the readings, in counts.
    pub noise: i32,
}

impl Default for SensorConfig {
    fn default() -> Self {
        Self {
            model: Some(Model::Mpu6050),
            // PS-MPU-6000A 6.3: 20 ms typical, 100 ms at most.
            start: 20 * MS,
            reset: 20 * MS,
            speed: 1.,
            motion: at_rest,
            noise: 3,
        }
    }
}

#[derive(Clone)]
pub struct Sensor {
    pub config: SensorConfig,
    registers: [u8; 128],
    ready: Ps,
    awake: Ps,
    /// Next register. It stays between transfers.
    pointer: u8,
    /// The next byte written is a register number.
    begins: bool,
    seen: u64,
    /// Values taken at the start of a reading, so that its bytes belong together.
    burst: [u8; 14],
    pub silent: bool,
    frozen: Option<u64>,
}

const PWR_MGMT_1: usize = 0x6b;

impl Sensor {
    pub fn new(config: SensorConfig) -> Self {
        let mut this = Self {
            config,
            registers: [0; 128],
            ready: config.start,
            awake: NEVER,
            pointer: 0,
            begins: true,
            seen: 0,
            burst: [0; 14],
            silent: false,
            frozen: None,
        };
        this.clear();
        this
    }
    fn is_6500(&self) -> bool {
        self.config.model == Some(Model::Mpu6500)
    }
    fn clear(&mut self) {
        self.registers = [0; 128];
        self.registers[0x75] = match self.config.model {
            Some(Model::Mpu6500) => 0x70,
            Some(Model::Other(id)) => id,
            _ => 0x68,
        };
        // Register map, section 3: 107 is 0x40, asleep.
        self.registers[PWR_MGMT_1] = if self.is_6500() { 1 } else { 0x40 };
        self.awake = if self.is_6500() { self.ready } else { NEVER };
    }
    pub fn answers(&self, now: Ps) -> bool {
        self.config.model.is_some() && !self.silent && now >= self.ready
    }

    /// Number of the sample at a date: 8 kHz without filter, else 1 kHz, then the divider.
    fn sample(&self, now: Ps) -> u64 {
        if now < self.awake {
            return 0;
        }
        let filter = self.registers[0x1a] & 7;
        let base = if filter == 0 || filter == 7 {
            125
        } else {
            1000
        };
        let period = (base * US) as f64 * (f64::from(self.registers[0x19]) + 1.);
        let sample = ((now - self.awake) as f64 * self.config.speed / period) as u64;
        self.frozen.map_or(sample, |f| sample.min(f))
    }
    pub fn freeze(&mut self, now: Ps) {
        self.frozen = Some(self.sample(now));
    }
    fn measure(&mut self, now: Ps) {
        let sample = self.sample(now);
        self.burst = [0; 14];
        // Asleep, or no sample yet. The gyro settles in 30 ms, not modelled.
        if sample == 0 {
            return;
        }
        let (gyro, accel) = (self.config.motion)(now);
        let amplitude = self.config.noise;
        let noise = |i: u64| {
            let mut x = (sample * 8 + i).wrapping_mul(0x9e37_79b9_7f4a_7c15);
            x ^= x >> 29;
            x = x.wrapping_mul(0xbf58_476d_1ce4_e5b9) >> 40;
            x as i32 % (2 * amplitude + 1) - amplitude
        };
        let gyro_scale = 131. / f64::from(1 << (self.registers[0x1b] >> 3 & 3));
        let accel_scale = 16384. / f64::from(1 << (self.registers[0x1c] >> 3 & 3));
        for i in 0..3 {
            let count = |x: f64, n| ((x.round() as i32) + noise(n)).clamp(-32768, 32767) as i16;
            let a = count(accel[i] * accel_scale, i as u64).to_be_bytes();
            let g = count(gyro[i] * gyro_scale, 4 + i as u64).to_be_bytes();
            self.burst[2 * i..][..2].copy_from_slice(&a);
            self.burst[8 + 2 * i..][..2].copy_from_slice(&g);
        }
    }

    pub fn stop(&mut self) {
        self.begins = true;
    }
    /// Start of a reading, after its address.
    pub fn begin_read(&mut self, now: Ps) {
        self.measure(now);
    }
    /// A master that is not stopped in time also reads what follows. Without a sensor behind this one
    /// and without FIFO, these registers have no effect.
    pub fn read(&mut self, now: Ps) -> u8 {
        let at = self.pointer & 0x7f;
        self.pointer = at + 1;
        match at {
            0x3a => {
                let sample = self.sample(now);
                let new = sample != self.seen && self.registers[0x38] & 1 != 0;
                self.seen = sample;
                u8::from(new)
            }
            0x3b..=0x48 => self.burst[at as usize - 0x3b],
            _ => self.registers[at as usize],
        }
    }
    /// The first byte is the number of the register.
    pub fn write(&mut self, x: u8, now: Ps) -> Result<(), String> {
        if std::mem::take(&mut self.begins) {
            self.pointer = x;
            return Ok(());
        }
        let at = self.pointer;
        self.pointer = at.wrapping_add(1);
        match (at, x) {
            (0x6b, _) if x & 0x80 != 0 => {
                self.ready = now + self.config.reset;
                self.clear();
            }
            (0x6b, _) => {
                let slept = self.registers[PWR_MGMT_1] & 0x40 != 0;
                if x & 0x40 != 0 {
                    self.awake = NEVER;
                } else if slept {
                    self.awake = now;
                }
                self.registers[PWR_MGMT_1] = x;
            }
            (0x19..=0x1c | 0x38, _) => self.registers[at as usize] = x,
            (0x1d, _) if self.is_6500() => self.registers[0x1d] = x,
            _ => {
                return Err(format!(
                    "sensor register {at:#04x} = {x:#04x} is not modelled"
                ))
            }
        }
        Ok(())
    }
}
