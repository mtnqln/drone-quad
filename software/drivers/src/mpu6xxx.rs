//! MPU-6050 and MPU-6500 accelerometer and gyro over I2C, register level, integer only.
//!
//! Sources:
//! - InvenSense MPU-6000 / MPU-6050 Register Map (RM-MPU-6000A-00 rev 4.2) and Product Spec (rev 3.4).
//! - InvenSense MPU-6500 Register Map (RM-MPU-6500A-00 rev 2.1) and Product Spec (rev 1.1).
//!
//! Configured with `DLPF_CFG = 0` (`CONFIG = 0x00`) and `SMPLRT_DIV = 0` (8 kHz internal gyro
//! output rate, ~0.98 ms gyro delay on MPU-6050 / ~0.97 ms on MPU-6500 vs 1.9 / 2.9 ms with
//! `DLPF_CFG = 1`). Reads gyro alone (6 bytes) each loop and `INT_STATUS` + accelerometer
//! (7 bytes) at 500 Hz. No floating-point math so targets without an FPU link no soft-float.
use crate::icm42688::Rotation;

/// Default 7-bit I2C address when AD0 is low.
pub const ADDR_LOW: u8 = 0x68;
/// Alternate 7-bit I2C address when AD0 is high.
pub const ADDR_HIGH: u8 = 0x69;

/// `DLPF_CFG = 0`: 8 kHz gyro output rate (256 Hz BW / 0.98 ms delay on MPU-6050;
/// 250 Hz BW / 0.97 ms delay on MPU-6500). Required for > 1 kHz loops and lowest sensor lag.
pub const DLPF_CFG: u8 = 0x00;
/// Internal gyro sample period with `DLPF_CFG = 0` and `SMPLRT_DIV = 0` (8 kHz -> 125 µs).
pub const GYRO_ODR_US: u64 = 125;
/// Nominal accelerometer + `INT_STATUS` read rate in Hz (matches the 500 Hz slow kernel).
pub const ACCEL_HZ: u32 = 500;
/// Nominal interval between accelerometer reads in µs (2000 µs at 500 Hz).
pub const ACCEL_PERIOD_US: u64 = 1_000_000 / ACCEL_HZ as u64;
/// Gyro-only I2C burst size (`GYRO_XOUT_H..=GYRO_ZOUT_L`, `0x43..=0x48`).
pub const I2C_GYRO_BYTES: usize = 6;
/// Accelerometer-only I2C burst size (`ACCEL_XOUT_H..=ACCEL_ZOUT_L`, `0x3B..=0x40`).
pub const I2C_ACCEL_BYTES: usize = 6;
/// Contiguous `INT_STATUS` + accelerometer I2C burst size (`0x3A..=0x40`).
pub const I2C_ACCEL_STATUS_BYTES: usize = 7;

const SMPLRT_DIV: u8 = 0x19;
const CONFIG: u8 = 0x1a;
const GYRO_CONFIG: u8 = 0x1b;
const ACCEL_CONFIG: u8 = 0x1c;
/// MPU-6500 only: accelerometer DLPF register (`A_DLPFCFG = 1` -> 184 Hz BW, 1 kHz ODR).
const ACCEL_CONFIG2: u8 = 0x1d;
const INT_ENABLE: u8 = 0x38;
const INT_STATUS: u8 = 0x3a;
const GYRO_XOUT_H: u8 = 0x43;
const PWR_MGMT_1: u8 = 0x6b;
const WHO_AM_I: u8 = 0x75;

const ID_MPU6050: u8 = 0x68;
const ID_MPU6500: u8 = 0x70;
const DEVICE_RESET: u8 = 0x80;
/// Wake up and select PLL clock source (recommended by both register maps).
const CLK_PLL: u8 = 0x01;
/// MPU-6500 accelerometer DLPF: `A_DLPFCFG = 1` (184 Hz BW, 1 kHz ODR, anti-aliasing for 500 Hz).
const MPU6500_ACCEL_DLPF: u8 = 0x01;
/// ±2000 deg/s (`FS_SEL = 3`, `FCHOICE_B = 0`).
const GYRO_2000DPS: u8 = 0x18;
/// ±16 g (`AFS_SEL = 3`).
const ACCEL_16G: u8 = 0x18;
const DATA_RDY: u8 = 0x01;

const POWER_UP_US: u64 = 10_000;
/// Both register maps specify up to 100 ms after DEVICE_RESET.
const RESET_US: u64 = 100_000;
/// Gyro wake margin (datasheet typical 30 to 35 ms).
const SETTLE_US: u64 = 50_000;
/// Total startup budget. Choice.
pub const INIT_LIMIT_US: u64 = 350_000;
/// Oldest sample repeated on transient read errors.
pub const MAX_AGE_US: u64 = 2500;
/// Identical consecutive raw gyro readings treated as a frozen sensor at 1 kHz (50 ms).
pub const FROZEN_LIMIT: u16 = 50;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Chip {
    Mpu6050,
    Mpu6500,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BusError {
    Nack,
    Arbitration,
    Timeout,
    /// Bus stayed busy or SDA/SCL stuck low; caller may run clock-pulse recovery.
    Stuck,
}

/// I2C register access provided by the board layer. Every call must finish in a bounded time.
pub trait I2cBus {
    fn read(&mut self, addr: u8, register: u8, out: &mut [u8]) -> Result<(), BusError>;
    fn write(&mut self, addr: u8, register: u8, value: u8) -> Result<(), BusError>;
    /// Attempts to release a stuck bus (9 SCL clocks + STOP).
    fn recover(&mut self) -> Result<(), BusError>;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Not a failure: chip is still starting.
    Starting,
    Bus,
    StuckBus,
    /// Identity or status reads 0x00 or 0xFF (open or shorted line).
    NoAnswer,
    /// Unknown WHO_AM_I value.
    Identity(u8),
    Reset,
    /// Register did not read back its written value.
    Config(u8),
    NoData,
    /// All-zero or all-0xFF accelerometer burst.
    Damaged,
    /// An axis hit `i16::MIN` or `i16::MAX`.
    Saturated,
    /// Raw gyro values did not change for 50 ms of fresh readings.
    Frozen,
    Clock,
}

#[derive(Clone, Copy, Debug)]
pub struct Config {
    addr: u8,
    period_us: u64,
    accel_div: u16,
    frozen_limit: u16,
    rotation: Rotation,
}

impl Config {
    /// Supported integer loop rates dividing the 8 kHz `DLPF_CFG = 0` gyro output rate.
    pub fn new(loop_hz: u32, addr: u8, rotation: Rotation) -> Option<Self> {
        if addr != ADDR_LOW && addr != ADDR_HIGH {
            return None;
        }
        let period_us = match loop_hz {
            4000 => 250,
            2000 => 500,
            1000 => 1000,
            500 => 2000,
            250 => 4000,
            200 => 5000,
            _ => return None,
        };
        let accel_div = (loop_hz / ACCEL_HZ).max(1) as u16;
        let frozen_limit = (loop_hz / 20).max(u32::from(FROZEN_LIMIT)) as u16;
        Some(Self {
            addr,
            period_us,
            accel_div,
            frozen_limit,
            rotation,
        })
    }

    pub const fn period_us(&self) -> u64 {
        self.period_us
    }

    /// Number of fast loops per 500 Hz accelerometer + status read.
    pub const fn accel_div(&self) -> u16 {
        self.accel_div
    }

    /// Consecutive identical raw gyro readings that trigger `Fault::Frozen` (50 ms wall time).
    pub const fn frozen_limit(&self) -> u16 {
        self.frozen_limit
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Oldest possible gyro measurement date: one 8 kHz sensor period before the reading.
    pub date_us: u64,
    /// Raw gyro in body axes (±2000 deg/s full scale).
    pub gyro: [i16; 3],
    /// Raw accelerometer in body axes (±16 g full scale), refreshed at 500 Hz.
    pub accel: [i16; 3],
    /// True when the accelerometer was freshly read on this call.
    pub accel_fresh: bool,
    pub chip: Chip,
}

#[derive(Clone, Copy)]
enum Step {
    PowerUp,
    ResetWait,
    Identify,
    Configure(u8),
    Settle,
    Running,
    Failed(Fault),
}

pub struct Mpu6xxx {
    config: Config,
    chip: Option<Chip>,
    step: Step,
    init_us: Option<u64>,
    step_us: u64,
    now_us: u64,
    data_rdy_us: u64,
    last: Option<Sample>,
    last_accel: [i16; 3],
    last_gyro: Option<[i16; 3]>,
    same_count: u16,
    ticks_since_accel: u16,
    accel_pending: bool,
    accel_fault: Option<Fault>,
    problem: Fault,
    tick_fault: Option<Fault>,
}

impl Mpu6xxx {
    pub fn new(config: Config) -> Self {
        Self {
            config,
            chip: None,
            step: Step::PowerUp,
            init_us: None,
            step_us: 0,
            now_us: 0,
            data_rdy_us: 0,
            last: None,
            last_accel: [0; 3],
            last_gyro: None,
            same_count: 0,
            ticks_since_accel: 0,
            accel_pending: false,
            accel_fault: None,
            problem: Fault::Starting,
            tick_fault: Some(Fault::Starting),
        }
    }

    /// Starts the chip again after a fault. Only on the ground.
    pub fn restart(&mut self) {
        *self = Self {
            now_us: self.now_us,
            ..Self::new(self.config)
        };
    }

    pub fn chip(&self) -> Option<Chip> {
        self.chip
    }

    pub const fn is_running(&self) -> bool {
        matches!(self.step, Step::Running)
    }

    /// True when a 500 Hz `INT_STATUS` + accelerometer read is due (or retrying a prior error).
    pub const fn accel_due(&self) -> bool {
        matches!(self.step, Step::Running) && self.accel_pending
    }

    /// Fault from the most recent `poll*`, even when a previous sample was held within `MAX_AGE_US`.
    pub const fn last_fault(&self) -> Option<Fault> {
        self.tick_fault
    }

    fn data_rdy_limit(&self) -> u64 {
        MAX_AGE_US.max(self.config.period_us)
    }

    /// Fast-path read: advances startup, or reads ONLY the 6-byte gyro burst (`0x43..=0x48`).
    /// Call `poll_accel` when `accel_due()` is true (500 Hz), e.g. after motor output emit.
    pub fn poll_gyro(&mut self, bus: &mut impl I2cBus, now_us: u64) -> Result<Sample, Fault> {
        if let Step::Failed(fault) = self.step {
            self.tick_fault = Some(fault);
            return Err(fault);
        }
        if now_us < self.now_us {
            self.last = None;
            self.tick_fault = Some(Fault::Clock);
            return Err(Fault::Clock);
        }
        self.now_us = now_us;
        if !matches!(self.step, Step::Running) {
            self.advance(bus, now_us);
            return match self.step {
                Step::Failed(fault) => {
                    self.tick_fault = Some(fault);
                    Err(fault)
                }
                Step::Running => {
                    self.tick_fault = None;
                    self.last.ok_or(Fault::Starting)
                }
                _ => {
                    self.tick_fault = Some(Fault::Starting);
                    Err(Fault::Starting)
                }
            };
        }

        self.ticks_since_accel = self.ticks_since_accel.saturating_add(1);
        if self.ticks_since_accel >= self.config.accel_div
            || now_us.saturating_sub(self.data_rdy_us) >= ACCEL_PERIOD_US
        {
            self.accel_pending = true;
        }

        match self.read_gyro(bus, now_us) {
            Ok(gyro) => {
                self.last = Some(Sample {
                    date_us: now_us.saturating_sub(GYRO_ODR_US),
                    gyro,
                    accel: self.last_accel,
                    accel_fresh: false,
                    chip: self.chip.unwrap_or(Chip::Mpu6050),
                });
                self.tick_fault = None;
            }
            Err(Fault::Frozen) => {
                self.last = None;
                self.problem = Fault::Frozen;
                self.tick_fault = Some(Fault::Frozen);
                return Err(Fault::Frozen);
            }
            Err(fault) => {
                self.problem = fault;
                self.tick_fault = Some(fault);
            }
        }

        self.last = self
            .last
            .filter(|s| now_us.saturating_sub(s.date_us) <= MAX_AGE_US);
        self.last.ok_or(self.problem)
    }

    /// Slow-path read (500 Hz): reads 7 contiguous bytes (`INT_STATUS` + 6-byte accel, `0x3A..=0x40`).
    /// Catches dead/reset sensor (`DATA_RDY == 0`), open bus (`0xFF`), damaged or saturated accel.
    pub fn poll_accel(&mut self, bus: &mut impl I2cBus, now_us: u64) -> Result<Sample, Fault> {
        if let Step::Failed(fault) = self.step {
            self.tick_fault = Some(fault);
            return Err(fault);
        }
        if !matches!(self.step, Step::Running) {
            return Err(Fault::Starting);
        }
        if now_us < self.now_us {
            self.last = None;
            self.tick_fault = Some(Fault::Clock);
            return Err(Fault::Clock);
        }
        self.now_us = now_us;

        match self.read_status_and_accel(bus) {
            Ok(accel) => {
                self.data_rdy_us = now_us;
                self.ticks_since_accel = 0;
                self.accel_pending = false;
                self.accel_fault = None;
                self.last_accel = accel;
                if let Some(s) = &mut self.last {
                    s.accel = accel;
                    s.accel_fresh = true;
                } else {
                    self.last = Some(Sample {
                        date_us: now_us.saturating_sub(GYRO_ODR_US),
                        gyro: [0; 3],
                        accel,
                        accel_fresh: true,
                        chip: self.chip.unwrap_or(Chip::Mpu6050),
                    });
                }
            }
            Err(fault) => {
                self.accel_pending = true;
                self.accel_fault = Some(fault);
                self.problem = fault;
                self.tick_fault = Some(fault);
                if now_us.saturating_sub(self.data_rdy_us) > self.data_rdy_limit() {
                    self.last = None;
                }
            }
        }

        self.last = self
            .last
            .filter(|s| now_us.saturating_sub(s.date_us) <= MAX_AGE_US);
        self.last.ok_or(self.problem)
    }

    /// Convenience combined poll: reads gyro (6 B) every call and `INT_STATUS` + accel (7 B) at 500 Hz.
    /// Skips the accel transfer in the same slot if the gyro transfer already failed (keeps recovery <= 1/slot).
    pub fn poll(&mut self, bus: &mut impl I2cBus, now_us: u64) -> Result<Sample, Fault> {
        let was_running = self.is_running();
        let gyro_res = self.poll_gyro(bus, now_us);
        if !was_running || !self.accel_due() || self.tick_fault.is_some() {
            return gyro_res;
        }
        self.poll_accel(bus, now_us)
    }

    fn advance(&mut self, bus: &mut impl I2cBus, now_us: u64) {
        let init_us = *self.init_us.get_or_insert_with(|| {
            self.step_us = now_us;
            now_us
        });
        match self.next(bus, now_us - self.step_us) {
            Ok(Some(step)) => {
                self.step = step;
                self.step_us = now_us;
            }
            Ok(None) => {}
            Err(
                fault @ (Fault::Bus
                | Fault::StuckBus
                | Fault::NoAnswer
                | Fault::Reset
                | Fault::NoData),
            ) => {
                self.problem = fault;
            }
            Err(Fault::Damaged | Fault::Saturated | Fault::Frozen) => self.problem = Fault::NoData,
            Err(fault) => self.step = Step::Failed(fault),
        }
        if now_us - init_us > INIT_LIMIT_US && !matches!(self.step, Step::Running | Step::Failed(_))
        {
            self.step = Step::Failed(self.problem);
        }
    }

    fn next(&mut self, bus: &mut impl I2cBus, elapsed_us: u64) -> Result<Option<Step>, Fault> {
        let addr = self.config.addr;
        match self.step {
            Step::PowerUp if elapsed_us >= POWER_UP_US => {
                write(bus, addr, PWR_MGMT_1, DEVICE_RESET)?;
                Ok(Some(Step::ResetWait))
            }
            Step::ResetWait if elapsed_us >= RESET_US => {
                if read_u8(bus, addr, PWR_MGMT_1)? & DEVICE_RESET != 0 {
                    return Err(Fault::Reset);
                }
                Ok(Some(Step::Identify))
            }
            Step::Identify => match read_u8(bus, addr, WHO_AM_I)? {
                ID_MPU6050 => {
                    self.chip = Some(Chip::Mpu6050);
                    Ok(Some(Step::Configure(0)))
                }
                ID_MPU6500 => {
                    self.chip = Some(Chip::Mpu6500);
                    Ok(Some(Step::Configure(0)))
                }
                0x00 | 0xff => Err(Fault::NoAnswer),
                other => Err(Fault::Identity(other)),
            },
            Step::Configure(i) => {
                let is_6500 = self.chip == Some(Chip::Mpu6500);
                let (reg, val, done) = match i {
                    0 => (PWR_MGMT_1, CLK_PLL, false),
                    // SMPLRT_DIV = 0 with DLPF_CFG = 0: 8 kHz gyro ODR on both MPU-6050 and MPU-6500.
                    1 => (SMPLRT_DIV, 0x00, false),
                    2 => (CONFIG, DLPF_CFG, false),
                    3 => (GYRO_CONFIG, GYRO_2000DPS, false),
                    4 => (ACCEL_CONFIG, ACCEL_16G, false),
                    5 if is_6500 => (ACCEL_CONFIG2, MPU6500_ACCEL_DLPF, false),
                    _ => (INT_ENABLE, DATA_RDY, true),
                };
                write(bus, addr, reg, val)?;
                if read_u8(bus, addr, reg)? != val {
                    return Err(Fault::Config(reg));
                }
                Ok(Some(if done {
                    Step::Settle
                } else {
                    Step::Configure(i + 1)
                }))
            }
            Step::Settle if elapsed_us >= SETTLE_US => {
                let accel = self.read_status_and_accel(bus)?;
                let gyro = self.read_gyro(bus, self.now_us)?;
                self.data_rdy_us = self.now_us;
                self.ticks_since_accel = 0;
                self.accel_pending = false;
                self.accel_fault = None;
                self.last_accel = accel;
                self.last = Some(Sample {
                    date_us: self.now_us.saturating_sub(GYRO_ODR_US),
                    gyro,
                    accel,
                    accel_fresh: true,
                    chip: self.chip.unwrap_or(Chip::Mpu6050),
                });
                Ok(Some(Step::Running))
            }
            _ => Ok(None),
        }
    }

    fn read_status_and_accel(&mut self, bus: &mut impl I2cBus) -> Result<[i16; 3], Fault> {
        let mut bytes = [0u8; I2C_ACCEL_STATUS_BYTES];
        read_slice(bus, self.config.addr, INT_STATUS, &mut bytes)?;
        let status = bytes[0];
        if status == 0xff {
            return Err(Fault::NoAnswer);
        }
        if status & DATA_RDY == 0 {
            return Err(Fault::NoData);
        }
        let accel_bytes = &bytes[1..7];
        if accel_bytes.iter().all(|&b| b == 0x00) || accel_bytes.iter().all(|&b| b == 0xff) {
            return Err(Fault::Damaged);
        }
        let be = |i: usize| i16::from_be_bytes([accel_bytes[i], accel_bytes[i + 1]]);
        let raw = [be(0), be(2), be(4)];
        if raw.iter().any(|&v| v == i16::MIN || v == i16::MAX) {
            return Err(Fault::Saturated);
        }
        Ok(self.config.rotation.apply_i16(raw))
    }

    fn read_gyro(&mut self, bus: &mut impl I2cBus, _now_us: u64) -> Result<[i16; 3], Fault> {
        let mut bytes = [0u8; I2C_GYRO_BYTES];
        read_slice(bus, self.config.addr, GYRO_XOUT_H, &mut bytes)?;
        let be = |i: usize| i16::from_be_bytes([bytes[i], bytes[i + 1]]);
        let raw = [be(0), be(2), be(4)];
        if raw.iter().any(|&v| v == i16::MIN || v == i16::MAX) {
            return Err(Fault::Saturated);
        }
        if self.last_gyro == Some(raw) {
            self.same_count = self.same_count.saturating_add(1);
            if self.same_count >= self.config.frozen_limit {
                return Err(Fault::Frozen);
            }
        } else {
            self.last_gyro = Some(raw);
            self.same_count = 1;
        }
        Ok(self.config.rotation.apply_i16(raw))
    }
}

fn map_err(bus: &mut impl I2cBus, err: BusError) -> Fault {
    match err {
        BusError::Stuck => {
            let _ = bus.recover();
            Fault::StuckBus
        }
        BusError::Nack | BusError::Arbitration | BusError::Timeout => Fault::Bus,
    }
}

fn read_slice(bus: &mut impl I2cBus, addr: u8, reg: u8, out: &mut [u8]) -> Result<(), Fault> {
    bus.read(addr, reg, out).map_err(|e| map_err(bus, e))
}

fn read_u8(bus: &mut impl I2cBus, addr: u8, reg: u8) -> Result<u8, Fault> {
    let mut v = [0u8; 1];
    read_slice(bus, addr, reg, &mut v)?;
    Ok(v[0])
}

fn write(bus: &mut impl I2cBus, addr: u8, reg: u8, val: u8) -> Result<(), Fault> {
    bus.write(addr, reg, val).map_err(|e| map_err(bus, e))
}
