//! MPU-6050 and MPU-6500 accelerometer and gyro over I2C, register level, integer only.
//!
//! Sources:
//! - InvenSense MPU-6000 / MPU-6050 Register Map (RM-MPU-6000A-00 rev 4.2) and Product Spec (rev 3.4).
//! - InvenSense MPU-6500 Register Map (RM-MPU-6500A-00 rev 2.1) and Product Spec (rev 1.1).
//!
//! No floating-point math so targets without an FPU link no soft-float routines.
use crate::icm42688::Rotation;

/// Default 7-bit I2C address when AD0 is low.
pub const ADDR_LOW: u8 = 0x68;
/// Alternate 7-bit I2C address when AD0 is high.
pub const ADDR_HIGH: u8 = 0x69;

const SMPLRT_DIV: u8 = 0x19;
const CONFIG: u8 = 0x1a;
const GYRO_CONFIG: u8 = 0x1b;
const ACCEL_CONFIG: u8 = 0x1c;
/// MPU-6500 only: accelerometer DLPF register.
const ACCEL_CONFIG2: u8 = 0x1d;
const INT_ENABLE: u8 = 0x38;
const INT_STATUS: u8 = 0x3a;
/// First of 14 bytes: accel x, y, z, temp, gyro x, y, z, big-endian i16.
const ACCEL_XOUT_H: u8 = 0x3b;
const PWR_MGMT_1: u8 = 0x6b;
const WHO_AM_I: u8 = 0x75;

const ID_MPU6050: u8 = 0x68;
const ID_MPU6500: u8 = 0x70;
const DEVICE_RESET: u8 = 0x80;
/// Wake up and select PLL clock source (recommended by both register maps).
const CLK_PLL: u8 = 0x01;
/// DLPF_CFG = 1: ~184 Hz bandwidth and 1 kHz gyro output rate on both chips.
const DLPF_1KHZ: u8 = 0x01;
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
/// Identical consecutive 6-axis raw readings treated as a frozen sensor (50 ms at 1 kHz).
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
    /// All-zero, all-0xFF or impossible burst.
    Damaged,
    /// An axis hit `i16::MIN` or `i16::MAX`.
    Saturated,
    /// Raw 6-axis values did not change for `FROZEN_LIMIT` fresh readings.
    Frozen,
    Clock,
}

#[derive(Clone, Copy, Debug)]
pub struct Config {
    addr: u8,
    smplrt_div: u8,
    period_us: u64,
    rotation: Rotation,
}

impl Config {
    /// Supported integer loop rates dividing the 1 kHz DLPF output rate.
    pub fn new(loop_hz: u32, addr: u8, rotation: Rotation) -> Option<Self> {
        if addr != ADDR_LOW && addr != ADDR_HIGH {
            return None;
        }
        let (smplrt_div, period_us) = match loop_hz {
            1000 => (0, 1000),
            500 => (1, 2000),
            250 => (3, 4000),
            200 => (4, 5000),
            _ => return None,
        };
        Some(Self {
            addr,
            smplrt_div,
            period_us,
            rotation,
        })
    }

    pub const fn period_us(&self) -> u64 {
        self.period_us
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Oldest possible measurement date: one sensor period before the reading.
    pub date_us: u64,
    /// Raw gyro in body axes (±2000 deg/s full scale).
    pub gyro: [i16; 3],
    /// Raw accelerometer in body axes (±16 g full scale).
    pub accel: [i16; 3],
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
    last: Option<Sample>,
    last_raw: Option<[i16; 6]>,
    same_count: u16,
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
            last: None,
            last_raw: None,
            same_count: 0,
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

    /// Fault from the most recent `poll`, even when a previous sample was held within `MAX_AGE_US`.
    pub const fn last_fault(&self) -> Option<Fault> {
        self.tick_fault
    }

    /// Call once per loop. Bounded to at most two register transfers and never waits.
    pub fn poll(&mut self, bus: &mut impl I2cBus, now_us: u64) -> Result<Sample, Fault> {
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
        match self.sample(bus, now_us) {
            Ok(s) => {
                self.last = Some(s);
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
                    1 => (SMPLRT_DIV, self.config.smplrt_div, false),
                    2 => (CONFIG, DLPF_1KHZ, false),
                    3 => (GYRO_CONFIG, GYRO_2000DPS, false),
                    4 => (ACCEL_CONFIG, ACCEL_16G, false),
                    5 if is_6500 => (ACCEL_CONFIG2, DLPF_1KHZ, false),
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
                let s = self.sample(bus, self.now_us)?;
                self.last = Some(s);
                Ok(Some(Step::Running))
            }
            _ => Ok(None),
        }
    }

    fn sample(&mut self, bus: &mut impl I2cBus, now_us: u64) -> Result<Sample, Fault> {
        let addr = self.config.addr;
        let status = read_u8(bus, addr, INT_STATUS)?;
        if status == 0xff {
            return Err(Fault::NoAnswer);
        }
        if status & DATA_RDY == 0 {
            return Err(Fault::NoData);
        }
        let mut bytes = [0u8; 14];
        read_slice(bus, addr, ACCEL_XOUT_H, &mut bytes)?;
        if bytes.iter().all(|&b| b == 0x00) || bytes.iter().all(|&b| b == 0xff) {
            return Err(Fault::Damaged);
        }
        let be = |i: usize| i16::from_be_bytes([bytes[i], bytes[i + 1]]);
        let raw = [be(0), be(2), be(4), be(8), be(10), be(12)];
        if raw == [0; 6] {
            return Err(Fault::Damaged);
        }
        if raw.iter().any(|&v| v == i16::MIN || v == i16::MAX) {
            return Err(Fault::Saturated);
        }
        if self.last_raw == Some(raw) {
            self.same_count = self.same_count.saturating_add(1);
            if self.same_count >= FROZEN_LIMIT {
                return Err(Fault::Frozen);
            }
        } else {
            self.last_raw = Some(raw);
            self.same_count = 1;
        }
        let accel = self.config.rotation.apply_i16([raw[0], raw[1], raw[2]]);
        let gyro = self.config.rotation.apply_i16([raw[3], raw[4], raw[5]]);
        Ok(Sample {
            date_us: now_us.saturating_sub(self.config.period_us),
            gyro,
            accel,
            chip: self.chip.unwrap_or(Chip::Mpu6050),
        })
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
