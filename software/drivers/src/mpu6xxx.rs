//! MPU-6050 and MPU-6500 accelerometer and gyro over I2C, register level, integer only.
//!
//! Sources:
//! - InvenSense MPU-6000 / MPU-6050 Register Map (RM-MPU-6000A-00 rev 4.2) and Product Spec (rev 3.4).
//! - InvenSense MPU-6500 Register Map (RM-MPU-6500A-00 rev 2.1) and Product Spec (rev 1.1).
//!
//! Starts the chip over a blocking bus, then decodes the two bursts that the board reads in flight:
//! the gyro alone, and `INT_STATUS` with the accelerometer. The flight kernel owns every rule on
//! held, late, saturated and frozen samples.

/// Default 7-bit I2C address when AD0 is low.
pub const ADDR_LOW: u8 = 0x68;
/// Alternate 7-bit I2C address when AD0 is high.
pub const ADDR_HIGH: u8 = 0x69;

/// `DLPF_CFG = 0`: 8 kHz gyro output rate (256 Hz BW / 0.98 ms delay on MPU-6050;
/// 250 Hz BW / 0.97 ms delay on MPU-6500). Required for > 1 kHz loops and lowest sensor lag.
pub const DLPF_CFG: u8 = 0x00;
/// A gyro reading can be this old: `DLPF_CFG = 0` and `SMPLRT_DIV = 0` give 8 kHz.
pub const GYRO_ODR_US: u64 = 125;
/// Gyro burst: register and length.
pub const GYRO: (u8, usize) = (0x43, 6);
/// `INT_STATUS` and accelerometer burst.
pub const ACCEL: (u8, usize) = (0x3a, 7);

const SMPLRT_DIV: u8 = 0x19;
const CONFIG: u8 = 0x1a;
const GYRO_CONFIG: u8 = 0x1b;
const ACCEL_CONFIG: u8 = 0x1c;
/// MPU-6500 only: accelerometer DLPF register (`A_DLPFCFG = 1` -> 184 Hz BW, 1 kHz ODR).
const ACCEL_CONFIG2: u8 = 0x1d;
const INT_ENABLE: u8 = 0x38;
const PWR_MGMT_1: u8 = 0x6b;
const WHO_AM_I: u8 = 0x75;

const ID_MPU6050: u8 = 0x68;
const ID_MPU6500: u8 = 0x70;
const DEVICE_RESET: u8 = 0x80;
/// Wake up and select PLL clock source (recommended by both register maps).
const CLK_PLL: u8 = 0x01;
/// MPU-6500 accelerometer DLPF: `A_DLPFCFG = 1` (184 Hz BW, 1 kHz ODR).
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
    Clock,
}

fn vector(b: [u8; 6]) -> [i16; 3] {
    let [a, b, c, d, e, f] = b;
    [[a, b], [c, d], [e, f]].map(i16::from_be_bytes)
}

/// Raw gyro in chip axes, ±2000 deg/s full scale.
pub fn gyro(burst: [u8; 6]) -> [i16; 3] {
    vector(burst)
}

/// Raw accelerometer in chip axes, ±16 g full scale. The status shows a chip that reset alone.
pub fn accel([status, burst @ ..]: [u8; 7]) -> Result<[i16; 3], Fault> {
    if status == 0xff {
        Err(Fault::NoAnswer)
    } else if status & DATA_RDY == 0 {
        Err(Fault::NoData)
    } else if burst == [0; 6] || burst == [0xff; 6] {
        Err(Fault::Damaged)
    } else {
        Ok(vector(burst))
    }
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

/// Start-up of the chip.
pub struct Mpu6xxx {
    addr: u8,
    chip: Option<Chip>,
    step: Step,
    init_us: Option<u64>,
    step_us: u64,
    now_us: u64,
    problem: Fault,
}

impl Mpu6xxx {
    pub fn new(addr: u8) -> Option<Self> {
        matches!(addr, ADDR_LOW | ADDR_HIGH).then_some(Self {
            addr,
            chip: None,
            step: Step::PowerUp,
            init_us: None,
            step_us: 0,
            now_us: 0,
            problem: Fault::NoData,
        })
    }

    /// Call about every ms. `None` while the chip starts. A fault stays.
    pub fn poll(&mut self, bus: &mut impl I2cBus, now_us: u64) -> Result<Option<Chip>, Fault> {
        if now_us < self.now_us {
            self.step = Step::Failed(Fault::Clock);
        }
        self.now_us = now_us;
        if !matches!(self.step, Step::Running | Step::Failed(_)) {
            self.advance(bus, now_us);
        }
        match self.step {
            Step::Failed(fault) => Err(fault),
            Step::Running => Ok(self.chip),
            _ => Ok(None),
        }
    }

    /// Both bursts, waiting on the bus. Only before the flight loop.
    pub fn read(&self, bus: &mut impl I2cBus) -> Result<([i16; 3], [i16; 3]), Fault> {
        let mut a = [0; ACCEL.1];
        read_slice(bus, self.addr, ACCEL.0, &mut a)?;
        let mut g = [0; GYRO.1];
        read_slice(bus, self.addr, GYRO.0, &mut g)?;
        Ok((gyro(g), accel(a)?))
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
            Err(Fault::Damaged) => self.problem = Fault::NoData,
            Err(fault) => self.step = Step::Failed(fault),
        }
        if now_us - init_us > INIT_LIMIT_US && !matches!(self.step, Step::Running | Step::Failed(_))
        {
            self.step = Step::Failed(self.problem);
        }
    }

    fn next(&mut self, bus: &mut impl I2cBus, elapsed_us: u64) -> Result<Option<Step>, Fault> {
        let addr = self.addr;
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
                self.read(bus)?;
                Ok(Some(Step::Running))
            }
            _ => Ok(None),
        }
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
