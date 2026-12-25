//! ICM-42688-P accelerometer and gyro, register level.
//!
//! Source: TDK datasheet DS-000347 rev 1.2 (register map sections 13 and 14, invalid data section
//! 12, start times section 3). The current revision is 1.9: compare before the first bench test.
//! Only the AFSR bits come from somewhere else (Betaflight), see `CONFIG1_AFSR`.
use controle::Mesures;

const DEVICE_CONFIG: u8 = 0x11;
/// First of 12 bytes: accelerometer x, y, z then gyro x, y, z, high byte first.
const ACCEL_DATA_X1: u8 = 0x1f;
/// Cleared by reading.
const INT_STATUS: u8 = 0x2d;
const RESET_DONE: u8 = 0x10;
const DATA_READY: u8 = 0x08;
const INTF_CONFIG0: u8 = 0x4c;
const INTF_CONFIG1: u8 = 0x4d;
const PWR_MGMT0: u8 = 0x4e;
/// ±2000 deg/s and ±16 g are code 0 in bits 7 to 5, the rate is in bits 3 to 0.
const GYRO_CONFIG0: u8 = 0x4f;
const ACCEL_CONFIG0: u8 = 0x50;
const WHO_AM_I: u8 = 0x75;
const REG_BANK_SEL: u8 = 0x76;

const IDENTITY: u8 = 0x47;
/// Both sensors in low noise mode.
const SENSORS_ON: u8 = 0x0f;
/// Big endian data, I2C off, invalid data marked with -32768.
const BIG_ENDIAN_SPI: u8 = 0x33;
/// Bits 7 and 6 at 01 turn AFSR off: Betaflight does it to avoid stalls of the gyro output.
/// These bits are "reserved" in DS-000347 rev 1.2. **Not verified in the datasheet.**
const CONFIG1_AFSR: [u8; 2] = [0xc0, 0x40];

/// The datasheet gives 1 ms for the supply start and 1 ms for the reset. Margins are choices.
const POWER_UP_US: u64 = 10_000;
const RESET_US: u64 = 2000;
/// Gyro start 30 ms (typical), and it must stay on for at least 45 ms. No write in the first 200 µs.
const SETTLE_US: u64 = 50_000;
/// The whole start must end before this delay. Choice.
pub const INIT_LIMIT_US: u64 = 200_000;
/// Oldest sample that the driver repeats: the same limit as the kernel.
pub const MAX_AGE_US: u64 = 2500;

const GYRO_SCALE: f32 = 2000. * core::f32::consts::PI / 180. / 32768.;
const ACCEL_SCALE: f32 = 16. * 9.80665 / 32768.;

/// Register access on the SPI bus. The board code adds the read bit (0x80), drives the chip select
/// and must give up after a bounded time. `None` means that the transfer failed.
pub trait Bus {
    fn read(&mut self, register: u8, out: &mut [u8]) -> Option<()>;
    fn write(&mut self, register: u8, value: u8) -> Option<()>;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Not a failure: the chip is not ready yet.
    Starting,
    Bus,
    /// The identity register reads 0x00 or 0xff, as an open line does.
    NoAnswer,
    /// Another chip.
    Identity(u8),
    Reset,
    /// This register did not keep its value.
    Config(u8),
    NoData,
    /// The chip marks the sample as invalid (-32768).
    Invalid,
    /// An axis is at the end of its range.
    Saturated,
    Clock,
}

/// Turns chip axes into body axes (forward, left, up).
#[derive(Clone, Copy, Debug)]
pub struct Rotation([[i8; 3]; 3]);

impl Rotation {
    /// **Assumption** until somebody checks the board: chip axes on the body axes.
    pub const IDENTITY: Self = Self([[1, 0, 0], [0, 1, 0], [0, 0, 1]]);

    /// One row per body axis, in chip axes. Accepts only the 24 rotations by quarter turns.
    pub fn new(m: [[i8; 3]; 3]) -> Option<Self> {
        let single = |v: [i8; 3]| {
            v.iter().all(|x| (-1..=1).contains(x)) && v.iter().filter(|x| **x != 0).count() == 1
        };
        if !m.iter().all(|row| single(*row)) {
            return None;
        }
        let [a, b, c] = m;
        let determinant = a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
            + a[2] * (b[0] * c[1] - b[1] * c[0]);
        (determinant == 1).then_some(Self(m))
    }

    pub fn apply(&self, [x, y, z]: [f32; 3]) -> [f32; 3] {
        self.0
            .map(|r| f32::from(r[0]) * x + f32::from(r[1]) * y + f32::from(r[2]) * z)
    }

    /// Integer rotation for raw 16-bit sensor readings.
    pub fn apply_i16(&self, [x, y, z]: [i16; 3]) -> [i16; 3] {
        self.0.map(|r| {
            i16::from(r[0])
                .saturating_mul(x)
                .saturating_add(i16::from(r[1]).saturating_mul(y))
                .saturating_add(i16::from(r[2]).saturating_mul(z))
        })
    }
}

#[derive(Clone, Copy)]
pub struct Config {
    rate_code: u8,
    /// Time between two samples of the chip.
    period_us: u64,
    rotation: Rotation,
}

impl Config {
    /// `loop_hz` is a kernel rate. The chip has no 400 Hz rate: that loop reads it at 1 kHz.
    pub fn new(loop_hz: u32, rotation: Rotation) -> Option<Self> {
        let (rate_code, period_us) = match loop_hz {
            400 | 1000 => (6, 1000),
            2000 => (5, 500),
            4000 => (4, 250),
            8000 => (3, 125),
            _ => return None,
        };
        Some(Self {
            rate_code,
            period_us,
            rotation,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// Oldest possible date of the measurement: one chip period before the reading.
    /// It can be up to one loop too recent, when the loop is slower than the chip or when a
    /// sample arrives during the reading.
    pub date_us: u64,
    /// rad/s, body axes.
    pub gyro: [f32; 3],
    /// m/s², body axes. +9.81 upwards at rest.
    pub accel: [f32; 3],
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

pub struct Icm42688 {
    config: Config,
    step: Step,
    /// Start of the whole sequence and of the current step.
    init_us: Option<u64>,
    step_us: u64,
    now_us: u64,
    last: Option<Sample>,
    /// Why the last call gave no new sample.
    problem: Fault,
}

impl Icm42688 {
    pub fn new(config: Config) -> Self {
        Self {
            config,
            step: Step::PowerUp,
            init_us: None,
            step_us: 0,
            now_us: 0,
            last: None,
            problem: Fault::Starting,
        }
    }

    /// Starts the chip again after a fault. Only on the ground.
    pub fn restart(&mut self) {
        *self = Self {
            now_us: self.now_us,
            ..Self::new(self.config)
        };
    }

    /// Call once per loop. Makes three bus transfers at most and never waits.
    /// A bad reading repeats the last good sample, with its date, until `MAX_AGE_US`.
    pub fn poll(&mut self, bus: &mut impl Bus, now_us: u64) -> Result<Sample, Fault> {
        if let Step::Failed(fault) = self.step {
            return Err(fault);
        }
        if now_us < self.now_us {
            self.last = None;
            return Err(Fault::Clock);
        }
        self.now_us = now_us;
        if !matches!(self.step, Step::Running) {
            self.advance(bus, now_us);
            return match self.step {
                Step::Failed(fault) => Err(fault),
                _ => self.last.ok_or(Fault::Starting),
            };
        }
        match self.sample(bus, now_us) {
            Ok(s) => self.last = Some(s),
            Err(fault) => self.problem = fault,
        }
        self.last = self
            .last
            .filter(|s| now_us.saturating_sub(s.date_us) <= MAX_AGE_US);
        self.last.ok_or(self.problem)
    }

    /// What the kernel receives. A fault becomes an invalid measurement, never a default value.
    pub fn measurements(
        &self,
        reading: &Result<Sample, Fault>,
        now_us: u64,
        assist_requested: bool,
    ) -> Mesures {
        // Dated like a new sample: the kernel stops for ever if a date goes back.
        let sample = reading.unwrap_or(Sample {
            date_us: now_us.saturating_sub(self.config.period_us),
            gyro: [f32::NAN; 3],
            accel: [f32::NAN; 3],
        });
        Mesures {
            temps_us: now_us,
            imu_us: sample.date_us,
            gyro: sample.gyro,
            accel: sample.accel,
            rpm: None,
            aide_demandee: assist_requested,
        }
    }

    fn advance(&mut self, bus: &mut impl Bus, now_us: u64) {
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
            // These may pass: try again until the time limit.
            Err(fault @ (Fault::Bus | Fault::NoAnswer | Fault::Reset | Fault::NoData)) => {
                self.problem = fault;
            }
            Err(Fault::Invalid | Fault::Saturated) => self.problem = Fault::NoData,
            Err(fault) => self.step = Step::Failed(fault),
        }
        if now_us - init_us > INIT_LIMIT_US && !matches!(self.step, Step::Running | Step::Failed(_))
        {
            self.step = Step::Failed(self.problem);
        }
    }

    /// The next step if this one is finished.
    fn next(&mut self, bus: &mut impl Bus, elapsed_us: u64) -> Result<Option<Step>, Fault> {
        match self.step {
            Step::PowerUp if elapsed_us >= POWER_UP_US => {
                bus.write(REG_BANK_SEL, 0).ok_or(Fault::Bus)?;
                bus.write(DEVICE_CONFIG, 1).ok_or(Fault::Bus)?;
                Ok(Some(Step::ResetWait))
            }
            Step::ResetWait if elapsed_us >= RESET_US => {
                if read(bus, INT_STATUS)? & RESET_DONE == 0 {
                    return Err(Fault::Reset);
                }
                Ok(Some(Step::Identify))
            }
            Step::Identify => match read(bus, WHO_AM_I)? {
                IDENTITY => Ok(Some(Step::Configure(0))),
                0x00 | 0xff => Err(Fault::NoAnswer),
                other => Err(Fault::Identity(other)),
            },
            Step::Configure(i) => {
                let rate = self.config.rate_code;
                let (register, value) = match i {
                    0 => (INTF_CONFIG0, BIG_ENDIAN_SPI),
                    1 => {
                        let [mask, off] = CONFIG1_AFSR;
                        (INTF_CONFIG1, read(bus, INTF_CONFIG1)? & !mask | off)
                    }
                    2 => (GYRO_CONFIG0, rate),
                    3 => (ACCEL_CONFIG0, rate),
                    _ => (PWR_MGMT0, SENSORS_ON),
                };
                bus.write(register, value).ok_or(Fault::Bus)?;
                if read(bus, register)? != value {
                    return Err(Fault::Config(register));
                }
                Ok(Some(if register == PWR_MGMT0 {
                    Step::Settle
                } else {
                    Step::Configure(i + 1)
                }))
            }
            Step::Settle if elapsed_us >= SETTLE_US => {
                self.last = Some(self.sample(bus, self.now_us)?);
                Ok(Some(Step::Running))
            }
            _ => Ok(None),
        }
    }

    /// A new sample. The status is read first: a sample that arrives between the two reads is
    /// used now and once more at the next call, see `Sample::date_us` for the date error.
    fn sample(&self, bus: &mut impl Bus, now_us: u64) -> Result<Sample, Fault> {
        let status = read(bus, INT_STATUS)?;
        if status == 0xff {
            return Err(Fault::NoAnswer);
        }
        if status & RESET_DONE != 0 {
            return Err(Fault::Reset);
        }
        if status & DATA_READY == 0 {
            return Err(Fault::NoData);
        }
        let mut bytes = [0; 12];
        bus.read(ACCEL_DATA_X1, &mut bytes).ok_or(Fault::Bus)?;
        let raw: [i16; 6] =
            core::array::from_fn(|i| i16::from_be_bytes([bytes[2 * i], bytes[2 * i + 1]]));
        if raw.contains(&i16::MIN) {
            return Err(Fault::Invalid);
        }
        // The chip never gives less than -32766 for a valid sample.
        if raw.iter().any(|v| !(-32765..=32766).contains(v)) {
            return Err(Fault::Saturated);
        }
        let [ax, ay, az, gx, gy, gz] = raw.map(f32::from);
        let turn = |v: [f32; 3], scale: f32| self.config.rotation.apply(v.map(|x| x * scale));
        Ok(Sample {
            date_us: now_us.saturating_sub(self.config.period_us),
            gyro: turn([gx, gy, gz], GYRO_SCALE),
            accel: turn([ax, ay, az], ACCEL_SCALE),
        })
    }
}

fn read(bus: &mut impl Bus, register: u8) -> Result<u8, Fault> {
    let mut value = [0];
    bus.read(register, &mut value).ok_or(Fault::Bus)?;
    Ok(value[0])
}
