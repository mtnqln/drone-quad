//! Local integer flight-kernel interface matching issue 210 until it is merged.
//!
//! Shape: `Kernel::new(&Settings)`, `Kernel::step(&mut self, &Sample, Option<Command>) -> Output`.
//! `Sample` holds raw `i16` gyro/accel, current loop time in µs and validity/fault flags.
//! `Output` holds four motor commands `0..=2000` (0 = stopped) and `armed`.

/// Validity and fault flag bits for `Sample::flags`.
pub const FLAG_GYRO_OK: u8 = 1 << 0;
pub const FLAG_ACCEL_OK: u8 = 1 << 1;
pub const FLAG_FRESH: u8 = 1 << 2;
/// Fatal or ground-stopping fault: motors must stop.
pub const FLAG_FAULT: u8 = 1 << 3;
/// IMU transfer/read fault occurred on this tick (even if a previous sample is held in flight).
pub const FLAG_IMU_FAULT: u8 = 1 << 4;
/// Elapsed time exceeded one nominal slot (`gap > PERIOD_US`).
pub const FLAG_MISSED_SLOT: u8 = 1 << 5;

/// Kernel configuration passed at creation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Settings {
    pub loop_hz: u32,
    pub imu_addr: u8,
    pub rotation: [[i8; 3]; 3],
}

/// One raw integer IMU sample at the current loop timestamp.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Raw gyro in body axes (±2000 deg/s full scale).
    pub gyro: [i16; 3],
    /// Raw accelerometer in body axes (±16 g full scale).
    pub accel: [i16; 3],
    /// Current loop timestamp in microseconds (reflects true elapsed time).
    pub time_us: u64,
    /// Bitmask of `FLAG_*` validity and fault bits.
    pub flags: u8,
}

impl Sample {
    pub const fn new(gyro: [i16; 3], accel: [i16; 3], time_us: u64, flags: u8) -> Self {
        Self {
            gyro,
            accel,
            time_us,
            flags,
        }
    }

    pub const fn valid(gyro: [i16; 3], accel: [i16; 3], time_us: u64, fresh: bool) -> Self {
        let mut flags = FLAG_GYRO_OK | FLAG_ACCEL_OK;
        if fresh {
            flags |= FLAG_FRESH;
        }
        Self {
            gyro,
            accel,
            time_us,
            flags,
        }
    }

    pub const fn invalid(time_us: u64, extra_flags: u8) -> Self {
        Self {
            gyro: [0; 3],
            accel: [0; 3],
            time_us,
            flags: FLAG_FAULT | extra_flags,
        }
    }

    pub const fn is_valid(&self) -> bool {
        self.flags & FLAG_FAULT == 0
            && (self.flags & (FLAG_GYRO_OK | FLAG_ACCEL_OK)) == (FLAG_GYRO_OK | FLAG_ACCEL_OK)
    }

    pub const fn has_fault(&self) -> bool {
        self.flags & (FLAG_FAULT | FLAG_IMU_FAULT | FLAG_MISSED_SLOT) != 0
    }
}

/// Integer pilot command decoded from S-BUS.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Command {
    /// Roll stick, `-1000..=1000` (0 = centre).
    pub roll: i16,
    /// Pitch stick, `-1000..=1000` (0 = centre).
    pub pitch: i16,
    /// Yaw stick, `-1000..=1000` (0 = centre).
    pub yaw: i16,
    /// Throttle stick, `0..=1000` (0 = minimum).
    pub throttle: u16,
    /// Arm switch state.
    pub arm: bool,
    /// Age of the radio frame in microseconds.
    pub age_us: u32,
}

/// Kernel output for four motors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Output {
    /// Four motor commands in `0..=2000`. Zero means stopped.
    pub motors: [u16; 4],
    pub armed: bool,
}

impl Output {
    pub const STOPPED: Self = Self {
        motors: [0; 4],
        armed: false,
    };
}

/// Trait matching the issue 210 integer flight kernel interface.
pub trait Kernel {
    fn new(settings: &Settings) -> Self;
    fn step(&mut self, sample: &Sample, command: Option<Command>) -> Output;
}

/// Placeholder kernel used until issue 210 is merged: always keeps all four motors at zero.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FakeKernel {
    steps: u32,
}

impl FakeKernel {
    pub const fn steps(&self) -> u32 {
        self.steps
    }
}

impl Kernel for FakeKernel {
    fn new(_settings: &Settings) -> Self {
        Self { steps: 0 }
    }

    fn step(&mut self, _sample: &Sample, _command: Option<Command>) -> Output {
        self.steps = self.steps.saturating_add(1);
        Output::STOPPED
    }
}
