//! Before the flight loop: start the sensor, then wait until the drone is still and nearly level.
//! This runs in the main thread, may wait on the bus, and no motor timer runs yet.
use crate::pins::{IMU_ADDR, IMU_ROTATION};
use drivers::{
    icm42688::Rotation,
    mpu6xxx::{Chip, Fault, I2cBus, Mpu6xxx},
};

/// Still readings in a row, one per ms.
pub const REST_READS: u32 = 100;

/// Raw counts, 2048 per g and 16.4 per deg/s. Thresholds are assumed.
#[derive(Default)]
pub struct Rest {
    first: [i16; 3],
    count: u32,
}

impl Rest {
    /// True once `REST_READS` readings in a row are still and nearly level.
    pub fn add(&mut self, gyro: [i16; 3], accel: [i16; 3]) -> bool {
        let [x, y, z] = accel;
        let norm2: i64 = accel.iter().map(|&a| i64::from(a) * i64::from(a)).sum();
        let still = gyro.iter().all(|v| v.unsigned_abs() <= 50)
            && (3_950_000..=4_450_000).contains(&norm2)
            && z > 1880
            && x.unsigned_abs() <= 420
            && y.unsigned_abs() <= 420
            && (self.count == 0 || (0..3).all(|i| self.first[i].abs_diff(accel[i]) <= 75));
        if !still {
            self.count = 0;
            return false;
        }
        if self.count == 0 {
            self.first = accel;
        }
        self.count += 1;
        self.count >= REST_READS
    }
}

pub struct Boot {
    imu: Mpu6xxx,
    rotation: Rotation,
    rest: Rest,
    /// Last raw gyro and acceleration, and identity of the sensor or 0. For the report.
    pub last: ([i16; 3], [i16; 3]),
    pub who: u8,
}

impl Boot {
    pub fn new() -> Option<Self> {
        Some(Self {
            imu: Mpu6xxx::new(IMU_ADDR)?,
            rotation: Rotation::new(IMU_ROTATION)?,
            rest: Rest::default(),
            last: ([0; 3], [0; 3]),
            who: 0,
        })
    }

    /// Call every ms until it gives true. An error means that the sensor cannot start.
    pub fn poll(&mut self, bus: &mut impl I2cBus, now_us: u64) -> Result<bool, Fault> {
        let Some(chip) = self.imu.poll(bus, now_us)? else {
            return Ok(false);
        };
        self.who = match chip {
            Chip::Mpu6050 => 0x68,
            Chip::Mpu6500 => 0x70,
        };
        let Ok(raw) = self.imu.read(bus) else {
            self.rest = Rest::default();
            return Ok(false);
        };
        let [gyro, accel] = [raw.0, raw.1].map(|v| self.rotation.apply_i16(v));
        self.last = (gyro, accel);
        Ok(self.rest.add(gyro, accel))
    }
}
