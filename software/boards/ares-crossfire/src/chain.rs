//! The flight chain: timer, gyro, fast part and motors, acceleration.
//!
//! No register here. On the board, interrupts of one priority call it. On the PC, the simulator
//! flies it. It never waits: a reading ends in [`Board::complete`] or in [`Board::late`].
use crate::{pins::IMU_ROTATION, read_us, sbus_in::SbusInput, RxByte, LOOP_HZ, PERIOD_US};
use drivers::{
    icm42688::Rotation,
    mpu6xxx::{accel, gyro, ACCEL, GYRO_ODR_US},
};
use fixed::{Decision, Fast, Job, Kernel, Mode, Sample, Settings, Slow};

/// Every second tick. A lost reading is tried again at the next tick.
const ACCEL_US: u64 = 2 * PERIOD_US;
/// The kernel latches off when the slow part is more than 5 ticks behind.
const JOBS: usize = 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Read {
    Gyro,
    /// Status and acceleration.
    Accel,
}

/// The hardware. No call waits.
pub trait Io {
    /// Starts a reading, after a STOP or directly after the last byte of another reading.
    /// False: the bus is not free.
    fn start(&mut self, read: Read) -> bool;
    /// STOP after the last byte.
    fn release(&mut self);
    /// Forgets the reading. The main thread then repairs the bus.
    fn recover(&mut self);
    /// M1..M4, 0..=2000, zero is stopped. False: the last pulse still runs, nothing is sent.
    fn motors(&mut self, values: [u16; 4]) -> bool;
    fn feed(&mut self);
}

/// Jobs for the slow part, oldest first. A lost job stops the kernel.
#[derive(Default)]
struct Jobs {
    jobs: [Option<Job>; JOBS],
    first: usize,
}

impl Jobs {
    fn push(&mut self, job: Job) {
        for i in 0..JOBS {
            let place = &mut self.jobs[(self.first + i) % JOBS];
            if place.is_none() {
                *place = Some(job);
                return;
            }
        }
    }

    fn pop(&mut self) -> Option<Job> {
        let job = self.jobs[self.first].take()?;
        self.first = (self.first + 1) % JOBS;
        Some(job)
    }
}

pub struct Board {
    radio: SbusInput,
    rotation: Rotation,
    fast: Fast,
    jobs: Jobs,
    /// Last good raw readings. `time_us` is the date of the tick.
    sample: Sample,
    accel_us: u64,
    pending: Option<Read>,
    /// The tick came during the end of an acceleration reading.
    waiting: bool,
    /// The arm switch was seen off since the start.
    unlocked: bool,
    turning: bool,
    /// For the debugger.
    pub lost: u32,
    pub mode: Mode,
}

impl Board {
    /// Call just before the timer starts, with the drone at rest. `None` only for wrong constants.
    pub fn new(now_us: u64) -> Option<(Self, Slow)> {
        let (fast, slow) = Kernel::split(&Settings {
            hz: LOOP_HZ,
            ..Settings::default()
        });
        let board = Self {
            radio: SbusInput::new()?,
            rotation: Rotation::new(IMU_ROTATION)?,
            fast,
            jobs: Jobs::default(),
            sample: Sample {
                time_us: now_us,
                imu_us: 0,
                gyro: [0; 3],
                accel: [0; 3],
                gyro_valid: false,
                accel_valid: false,
                battery_mv: None, // The pin is not verified.
            },
            accel_us: 0,
            pending: None,
            waiting: false,
            unlocked: false,
            turning: false,
            lost: 0,
            mode: Mode::Idle,
        };
        Some((board, slow))
    }

    /// Every tick, with the bytes received since the last one.
    pub fn timer(&mut self, now_us: u64, rx: impl Iterator<Item = RxByte>, io: &mut impl Io) {
        // Whole periods, so that the delay of the interrupt is not in the dates.
        let ticks = now_us.saturating_sub(self.sample.time_us) as u32 / PERIOD_US as u32;
        if ticks == 0 {
            return;
        }
        self.sample.time_us += u64::from(ticks) * PERIOD_US;
        if self.pending.is_some() {
            self.waiting = true;
        } else {
            self.begin(io);
        }
        let tick = self.sample.time_us;
        for b in rx {
            self.radio.push(b.byte, b.damaged, tick);
        }
        self.radio.quiet(tick);
    }

    /// `late_us(read)` after each tick: this reading must be over.
    pub fn late(&mut self, read: Read, io: &mut impl Io) {
        if self.pending != Some(read) || (read == Read::Accel && !self.waiting) {
            return;
        }
        if read == Read::Accel {
            self.lose(read);
        }
        self.fly_without_gyro(io);
    }

    /// The main thread repaired the bus. If there is time, an acceleration lost with the gyro of
    /// this tick is read now, so that two losses in a row stay under the age limit of the kernel.
    pub fn repaired(&mut self, now_us: u64, io: &mut impl Io) {
        let time_us = now_us.saturating_sub(self.sample.time_us);
        if self.pending.is_none() && time_us < PERIOD_US - read_us(ACCEL.1) - 15 {
            self.read_accel(io);
        }
    }

    /// End of the reading, with the bytes if it worked.
    pub fn complete(&mut self, bytes: Option<[u8; 7]>, io: &mut impl Io) {
        match (self.pending.take(), bytes) {
            // The end of a reading that `late` gave up.
            (None, _) => {}
            (Some(Read::Gyro), Some([a, b, c, d, e, f, _])) => {
                io.release();
                self.sample.gyro = self.rotation.apply_i16(gyro([a, b, c, d, e, f]));
                self.sample.gyro_valid = true;
                self.sample.imu_us = self.sample.time_us.saturating_sub(GYRO_ODR_US);
                self.fly(io);
                self.read_accel(io);
            }
            (Some(Read::Gyro), None) => self.fly_without_gyro(io),
            (Some(Read::Accel), bytes) => {
                if let Some(Ok(a)) = bytes.map(accel) {
                    self.sample.accel = self.rotation.apply_i16(a);
                    self.sample.accel_valid = true;
                    // The date of the tick that started it.
                    self.accel_us = self.sample.time_us - if self.waiting { PERIOD_US } else { 0 };
                } else {
                    self.lose(Read::Accel);
                }
                match (bytes.is_some(), core::mem::take(&mut self.waiting)) {
                    (true, true) => self.begin(io),
                    (true, false) => io.release(),
                    (false, true) => self.fly_without_gyro(io),
                    (false, false) => io.recover(),
                }
            }
        }
    }

    /// Next job for the slow part.
    pub fn pop(&mut self) -> Option<Job> {
        self.jobs.pop()
    }

    /// The answer of the slow part. A stop goes to the motors now, or at the next tick if a pulse runs.
    pub fn publish(&mut self, d: Decision, io: &mut impl Io) {
        self.mode = d.output().mode;
        if self.fast.publish(d) && self.turning && io.motors([0; 4]) {
            self.turning = false;
        }
    }

    fn begin(&mut self, io: &mut impl Io) {
        if io.start(Read::Gyro) {
            self.pending = Some(Read::Gyro);
        } else {
            self.fly_without_gyro(io);
        }
    }

    fn read_accel(&mut self, io: &mut impl Io) {
        if self.sample.time_us - self.accel_us < ACCEL_US {
            return;
        }
        if io.start(Read::Accel) {
            self.pending = Some(Read::Accel);
        } else {
            self.lose(Read::Accel);
            io.recover();
        }
    }

    /// In flight the last value stays, and the kernel limits its age. On the ground nothing is held.
    fn lose(&mut self, read: Read) {
        self.lost = self.lost.saturating_add(1);
        if self.fast.flying() {
            return;
        }
        match read {
            Read::Gyro => {
                self.sample.gyro_valid = false;
                self.sample.imu_us = self.sample.time_us;
            }
            Read::Accel => {
                self.sample.accel_valid = false;
                self.accel_us = self.sample.time_us;
            }
        }
    }

    fn fly_without_gyro(&mut self, io: &mut impl Io) {
        self.pending = None;
        self.waiting = false;
        self.lose(Read::Gyro);
        io.recover();
        self.fly(io);
    }

    fn fly(&mut self, io: &mut impl Io) {
        let mut command = self.radio.command(self.sample.time_us);
        if let Some(c) = &mut command {
            self.unlocked |= !c.enabled;
            c.enabled &= self.unlocked;
        }
        let (motors, job) = self
            .fast
            .fast(&self.sample.scale_raw(), self.accel_us, command);
        let sent = io.motors(motors);
        if sent {
            self.turning = motors != [0; 4];
        }
        self.jobs.push(job);
        if sent && self.fast.healthy() {
            io.feed();
        }
    }
}
