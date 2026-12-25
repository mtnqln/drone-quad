//! The flight chain: timer, gyro, fast part and motors, acceleration.
//!
//! No register here. On the board, interrupts of one priority call it. On the PC, the simulator
//! flies it. A reading ends in [`Board::complete`], or [`Board::timer`] gives it up. Every decision comes
//! from the time, never from the order in which merged interrupts are seen.
use crate::{
    late_us, pins::IMU_ROTATION, read_us, sbus_in::SbusInput, RxByte, LOOP_HZ, PERIOD_US, START_US,
};
use drivers::{
    arming::{accel_level_raw, Lock, Mode as Safe, State, Switch},
    icm42688::Rotation,
    mpu6xxx::{accel, gyro, ACCEL, GYRO_ODR_US},
};
use fixed::{Decision, Fast, Job, Kernel, Mode, Sample, Settings, Slow, MAX_AGE};

/// Every second tick. A lost reading is tried again at the next tick.
const ACCEL_US: u64 = 2 * PERIOD_US;
/// The kernel latches off when the slow part is more than 5 ticks behind.
const JOBS: usize = 6;
/// 5 % of 2000, as in the kernel.
const LOW_THROTTLE: u16 = 100;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Read {
    Gyro,
    /// Status and acceleration.
    Accel,
}

/// The hardware. No call waits, except `start` for the end of a STOP, a few µs.
pub trait Io {
    /// Starts a reading. False: the bus is not free.
    fn start(&mut self, read: Read) -> bool;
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
    lock: Lock,
    fast: Fast,
    jobs: Jobs,
    /// Last good raw readings. `time_us` is the date of the tick.
    sample: Sample,
    accel_us: u64,
    /// The reading on the bus, and the date of the tick in which it started.
    pending: Option<(Read, u64)>,
    /// The fast part of this tick did not run yet. True while a gyro reading is on the bus.
    due: bool,
    /// The first fast part that saw the switch on. Older answers do not know it.
    armed_at: u64,
    turning: bool,
    /// For the debugger: fast parts, lost readings, mode of the kernel.
    pub flown: u64,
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
            lock: Lock::default(),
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
            due: false,
            armed_at: 0,
            turning: false,
            flown: 0,
            lost: 0,
            mode: Mode::Idle,
        };
        Some((board, slow))
    }

    /// Armed, or the reason of the last refusal or stop.
    pub fn state(&self) -> State {
        self.lock.state()
    }

    /// Every timer event: the tick and each `late_us` after it. `rx` gives the bytes received since
    /// the last tick. Merged ticks count as one, with one fast part.
    pub fn timer(&mut self, now_us: u64, rx: impl Iterator<Item = RxByte>, io: &mut impl Io) {
        // Whole periods, so that the delay of the interrupt is not in the dates.
        let ticks = now_us.saturating_sub(self.sample.time_us) as u32 / PERIOD_US as u32;
        self.sample.time_us += u64::from(ticks) * PERIOD_US;
        self.due |= ticks > 0;
        let tick = self.sample.time_us;
        let phase = now_us.saturating_sub(tick);
        if self.due {
            match self.pending {
                None if phase <= START_US => self.begin(io),
                // Too late for a gyro reading. The bus is free for the acceleration.
                None => {
                    self.fly_without_gyro(io);
                    self.accel_if_time(phase, io);
                }
                // The gyro follows an acceleration that ends soon.
                Some((Read::Accel, _)) if phase < late_us(Read::Accel) => {}
                Some((Read::Gyro, date)) if date == tick && phase < late_us(Read::Gyro) => {}
                _ => self.fly_without_gyro(io),
            }
        }
        if ticks == 0 {
            return;
        }
        for b in rx {
            self.radio.push(b.byte, b.damaged, tick);
        }
        self.radio.quiet(tick);
    }

    /// The main thread repaired the bus. An acceleration lost with the gyro of this tick is read
    /// now, so that two losses in a row stay under the age limit of the kernel.
    pub fn repaired(&mut self, now_us: u64, io: &mut impl Io) {
        self.accel_if_time(now_us.saturating_sub(self.sample.time_us), io);
    }

    fn accel_if_time(&mut self, phase: u64, io: &mut impl Io) {
        if self.pending.is_none()
            && phase + read_us(ACCEL.1) + 15 < PERIOD_US + late_us(Read::Accel)
        {
            self.read_accel(io);
        }
    }

    /// End of the reading, with the bytes if it worked.
    pub fn complete(&mut self, bytes: Option<[u8; 7]>, io: &mut impl Io) {
        match (self.pending.take(), bytes) {
            // The end of a reading that `timer` gave up.
            (None, _) => {}
            (Some((Read::Gyro, date)), Some([a, b, c, d, e, f, _])) => {
                self.sample.gyro = self.rotation.apply_i16(gyro([a, b, c, d, e, f]));
                self.sample.gyro_valid = true;
                self.sample.imu_us = date.saturating_sub(GYRO_ODR_US);
                self.fly(io);
                self.read_accel(io);
            }
            (Some((Read::Accel, date)), Some(bytes)) => {
                if let Ok(a) = accel(bytes) {
                    self.sample.accel = self.rotation.apply_i16(a);
                    self.sample.accel_valid = true;
                    self.accel_us = date;
                } else {
                    self.lose(Read::Accel);
                }
                if self.due {
                    self.begin(io);
                }
            }
            (Some((read, _)), None) => {
                io.recover();
                if read == Read::Accel {
                    self.lose(read);
                }
                if self.due {
                    self.fly_without_gyro(io);
                }
            }
        }
    }

    /// Next job for the slow part.
    pub fn pop(&mut self) -> Option<Job> {
        self.jobs.pop()
    }

    /// The answer of the slow part. After a stop no pulse that turns a motor starts. The stop
    /// pulse goes out now, or at the next tick if a pulse runs.
    pub fn publish(&mut self, d: Decision, io: &mut impl Io) {
        self.mode = d.output().mode;
        if self.state() != State::Armed || d.sequence() >= self.armed_at {
            let mode = match self.mode {
                Mode::Idle => Safe::Idle,
                Mode::Pilot => Safe::Pilot,
                Mode::Descent => Safe::Descent,
                Mode::Cut => Safe::Cut,
                Mode::Stop => Safe::Stop,
            };
            self.lock.motors(mode, true);
        }
        let stop = self.fast.publish(d) || self.state() != State::Armed;
        if stop && self.turning && io.motors([0; 4]) {
            self.turning = false;
        }
    }

    fn begin(&mut self, io: &mut impl Io) {
        if io.start(Read::Gyro) {
            self.pending = Some((Read::Gyro, self.sample.time_us));
        } else {
            io.recover();
            self.fly_without_gyro(io);
        }
    }

    fn read_accel(&mut self, io: &mut impl Io) {
        if self.sample.time_us - self.accel_us < ACCEL_US {
            return;
        }
        if io.start(Read::Accel) {
            self.pending = Some((Read::Accel, self.sample.time_us));
        } else {
            self.lose(Read::Accel);
            io.recover();
        }
    }

    /// In flight the last value stays as long as the kernel accepts its age. On the ground nothing
    /// is held. An invalid value stops the motors, and the next good reading makes the board healthy.
    fn lose(&mut self, read: Read) {
        self.lost = self.lost.saturating_add(1);
        let now = self.sample.time_us;
        match read {
            Read::Gyro if !self.fast.flying() || now - self.sample.imu_us > MAX_AGE => {
                self.sample.gyro_valid = false;
                self.sample.imu_us = now;
            }
            Read::Accel if !self.fast.flying() => self.sample.accel_valid = false,
            _ => {}
        }
    }

    fn fly_without_gyro(&mut self, io: &mut impl Io) {
        if let Some((read, _)) = self.pending.take() {
            io.recover();
            if read == Read::Accel {
                self.lose(read);
            }
        }
        self.lose(Read::Gyro);
        self.fly(io);
    }

    fn fly(&mut self, io: &mut impl Io) {
        self.due = false;
        self.flown += 1;
        let now = self.sample.time_us;
        let mut command = self.radio.command(now);
        let before = self.state();
        let armed = self.lock.update(
            now,
            command.map(|c| Switch {
                age_us: c.age_us,
                enabled: c.enabled,
                low_throttle: c.throttle <= LOW_THROTTLE,
            }),
            self.sample.gyro_valid && self.sample.accel_valid,
            accel_level_raw(self.sample.accel),
            self.radio.assist(),
        );
        if armed && before != State::Armed {
            self.armed_at = self.flown;
        }
        if let Some(c) = &mut command {
            c.enabled &= armed;
        }
        let (mut motors, job) = self
            .fast
            .fast(&self.sample.scale_raw(), self.accel_us, command);
        if !armed {
            motors = [0; 4];
        }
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
