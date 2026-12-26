//! The flight chain: timer, gyro, fast part and motors, acceleration.
//!
//! No register here. On the board, interrupts of one priority call it. On the PC, the simulator
//! flies it. Every interrupt ends in [`Board::run`], which alone gives up a reading or starts the next one.
//! It decides from the time, never from the interrupt that comes first.
use crate::{
    late_us,
    pins::IMU_ROTATION,
    sbus_in::{LinkState, SbusInput},
    start_us, RxByte, CLOCK_LAG_US, LOOP_HZ, PERIOD_US,
};
use drivers::{
    arming::{accel_level_raw, Lock, Mode as Safe, State, Switch},
    icm42688::Rotation,
    mpu6xxx::{accel, gyro, GYRO_ODR_US},
};
use fixed::{Decision, Fast, Job, Kernel, Mode, Sample, Settings, Slow, MAX_AGE};

/// Every second tick. A lost reading is tried again at the next tick.
const ACCEL_US: u64 = 2 * PERIOD_US;
/// The kernel latches off when the slow part is more than 5 ticks behind.
const JOBS: usize = 6;
/// 5 % of 2000, as in the kernel.
const LOW_THROTTLE: u16 = 100;
/// Throttle after a radio loss, in 1/2000. It must stay below the hover throttle, or the drone climbs
/// for 10 s. The thrust was never measured: 0.12 lands with 250 to 900 g per motor at 560 g.
const DESCENT: u16 = 240;
/// Highest raw gyro count that the kernel can hold, 32 rad/s. The sensor goes to 34.9.
const GYRO_MAX: i16 = 30_069;
/// In flight a knock may stay above for less than 50 ms, as for the acceleration in the kernel.
const OVER_TICKS: u32 = 50_000 / PERIOD_US as u32;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Read {
    Gyro,
    /// Status and acceleration.
    Accel,
}

/// The hardware. No call waits.
pub trait Io {
    /// The clock of the dates given to `Board::new`.
    fn now_us(&self) -> u64;
    /// Starts a reading, at once or a few µs later, after a STOP that still runs. False: the bus is closed.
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

    fn pop_into(&mut self, next: &mut Option<Job>) {
        let slot = &mut self.jobs[self.first];
        if slot.is_some() {
            *next = *slot;
            *slot = None;
            self.first = (self.first + 1) % JOBS;
        } else {
            *next = None;
        }
    }
}

/// A copy for the report over USB. Raw gyro and acceleration, body axes.
#[derive(Clone, Copy)]
pub struct Look {
    pub gyro: [i16; 3],
    pub accel: [i16; 3],
    /// In µs, 0 without a frame.
    pub channels: [u16; 6],
    pub link: LinkState,
    /// False in a silence of the radio.
    pub fresh: bool,
    pub state: State,
    pub flown: u64,
    pub lost: u32,
}

impl Default for Look {
    fn default() -> Self {
        Self {
            gyro: [0; 3],
            accel: [0; 3],
            channels: [0; 6],
            link: LinkState::Waiting,
            fresh: false,
            state: Lock::default().state(),
            flown: 0,
            lost: 0,
        }
    }
}

pub struct Board {
    radio: SbusInput,
    rotation: Rotation,
    lock: Lock,
    fast: Fast,
    jobs: Jobs,
    /// Last good raw readings. `time_us` is the date of the tick, `CLOCK_LAG_US` early.
    sample: Sample,
    accel_us: u64,
    /// Gyro readings in a row above `GYRO_MAX`.
    over: u32,
    /// The reading on the bus, and the date of the tick in which it started.
    pending: Option<(Read, u64)>,
    /// The fast part of this tick did not run yet. True while a gyro reading is on the bus.
    due: bool,
    /// The first fast part that saw the switch on. Older answers do not know it.
    armed_at: u64,
    turning: bool,
    /// For the report: fast parts, lost readings, mode of the kernel.
    pub flown: u64,
    pub lost: u32,
    pub mode: Mode,
}

impl Board {
    /// With the drone at rest. Then `begin`. `None` only for wrong constants.
    pub fn new(now_us: u64) -> Option<(Self, Slow)> {
        let (fast, slow) = Kernel::split(&Settings {
            hz: LOOP_HZ,
            descent: DESCENT,
            ..Settings::default()
        });
        let now_us = now_us.saturating_sub(CLOCK_LAG_US);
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
            over: 0,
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

    /// Call just before the timer starts. `new` is too early: the copies of the board that follow it
    /// took up to 0.24 ms, and the chain then counted its ticks that much too early.
    pub fn begin(&mut self, now_us: u64) {
        self.sample.time_us = now_us.saturating_sub(CLOCK_LAG_US);
    }

    /// Armed, or the reason of the last refusal or stop.
    pub fn state(&self) -> State {
        self.lock.state()
    }

    pub fn look(&self) -> Look {
        Look {
            gyro: self.sample.gyro,
            accel: self.sample.accel,
            channels: self.radio.channels(),
            link: self.radio.link(),
            fresh: self.radio.fresh(self.sample.time_us),
            state: self.state(),
            flown: self.flown,
            lost: self.lost,
        }
    }

    /// Every timer event: the tick and each `late_us` after it. `rx` gives the new radio bytes.
    pub fn timer(&mut self, rx: impl Iterator<Item = RxByte>, io: &mut impl Io) {
        self.run(io);
        // Whole periods, so that the delay of the interrupt is not in the dates.
        let tick = self.sample.time_us;
        for b in rx {
            self.radio.push(b.byte, b.damaged, tick);
        }
        self.radio.quiet(tick);
    }

    /// The main thread repaired the bus. An acceleration lost with the gyro of this tick can be
    /// read now, so that two losses in a row stay under the age limit of the kernel.
    pub fn repaired(&mut self, io: &mut impl Io) {
        self.run(io);
    }

    fn phase(&self, io: &impl Io) -> u64 {
        io.now_us().saturating_sub(self.sample.time_us)
    }

    /// What comes next. Each tick that is seen has one fast part. Ticks merged before it count as
    /// one. No reading starts that would end after its limit.
    fn run(&mut self, io: &mut impl Io) {
        if self.due && self.phase(io) >= PERIOD_US {
            self.fly_without_gyro(io);
        }
        let ticks = self.phase(io) as u32 / PERIOD_US as u32;
        self.sample.time_us += u64::from(ticks) * PERIOD_US;
        self.due |= ticks > 0;
        if self.due {
            let phase = self.phase(io);
            let wait = match self.pending {
                // The gyro follows an acceleration that ends soon.
                Some((read, _)) => phase < late_us(read),
                None => phase <= start_us(Read::Gyro) && self.start(Read::Gyro, io),
            };
            if wait {
                return;
            }
            self.fly_without_gyro(io);
        }
        if self.pending.is_none()
            && self.sample.time_us - self.accel_us >= ACCEL_US
            && self.phase(io) <= start_us(Read::Accel)
        {
            self.start(Read::Accel, io);
        }
    }

    fn start(&mut self, read: Read, io: &mut impl Io) -> bool {
        let started = io.start(read);
        if started {
            self.pending = Some((read, self.sample.time_us));
        } else {
            io.recover();
            if read == Read::Accel {
                self.lose(read);
            }
        }
        started
    }

    fn rotate(&self, raw: [i16; 3]) -> [i16; 3] {
        // Fold the identity case at build time. Board::new still checks the matrix.
        if IMU_ROTATION == [[1, 0, 0], [0, 1, 0], [0, 0, 1]] {
            raw
        } else {
            self.rotation.apply_i16(raw)
        }
    }

    /// End of the reading, with the bytes if it worked.
    pub fn complete(&mut self, bytes: Option<[u8; 7]>, io: &mut impl Io) {
        match (self.pending.take(), bytes) {
            // The end of a reading that `run` gave up.
            (None, _) => return,
            (Some((Read::Gyro, date)), Some([a, b, c, d, e, f, _])) => {
                self.sample.gyro = self.rotate(gyro([a, b, c, d, e, f]));
                self.sample.gyro_valid = true;
                self.sample.imu_us = date.saturating_sub(GYRO_ODR_US);
                self.limit_gyro();
                self.fly(io);
            }
            (Some((Read::Accel, date)), Some(bytes)) => match accel(bytes) {
                Ok(a) => {
                    self.sample.accel = self.rotate(a);
                    self.sample.accel_valid = true;
                    self.accel_us = date;
                }
                Err(_) => self.lose(Read::Accel),
            },
            (Some((read, _)), None) => {
                io.recover();
                if read == Read::Accel {
                    self.lose(read);
                }
            }
        }
        self.run(io);
    }

    pub fn has_job(&self) -> bool {
        self.jobs.jobs[self.jobs.first].is_some()
    }

    /// A short knock over the range of the kernel must not stop the motors in the air: it reads as
    /// the highest rate. On the ground or for longer the kernel gets the real value and stops.
    fn limit_gyro(&mut self) {
        let over = |x: &i16| x.unsigned_abs() > GYRO_MAX as u16;
        if !self.sample.gyro.iter().any(over) {
            self.over = 0;
            return;
        }
        self.over = self.over.saturating_add(1);
        if self.over < OVER_TICKS && self.fast.flying() {
            self.sample.gyro = self.sample.gyro.map(|x| x.clamp(-GYRO_MAX, GYRO_MAX));
        }
    }

    /// Next job for the slow part.
    pub fn pop(&mut self) -> Option<Job> {
        let mut next = None;
        self.pop_into(&mut next);
        next
    }

    /// Copy at most once while interrupts are masked, never on an empty wake.
    pub fn pop_into(&mut self, next: &mut Option<Job>) {
        self.jobs.pop_into(next);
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
