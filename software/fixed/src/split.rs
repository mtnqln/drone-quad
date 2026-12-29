//! Single producer per direction. The board queues Jobs FIFO by value.
//! Only publish needs exclusive access to Fast from the lower priority.
use super::*;

/// Oldest gyro, acceleration and answer of the slow part that still fly.
pub const MAX_AGE: u64 = 2500;

#[derive(Default)]
pub(super) struct Setpoint {
    pub rates: [i32; 3],
    pub throttle: i32,
    bias: [i32; 2],
    mode: Mode,
    flown: bool,
    failed: bool,
}

/// Immutable input to the lower priority. Never contains a correction.
#[derive(Clone, Copy)]
pub struct Job {
    seq: u64,
    sample: Sample,
    accel_us: u64,
    radio: Option<Command>,
}

/// Only the slow task can construct a complete decision.
pub struct Decision {
    seq: u64,
    time: u64,
    plan: Setpoint,
    output: Output,
}

impl Decision {
    pub fn sequence(&self) -> u64 {
        self.seq
    }

    /// Synchronous reference diagnostics. Never send these motors to the board.
    pub fn output(&self) -> &Output {
        &self.output
    }
}

pub struct Slow {
    kernel: Kernel,
    seq: u64,
}

impl Slow {
    /// True between attitude updates, while gyro samples are accumulating.
    pub fn accumulating(&self) -> bool {
        self.kernel.elapsed != 0
    }

    /// Run once per queued tick. Repeated jobs are inert. Gaps latch Stop.
    pub fn slow(&mut self, job: Job) -> Option<Decision> {
        self.slow_ref(&job)
    }

    /// The caller already owns a copy from the queue.
    pub fn slow_ref(&mut self, job: &Job) -> Option<Decision> {
        if job.seq <= self.seq {
            return None;
        }
        self.kernel.failed |=
            job.seq != self.seq.saturating_add(1) || job.accel_us > job.sample.time_us;
        self.seq = job.seq;
        let mut plan = Setpoint::default();
        // Keep the uncorrected PID history for safety even under preemption.
        let output = self
            .kernel
            .run(&job.sample, job.accel_us, job.radio, &mut plan);
        plan.mode = output.mode;
        plan.flown = self.kernel.guard.flown;
        plan.failed = self.kernel.failed;
        plan.bias = self.kernel.observer.bias_urad();
        Some(Decision {
            seq: job.seq,
            time: job.sample.time_us,
            plan,
            output,
        })
    }
}

pub struct Fast {
    period: u32,
    filter: Filter,
    pid: Controller,
    previous: Option<Sample>,
    accel_us: u64,
    seq: u64,
    published: u64,
    stamp: u64,
    inhibit: u64,
    failed: bool,
    plan: Setpoint,
    correction: [i32; 3],
}

impl Kernel {
    /// Separate owners for the two interrupt priorities. Starts stopped.
    pub fn split(cfg: &Settings) -> (Fast, Slow) {
        let kernel = Self::new(cfg);
        let fast = Fast {
            period: kernel.period,
            filter: Filter::new(cfg.hz).unwrap_or_default(),
            pid: Controller::default(),
            previous: None,
            accel_us: 0,
            seq: 0,
            published: 0,
            stamp: 0,
            inhibit: 0,
            failed: kernel.failed,
            plan: Setpoint::default(),
            correction: [0; 3],
        };
        (fast, Slow { kernel, seq: 0 })
    }
}

impl Fast {
    /// True once the throttle was raised, until the motors stop. The board
    /// may then hold the last reading for a lost one.
    pub fn flying(&self) -> bool {
        !self.stopped() && self.plan.flown
    }

    /// The board feeds its watchdog only after a tick where this is true.
    /// A stop by the safety rules or by the pilot is healthy. A dead sensor,
    /// a dead slow part or a latched timing failure is not.
    pub fn healthy(&self) -> bool {
        !self.failed
            && self.published != 0
            && self.previous.is_some_and(|s| {
                s.gyro_valid
                    && s.accel_valid
                    && s.time_us.saturating_sub(self.accel_us) <= MAX_AGE
                    && s.time_us.saturating_sub(self.stamp) <= MAX_AGE
            })
    }

    fn stopped(&self) -> bool {
        self.failed
            || self.published < self.inhibit
            || !matches!(self.plan.mode, Mode::Pilot | Mode::Descent)
    }

    /// Mask the fast interrupt for this move and any resulting stop write.
    /// True means write four zeros immediately, even between fast ticks.
    #[must_use]
    #[inline(always)]
    pub fn publish(&mut self, d: Decision) -> bool {
        let now = self.previous.map_or(0, |s| s.time_us);
        self.failed |= d.seq != self.published.saturating_add(1)
            || d.seq > self.seq
            || d.time > now
            || now.saturating_sub(d.time) > MAX_AGE
            || d.plan.failed;
        self.published = d.seq;
        self.stamp = d.time;
        self.plan = d.plan;
        if self.stopped() {
            self.pid = Controller::default();
            return true;
        }
        false
    }

    /// One pilot tick, µrad/s. Consumed even when inhibited.
    pub fn set_rate_correction(&mut self, delta: [i32; 3]) {
        self.correction = delta.map(|v| v.clamp(-300000, 300000));
    }

    /// Sample.imu_us dates the gyro. Give the held accelerometer its own date.
    pub fn fast(
        &mut self,
        sample: &Sample,
        accel_us: u64,
        radio: Option<Command>,
    ) -> ([u16; 4], Job) {
        let mut s = *sample;
        let now = s.time_us;
        self.seq = self.seq.saturating_add(1);
        let mut dt = self.period;
        if let Some(old) = &self.previous {
            let gap = now.saturating_sub(old.time_us);
            self.failed |= gap < u64::from(self.period)
                || s.imu_us < old.imu_us
                || (s.imu_us == old.imu_us
                    && (s.gyro != old.gyro || s.gyro_valid != old.gyro_valid))
                || accel_us < self.accel_us
                || (accel_us == self.accel_us
                    && (s.accel != old.accel || (s.accel_valid && !old.accel_valid)));
            dt = gap.min(5000) as u32;
        }
        self.previous = Some(s);
        self.accel_us = accel_us;
        self.failed |= s.imu_us > now || accel_us > now || now.saturating_sub(s.imu_us) > MAX_AGE;
        if !self.stopped() && now.saturating_sub(self.stamp) > MAX_AGE {
            // With no work pending this was a late board tick. Wait for
            // the reference timing check. A stalled worker latches off.
            self.failed |= self.published != self.seq - 1;
            self.inhibit = self.seq;
        }
        s.accel_valid &= now.saturating_sub(accel_us) <= MAX_AGE;
        // Only a valid age-zero disarm is unconditionally newer. Slow
        // checks the history before accepting any older switch change.
        let disarm = radio.is_some_and(|c| !c.enabled && c.age_us == 0 && c.throttle <= 2000);
        if !s.accel_valid || !s.gyro_valid || disarm {
            self.inhibit = self.seq;
        }
        let job = Job {
            seq: self.seq,
            sample: s,
            accel_us,
            radio,
        };
        let delta = core::mem::take(&mut self.correction);
        let filtered = self.filter.step(if s.gyro_valid { s.gyro } else { [0; 3] });
        if self.stopped() {
            self.pid = Controller::default();
            return ([0; 4], job);
        }
        let gyro = [
            filtered[0] - self.plan.bias[0],
            filtered[1] - self.plan.bias[1],
            filtered[2],
        ];
        let mut rates = self.plan.rates;
        if self.plan.mode == Mode::Pilot && self.plan.throttle > 50000 {
            for (r, d) in rates.iter_mut().zip(delta) {
                *r += d;
            }
        }
        let drive = self.pid.step(rates, gyro, self.plan.throttle, dt);
        (drive.motors, job)
    }
}
