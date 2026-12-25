//! Turns one motor at a time at low power, without propellers. Replaces flying: no flight kernel here.
//! Only a human runs this image.
use crate::{
    setup::{Refusal, Setup},
    Output, PERIOD,
};
use controle::guard::{Mode, LOW_THROTTLE};
use drivers::{
    arming::{accel_level, Gate, Reason, ReasonSet, State, RADIO_AGE_US},
    icm42688::{Sample, MAX_AGE_US},
    radio::{Link, Radio},
};

/// Power of the motor that turns, from 0 to 1. Assumption: enough to start, never measured.
pub const THROTTLE: f32 = 0.06;
/// Choices. Every motor turns once, after a pause.
pub const RUN_US: u64 = 1_000_000;
pub const PAUSE_US: u64 = 2_000_000;
/// M1 to M4, as in `MOTEURS_QUAD_X` of software/contrats.py. The `motor_outputs` setting must follow it.
pub const ORDER: [&str; 4] = ["rear right", "front right", "rear left", "front left"];
/// Out of range on purpose: DShot sends its stop value. Zero would turn slowly.
pub const STOPPED: f32 = -1.;

/// Names the image, also for the check in `software/drone`.
#[used]
pub static IMAGE: [u8; 16] = *b"motor-test image";

pub struct MotorTest {
    gate: Gate,
    radio: Radio,
    setup: Setup,
    last: Option<u64>,
    start: Option<u64>,
}

impl MotorTest {
    pub fn new(setup: Setup) -> Option<Self> {
        core::hint::black_box((&IMAGE, &crate::profile::DRONE_NAME));
        Some(Self {
            gate: Gate::default(),
            radio: Radio::new(setup.mapping)?,
            setup,
            last: None,
            start: None,
        })
    }

    pub fn arming(&self) -> Result<(), Refusal> {
        self.setup.arming
    }

    /// Same rule as the flight images. Does nothing while a motor may turn.
    pub fn set_arming(&mut self, arming: Result<(), Refusal>) {
        if !self.running() {
            self.setup.arming = arming;
        }
    }

    pub fn running(&self) -> bool {
        self.gate.state() == State::Armed
    }

    pub fn state(&self) -> State {
        self.gate.state()
    }

    pub fn reasons(&self, now: u64, sample: Option<Sample>, failed: bool) -> ReasonSet {
        let mut set = ReasonSet::EMPTY;
        if let Err(refusal) = self.setup.arming {
            set.add(match refusal {
                Refusal::Settings(settings::Error::NotConfirmed) => Reason::SettingsNotConfirmed,
                Refusal::Settings(_) => Reason::SettingsNotSaved,
                Refusal::Directions => Reason::MotorDirections,
            });
        }
        let age = sample.and_then(|s| now.checked_sub(s.date_us));
        let imu_ok = !failed && age.is_some_and(|a| a <= MAX_AGE_US);
        let tilt_ok = sample.is_some_and(|s| accel_level(s.accel));
        for r in self
            .gate
            .reasons(
                now,
                self.radio.request(now),
                imu_ok,
                tilt_ok,
                self.radio.assist_requested(),
            )
            .iter()
        {
            set.add(r);
        }
        set
    }

    /// Reads at most one full queue.
    pub fn read_radio(&mut self, now: u64, mut next: impl FnMut() -> Option<u8>) {
        for _ in 0..64 {
            let Some(b) = next() else { break };
            self.radio.push(b, now)
        }
    }

    /// Late work. Stops until the switch goes off then on.
    pub fn overrun(&mut self) {
        self.gate.motors(Mode::Stop, [0.; 4]);
    }

    /// Not inlined, so that its name proves which image contains it.
    #[inline(never)]
    pub fn tick(&mut self, now: u64, sample: Option<Sample>, failed: bool) -> Output {
        let on_time = self
            .last
            .replace(now)
            .is_none_or(|t| now.checked_sub(t) == Some(PERIOD));
        let age = sample.and_then(|s| now.checked_sub(s.date_us));
        let healthy = on_time && !failed && age.is_some_and(|a| a <= MAX_AGE_US);
        let radio = self.radio.request(now);
        let tilt_ok = sample.is_some_and(|s| accel_level(s.accel));
        self.setup.hold(&mut self.gate);
        self.gate
            .update(now, radio, healthy, tilt_ok, self.radio.assist_requested());
        Output {
            motors: self.motors(now),
            feed: healthy && age == Some(PERIOD),
            flight_progress: false,
        }
    }

    fn motors(&mut self, now: u64) -> Option<[f32; 4]> {
        if !self.running() {
            self.start = None;
            self.gate.motors(Mode::Idle, [0.; 4]);
            return None;
        }
        let elapsed = now - *self.start.get_or_insert(now);
        let radio_ok = self.radio.link() == Link::Good
            && self.radio.request(now).is_some_and(|r| {
                (0..=RADIO_AGE_US).contains(&r.age_us) && r.throttle <= LOW_THROTTLE
            });
        let id = (elapsed / (PAUSE_US + RUN_US)) as usize;
        let mode = if radio_ok && id < ORDER.len() {
            Mode::Pilot
        } else {
            Mode::Stop
        };
        self.gate.motors(mode, [THROTTLE; 4])?;
        if elapsed % (PAUSE_US + RUN_US) < PAUSE_US {
            return None;
        }
        let mut motors = [STOPPED; 4];
        *motors.get_mut(id)? = THROTTLE;
        Some(self.setup.pads(motors))
    }
}
