//! The last gate between the pilot and the motors.
//!
//! The kernel guard (`controle::guard`) already waits for a low throttle, stops on a bad sensor,
//! lands then cuts on a radio loss, and stays stopped until the pilot disarms. It has two limits
//! that this gate covers: it starts as soon as the switch is on, even at power up, and it knows
//! nothing about the drivers. The gate only decides if the kernel may see the switch, and if its
//! motor values may leave. It never flies: a radio loss in flight stays with the kernel.
use controle::guard::{Mode, Request, LOW_THROTTLE};

/// The radio must be good for this long before arming. Choice.
pub const RADIO_US: u64 = 1_000_000;
/// A frame older than this is not good enough to arm. Assumption: many i-BUS frames.
pub const RADIO_AGE_US: i64 = 100_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reason {
    /// The switch was never seen off since power up.
    SwitchNotOff,
    // Refused when the switch was turned on. `Imu` is also a fault in flight.
    Throttle,
    Imu,
    Radio,
    /// The assist switch was already on.
    Assist,
    /// The kernel was not idle.
    Kernel,
    /// The kernel stopped, went back to idle alone, or refused to start because of the tilt.
    KernelStop,
    /// The kernel cut the motors after a radio loss.
    RadioLost,
    /// Motor value not finite or outside 0 to 1.
    Motors,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Disarmed,
    Armed,
    /// Motors stopped until a fresh frame shows the switch off.
    Blocked(Reason),
}

pub struct Gate {
    state: State,
    /// Start of the current period of good radio.
    radio_since: Option<u64>,
    kernel_idle: bool,
}

impl Default for Gate {
    fn default() -> Self {
        Self {
            state: State::Blocked(Reason::SwitchNotOff),
            radio_since: None,
            kernel_idle: false,
        }
    }
}

impl Gate {
    pub fn state(&self) -> State {
        self.state
    }

    /// Call before the kernel. Gives the request that the kernel may see.
    /// `assist_on` is the assist switch: it may turn on only after the start.
    pub fn update(
        &mut self,
        now_us: u64,
        radio: Option<Request>,
        imu_ok: bool,
        assist_on: bool,
    ) -> Option<Request> {
        let fresh = radio.filter(|r| (0..=RADIO_AGE_US).contains(&r.age_us));
        self.radio_since = fresh.map(|_| self.radio_since.unwrap_or(now_us));
        let radio_ok = self
            .radio_since
            .is_some_and(|t| now_us.saturating_sub(t) >= RADIO_US);
        match (self.state, fresh) {
            (State::Armed, _) if radio.is_some_and(|r| !r.enabled) => self.state = State::Disarmed,
            (State::Armed, _) if !imu_ok => self.state = State::Blocked(Reason::Imu),
            (State::Blocked(_), Some(r)) if !r.enabled => self.state = State::Disarmed,
            (State::Disarmed, Some(r)) if r.enabled => {
                self.state = if !(0.0..=LOW_THROTTLE).contains(&r.throttle) {
                    State::Blocked(Reason::Throttle)
                } else if !imu_ok {
                    State::Blocked(Reason::Imu)
                } else if !radio_ok {
                    State::Blocked(Reason::Radio)
                } else if assist_on {
                    State::Blocked(Reason::Assist)
                } else if !self.kernel_idle {
                    State::Blocked(Reason::Kernel)
                } else {
                    State::Armed
                }
            }
            _ => {}
        }
        radio.map(|r| Request {
            enabled: r.enabled && self.state == State::Armed,
            ..r
        })
    }

    /// Call after the kernel. Gives the motor values from 0 to 1, or `None` for stopped motors.
    pub fn motors(&mut self, mode: Mode, motors: [f32; 4]) -> Option<[f32; 4]> {
        self.kernel_idle = mode == Mode::Idle;
        if self.state != State::Armed {
            return None;
        }
        let fault = match mode {
            Mode::Stop | Mode::Idle => Reason::KernelStop,
            Mode::Cut => Reason::RadioLost,
            Mode::Pilot | Mode::Descent => {
                if motors.iter().all(|m| (0.0..=1.0).contains(m)) {
                    return Some(motors);
                }
                Reason::Motors
            }
        };
        self.state = State::Blocked(fault);
        None
    }
}
