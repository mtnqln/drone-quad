//! The shared radio driver owns framing, link checks, signs and deadband.
//! PA3 needs an external or onboard inverter (not verified).

pub use drivers::radio::Link as LinkState;
use drivers::radio::{Feel, Mapping, Protocol, Radio, Received};
use fixed::Command;

const MAP: Mapping = Mapping {
    protocol: Protocol::Sbus,
    ..Mapping::ASSUMED
};
const TILT: u32 = (MAP.max_tilt * 1000.) as u32;
const YAW: u32 = (MAP.max_yaw_rate * 1000.) as u32;

// Feel::shape in mrad or mrad/s. For this mapping, n * limit <= 500² * 5 * 2000.
const _: () = assert!(YAW <= 2000 && TILT <= 2000 && MAP.span() > 0);
fn stick(v: i16, limit: u32) -> i16 {
    let span = u32::from(MAP.span());
    let x = u32::from(v.unsigned_abs());
    let (n, d) = match MAP.feel {
        Feel::Calm => (x * (2 * span + 3 * x), 5 * span * span),
        Feel::Normal => (x, span),
        Feel::Lively => (x * (2 * span - x), span * span),
    };
    ((n * limit + d / 2) / d) as i16 * v.signum()
}

pub struct SbusInput(Radio);

impl SbusInput {
    /// `None` only for a wrong `MAP`.
    pub fn new() -> Option<Self> {
        Radio::new(MAP).map(Self)
    }

    pub fn push(&mut self, byte: u8, damaged: bool, now_us: u64) {
        self.0.push(Received { byte, damaged }, now_us);
    }

    pub fn quiet(&mut self, now_us: u64) {
        self.0.quiet(now_us);
    }

    pub fn command(&self, now_us: u64) -> Option<Command> {
        // Newer than the sticks. Also the only way to disarm after a failsafe with a broken channel.
        if let Some(age_us) = self.0.switch_off_age(now_us) {
            return Some(Command {
                age_us,
                enabled: false,
                axes: [0; 3],
                throttle: 0,
            });
        }
        let s = self.0.sticks(now_us)?;
        let [roll, pitch, yaw] = s.axes;
        Some(Command {
            age_us: s.age_us,
            enabled: s.enabled,
            throttle: s.throttle * 2,
            axes: [stick(roll, TILT), stick(pitch, TILT), stick(yaw, YAW)],
        })
    }

    /// The assist switch. This board has no assist: it only refuses arming.
    pub fn assist(&self) -> bool {
        self.0.assist_requested()
    }

    /// The first six channels of the last whole frame, 0 without one.
    pub fn channels(&self) -> [u16; 6] {
        let all = self.0.sbus_channels().unwrap_or_default();
        core::array::from_fn(|i| all[i])
    }

    /// A good frame came less than 0.1 s ago. `link` keeps its last value in a silence.
    pub fn fresh(&self, now_us: u64) -> bool {
        self.0.sticks(now_us).is_some_and(|s| s.age_us <= 100_000)
    }

    pub fn link(&self) -> LinkState {
        self.0.link()
    }

    pub fn rejected(&self) -> u32 {
        self.0.rejected_frames()
    }
}
