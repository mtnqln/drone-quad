//! What the board uses from the settings. Built once at power up: a save restarts the board.
use core::fmt;
use drivers::{arming::Gate, icm42688::Rotation, radio::Mapping};
use settings::{Error, Settings};

/// Why the motors cannot be armed. The `list` command shows it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    Settings(Error),
    /// Turning a motor the other way needs ESC commands, which do not exist here yet.
    Directions,
}

impl fmt::Display for Refusal {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Self::Settings(e) => e.fmt(f),
            Self::Directions => f.write_str(
                "This firmware cannot reverse a motor. Swap two of its three wires, and keep motor_directions normal.",
            ),
        }
    }
}

/// For the debugger: 0 allowed, 1 not confirmed, 2 not saved, 3 motor directions.
pub fn code(arming: Result<(), Refusal>) -> u32 {
    match arming {
        Ok(()) => 0,
        Err(Refusal::Settings(Error::NotConfirmed)) => 1,
        Err(Refusal::Settings(_)) => 2,
        Err(Refusal::Directions) => 3,
    }
}

pub fn arming(settings: &Settings) -> Result<(), Refusal> {
    settings.arming_allowed().map_err(Refusal::Settings)?;
    if settings.values().motors_reversed().contains(&true) {
        return Err(Refusal::Directions);
    }
    Ok(())
}

#[derive(Clone, Copy)]
pub struct Setup {
    /// Channels, tilt and yaw limits.
    pub mapping: Mapping,
    pub rotation: Rotation,
    outputs: [usize; 4],
    pub arming: Result<(), Refusal>,
}

impl Setup {
    /// Always `Some`: the settings are checked before.
    pub fn new(settings: &Settings) -> Option<Self> {
        let values = settings.values();
        Some(Self {
            mapping: values.mapping(),
            rotation: values.rotation()?,
            outputs: values.motor_outputs(),
            arming: arming(settings),
        })
    }

    /// From the kernel order M1 to M4 to the board outputs.
    pub(crate) fn pads(&self, motors: [f32; 4]) -> [f32; 4] {
        let mut pads = [0.; 4];
        for (output, motor) in self.outputs.into_iter().zip(motors) {
            pads[output & 3] = motor;
        }
        pads
    }

    /// Call before each `Gate::update`. A new gate cannot arm in its first update.
    pub(crate) fn hold(&self, gate: &mut Gate) {
        if self.arming.is_err() {
            *gate = Gate::default();
        }
    }
}
