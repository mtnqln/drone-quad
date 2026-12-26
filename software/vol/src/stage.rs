//! When the flight gains can replace the takeoff gains. It never stops a motor.
//! The takeoff check of `safety.rs` must first confirm the flight. All values are assumptions.
use crate::guard::LOW_THROTTLE;

/// Low throttle for this long (us) counts as a landing.
const LANDED_US: u32 = 500_000;
/// Turn rate (rad/s) that no pilot can ask for: a knock or a lost propeller.
const KNOCK_RATE: f32 = 7.0;
/// Calm flight (us) needed after a landing or a knock.
const CALM_US: u32 = 1_500_000;

#[derive(Default)]
pub(crate) struct Stage {
    low_us: u32,
    /// Calm flight still missing.
    wait_us: u32,
}

impl Stage {
    /// Once per attitude window. True if the flight gains can be used.
    #[inline(always)]
    pub(crate) fn step(
        &mut self,
        confirmed: bool,
        [roll, pitch, _]: [f32; 3],
        gyro: [f32; 3],
        throttle: f32,
        dt_us: u32,
    ) -> bool {
        if !confirmed {
            *self = Self::default();
            return false;
        }
        if throttle <= LOW_THROTTLE {
            self.low_us = self.low_us.saturating_add(dt_us);
            if self.low_us >= LANDED_US {
                self.wait_us = CALM_US;
            }
        } else {
            self.low_us = 0;
            if gyro.iter().any(|g| g.abs() > KNOCK_RATE) {
                self.wait_us = CALM_US;
            } else if throttle > 0.15 && roll.abs() < 0.75 && pitch.abs() < 0.75 {
                self.wait_us = self.wait_us.saturating_sub(dt_us);
            }
        }
        self.wait_us == 0
    }
}
