//! Low-battery monitor: arming refusal at rest, warning, then a slowly growing throttle limit.
//!
//! All thresholds and timings are assumptions, never verified on a real board or battery.
//! The pilot always keeps control: this module never cuts the motors or forces a descent.

use crate::guard::LOW_THROTTLE;

/// Low-pass filter time constant for voltage sag rejection, in seconds. Assumption.
pub const FILTER_TAU_S: f32 = 1.0;
/// Filtered voltage must stay below `warn_v` this long to enter `Warning`, in us. Assumption.
pub const WARN_HOLD_US: u32 = 2_000_000;
/// While in `Warning`, filtered voltage must stay below `limit_v` this long to enter `Limited`, in us. Assumption.
pub const LIMIT_HOLD_US: u32 = 2_000_000;
/// Rate at which the throttle ceiling lowers once `Limited`, in 1/s. Assumption.
pub const LIMIT_RATE_PER_S: f32 = 0.04;
/// Delay without a reading before reporting `BatteryFault::Missing`, in us. Assumption.
pub const MISSING_US: u32 = 500_000;
/// Delay with an identical reading while flying before reporting `BatteryFault::Frozen`, in us. Assumption.
pub const FROZEN_US: u32 = 5_000_000;
/// Shorter frozen delay when throttle moves by at least `FROZEN_THROTTLE_SPAN`, in us. Assumption.
pub const FROZEN_MOVE_US: u32 = 2_000_000;
/// Throttle range while flying that expects a real battery voltage to move. Assumption.
pub const FROZEN_THROTTLE_SPAN: f32 = 0.20;

/// Per-drone battery thresholds, in volts and normalized throttle (0..=1).
/// Every value is an assumption until verified on real hardware.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BatteryLimits {
    /// Readings outside `[valid_min_v, valid_max_v]` are reported as `BatteryFault::Absurd`.
    pub valid_min_v: f32,
    pub valid_max_v: f32,
    /// Arming is refused at rest when filtered voltage is below this, in V.
    pub arm_min_v: f32,
    /// Filtered voltage below this starts the warning timer, in V.
    pub warn_v: f32,
    /// Filtered voltage below this (while in `Warning`) starts the limit timer, in V.
    pub limit_v: f32,
    /// Lowest throttle ceiling reached while `Limited`, high enough to hold hover and land.
    pub throttle_floor: f32,
}

impl BatteryLimits {
    /// 3S 2200 mAh assumption for `grand-drone` (thrust/weight ~2.87, 1322 g max battery). Not verified on hardware.
    pub const GRAND_DRONE: Self = Self {
        valid_min_v: 5.0,
        valid_max_v: 14.0,
        arm_min_v: 11.1,
        warn_v: 10.65,
        limit_v: 10.20,
        throttle_floor: 0.85,
    };

    /// 3S 1300 mAh assumption for `petit-drone` (thrust/weight ~3.80 bare, ~2.47 at 810 g max load). Not verified on hardware.
    pub const PETIT_DRONE: Self = Self {
        valid_min_v: 5.0,
        valid_max_v: 14.0,
        arm_min_v: 10.8,
        warn_v: 10.50,
        limit_v: 9.90,
        throttle_floor: 0.85,
    };

    pub fn valid(&self) -> bool {
        let all = [
            self.valid_min_v,
            self.valid_max_v,
            self.arm_min_v,
            self.warn_v,
            self.limit_v,
            self.throttle_floor,
        ];
        all.iter().all(|x| x.is_finite())
            && self.valid_min_v > 0.0
            && self.valid_min_v < self.limit_v
            && self.limit_v < self.warn_v
            && self.warn_v < self.arm_min_v
            && self.arm_min_v < self.valid_max_v
            && self.throttle_floor > 0.2
            && self.throttle_floor < 1.0
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum BatteryLevel {
    /// Monitor disabled or no valid voltage seen yet.
    #[default]
    Unknown,
    Normal,
    Warning,
    Limited,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum BatteryFault {
    #[default]
    None,
    Missing,
    Frozen,
    Absurd,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BatteryStatus {
    pub level: BatteryLevel,
    pub fault: BatteryFault,
    /// Filtered voltage in V, once at least one valid sample has been seen.
    pub voltage_v: Option<f32>,
    /// Current throttle ceiling, from `throttle_floor` to `1.0`.
    pub throttle_cap: f32,
    /// True when a valid resting voltage is below `arm_min_v`.
    pub arm_refused: bool,
}

impl Default for BatteryStatus {
    fn default() -> Self {
        Self {
            level: BatteryLevel::Unknown,
            fault: BatteryFault::None,
            voltage_v: None,
            throttle_cap: 1.0,
            arm_refused: false,
        }
    }
}

pub(crate) struct Battery {
    limits: Option<BatteryLimits>,
    level: BatteryLevel,
    fault: BatteryFault,
    filtered_v: Option<f32>,
    throttle_cap: f32,
    arm_refused: bool,
    warn_us: u32,
    limit_us: u32,
    missing_us: u32,
    bad_us: u32,
    last_bits: Option<u32>,
    same_us: u32,
    min_thr: f32,
    max_thr: f32,
}

impl Battery {
    pub(crate) const fn disabled() -> Self {
        Self {
            limits: None,
            level: BatteryLevel::Unknown,
            fault: BatteryFault::None,
            filtered_v: None,
            throttle_cap: 1.0,
            arm_refused: false,
            warn_us: 0,
            limit_us: 0,
            missing_us: 0,
            bad_us: 0,
            last_bits: None,
            same_us: 0,
            min_thr: 0.0,
            max_thr: 0.0,
        }
    }

    pub(crate) fn configure(&mut self, limits: BatteryLimits) -> Option<()> {
        if !limits.valid() {
            return None;
        }
        *self = Self {
            limits: Some(limits),
            ..Self::disabled()
        };
        Some(())
    }

    pub(crate) fn status(&self) -> BatteryStatus {
        BatteryStatus {
            level: self.level,
            fault: self.fault,
            voltage_v: self.filtered_v,
            throttle_cap: self.throttle_cap,
            arm_refused: self.arm_refused,
        }
    }

    /// True if arming is allowed. Refuses only on a valid resting voltage below `arm_min_v`.
    /// Missing, frozen, or absurd readings are reported and do not block arming (ADC scale is unverified).
    #[inline]
    pub(crate) fn can_arm_with(&self, voltage_v: Option<f32>) -> bool {
        let Some(limits) = self.limits else {
            return true;
        };
        let v = match self.filtered_v {
            Some(f) => f,
            None => match voltage_v {
                Some(x) if x >= limits.valid_min_v && x <= limits.valid_max_v => x,
                _ => return true,
            },
        };
        v >= limits.arm_min_v
    }

    /// Updates battery state and returns the (possibly limited) throttle.
    /// Zero division, pure f32, no allocation, no panic.
    #[inline]
    pub(crate) fn step(
        &mut self,
        voltage_v: Option<f32>,
        dt_us: u32,
        dt_s: f32,
        idle: bool,
        throttle: f32,
    ) -> f32 {
        let Some(limits) = self.limits else {
            return throttle;
        };
        self.update(&limits, voltage_v, dt_us, dt_s, idle, throttle);
        if self.level == BatteryLevel::Limited {
            throttle.min(self.throttle_cap)
        } else {
            throttle
        }
    }

    fn idle_fault(&mut self) {
        self.warn_us = 0;
        self.limit_us = 0;
        self.throttle_cap = 1.0;
        if self.level == BatteryLevel::Limited {
            self.level = BatteryLevel::Warning;
        }
        if self.bad_us >= MISSING_US {
            self.filtered_v = None;
            self.level = BatteryLevel::Unknown;
            self.arm_refused = false;
        }
    }

    fn update(
        &mut self,
        limits: &BatteryLimits,
        voltage_v: Option<f32>,
        dt_us: u32,
        dt_s: f32,
        idle: bool,
        throttle: f32,
    ) {
        let Some(v) = voltage_v else {
            self.missing_us = self.missing_us.saturating_add(dt_us);
            self.bad_us = self.bad_us.saturating_add(dt_us);
            if self.missing_us >= MISSING_US {
                self.fault = BatteryFault::Missing;
            }
            if idle {
                self.idle_fault();
            }
            return;
        };
        self.missing_us = 0;
        if !(v >= limits.valid_min_v && v <= limits.valid_max_v) {
            self.bad_us = self.bad_us.saturating_add(dt_us);
            self.fault = BatteryFault::Absurd;
            if idle {
                self.idle_fault();
            }
            return;
        }
        self.bad_us = 0;
        let bits = v.to_bits();
        let flying = !idle && throttle > LOW_THROTTLE;
        if flying && self.last_bits == Some(bits) {
            self.same_us = self.same_us.saturating_add(dt_us);
            if throttle < self.min_thr {
                self.min_thr = throttle;
            }
            if throttle > self.max_thr {
                self.max_thr = throttle;
            }
            if self.same_us >= FROZEN_US
                || (self.same_us >= FROZEN_MOVE_US
                    && (self.max_thr - self.min_thr) >= FROZEN_THROTTLE_SPAN)
            {
                self.fault = BatteryFault::Frozen;
                return;
            }
            self.fault = BatteryFault::None;
        } else {
            self.last_bits = Some(bits);
            self.same_us = 0;
            self.min_thr = throttle;
            self.max_thr = throttle;
            self.fault = BatteryFault::None;
        }

        let filt = match self.filtered_v {
            Some(prev) => {
                let alpha = (dt_s * (1.0 / FILTER_TAU_S)).min(1.0);
                prev + (v - prev) * alpha
            }
            None => v,
        };
        self.filtered_v = Some(filt);

        if idle {
            self.warn_us = 0;
            self.limit_us = 0;
            self.throttle_cap = 1.0;
            self.arm_refused = filt < limits.arm_min_v;
            self.level = if filt < limits.warn_v {
                BatteryLevel::Warning
            } else {
                BatteryLevel::Normal
            };
            return;
        }

        self.arm_refused = false;
        match self.level {
            BatteryLevel::Unknown | BatteryLevel::Normal => {
                self.level = BatteryLevel::Normal;
                if filt < limits.warn_v {
                    self.warn_us = self.warn_us.saturating_add(dt_us);
                    if self.warn_us >= WARN_HOLD_US {
                        self.level = BatteryLevel::Warning;
                        self.limit_us = 0;
                    }
                } else {
                    self.warn_us = 0;
                }
            }
            BatteryLevel::Warning => {
                if filt < limits.limit_v {
                    self.limit_us = self.limit_us.saturating_add(dt_us);
                    if self.limit_us >= LIMIT_HOLD_US {
                        self.level = BatteryLevel::Limited;
                    }
                } else {
                    self.limit_us = 0;
                }
            }
            BatteryLevel::Limited => {
                self.throttle_cap =
                    (self.throttle_cap - LIMIT_RATE_PER_S * dt_s).max(limits.throttle_floor);
            }
        }
    }
}
