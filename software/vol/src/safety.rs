//! Wild takeoff, blocked drone, upside-down and crash detection.
//!
//! All thresholds and timings are simulation assumptions, never verified on a real board.
//! Principle: cut fast on clear ground/takeoff faults and unambiguous crashes; when unsure
//! in flight, do not cut (a false cut in the air makes the drone fall).

use crate::guard::LOW_THROTTLE;

/// Why the safety monitor cut the motors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CutReason {
    /// Drone accelerated or spun strongly against the motor command during takeoff.
    WildTakeoff,
    /// Drone remained physically blocked despite high motor differential and rate error.
    Blocked,
    /// Sustained inverted gravity reading while armed.
    UpsideDown,
    /// Violent tumble that the motors do not slow down.
    Crash,
}

// All constants below are simulation assumptions, checked across 400 and 8000 Hz campaigns.
/// Filter time constants (seconds) and their reciprocals to avoid division on the hot path.
const INV_TAU_ACCEL: f32 = 1.0 / 0.030;

/// Minimum armed throttle to activate takeoff runaway checks.
const TAKEOFF_THROTTLE: f32 = 0.12;
/// Healthy flight duration (us) before disabling the sensitive takeoff detector.
const HEALTHY_FLIGHT_US: u32 = 1_500_000;

/// Yaw rate (rad/s) of a healthy takeoff, first and highest. One weak motor can keep the drone
/// turning slowly for the whole flight. With a reversed drive the rate grows: each new highest
/// rate starts the healthy time again.
const CALM_YAW: [f32; 2] = [0.10, 0.35];
/// The highest rate counts only after this change of the vertical acceleration (m/s^2): a drone
/// held on the ground by a wiring fault can turn slowly too, but its acceleration stays at 9.8.
const LIFT: f32 = 3.0;

/// Arming refusal threshold on filtered accel_z (m/s^2): clearly inverted, never triggers on 0.
const ARM_MIN_ACCEL_Z: f32 = -2.0;
/// Sustained inverted accel_z (m/s^2) and persistence (us) to cut while armed.
const INVERTED_ACCEL_Z: f32 = -3.5;
const INVERTED_HOLD_US: u32 = 80_000;
/// Largest accel_z (m/s^2) for this check: a drone at rest on its back shows -9.8.
const SHOCK_Z: f32 = 15.0;

/// Wild takeoff opposing-rate gain check (roll/pitch, then yaw).
const RP_DRIVE_MIN: f32 = 0.08;
const RP_OPP_RATE: f32 = 1.8;
const RP_OPP_GAIN: f32 = 1.2;
const RP_TILT_MIN: f32 = 0.16;
const RP_OPP_HOLD_US: u32 = 55_000;

const YAW_DRIVE_MIN: f32 = 0.06;
const YAW_OPP_RATE: f32 = 1.2;
const YAW_OPP_GAIN: f32 = 0.8;
const YAW_OPP_HOLD_US: u32 = 60_000;

/// Yaw spin at takeoff (rad/s) far over the 4.5 that a pilot can ask, for example without one
/// propeller: roll and pitch come first, so the drone can stay level and spin.
const SPIN_RATE: f32 = 7.0;
const SPIN_HOLD_US: u32 = 100_000;

/// Combined 2D roll+pitch spiral runaway (catches 90 deg board rotation cleanly).
const SPIRAL_POWER: f32 = 0.25;
const SPIRAL_RATE2: f32 = 2.2 * 2.2;
const SPIRAL_GAIN2: f32 = 4.0;
const SPIRAL_HOLD_US: u32 = 55_000;

/// Blocked / wedged drone: high roll/pitch motor differential with high rate error and near-zero gyro.
const BLOCKED_THROTTLE: f32 = 0.35;
const BLOCKED_DRIVE: f32 = 0.12;
const BLOCKED_ERR: f32 = 1.0;
const BLOCKED_GYRO: f32 = 0.35;
const BLOCKED_HOLD_US: u32 = 580_000;

/// Violent tumble in flight that the motors do not slow down (lost propeller, yaw spin).
/// A shock alone never cuts: the drone recovers from most knocks, and a cut makes it fall.
const FLIGHT_DRIVE_MIN: f32 = 0.20;
const FLIGHT_OPP_RATE: f32 = 5.0;
const FLIGHT_OPP_GAIN: f32 = 1.5;
const FLIGHT_OPP_HOLD_US: u32 = 100_000;
const FLIGHT_FLIP_RAD: f32 = 1.25;
const FLIGHT_FLIP_RATE: f32 = 2.5;
const FLIGHT_FLIP_GAIN: f32 = 1.0;
const FLIGHT_FLIP_HOLD_US: u32 = 100_000;
const FLIGHT_YAW_DRIVE: f32 = 0.25;
const FLIGHT_YAW_RATE: f32 = 6.0;
const FLIGHT_YAW_GAIN: f32 = 1.5;
const FLIGHT_YAW_HOLD_US: u32 = 80_000;

#[repr(C)]
pub(crate) struct Safety {
    armed: bool,
    takeoff_confirmed: bool,
    lifted: bool,
    accel_ready: bool,
    spiral_active: bool,
    opp_sign: [i8; 3],
    reason: Option<CutReason>,
    accel_filt: [f32; 3],
    healthy_us: u32,
    calm_yaw: f32,
    inverted_us: u32,
    spiral_us: u32,
    blocked_us: u32,
    diagonal_us: u32,
    corner_us: u32,
    spin_us: u32,
    rp_peak2: f32,
    yaw_peak: f32,
    spin_peak: f32,
    flip_us: u32,
    opp_min: [f32; 3],
    runaway_us: [u32; 3],
    spiral_min2: f32,
    tumble_us: [u32; 3],
}

impl Default for Safety {
    fn default() -> Self {
        Self {
            armed: false,
            takeoff_confirmed: false,
            lifted: false,
            accel_ready: false,
            accel_filt: [0.; 3],
            opp_sign: [0; 3],
            opp_min: [0.; 3],
            spiral_active: false,
            spiral_min2: 0.,
            healthy_us: 0,
            calm_yaw: CALM_YAW[0],
            inverted_us: 0,
            runaway_us: [0; 3],
            spiral_us: 0,
            blocked_us: 0,
            diagonal_us: 0,
            corner_us: 0,
            spin_us: 0,
            rp_peak2: 0.,
            yaw_peak: 0.,
            spin_peak: 0.,
            tumble_us: [0; 3],
            flip_us: 0,
            reason: None,
        }
    }
}

#[inline(always)]
fn track_opp(
    drive: f32,
    drive_min: f32,
    gyro: f32,
    sign_slot: &mut i8,
    min_slot: &mut f32,
    runaway_slot: &mut u32,
    tumble_slot: &mut u32,
) -> (f32, f32) {
    let sgn = if drive > 0.0 { 1i8 } else { -1i8 };
    let r = if drive > 0.0 { -gyro } else { gyro };
    if drive.abs() >= drive_min && r > 0.0 {
        if *sign_slot != sgn {
            *sign_slot = sgn;
            *min_slot = r;
            *runaway_slot = 0;
            *tumble_slot = 0;
        } else if r < *min_slot {
            *min_slot = r;
        }
        (r, r - *min_slot)
    } else {
        *sign_slot = 0;
        *min_slot = 0.0;
        *runaway_slot = 0;
        *tumble_slot = 0;
        (0.0, 0.0)
    }
}

// A yaw knock can leave the rate high but falling. Recheck after another window
// if it fell by more than 1% (simulation assumption).
fn spinning(us: &mut u32, peak: &mut f32, rate: f32, dt: u32, hold: u32) -> bool {
    if *us == 0 || rate > *peak {
        *peak = rate;
    }
    *us = us.saturating_add(dt);
    if *us < hold {
        return false;
    }
    if rate < 0.99 * *peak {
        *us = 0;
        return false;
    }
    true
}

impl Safety {
    pub(crate) fn reason(&self) -> Option<CutReason> {
        self.reason
    }

    #[cold]
    #[inline(never)]
    pub(crate) fn on_arm(&mut self, accel: [f32; 3], imu_valid: bool) {
        self.reason = None;
        if imu_valid && !self.accel_ready {
            self.accel_filt = accel;
            self.accel_ready = true;
        }
    }

    /// True if the accelerometer does not show the drone upside down on the ground.
    #[inline]
    pub(crate) fn can_arm(&self, accel: [f32; 3]) -> bool {
        let az = if self.accel_ready {
            self.accel_filt[2]
        } else {
            accel[2]
        };
        az >= ARM_MIN_ACCEL_Z
    }

    /// Update while disarmed or stopped. Keeps the last `CutReason` until the next arming.
    #[cold]
    #[inline(never)]
    pub(crate) fn idle(&mut self, accel: [f32; 3], imu_valid: bool, dt: f32) {
        self.armed = false;
        self.takeoff_confirmed = false;
        self.lifted = false;
        self.spiral_active = false;
        self.opp_sign = [0; 3];
        self.healthy_us = 0;
        self.calm_yaw = CALM_YAW[0];
        self.corner_us = 0;
        self.inverted_us = 0;
        self.spiral_us = 0;
        self.blocked_us = 0;
        self.diagonal_us = 0;
        self.spin_us = 0;
        self.rp_peak2 = 0.;
        self.flip_us = 0;
        self.runaway_us = [0; 3];
        self.tumble_us = [0; 3];
        if imu_valid {
            self.filter_accel(accel, dt);
        }
    }

    #[inline(always)]
    fn filter_accel(&mut self, [ax, ay, az]: [f32; 3], dt: f32) {
        if !self.accel_ready {
            self.accel_filt = [ax, ay, az];
            self.accel_ready = true;
            return;
        }
        let a_slow = (dt * INV_TAU_ACCEL).min(1.0);
        self.accel_filt[0] += a_slow * (ax - self.accel_filt[0]);
        self.accel_filt[1] += a_slow * (ay - self.accel_filt[1]);
        self.accel_filt[2] += a_slow * (az - self.accel_filt[2]);
    }

    /// Check one armed tick. Returns `Some(CutReason)` when motors must be cut immediately.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn step(
        &mut self,
        target: [f32; 3],
        angles: [f32; 3],
        gyro: [f32; 3],
        accel: [f32; 3],
        moteurs: [f32; 4],
        throttle: f32,
        dt_us: u32,
        dt: f32,
    ) -> Option<CutReason> {
        if !self.armed {
            self.armed = true;
            self.reason = None;
        }
        // Unlimited, a short knock would stay in the filter for longer than the hold time.
        let az = accel[2].clamp(-SHOCK_Z, SHOCK_Z);
        self.filter_accel([accel[0], accel[1], az], dt);
        let dt2 = dt_us.saturating_mul(2);

        // 1. Sustained upside-down accelerometer reading while armed (even at low throttle).
        if self.accel_filt[2] < INVERTED_ACCEL_Z {
            self.inverted_us = self.inverted_us.saturating_add(dt_us);
            if self.inverted_us >= INVERTED_HOLD_US {
                return self.trip(CutReason::UpsideDown);
            }
        } else {
            self.inverted_us = self.inverted_us.saturating_sub(dt2);
        }

        // Below LOW_THROTTLE the pilot is idling on the ground: skip flight/takeoff checks.
        if throttle <= LOW_THROTTLE {
            self.opp_sign = [0; 3];
            self.corner_us = 0;
            self.spiral_active = false;
            self.runaway_us = [0; 3];
            self.spiral_us = 0;
            self.blocked_us = 0;
            self.diagonal_us = 0;
            self.spin_us = 0;
            self.rp_peak2 = 0.;
            self.tumble_us = [0; 3];
            self.flip_us = 0;
            return None;
        }

        // Actual torque drive on each axis from the mixed motor outputs (FLU Quad-X).
        let dx = 0.25 * (-moteurs[0] - moteurs[1] + moteurs[2] + moteurs[3]);
        let dy = 0.25 * (moteurs[0] - moteurs[1] + moteurs[2] - moteurs[3]);
        let dz = 0.25 * (moteurs[0] - moteurs[1] - moteurs[2] + moteurs[3]);
        let rc0 = (4.5 * (target[0] - angles[0])).clamp(-4.0, 4.0);
        let rc1 = (4.5 * (target[1] - angles[1])).clamp(-4.0, 4.0);

        let (or0, og0) = track_opp(
            dx,
            RP_DRIVE_MIN,
            gyro[0],
            &mut self.opp_sign[0],
            &mut self.opp_min[0],
            &mut self.runaway_us[0],
            &mut self.tumble_us[0],
        );
        let (or1, og1) = track_opp(
            dy,
            RP_DRIVE_MIN,
            gyro[1],
            &mut self.opp_sign[1],
            &mut self.opp_min[1],
            &mut self.runaway_us[1],
            &mut self.tumble_us[1],
        );
        let (or2, og2) = track_opp(
            dz,
            YAW_DRIVE_MIN,
            gyro[2],
            &mut self.opp_sign[2],
            &mut self.opp_min[2],
            &mut self.runaway_us[2],
            &mut self.tumble_us[2],
        );

        let max_tilt = angles[0].abs().max(angles[1].abs());

        // In flight a level spin can land more slowly than a fall. Require
        // sustained spin with little motor headroom, then a hard impact.
        if self.takeoff_confirmed {
            if gyro[2].abs() >= FLIGHT_YAW_RATE && dx.abs() + dy.abs() >= 0.35 {
                self.spin_us = (self.spin_us + dt_us).min(2 * SPIN_HOLD_US);
            } else {
                self.spin_us = self.spin_us.saturating_sub(dt2);
            }
            if self.spin_us >= SPIN_HOLD_US && accel[2] >= crate::guard::ACCEL_RAIL {
                return self.trip(CutReason::Crash);
            }
        } else if throttle > TAKEOFF_THROTTLE && gyro[2].abs() >= SPIN_RATE {
            if spinning(
                &mut self.spin_us,
                &mut self.spin_peak,
                gyro[2].abs(),
                dt_us,
                SPIN_HOLD_US,
            ) {
                return self.trip(CutReason::WildTakeoff);
            }
        } else {
            self.spin_us = 0;
        }

        // 3. Takeoff window: sensitive runaway checks while wiring/orientation are not yet proven.
        if !self.takeoff_confirmed {
            // One corner held down: both axes drift against near-full
            // differential for much longer than a knock, even at low rates.
            if throttle > BLOCKED_THROTTLE
                && dx.abs() >= 0.20
                && dy.abs() >= 0.20
                && or0 > 0.
                && or1 > 0.
                && max_tilt >= RP_TILT_MIN
            {
                self.diagonal_us += dt_us;
                if self.diagonal_us >= 200_000 {
                    return self.trip(CutReason::Blocked);
                }
            } else {
                self.diagonal_us = 0;
            }
            // With a dead corner the two axes trade effort. Count both
            // opposing a level request, allowing brief gaps from vibration.
            if throttle > BLOCKED_THROTTLE
                && (BLOCKED_GYRO..=3.).contains(&or0)
                && (BLOCKED_GYRO..=3.).contains(&or1)
                && target[0].abs() <= 0.04
                && target[1].abs() <= 0.04
                && angles[0] * gyro[0] > 0.
                && angles[1] * gyro[1] > 0.
            {
                self.corner_us += dt_us;
                if self.corner_us >= 70_000 {
                    return self.trip(CutReason::Blocked);
                }
            } else {
                self.corner_us = self.corner_us.saturating_sub(dt_us);
            }
            // A slowly growing uncommanded yaw can still be a reversed drive.
            let turning = target[2].abs() > 0.25;
            let yaw = gyro[2].abs();
            self.lifted |= (self.accel_filt[2] - 9.8).abs() > LIFT;
            if self.lifted && !turning && yaw > self.calm_yaw {
                self.calm_yaw = (1.25 * yaw).min(CALM_YAW[1]);
                self.healthy_us = 0;
            }
            let yaw_ok = or2 < 0.35 && (turning || (yaw <= self.calm_yaw && dz.abs() < 0.10));
            let no_timers = (self.runaway_us[0]
                | self.runaway_us[1]
                | self.runaway_us[2]
                | self.spiral_us
                | self.corner_us
                | self.blocked_us)
                == 0;
            let healthy = throttle > 0.15
                && self.accel_filt[2] > 4.0
                && max_tilt < 0.75
                && yaw_ok
                && no_timers
                && og0 < 0.8
                && og1 < 0.8;
            if healthy {
                self.healthy_us = self.healthy_us.saturating_add(dt_us);
                if self.healthy_us >= HEALTHY_FLIGHT_US {
                    self.takeoff_confirmed = true;
                }
            } else {
                self.healthy_us = self.healthy_us.saturating_sub(dt2);
            }

            if throttle > TAKEOFF_THROTTLE {
                // Roll and pitch can trade speed after a knock. Check their combined
                // rate. Keep the peak through the hold to see braking after a reversal.
                let rp_rate2 = gyro[0] * gyro[0] + gyro[1] * gyro[1];
                let held = self.runaway_us[0]
                    .max(self.runaway_us[1])
                    .max(self.spiral_us);
                if held == 0 || held >= RP_OPP_HOLD_US {
                    self.rp_peak2 += dt * 100. * (rp_rate2 - self.rp_peak2);
                }
                self.rp_peak2 = self.rp_peak2.max(rp_rate2);
                let diverging = max_tilt >= RP_TILT_MIN && rp_rate2 >= 0.9 * self.rp_peak2;
                let e0 = angles[0] - target[0];
                let e1 = angles[1] - target[1];
                // 3a. Roll and pitch accelerating away from target against motor drive.
                if e0 * gyro[0] > 0.0
                    && or0 >= RP_OPP_RATE
                    && og0 >= RP_OPP_GAIN
                    && or0 >= 1.5 * self.opp_min[0]
                {
                    self.runaway_us[0] = self.runaway_us[0].saturating_add(dt_us);
                    if diverging && self.runaway_us[0] >= RP_OPP_HOLD_US {
                        return self.trip(CutReason::WildTakeoff);
                    }
                } else {
                    self.runaway_us[0] = 0;
                }
                if e1 * gyro[1] > 0.0
                    && or1 >= RP_OPP_RATE
                    && og1 >= RP_OPP_GAIN
                    && or1 >= 1.5 * self.opp_min[1]
                {
                    self.runaway_us[1] = self.runaway_us[1].saturating_add(dt_us);
                    if diverging && self.runaway_us[1] >= RP_OPP_HOLD_US {
                        return self.trip(CutReason::WildTakeoff);
                    }
                } else {
                    self.runaway_us[1] = 0;
                }

                // 3b. Combined 2D roll+pitch spiral runaway (90 deg board rotation / swaps).
                let rp_power = -(dx * gyro[0] + dy * gyro[1]);
                if rp_power >= SPIRAL_POWER && e0 * gyro[0] + e1 * gyro[1] > 0.0 {
                    if !self.spiral_active {
                        self.spiral_active = true;
                        self.spiral_min2 = rp_rate2;
                    } else if rp_rate2 < self.spiral_min2 {
                        self.spiral_min2 = rp_rate2;
                    }
                    if rp_rate2 >= SPIRAL_RATE2
                        && rp_rate2 - self.spiral_min2 >= SPIRAL_GAIN2
                        && rp_rate2 >= 2.25 * self.spiral_min2
                    {
                        self.spiral_us = self.spiral_us.saturating_add(dt_us);
                        if diverging && self.spiral_us >= SPIRAL_HOLD_US {
                            return self.trip(CutReason::WildTakeoff);
                        }
                    } else {
                        self.spiral_us = 0;
                    }
                } else {
                    self.spiral_active = false;
                    self.spiral_min2 = 0.0;
                    self.spiral_us = 0;
                }

                // 3c. Yaw runaway (all-4 reversed props / motor swap).
                if or2 >= YAW_OPP_RATE && og2 >= YAW_OPP_GAIN && or2 >= 1.5 * self.opp_min[2] {
                    if spinning(
                        &mut self.runaway_us[2],
                        &mut self.yaw_peak,
                        or2,
                        dt_us,
                        YAW_OPP_HOLD_US,
                    ) {
                        return self.trip(CutReason::WildTakeoff);
                    }
                } else {
                    self.runaway_us[2] = self.runaway_us[2].saturating_sub(dt2);
                }
            }
        } else {
            // 5. Uncontrolled violent in-flight tumble (mid-air prop/motor loss or yaw spin).
            let tumbled = max_tilt >= 1.0;
            if tumbled
                && dx.abs() >= FLIGHT_DRIVE_MIN
                && or0 >= FLIGHT_OPP_RATE
                && og0 >= FLIGHT_OPP_GAIN
            {
                self.tumble_us[0] = self.tumble_us[0].saturating_add(dt_us);
                if self.tumble_us[0] >= FLIGHT_OPP_HOLD_US {
                    return self.trip(CutReason::Crash);
                }
            } else {
                self.tumble_us[0] = self.tumble_us[0].saturating_sub(dt2);
            }
            if tumbled
                && dy.abs() >= FLIGHT_DRIVE_MIN
                && or1 >= FLIGHT_OPP_RATE
                && og1 >= FLIGHT_OPP_GAIN
            {
                self.tumble_us[1] = self.tumble_us[1].saturating_add(dt_us);
                if self.tumble_us[1] >= FLIGHT_OPP_HOLD_US {
                    return self.trip(CutReason::Crash);
                }
            } else {
                self.tumble_us[1] = self.tumble_us[1].saturating_sub(dt2);
            }
            if dz.abs() >= FLIGHT_YAW_DRIVE && or2 >= FLIGHT_YAW_RATE && og2 >= FLIGHT_YAW_GAIN {
                if spinning(
                    &mut self.tumble_us[2],
                    &mut self.yaw_peak,
                    or2,
                    dt_us,
                    FLIGHT_YAW_HOLD_US,
                ) {
                    return self.trip(CutReason::Crash);
                }
            } else {
                self.tumble_us[2] = self.tumble_us[2].saturating_sub(dt2);
            }
            let flipping = max_tilt >= FLIGHT_FLIP_RAD
                && ((dx.abs() >= FLIGHT_DRIVE_MIN
                    && or0 >= FLIGHT_FLIP_RATE
                    && og0 >= FLIGHT_FLIP_GAIN)
                    || (dy.abs() >= FLIGHT_DRIVE_MIN
                        && or1 >= FLIGHT_FLIP_RATE
                        && og1 >= FLIGHT_FLIP_GAIN));
            if flipping {
                self.flip_us = self.flip_us.saturating_add(dt_us);
                if self.flip_us >= FLIGHT_FLIP_HOLD_US {
                    return self.trip(CutReason::Crash);
                }
            } else {
                self.flip_us = self.flip_us.saturating_sub(dt2);
            }
        }

        // 4. Blocked on the ground or wedged after a crash.
        let (b_thr, b_drv, b_err) = if self.takeoff_confirmed {
            (0.20, 0.24, 2.2)
        } else {
            (BLOCKED_THROTTLE, BLOCKED_DRIVE, BLOCKED_ERR)
        };
        let stuck = throttle > b_thr
            && ((dx.abs() >= b_drv
                && (rc0 - gyro[0]).abs() >= b_err
                && gyro[0].abs() <= BLOCKED_GYRO)
                || (dy.abs() >= b_drv
                    && (rc1 - gyro[1]).abs() >= b_err
                    && gyro[1].abs() <= BLOCKED_GYRO));
        if stuck {
            self.blocked_us = self.blocked_us.saturating_add(dt_us);
            if self.blocked_us >= BLOCKED_HOLD_US {
                return self.trip(CutReason::Blocked);
            }
        } else {
            self.blocked_us = self.blocked_us.saturating_sub(dt2);
        }

        None
    }

    #[cold]
    #[inline(never)]
    fn trip(&mut self, reason: CutReason) -> Option<CutReason> {
        self.reason = Some(reason);
        Some(reason)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One tick at 400 Hz in flight, level, with this yaw rate and vertical acceleration.
    fn tick(s: &mut Safety, yaw: f32, az: f32) -> Option<CutReason> {
        // The drive that the yaw control gives against this rate.
        let z = 0.25 * yaw.clamp(-0.4, 0.4);
        let motors = [0.4 - z, 0.4 + z, 0.4 + z, 0.4 - z];
        let accel = [0., 0., az];
        s.step(
            [0.; 3],
            [0.; 3],
            [0., 0., yaw],
            accel,
            motors,
            0.4,
            2500,
            0.0025,
        )
    }

    #[test]
    fn a_steady_slow_turn_ends_the_takeoff_check() {
        for yaw in [0.2, -0.2, 0.3] {
            let mut s = Safety::default();
            for i in 0..680 {
                let rate = yaw * (i as f32 / 10.).min(1.);
                let az = if i < 60 { 14. } else { 9.8 };
                assert_eq!(tick(&mut s, rate, az), None);
            }
            assert!(s.takeoff_confirmed, "{yaw}");
        }
    }

    #[test]
    fn a_growing_turn_keeps_the_takeoff_check() {
        let mut s = Safety::default();
        let mut yaw = 0.09;
        // A lift and almost enough healthy time, then a reversed drive.
        for i in 0..580 {
            let az = if i < 60 { 14. } else { 9.8 };
            assert_eq!(tick(&mut s, yaw, az), None);
        }
        let mut ticks = 0;
        while tick(&mut s, yaw, 9.8).is_none() {
            assert!(!s.takeoff_confirmed);
            yaw *= 1.01;
            ticks += 1;
            assert!(ticks < 2000 && yaw < 4., "{yaw}");
        }
        assert_eq!(s.reason(), Some(CutReason::WildTakeoff));
    }

    #[test]
    fn a_slow_turn_without_a_lift_keeps_the_takeoff_check() {
        let mut s = Safety::default();
        for _ in 0..2000 {
            assert_eq!(tick(&mut s, 0.2, 9.8), None);
        }
        assert!(!s.takeoff_confirmed);
    }

    #[test]
    fn a_short_push_down_is_not_upside_down() {
        for (push, ticks) in [(-156., 8), (-100., 12), (-60., 24)] {
            let mut s = Safety::default();
            for i in 0..400 {
                let az = if (100..100 + ticks).contains(&i) {
                    push
                } else {
                    7.
                };
                assert_eq!(tick(&mut s, 0., az), None, "{push} tick {i}");
            }
        }
        let mut s = Safety::default();
        for _ in 0..100 {
            tick(&mut s, 0., 9.8);
        }
        let stop = (0..100).find(|_| tick(&mut s, 0., -9.8).is_some());
        assert!(stop.is_some_and(|i| i < 50), "{stop:?}");
        assert_eq!(s.reason(), Some(CutReason::UpsideDown));
    }
}
