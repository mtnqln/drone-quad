//! Port of the vol/controleur.py simulation model with default GainsPID.
//! Outputs are virtual thrust fractions. No hardware access.

/// Maximum effective throttle when lifting a low throttle to keep tilt control.
/// Below hover of both drones (petit ~0.263, min ~0.206; grand ~0.349, min ~0.273)
/// so a normal correction at low throttle never causes a climb. Assumption.
const LOW_THROTTLE_BOOST_CAP: f32 = 0.15;

/// Finite-only min/max: avoids IEEE NaN checks on Cortex-M4F after inputs are validated.
#[inline(always)]
fn fmin(a: f32, b: f32) -> f32 {
    if a < b {
        a
    } else {
        b
    }
}

#[inline(always)]
fn fmax(a: f32, b: f32) -> f32 {
    if a > b {
        a
    } else {
        b
    }
}

/// Priority Quad-X mixer: roll and pitch first, then throttle, yaw last.
/// Returns bounded motor commands in `[0, 1]` and whether any motor or axis hit a limit.
fn mix_limited(throttle: f32, [mut x, mut y, z]: [f32; 3]) -> Option<([f32; 4], bool)> {
    if !(0.0..=1.0).contains(&throttle) || !x.is_finite() || !y.is_finite() || !z.is_finite() {
        return None;
    }
    let rp_max = x.abs() + y.abs();
    if !rp_max.is_finite() {
        return None;
    }
    // 1. Roll and pitch first: keep tilt direction; cap upward shift at low throttle to prevent climb.
    // Above the cap, a hard knock still gets what clamping each motor alone would give: the largest
    // difference between two motors is then throttle + rp_max, for the same mean thrust.
    let knocked = 0.5 * (throttle + rp_max);
    let rp_cap = fmin(fmax(fmax(throttle, LOW_THROTTLE_BOOST_CAP), knocked), 0.5);
    let rp_clipped = rp_max > rp_cap;
    let rp_span = if rp_clipped {
        let scale = rp_cap / rp_max;
        x *= scale;
        y *= scale;
        rp_cap
    } else {
        rp_max
    };
    // 2. Throttle second: shift down from 1 or up from 0 (at most to rp_cap) to fit roll/pitch.
    let t = fmin(fmax(throttle, rp_span), 1.0 - rp_span);
    let b0 = t - x + y;
    let b1 = t - x - y;
    let b2 = t + x + y;
    let b3 = t + x - y;
    // 3. Yaw last: use only the remaining headroom without moving roll, pitch, or throttle.
    let (z_eff, room) = if z >= 0.0 {
        let room = fmin(fmin(1.0 - b0, b1), fmin(b2, 1.0 - b3));
        (fmin(z, fmax(0.0, room)), room)
    } else {
        let room = fmin(fmin(b0, 1.0 - b1), fmin(1.0 - b2, b3));
        (fmax(z, -fmax(0.0, room)), room)
    };
    let out = [b0 + z_eff, b1 - z_eff, b2 - z_eff, b3 + z_eff].map(|v| fmin(fmax(v, 0.0), 1.0));
    let saturated =
        rp_clipped || throttle <= rp_span || throttle >= 1.0 - rp_span || z.abs() >= room;
    Some((out, saturated))
}

/// Motor order and signs from contrats.MOTEURS_QUAD_X in the FLU frame.
/// Priority: roll and pitch first, then throttle, yaw last.
pub fn mix(throttle: f32, effort: [f32; 3]) -> Option<[f32; 4]> {
    mix_limited(throttle, effort).map(|(m, _)| m)
}

/// Per-drone cascade PID gains, validated at start.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gains {
    pub angle_kp: f32,
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub yaw_kp: f32,
    pub yaw_ki: f32,
}

impl Gains {
    /// Today's default gains, kept bit-for-bit identical.
    pub const DEFAULT: Self = Self {
        angle_kp: 4.5,
        kp: 0.12,
        ki: 0.04,
        kd: 0.003,
        yaw_kp: 0.25,
        yaw_ki: 0.05,
    };

    /// Checks that every gain is finite and inside safe limits.
    pub fn valid(&self) -> bool {
        (0.5..=20.0).contains(&self.angle_kp)
            && (0.01..=1.0).contains(&self.kp)
            && (0.0..=1.0).contains(&self.ki)
            && (0.0..=0.05).contains(&self.kd)
            && (0.02..=2.0).contains(&self.yaw_kp)
            && (0.0..=1.0).contains(&self.yaw_ki)
    }
}

impl Default for Gains {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Windows of the change between the two stages, about 0.25 s. Simulation assumption.
const BLEND: u8 = 100;

pub struct Cascade {
    /// Gains in use now.
    gains: Gains,
    takeoff: Gains,
    flight: Option<Gains>,
    /// From 0, all takeoff gains, to `BLEND`, all flight gains.
    blend: u8,
    integral: [f32; 3],
    previous: Option<[f32; 3]>,
}

impl Default for Cascade {
    fn default() -> Self {
        Self::new(Gains::DEFAULT)
    }
}

impl Cascade {
    fn new(gains: Gains) -> Self {
        Self {
            gains,
            takeoff: gains,
            flight: None,
            blend: 0,
            integral: [0.; 3],
            previous: None,
        }
    }

    pub fn with_gains(gains: Gains) -> Option<Self> {
        gains.valid().then(|| Self::new(gains))
    }

    /// Gains in use now.
    pub fn gains(&self) -> Gains {
        self.gains
    }

    /// Second stage, used while [`Self::stage`] says so.
    pub(crate) fn set_flight(&mut self, gains: Gains) -> Option<()> {
        self.flight = Some(gains.valid().then_some(gains)?);
        Some(())
    }

    /// One step towards the flight gains or back. Call it once per attitude window.
    #[inline(always)]
    pub(crate) fn stage(&mut self, flying: bool) {
        let end = if flying && self.flight.is_some() {
            BLEND
        } else {
            0
        };
        if self.blend != end {
            self.blend_step(end > 0);
        }
    }

    /// The integral effort `ki * integral` stays the same, so the motors do not jump.
    #[cold]
    #[inline(never)]
    fn blend_step(&mut self, up: bool) {
        let Some(b) = self.flight else { return };
        self.blend = if up { self.blend + 1 } else { self.blend - 1 };
        let (a, old) = (self.takeoff, self.gains);
        let share = f32::from(self.blend) / f32::from(BLEND);
        let mix = |a: f32, b: f32| a + share * (b - a);
        self.gains = match self.blend {
            0 => a,
            BLEND => b,
            _ => Gains {
                angle_kp: mix(a.angle_kp, b.angle_kp),
                kp: mix(a.kp, b.kp),
                ki: mix(a.ki, b.ki),
                kd: mix(a.kd, b.kd),
                yaw_kp: mix(a.yaw_kp, b.yaw_kp),
                yaw_ki: mix(a.yaw_ki, b.yaw_ki),
            },
        };
        let new = self.gains;
        for (i, (old, new)) in self.integral.iter_mut().zip([
            (old.ki, new.ki),
            (old.ki, new.ki),
            (old.yaw_ki, new.yaw_ki),
        ]) {
            if new > 0. {
                *i = (*i * (old / new)).clamp(-0.2, 0.2);
            }
        }
    }

    /// Motors stopped: back to the takeoff gains.
    pub fn reset(&mut self) {
        self.integral = [0.; 3];
        self.previous = None;
        self.gains = self.takeoff;
        self.blend = 0;
    }

    /// Roll and pitch targets (rad) and yaw rate target (rad/s).
    /// Attitude in rad, filtered gyro in rad/s, time step in seconds.
    pub fn step(
        &mut self,
        target: [f32; 3],
        tilt: [f32; 2],
        gyro: [f32; 3],
        throttle: f32,
        dt: f32,
    ) -> Option<[f32; 4]> {
        if !(0.0005..=0.02).contains(&dt)
            || !target
                .iter()
                .chain(&tilt)
                .chain(&gyro)
                .all(|v| v.is_finite())
            || target[0].abs() > 0.65
            || target[1].abs() > 0.65
            || target[2].abs() > 4.5
        {
            return None;
        }
        self.control(target, tilt, gyro, throttle, dt, 1. / dt)
    }
    pub(crate) fn control(
        &mut self,
        target: [f32; 3],
        tilt: [f32; 2],
        gyro: [f32; 3],
        throttle: f32,
        dt: f32,
        hz: f32,
    ) -> Option<[f32; 4]> {
        let g = self.gains;
        let mut next_i = [0.; 3];
        let mut effort = [0.; 3];
        for axis in 0..3 {
            let (rate, kp, ki, kd) = if axis == 2 {
                (target[2], g.yaw_kp, g.yaw_ki, 0.)
            } else {
                (
                    (g.angle_kp * (target[axis] - tilt[axis])).clamp(-4., 4.),
                    g.kp,
                    g.ki,
                    g.kd,
                )
            };
            let error = rate - gyro[axis];
            next_i[axis] = if throttle >= 0.08 {
                (self.integral[axis] + error * dt).clamp(-0.2, 0.2)
            } else {
                0.
            };
            let derivative = self
                .previous
                .map_or(0., |prev| (gyro[axis] - prev[axis]) * hz);
            // Limit the effect of vibration spikes without adding delay.
            // Simulation threshold checked by the test campaign and phase bench.
            effort[axis] = kp * error + ki * next_i[axis] - (kd * derivative).clamp(-0.065, 0.065);
        }
        let (result, saturated) = mix_limited(throttle, effort)?;
        self.previous = Some(gyro);
        if throttle < 0.08 {
            self.integral = [0.; 3];
        } else if !saturated {
            self.integral = next_i;
        } else {
            for (kept, next) in self.integral.iter_mut().zip(next_i) {
                if next.abs() < kept.abs() {
                    *kept = next;
                } else if *kept * next < 0.0 {
                    *kept = 0.0;
                }
            }
        }
        Some(result)
    }
}
