//! Attitude and gyro bias from the gyro, the accelerometer and a linear drag model.
//!
//! In flight the accelerometer does not measure gravity. Across the propeller axis it only
//! measures the air drag `f = -k * v` (body axes, v relative to the air). With the speed
//! equation this gives `f' = k * (g_body - f) - gyro x f`: the drag follows the tilt with a
//! delay of 1/k seconds. The observer predicts f. The gap with the measurement corrects the
//! drag, the tilt and the gyro bias, so a held tilt is not mistaken for level flight.
//!
//! A gust also makes a gap: the gap divided by k is an error of air speed. The gains come from
//! a small Kalman filter whose measurement noise follows the size of the recent gaps. So the
//! observer learns fast in calm air, and slowly, but without a stop, in gusts.
//!
//! The given k is only an assumption. Each tilt change shows how fast the drag really follows,
//! so k is learned too. A wrong k would look like a wrong tilt.
//!
//! At rest with the motors off, the gyro gives the bias and the accelerometer gives the tilt.
//! Not observable here: the yaw bias, an accelerometer bias (it looks like a tilt), and any
//! tilt or bias if there is no drag at all.
use crate::attitude::EstimateurAttitude;

const G: f32 = 9.81;
// All values below are simulation choices, checked by the campaign, by tests/gyro_bias.rs and
// by tests/gust_flights.rs. The real gusts, drag and bias were never measured.
/// Standard deviations at the start: air speed (m/s), tilt (rad) and bias (rad/s).
const SPEED_0: f32 = 10.;
const TILT_0: f32 = 0.04;
const BIAS_0: f32 = 0.015;
/// Slow drift of the tilt (rad/sqrt(s)) and of the bias (rad/s/sqrt(s)).
const TILT_DRIFT: f32 = 0.002;
const BIAS_DRIFT: f32 = 0.0005;
/// Noise of the air speed in calm air, in (m/s)² s.
const CALM: f32 = 0.1;
/// Time during which a gust keeps its speed, in seconds.
const GUST_TIME: f32 = 1.;
/// Part of the squared gap taken as a lasting change of wind, in 1/s.
const WIND_CHANGE: f32 = 0.2;
/// Filters of the squared gap when it rises and falls, in seconds.
const RISE: f32 = 0.1;
const FALL: f32 = 2.5;
/// First and largest squared gap, in (m/s)².
const GAP2_0: f32 = 0.3;
const GAP2_MAX: f32 = 12.;
/// Doubt on the drag while it changes, in sqrt(s). An error on k only shows there.
const DRAG_DOUBT: f32 = 0.4;
/// Weight of the given drag against the learned one, in m²/s³.
const DRAG_TRUST: f32 = 50.;
/// Time window and memory of the learned drag, in seconds.
const WINDOW: f32 = 2.5;
const MEMORY: f32 = 200.;
/// Time to measure the first drag, in seconds.
const SETTLE: f32 = 0.5;
/// Smallest and largest learned drag, as a factor of the given one.
const DRAG_RANGE: [f32; 2] = [0.2, 4.];
/// Time constant of the filter that removes vibration from the gap, in seconds.
const SMOOTH: f32 = 0.07;
/// Largest learned bias in rad/s, twice the bias of the campaign. Assumption.
const BIAS_MAX: f32 = 0.02;
/// With the motors off, a faster rotation in rad/s is a movement, not a bias.
const STILL: f32 = 0.04;
/// Time constant at rest in seconds, and doubt left on the tilt (rad) and the bias (rad/s).
const REST: f32 = 0.5;
const TILT_REST: f32 = 0.005;
const BIAS_REST: f32 = 0.001;

/// Covariance of the errors of air speed v, tilt t and bias b, the same for roll and pitch.
/// A yaw rotation mixes the axes of the bias and of the tilt: `vb` and `tb` have a second
/// part, between roll and pitch.
struct Doubt {
    vv: f32,
    vt: f32,
    tt: f32,
    bb: f32,
    vb: [f32; 2],
    tb: [f32; 2],
}

const START: Doubt = Doubt {
    vv: SPEED_0 * SPEED_0,
    vt: 0.,
    tt: TILT_0 * TILT_0,
    bb: BIAS_0 * BIAS_0,
    vb: [0.; 2],
    tb: [0.; 2],
};

pub(crate) struct Observer {
    attitude: EstimateurAttitude,
    /// Drag divided by mass in 1/s: given, learned, and inverse of the learned one.
    first: f32,
    drag: f32,
    delay: f32,
    /// To learn the drag: its slow part (m/s²), the filtered cause of its changes (m/s²)·s,
    /// and the two sums of the least squares.
    slow: [f32; 2],
    push: [f32; 2],
    sums: [f32; 2],
    /// Time left before that, in seconds: the first wind must not look like a tilt.
    wait: f32,
    doubt: Doubt,
    /// Filtered gap in m/s², and the recent size of its square in (m/s)².
    gap: [f32; 2],
    gap2: f32,
    force: [f32; 2],
    bias: [f32; 2],
}

impl Observer {
    /// Start angles in rad, drag divided by mass in 1/s.
    pub fn new(angles: [f32; 3], drag: f32) -> Option<Self> {
        if !(0.02..=1.).contains(&drag) {
            return None;
        }
        Some(Self {
            attitude: EstimateurAttitude::new(angles)?,
            drag,
            delay: 1. / drag,
            doubt: START,
            gap: [0.; 2],
            gap2: GAP2_0,
            first: drag,
            slow: [0.; 2],
            push: [0.; 2],
            sums: [0.; 2],
            wait: SETTLE,
            force: [0.; 2],
            bias: [0.; 2],
        })
    }

    pub fn angles(&self) -> [f32; 3] {
        self.attitude.angles()
    }

    /// Rates in rad/s without the learned roll and pitch bias.
    pub fn unbias(&self, [x, y, z]: [f32; 3]) -> [f32; 3] {
        [x - self.bias[0], y - self.bias[1], z]
    }

    /// Filtered gyro in rad/s, acceleration in m/s² if it is a new one, step in seconds.
    /// `rest` says that the motors are off before a flight.
    pub fn update(
        &mut self,
        raw: [f32; 3],
        accel: Option<[f32; 3]>,
        dt: f32,
        rest: bool,
    ) -> Option<()> {
        let gyro = self.unbias(raw);
        let up = self.attitude.propager(gyro, dt)?;
        if rest {
            self.rest(raw, up, accel, dt);
        } else {
            self.fly(gyro[2], up, accel, dt);
        }
        Some(())
    }

    fn fly(&mut self, yaw: f32, [ux, uy]: [f32; 2], accel: Option<[f32; 3]>, dt: f32) {
        let k = self.drag;
        let [fx, fy] = self.force;
        let change = [G * ux - fx, G * uy - fy];
        let Doubt {
            vv,
            vt,
            tt,
            bb,
            vb: [vb, vb2],
            tb: [tb, tb2],
        } = self.doubt;
        // `vv * dt` keeps the first steps stable, when the air speed is unknown.
        // Without a new measurement there is nothing to learn.
        let inverse = if accel.is_some() {
            1. / (CALM + GUST_TIME * self.gap2 + vv * dt)
        } else {
            0.
        };
        let [on_speed, on_tilt, on_bias, on_bias2] = [vv, vt, vb, vb2].map(|p| p * inverse);

        self.force = [
            fx + dt * (k * change[0] + yaw * fy),
            fy + dt * (k * change[1] - yaw * fx),
        ];
        if let Some([x, y, _]) = accel {
            let part = dt / (SMOOTH + dt);
            for ((f, gap), raw) in self
                .force
                .iter_mut()
                .zip(&mut self.gap)
                .zip([x - fx, y - fy])
            {
                *f += (on_speed - k) * dt * raw;
                // Smooth the gap, not the measurement: a delay on one side would look like drag.
                *gap += part * (raw - *gap);
            }
        }
        // Roll tilts the drag to +y, pitch tilts it to -x.
        let [x, y] = self.gap.map(|gap| gap * self.delay);
        let [roll, pitch] = [y * dt, -x * dt];
        self.attitude.corriger([on_tilt * roll, on_tilt * pitch]);
        let [b_roll, b_pitch] = self.bias;
        self.bias = [
            b_roll - on_bias * roll - on_bias2 * pitch,
            b_pitch - on_bias * pitch + on_bias2 * roll,
        ]
        .map(|b| b.clamp(-BIAS_MAX, BIAS_MAX));

        // Never use the present square for the gains: with two vibrating axes it would mix them.
        let square = (x * x + y * y).min(GAP2_MAX);
        let filter = if square > self.gap2 {
            1. / RISE
        } else {
            1. / FALL
        };
        self.gap2 += dt * filter * (square - self.gap2);
        let wrong_drag = DRAG_DOUBT * DRAG_DOUBT * (change[0] * change[0] + change[1] * change[1]);
        self.doubt = Doubt {
            vv: vv + dt * (2. * G * vt + wrong_drag + WIND_CHANGE * self.gap2 - on_speed * vv),
            vt: vt + dt * (G * tt + vb - on_speed * vt),
            tt: tt + dt * (2. * tb + TILT_DRIFT * TILT_DRIFT - on_tilt * vt),
            bb: bb + dt * (BIAS_DRIFT * BIAS_DRIFT - on_bias * vb - on_bias2 * vb2),
            vb: [
                vb + dt * (G * tb - on_speed * vb + yaw * vb2),
                vb2 + dt * (G * tb2 - on_speed * vb2 - yaw * vb),
            ],
            tb: [
                tb + dt * (bb - on_tilt * vb + yaw * tb2),
                tb2 - dt * (on_tilt * vb2 + yaw * tb),
            ],
        };
        self.learn_drag(yaw, [ux, uy], dt);
    }

    /// Least squares on `f' = k * (G * u - f)`, both sides seen through the same slow filter.
    fn learn_drag(&mut self, yaw: f32, [ux, uy]: [f32; 2], dt: f32) {
        let f = [self.force[0] + self.gap[0], self.force[1] + self.gap[1]];
        if self.wait > 0. {
            self.wait -= dt;
            (self.slow, self.push) = (f, [0.; 2]);
            return;
        }
        let ([sx, sy], [px, py]) = (self.slow, self.push);
        let (rise_x, rise_y) = (f[0] - sx, f[1] - sy);
        let part = dt * (1. / WINDOW);
        let forget = 1. - dt * (1. / MEMORY);
        self.sums = [
            self.sums[0] * forget + dt * (rise_x * px + rise_y * py),
            self.sums[1] * forget + dt * (px * px + py * py),
        ];
        self.slow = [
            sx + part * rise_x + dt * yaw * sy,
            sy + part * rise_y - dt * yaw * sx,
        ];
        self.push = [
            px + dt * (G * ux - f[0] + yaw * py) - part * px,
            py + dt * (G * uy - f[1] - yaw * px) - part * py,
        ];
        self.drag = ((self.first * DRAG_TRUST + self.sums[0]) / (DRAG_TRUST + self.sums[1]))
            .clamp(DRAG_RANGE[0] * self.first, DRAG_RANGE[1] * self.first);
        self.delay = 1. / self.drag;
    }

    /// Motors off: no drag. Unless the drone falls or is shaken, the accelerometer measures
    /// gravity. If it does not turn either, the gyro measures its own bias.
    fn rest(&mut self, raw: [f32; 3], [ux, uy]: [f32; 2], accel: Option<[f32; 3]>, dt: f32) {
        let part = dt * (1. / REST);
        let Doubt { mut tt, mut bb, .. } = self.doubt;
        if let Some([x, y, z]) = accel {
            (tt, bb) = (START.tt, START.bb);
            let square = (x * x + y * y + z * z) * (1. / (G * G));
            if (0.8..1.2).contains(&square) {
                let on_tilt = part * (1. / G);
                self.attitude
                    .corriger([on_tilt * (y - G * uy), on_tilt * (G * ux - x)]);
                if raw.iter().all(|w| w.abs() < STILL) {
                    for (b, w) in self.bias.iter_mut().zip(raw) {
                        *b = (*b + part * (w - *b)).clamp(-BIAS_MAX, BIAS_MAX);
                    }
                    tt = self.doubt.tt + part * (TILT_REST * TILT_REST - self.doubt.tt);
                    bb = self.doubt.bb + part * (BIAS_REST * BIAS_REST - self.doubt.bb);
                }
            }
        }
        self.doubt = Doubt { tt, bb, ..START };
        self.gap = [0.; 2];
        self.gap2 = GAP2_0;
        self.force = [G * ux, G * uy];
        self.slow = self.force;
        self.push = [0.; 2];
    }
}
