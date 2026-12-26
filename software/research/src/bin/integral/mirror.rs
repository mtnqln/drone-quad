#![allow(dead_code)]
// Identical safety, filter, observer, battery, and soft-descent shell around any `ControlLaw`.
//
// Mirrors `controle::Vol<F>` operation-for-operation so `Shell<F, PresentLaw>` produces
// bit-exact identical outputs to `controle::Vol<F>`, while allowing any candidate control law
// to be tested under the exact same sensor validation, timing guards, battery limits,
// soft descent, and wild-takeoff / crash cuts.
//
// Workaround note: `controle::observer`, `controle::descent`, `controle::safety`,
// `controle::battery::Battery`, `controle::guard::Guard::{at, check_imu, idle, trip}`,
// `controle::attitude::EstimateurAttitude::{propager, corriger}`, and
// `controle::cascade::mix_limited` are private/`pub(crate)` in `software/vol`, so they are
// mirrored here without touching `software/vol`.

use controle::{
    battery::{BatteryFault, BatteryLevel, BatteryLimits, BatteryStatus},
    guard::{Mode, Request, FROZEN_ASSIST_US, LOW_THROTTLE},
    safety::CutReason,
    Mesures, Profil, Sortie, START_TILT,
};
use core::f32::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

/// Inputs passed to a `ControlLaw` on every active control tick.
#[derive(Clone, Copy)]
pub struct LawInput {
    pub target: [f32; 3],
    pub angles: [f32; 3],
    /// Raw (post rail-clip, pre fixed-notch/LPF) gyro in rad/s.
    pub raw_gyro: [f32; 3],
    /// `Vol`'s fixed-notch + RPM-notch + 90 Hz PT1 filtered, unbiased gyro in rad/s.
    pub filt_gyro: [f32; 3],
    /// Learned roll and pitch gyro bias from the observer, in rad/s.
    pub bias: [f32; 2],
    /// Mechanical motor speed in rpm if valid & present on this tick.
    pub rpm: Option<f32>,
    /// Battery-limited throttle command in `[0, 1]`.
    pub throttle: f32,
    pub dt_us: u32,
    pub dt: f32,
    pub hz: f32,
    /// True when `m.imu_us` advanced on this tick (not a zero-order hold).
    pub imu_fresh: bool,
    /// Motor commands actually output on the previous tick.
    pub prev_motors: [f32; 4],
    /// True once `Safety` has confirmed a healthy takeoff.
    pub takeoff_confirmed: bool,
}

/// Pluggable flight control law evaluated inside `Shell<F, C>`.
pub trait ControlLaw {
    fn reset(&mut self);
    fn step(&mut self, inp: &LawInput) -> Option<[f32; 4]>;
}

const ACCEL_RAIL: f32 = 156.9;

fn small_tilt([roll, pitch, _]: [f32; 3]) -> bool {
    roll.abs() <= START_TILT && pitch.abs() <= START_TILT
}

// --- Exact mirror of controle::notch::cos_sin & RpmNotch ---

fn cos_sin(angle: f32) -> (f32, f32) {
    let negative = angle > FRAC_PI_2;
    let angle = if negative { PI - angle } else { angle };
    let swap = angle > FRAC_PI_4;
    let angle = if swap { FRAC_PI_2 - angle } else { angle };
    let z = angle * angle;
    let cos = 1.0 + z * (-0.5 + z * (1.0 / 24.0 + z * (-1.0 / 720.0 + z * (1.0 / 40320.0))));
    let sin = angle * (1.0 + z * (-1.0 / 6.0 + z * (1.0 / 120.0 - z * (1.0 / 5040.0))));
    let (cos, sin) = if swap { (sin, cos) } else { (cos, sin) };
    let cos = if negative { -cos } else { cos };
    (cos, sin)
}

#[derive(Default)]
struct RpmNotch {
    inner: f32,
    outer: f32,
}

impl RpmNotch {
    fn apply(&mut self, sample: f32, (cos, sin): (f32, f32)) -> Option<f32> {
        let allpass = 0.96 * sample + 0.28 * self.outer;
        let forward = 0.28 * sample - 0.96 * self.outer;
        self.outer = -cos * forward + sin * self.inner;
        self.inner = sin * forward + cos * self.inner;
        let output = 0.5 * sample + 0.5 * allpass;
        if !output.is_finite() || !self.inner.is_finite() || !self.outer.is_finite() {
            *self = Self::default();
            return None;
        }
        Some(output)
    }
}

#[derive(Default)]
struct Acquisition {
    precedent: Option<u64>,
    axes: [RpmNotch; 3],
    dernier: f32,
    rotation: (f32, f32),
}

impl Acquisition {
    #[inline(always)]
    fn filtrer<const F: u32>(
        &mut self,
        g: &mut [f32; 3],
        t: u64,
        mesure: Option<(u64, f32)>,
        bande: Option<[f32; 2]>,
    ) -> bool {
        match (bande, mesure) {
            (Some(b), Some((stamp, r))) if stamp == t => self.update::<F>(g, r, b),
            (None, None) => true,
            _ => false,
        }
    }

    fn update<const F: u32>(&mut self, g: &mut [f32; 3], rpm: f32, [min, max]: [f32; 2]) -> bool {
        if !(0. < min
            && min < max
            && max < F as f32 * 0.5
            && (min * 60. ..=max * 60.).contains(&rpm))
        {
            return false;
        }
        if rpm != self.dernier {
            self.rotation = cos_sin(rpm * (TAU / (60. * F as f32)));
            self.dernier = rpm;
        }
        for (a, x) in self.axes.iter_mut().zip(g) {
            let Some(y) = a.apply(*x, self.rotation) else {
                return false;
            };
            *x = y;
        }
        true
    }
}

// --- Exact mirror of controle::gyro::GyroFilter ---

#[derive(Default, Clone, Copy)]
struct GyroAxis {
    z1: f32,
    z2: f32,
    low: f32,
}

struct GyroFilter {
    axes: [GyroAxis; 3],
    coeff: [f32; 3],
}

impl GyroFilter {
    fn snapshot(&self) -> Self {
        Self {
            axes: self.axes,
            coeff: self.coeff,
        }
    }

    fn at<const F: u32>(freq: f32) -> Option<Self> {
        let dt = 1. / F as f32;
        if !(freq > 0. && freq < 0.5 / dt) {
            return None;
        }
        let angle = TAU * freq * dt;
        let (cos, sin) = cos_sin(angle);
        let a = sin / 4.;
        let coeff = [1. / (1. + a), -2. * cos / (1. + a), (1. - a) / (1. + a)];
        Some(Self {
            coeff,
            axes: [GyroAxis::default(); 3],
        })
    }

    #[inline(always)]
    fn filter<const F: u32>(&mut self, mut gyro: [f32; 3]) -> Option<[f32; 3]> {
        let dt = 1. / F as f32;
        let mut axes = self.axes;
        let [b, c, d] = self.coeff;
        let alpha = dt / (dt + 1. / (TAU * 90.));
        let finite = |x: f32| (x.to_bits() << 1) < (f32::INFINITY.to_bits() << 1);
        for (sample, state) in gyro.iter_mut().zip(&mut axes) {
            let y = b * *sample + state.z1;
            state.z1 = c * *sample - c * y + state.z2;
            state.z2 = b * *sample - d * y;
            state.low += alpha * (y - state.low);
            *sample = state.low;
            if !(finite(state.low) && finite(state.z1) && finite(state.z2)) {
                return None;
            }
        }
        self.axes = axes;
        Some(gyro)
    }
}

// --- Exact mirror of controle::attitude::EstimateurAttitude ---

fn atan2(y: f32, x: f32) -> f32 {
    let (a, b) = (y.abs(), x.abs());
    let mut angle = 0.;
    if a.max(b) > 0. {
        let mut t = a.min(b) / a.max(b);
        if t > core::f32::consts::SQRT_2 - 1. {
            angle = FRAC_PI_4;
            t = (t - 1.) / (t + 1.);
        }
        let mut term = t;
        for i in 0..9 {
            angle += term / (2 * i + 1) as f32;
            term *= -t * t;
        }
        if a > b {
            angle = FRAC_PI_2 - angle;
        }
    }
    if x.is_sign_negative() {
        angle = PI - angle;
    }
    angle.copysign(y)
}

fn hypot(y: f32, z: f32) -> f32 {
    let scale = y.abs().max(z.abs());
    if scale == 0. {
        return 0.;
    }
    let r = y.abs().min(z.abs()) / scale;
    let n = 1. + r * r;
    let mut x = 1.;
    for _ in 0..5 {
        x = 0.5 * (x + n / x);
    }
    scale * x
}

fn kahan_add(angle: &mut f32, residual: &mut f32, increment: f32) {
    let delta = increment - *residual;
    let sum = *angle + delta;
    *residual = (sum - *angle) - delta;
    *angle = sum;
}

fn turn(a: f32) -> f32 {
    if a.abs() < TAU {
        return a;
    }
    large_turn(a)
}

#[cold]
#[inline(never)]
fn large_turn(a: f32) -> f32 {
    if !a.is_finite() {
        return f32::NAN;
    }
    const HIDDEN: u32 = 1 << 23;
    const DIVISOR: u32 = HIDDEN | (TAU.to_bits() & (HIDDEN - 1));
    let bits = a.abs().to_bits();
    let shift = (bits >> 23) - (TAU.to_bits() >> 23);
    let mut r = (HIDDEN | (bits & (HIDDEN - 1))) << (shift & 7);
    r %= DIVISOR;
    for i in 0..15 {
        if i < shift / 8 {
            r = (r << 8) % DIVISOR;
        }
    }
    (r as f32 * (1. / 2097152.)).copysign(a)
}

#[inline(always)]
fn derivee([r, t, _]: [f32; 3], [p, q, w]: [f32; 3]) -> Option<([f32; 3], [f32; 2])> {
    let trig = |a: f32| {
        let mut a = turn(a);
        if a.abs() > PI {
            a -= TAU.copysign(a);
        }
        let (c, s) = cos_sin(a.abs());
        (c, s.copysign(a))
    };
    let (cr, sr) = trig(r);
    let (ct, st) = trig(t);
    if ct.abs() < 1e-4 {
        return None;
    }
    let lacet = (sr * q + cr * w) / ct;
    Some(([p + st * lacet, cr * q - sr * w, lacet], [-st, sr * ct]))
}

struct Attitude {
    angles: [f32; 3],
    residual: [f32; 3],
    alpha: Option<f32>,
    tau: f32,
}

impl Attitude {
    fn new(angles: [f32; 3]) -> Option<Self> {
        Self::with_filter(angles, None, 2.)
    }

    fn with_filter(angles: [f32; 3], alpha: Option<f32>, tau: f32) -> Option<Self> {
        if !angles.iter().all(|v| v.is_finite())
            || alpha.is_some_and(|a| !(0.0..=1.).contains(&a))
            || !tau.is_finite()
            || tau <= 0.
        {
            return None;
        }
        Some(Self {
            angles,
            alpha,
            tau,
            residual: [0.; 3],
        })
    }

    fn angles(&self) -> [f32; 3] {
        self.angles
    }

    fn update(&mut self, gyro: [f32; 3], accel: [f32; 3], dt: f32) -> Option<[f32; 3]> {
        if dt <= 0. || !dt.is_finite() || !accel.iter().all(|v| v.is_finite()) {
            return None;
        }
        let gain = self.alpha.map_or_else(|| dt / (self.tau + dt), |a| 1. - a);
        self.propager(gyro, dt)?;
        let [x, y, z] = accel;
        const G: f32 = 9.81;
        let norm2 = x * x + y * y + z * z;
        let low = ((0.5 * G) * (0.5 * G)).next_down().next_down();
        if (low..=(1.5 * G) * (1.5 * G)).contains(&norm2) {
            let [r, t, _] = self.angles;
            self.corriger([
                gain * (atan2(y, z) - r),
                gain * (atan2(-x, hypot(y, z)) - t),
            ]);
        }
        Some(self.angles)
    }

    fn propager(&mut self, gyro: [f32; 3], dt: f32) -> Option<[f32; 2]> {
        let mut next = self.angles;
        let mut residual = self.residual;
        let (debut, _) = derivee(next, gyro)?;
        let (vitesse, haut) = derivee(
            core::array::from_fn(|i| next[i] + debut[i] * (dt * 0.5)),
            gyro,
        )?;
        for ((angle, error), rate) in next.iter_mut().zip(&mut residual).zip(vitesse) {
            kahan_add(angle, error, rate * dt);
        }
        if !next.iter().chain(&residual).all(|v| v.is_finite()) {
            return None;
        }
        if !(-PI..PI).contains(&next[2]) {
            next[2] = turn(next[2]);
            if next[2] >= PI {
                next[2] -= TAU;
            } else if next[2] < -PI {
                next[2] += TAU;
            }
        }
        self.residual = residual;
        self.angles = next;
        Some(haut)
    }

    fn corriger(&mut self, corrections: [f32; 2]) {
        for (i, c) in corrections.into_iter().enumerate() {
            kahan_add(&mut self.angles[i], &mut self.residual[i], c);
        }
    }
}

// --- Exact mirror of controle::observer::Observer ---

const G: f32 = 9.81;
const SPEED_0: f32 = 10.;
const TILT_0: f32 = 0.04;
const BIAS_0: f32 = 0.015;
const TILT_DRIFT: f32 = 0.002;
const BIAS_DRIFT: f32 = 0.0005;
const CALM: f32 = 0.1;
const GUST_TIME: f32 = 1.;
const WIND_CHANGE: f32 = 0.2;
const RISE: f32 = 0.1;
const FALL: f32 = 2.5;
const GAP2_0: f32 = 0.3;
const GAP2_MAX: f32 = 12.;
const DRAG_DOUBT: f32 = 0.4;
const DRAG_TRUST: f32 = 50.;
const WINDOW: f32 = 2.5;
const MEMORY: f32 = 200.;
const SETTLE: f32 = 0.5;
const DRAG_RANGE: [f32; 2] = [0.2, 4.];
const SMOOTH: f32 = 0.07;
const BIAS_MAX: f32 = 0.02;
const STILL: f32 = 0.04;
const REST: f32 = 0.5;
const TILT_REST: f32 = 0.005;
const BIAS_REST: f32 = 0.001;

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

struct Observer {
    attitude: Attitude,
    first: f32,
    drag: f32,
    delay: f32,
    slow: [f32; 2],
    push: [f32; 2],
    sums: [f32; 2],
    wait: f32,
    doubt: Doubt,
    gap: [f32; 2],
    gap2: f32,
    force: [f32; 2],
    bias: [f32; 2],
}

impl Observer {
    fn new(angles: [f32; 3], drag: f32) -> Option<Self> {
        if !(0.02..=1.).contains(&drag) {
            return None;
        }
        Some(Self {
            attitude: Attitude::new(angles)?,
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

    fn angles(&self) -> [f32; 3] {
        self.attitude.angles()
    }

    fn unbias(&self, [x, y, z]: [f32; 3]) -> [f32; 3] {
        [x - self.bias[0], y - self.bias[1], z]
    }

    fn update(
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
                *gap += part * (raw - *gap);
            }
        }
        let [x, y] = self.gap.map(|gap| gap * self.delay);
        let [roll, pitch] = [y * dt, -x * dt];
        self.attitude.corriger([on_tilt * roll, on_tilt * pitch]);
        let [b_roll, b_pitch] = self.bias;
        self.bias = [
            b_roll - on_bias * roll - on_bias2 * pitch,
            b_pitch - on_bias * pitch + on_bias2 * roll,
        ]
        .map(|b| b.clamp(-BIAS_MAX, BIAS_MAX));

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

// --- Exact mirror of controle::descent::Descent ---

const DESCENT_LONGEST: u32 = 10_000_000;
const DESCENT_KNOCK: u8 = 2;

#[derive(Default)]
struct Descent {
    elapsed: u32,
    sum: [f32; 3],
    first_z: f32,
    changed_z: bool,
    throttle: f32,
    supported: u32,
    rebound: u8,
    unload: bool,
    full_stick: bool,
}

impl Descent {
    fn step(&mut self, accel: [f32; 3], dt: u32, age: u32, base: f32) -> Option<f32> {
        if age == 0 {
            self.throttle = if self.full_stick { base * 0.15 } else { base };
        }
        if self.elapsed == 0 {
            self.first_z = accel[2];
            self.changed_z = false;
        }
        self.changed_z |= accel[2] != self.first_z;
        for (sum, a) in self.sum.iter_mut().zip(accel) {
            *sum += a * dt as f32;
        }
        self.elapsed += dt;
        if self.elapsed >= 50_000 {
            let [x, y, z] = self.sum.map(|v| v / self.elapsed as f32);
            let square = x * x + y * y + z * z;
            let near = 0.5 * (9.81 + square / 9.81);
            let force = 0.5 * (near + square / near);
            let window = self.elapsed;
            self.elapsed = 0;
            self.sum = [0.; 3];
            let before = self.throttle;
            if self.full_stick && age < 700_000 {
                self.throttle = base * 0.15;
            } else if !self.changed_z {
                self.throttle = base;
            } else if age >= 250_000 {
                let change = ((8.35 - force) * 0.018).clamp(-0.09, 0.06);
                self.throttle = (self.throttle + change).clamp(base, 0.65_f32.max(base));
            }
            let carried = self.rebound > 0 && force >= 9.81 - 0.5;
            if age >= 250_000 && (square > 20. * 20. || carried) {
                self.rebound = self.rebound.max(if carried { 10 } else { DESCENT_KNOCK });
            }
            self.unload = self.rebound > 0;
            if self.unload {
                self.rebound -= 1;
                self.throttle = if carried {
                    base
                } else {
                    self.throttle.min(before)
                };
            }
            if age >= 2_600_000 && (force - 9.81).abs() < 0.5 {
                self.supported += window;
                self.throttle = base * 0.4;
            } else {
                self.supported = 0;
            }
        }
        let landed = age >= 3_000_000 && self.supported >= 300_000;
        let throttle = if self.unload {
            self.throttle.min(base * 0.4)
        } else {
            self.throttle
        };
        (!landed && age < DESCENT_LONGEST).then_some(throttle)
    }
}

// --- Exact mirror of controle::battery::Battery ---

struct Battery {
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
    const fn disabled() -> Self {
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

    fn configure(&mut self, limits: BatteryLimits) -> Option<()> {
        if !limits.valid() {
            return None;
        }
        *self = Self {
            limits: Some(limits),
            ..Self::disabled()
        };
        Some(())
    }

    fn status(&self) -> BatteryStatus {
        BatteryStatus {
            level: self.level,
            fault: self.fault,
            voltage_v: self.filtered_v,
            throttle_cap: self.throttle_cap,
            arm_refused: self.arm_refused,
        }
    }

    fn can_arm_with(&self, voltage_v: Option<f32>) -> bool {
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

    fn step(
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
        use controle::battery::MISSING_US;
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
        use controle::battery::{
            FILTER_TAU_S, FROZEN_MOVE_US, FROZEN_THROTTLE_SPAN, FROZEN_US, LIMIT_HOLD_US,
            LIMIT_RATE_PER_S, MISSING_US, WARN_HOLD_US,
        };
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

// --- Exact mirror of controle::safety::Safety ---
#[derive(Clone, Copy, Debug, Default)]
pub struct SafetySnap {
    pub takeoff_confirmed: bool,
    pub healthy_us: u32,
    pub inverted_us: u32,
    pub spiral_us: u32,
    pub blocked_us: u32,
    pub diagonal_us: u32,
    pub corner_us: u32,
    pub spin_us: u32,
    pub runaway_us: [u32; 3],
    pub tumble_us: [u32; 3],
    pub flip_us: u32,
    pub accel_filt: [f32; 3],
    pub opp_min: [f32; 3],
    pub reason: Option<CutReason>,
}

// Wild takeoff, blocked drone, upside-down and crash detection.
//
// All thresholds and timings are simulation assumptions, never verified on a real board.
// Principle: cut fast on clear ground/takeoff faults and unambiguous crashes; when unsure
// in flight, do not cut (a false cut in the air makes the drone fall).


/// Why the safety monitor cut the motors.

// All constants below are simulation assumptions, checked across 400 and 8000 Hz campaigns.
/// Filter time constants (seconds) and their reciprocals to avoid division on the hot path.
const INV_TAU_ACCEL: f32 = 1.0 / 0.030;

/// Minimum armed throttle to activate takeoff runaway checks.
const TAKEOFF_THROTTLE: f32 = 0.12;
/// Healthy flight duration (us) before disabling the sensitive takeoff detector.
const HEALTHY_FLIGHT_US: u32 = 1_500_000;

/// Arming refusal threshold on filtered accel_z (m/s^2): clearly inverted, never triggers on 0.
const ARM_MIN_ACCEL_Z: f32 = -2.0;
/// Sustained inverted accel_z (m/s^2) and persistence (us) to cut while armed.
const INVERTED_ACCEL_Z: f32 = -3.5;
const INVERTED_HOLD_US: u32 = 80_000;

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
struct Safety {
    armed: bool,
    takeoff_confirmed: bool,
    accel_ready: bool,
    spiral_active: bool,
    opp_sign: [i8; 3],
    reason: Option<CutReason>,
    accel_filt: [f32; 3],
    healthy_us: u32,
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
            accel_ready: false,
            accel_filt: [0.; 3],
            opp_sign: [0; 3],
            opp_min: [0.; 3],
            spiral_active: false,
            spiral_min2: 0.,
            healthy_us: 0,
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
    fn reason(&self) -> Option<CutReason> {
        self.reason
    }

    #[cold]
    #[inline(never)]
    fn on_arm(&mut self, accel: [f32; 3], imu_valid: bool) {
        self.reason = None;
        if imu_valid && !self.accel_ready {
            self.accel_filt = accel;
            self.accel_ready = true;
        }
    }

    /// True if the accelerometer does not show the drone upside down on the ground.
    #[inline]
    fn can_arm(&self, accel: [f32; 3]) -> bool {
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
    fn idle(&mut self, accel: [f32; 3], imu_valid: bool, dt: f32) {
        self.armed = false;
        self.takeoff_confirmed = false;
        self.spiral_active = false;
        self.opp_sign = [0; 3];
        self.healthy_us = 0;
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
    fn step(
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
        // A clipped shock would persist in the inversion filter after the knock.
        if accel[2].abs() < ACCEL_RAIL {
            self.filter_accel(accel, dt);
        }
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
            if self.spin_us >= SPIN_HOLD_US && accel[2] >= ACCEL_RAIL {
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
            let yaw_ok =
                or2 < 0.35 && (target[2].abs() > 0.25 || (gyro[2].abs() < 0.10 && dz.abs() < 0.10));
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

// --- Exact mirror of controle::guard::Guard ---

#[derive(Clone, Copy)]
struct GuardInput {
    radio: Option<Request>,
    assist: Option<Request>,
    assist_requested: bool,
    gyro: [f32; 3],
    accel: [f32; 3],
}

fn req_fresh(r: &Request, timeout: i64) -> bool {
    (0..=timeout).contains(&r.age_us)
        && r.throttle.is_finite()
        && r.axes.iter().all(|v| v.is_finite())
}

fn req_bounded(mut r: Request, angle: f32, yaw: f32) -> Request {
    for (value, limit) in r.axes.iter_mut().zip([angle, angle, yaw]) {
        *value = value.clamp(-limit, limit);
    }
    r
}

impl GuardInput {
    fn radio_valide(&self) -> Option<Request> {
        self.radio
            .filter(|r| req_fresh(r, 500_000) && (0.0..=1.0).contains(&r.throttle))
    }
    fn valid_gyro(&self) -> bool {
        self.gyro.iter().all(|x| x.abs() <= 35.)
    }
    fn valid_imu(&self) -> bool {
        self.valid_gyro() && self.accel.iter().all(|x| x.abs() <= 160.)
    }
}

struct GuardDecision {
    mode: Mode,
    request: Option<Request>,
    assisted: bool,
}

#[derive(Default)]
struct Guard {
    mode: Mode,
    previous: Option<[f32; 3]>,
    repeats: u32,
    saturated_us: u16,
    perte_us: u32,
    descent: Option<Descent>,
    flown: bool,
    assist_throttle: f32,
    assist_same_us: u32,
    assist_frozen: bool,
}

impl Guard {
    fn idle(&self) -> bool {
        self.mode == Mode::Idle
    }

    #[cold]
    #[inline(never)]
    fn trip(&mut self) -> GuardDecision {
        self.keep_gyro(Mode::Stop)
    }

    fn inactive(&mut self, mode: Mode) -> GuardDecision {
        *self = Self {
            mode,
            descent: self.descent.as_ref().map(|_| Default::default()),
            ..Self::default()
        };
        GuardDecision {
            mode,
            request: None,
            assisted: false,
        }
    }

    fn keep_gyro(&mut self, mode: Mode) -> GuardDecision {
        let (previous, repeats) = (self.previous, self.repeats);
        let decision = self.inactive(mode);
        (self.previous, self.repeats) = (previous, repeats);
        decision
    }

    fn check_imu(&mut self, input: &mut GuardInput, dt: u32) -> bool {
        if input.accel.iter().all(|x| x.abs() < ACCEL_RAIL) {
            self.saturated_us = 0;
            return input.valid_gyro();
        }
        self.saturated_us = self.saturated_us.saturating_add(dt as u16);
        if self.saturated_us >= 50_000 || !input.accel.iter().all(|x| x.is_finite()) {
            return false;
        }
        if self.flown {
            input.accel = input.accel.map(|x| x.clamp(-157., 157.));
        }
        input.valid_imu()
    }

    #[inline(always)]
    fn at(
        &mut self,
        input: GuardInput,
        radio: Option<Request>,
        imu_valide: bool,
        level: bool,
        gaz_descente: f32,
        [dt_us, periode]: [u32; 2],
    ) -> GuardDecision {
        use Mode::*;
        if !imu_valide {
            return self.inactive(if self.mode == Idle { Idle } else { Stop });
        }
        self.repeats = if self.previous == Some(input.gyro) {
            self.repeats.saturating_add(dt_us)
        } else {
            periode
        };
        self.previous = Some(input.gyro);
        if radio.is_some_and(|r| !r.enabled) {
            return self.keep_gyro(Idle);
        }
        if matches!(self.mode, Cut | Stop) {
            return self.keep_gyro(self.mode);
        }
        let starting = self.mode == Idle;
        if starting && !(level && radio.is_some_and(|r| r.throttle <= LOW_THROTTLE)) {
            return self.keep_gyro(Idle);
        }
        if self.repeats >= 50_000 {
            return self.keep_gyro(if starting { Idle } else { Stop });
        }
        let Some(pilot) = radio else {
            if !self.flown {
                return self.keep_gyro(Cut);
            }
            if self.mode == Descent {
                self.perte_us = self.perte_us.saturating_add(dt_us);
            }
            let throttle = match &mut self.descent {
                Some(controller) => {
                    let Some(value) =
                        controller.step(input.accel, dt_us, self.perte_us, gaz_descente)
                    else {
                        return self.keep_gyro(Cut);
                    };
                    value
                }
                None if self.perte_us >= 3_000_000 => return self.keep_gyro(Cut),
                None => gaz_descente,
            };
            self.mode = Descent;
            return GuardDecision {
                mode: Descent,
                assisted: false,
                request: Some(Request {
                    age_us: 0,
                    enabled: true,
                    axes: [0.; 3],
                    throttle,
                }),
            };
        };
        if let Some(state) = &mut self.descent {
            if self.mode == Descent {
                *state = Default::default();
            }
            state.full_stick = pilot.throttle >= 0.95;
        }
        self.perte_us = 0;
        self.mode = Pilot;
        let raised = pilot.throttle > LOW_THROTTLE;
        self.flown |= raised;
        let [x, y, z] = pilot.axes;
        let neutral = x.abs() <= 0.04 && y.abs() <= 0.04 && z.abs() <= 0.08;
        if let Some(mut req) = input.assist.filter(|a| {
            input.assist_requested && raised && neutral && a.enabled && req_fresh(a, 200_000)
        }) {
            req.throttle = req.throttle.clamp(0.15, 0.75);
            if req.throttle != self.assist_throttle {
                self.assist_throttle = req.throttle;
                self.assist_same_us = 0;
                self.assist_frozen = false;
            } else {
                self.assist_same_us = self.assist_same_us.saturating_add(dt_us);
                self.assist_frozen |=
                    self.assist_same_us > FROZEN_ASSIST_US && req.throttle < pilot.throttle;
            }
            if !self.assist_frozen {
                return GuardDecision {
                    mode: Pilot,
                    request: Some(req_bounded(req, 0.25, 1.)),
                    assisted: true,
                };
            }
        }
        GuardDecision {
            mode: Pilot,
            request: Some(req_bounded(pilot, 0.65, 4.5)),
            assisted: false,
        }
    }
}

enum Restart {
    WaitOff(u64),
    WaitOn(u64),
}

#[cold]
#[inline(never)]
fn delayed_timing(us: u32, scale: f32) -> (f32, f32) {
    (us as f32 * 1e-6, scale / us as f32)
}

/// Complete flight wrapper around any `ControlLaw`, identical to `controle::Vol<F>`.
pub struct Shell<const F: u32, C: ControlLaw> {
    garde: Guard,
    gaz_descente: f32,
    filtre: GyroFilter,
    capteurs: Acquisition,
    bande: Option<[f32; 2]>,
    attitude: Observer,
    drag: f32,
    tilted: bool,
    law: C,
    prev_motors: [f32; 4],
    somme: [f32; 3],
    fenetre_us: u32,
    imu: Option<(u64, [f32; 3], [f32; 3])>,
    correction_us: Option<u64>,
    radio_precedente: Option<Request>,
    panne: bool,
    late_idle: Option<Restart>,
    battery: Battery,
    safety: Safety,
}

impl<const F: u32, C: ControlLaw> Shell<F, C> {
    const N: u32 = if F == 400 {
        1
    } else if F == 1000 {
        2
    } else {
        F / 400
    };

    pub fn initialiser(p: Profil, law: C) -> Option<Self> {
        if !matches!(F, 400 | 1000 | 2000 | 4000 | 8000)
            || !(0. < p.gaz_descente && p.gaz_descente < 1.)
            || p.bande
                .is_some_and(|[a, b]| !(0. < a && a < b && b < F as f32 * 0.5))
        {
            return None;
        }
        Some(Self {
            garde: Guard::default(),
            gaz_descente: p.gaz_descente,
            filtre: GyroFilter::at::<F>(p.frequence)?,
            capteurs: Acquisition::default(),
            bande: p.bande,
            attitude: Observer::new(p.angles, p.drag)?,
            drag: p.drag,
            tilted: !small_tilt(p.angles),
            law,
            prev_motors: [0.; 4],
            somme: [0.; 3],
            fenetre_us: 0,
            imu: None,
            correction_us: None,
            radio_precedente: None,
            panne: false,
            late_idle: None,
            battery: Battery::disabled(),
            safety: Safety::default(),
        })
    }

    pub fn with_soft_descent(mut self) -> Self {
        self.garde.descent = Some(Default::default());
        self
    }

    pub fn set_battery(&mut self, limits: BatteryLimits) -> Option<()> {
        self.battery.configure(limits)
    }

    pub fn battery(&self) -> BatteryStatus {
        self.battery.status()
    }

    pub fn cut_reason(&self) -> Option<CutReason> {
        self.safety.reason()
    }

    pub fn law(&self) -> &C {
        &self.law
    }

    pub fn safety_snap(&self) -> SafetySnap {
        SafetySnap {
            takeoff_confirmed: self.safety.takeoff_confirmed,
            healthy_us: self.safety.healthy_us,
            inverted_us: self.safety.inverted_us,
            spiral_us: self.safety.spiral_us,
            blocked_us: self.safety.blocked_us,
            diagonal_us: self.safety.diagonal_us,
            corner_us: self.safety.corner_us,
            spin_us: self.safety.spin_us,
            runaway_us: self.safety.runaway_us,
            tumble_us: self.safety.tumble_us,
            flip_us: self.safety.flip_us,
            accel_filt: self.safety.accel_filt,
            opp_min: self.safety.opp_min,
            reason: self.safety.reason,
        }
    }

    pub fn bias(&self) -> [f32; 2] {
        self.attitude.bias
    }

    pub fn law_mut(&mut self) -> &mut C {
        &mut self.law
    }

    pub fn pas(&mut self, m: Mesures, radio: Option<Request>, aide: Option<Request>) -> Sortie {
        self.pas_battery(m, radio, aide, None)
    }

    pub fn pas_battery(
        &mut self,
        m: Mesures,
        radio: Option<Request>,
        aide: Option<Request>,
        voltage_v: Option<f32>,
    ) -> Sortie {
        if !self.panne {
            if let Some(s) = self.avancer(m, radio, aide, voltage_v) {
                return s;
            }
            self.panne = true;
        }
        self.stopped()
    }

    fn stopped(&self) -> Sortie {
        Sortie {
            mode: Mode::Stop,
            assisted: false,
            regime_suivi: false,
            gyro: [0.; 3],
            angles: self.attitude.angles(),
            moteurs: [0.; 4],
        }
    }

    #[cold]
    #[inline(never)]
    fn missed_ticks(&mut self, mut left: u32) -> Option<u32> {
        let periode = 1_000_000 / F.max(1);
        let (_, mut gyro, _) = self.imu?;
        if !gyro.iter().all(|x| x.abs() <= 35.) {
            gyro = [0.; 3];
        }
        let mut filter = self.filtre.snapshot();
        let mut sums = self.somme;
        while left >= 2 * periode {
            let filtered = filter.filter::<F>(gyro)?;
            for (s, x) in sums.iter_mut().zip(filtered) {
                *s += x * periode as f32;
            }
            left -= periode;
        }
        self.filtre = filter;
        self.somme = sums;
        Some(left)
    }

    #[cold]
    #[inline(never)]
    fn at_rest(&mut self, gyro: [f32; 3], accel: [f32; 3]) -> Option<()> {
        let angles = self.attitude.angles();
        self.tilted |= !small_tilt(angles);
        let force: f32 = accel.iter().map(|a| a * a).sum();
        if self.tilted && gyro.iter().all(|g| g.abs() <= 0.05) && (91.0..=101.0).contains(&force) {
            let start = [0., 0., angles[2]];
            let mut gravity = Attitude::with_filter(start, Some(0.), 1.)?;
            let angles = gravity.update([0.; 3], accel, 1.)?;
            self.attitude = Observer::new(angles, self.drag)?;
            self.tilted = !small_tilt(angles);
        }
        Some(())
    }

    fn avancer(
        &mut self,
        m: Mesures,
        radio: Option<Request>,
        assist: Option<Request>,
        voltage_v: Option<f32>,
    ) -> Option<Sortie> {
        let periode = 1_000_000 / F.max(1) as u64;
        let ecart = match self.capteurs.precedent {
            Some(t) => m.temps_us.checked_sub(t)?,
            None => periode,
        };
        if ecart < periode || m.temps_us.checked_sub(m.imu_us)? > 2500 {
            return None;
        }
        self.capteurs.precedent = Some(m.temps_us);
        let same_bits =
            |a: [f32; 3], b: [f32; 3]| a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits());
        let mut imu_fresh = true;
        if let Some((date, g, a)) = self.imu {
            if m.imu_us < date {
                return None;
            }
            if m.imu_us == date {
                imu_fresh = false;
                if !same_bits(m.gyro, g) || !same_bits(m.accel, a) {
                    return None;
                }
            }
        }
        if ecart > periode + 2500 {
            if !self.garde.idle() {
                return None;
            }
            self.late_idle = Some(Restart::WaitOff(m.temps_us));
            self.somme = [0.; 3];
            self.fenetre_us = 0;
            self.radio_precedente = None;
        }
        let mut input = GuardInput {
            radio,
            assist,
            assist_requested: m.aide_demandee,
            gyro: m.gyro,
            accel: m.accel,
        };
        if let Some(restart) = self.late_idle.take() {
            let frame = input.radio_valide().filter(|_| input.valid_imu());
            let stamp = frame.and_then(|r| m.temps_us.checked_sub(r.age_us as u64));
            match (restart, frame, stamp) {
                (Restart::WaitOff(since), Some(r), Some(t)) if !r.enabled && t > since => {
                    self.late_idle = Some(Restart::WaitOn(t));
                }
                (Restart::WaitOn(off), Some(r), Some(t)) if !r.enabled && t >= off => {
                    self.late_idle = Some(Restart::WaitOn(t));
                }
                (Restart::WaitOn(off), Some(r), Some(t)) if r.enabled && t > off => {
                    if r.throttle > 0.05 {
                        self.late_idle = Some(Restart::WaitOff(m.temps_us));
                    }
                }
                _ => {
                    self.late_idle = Some(Restart::WaitOff(m.temps_us));
                    self.imu = Some((m.imu_us, m.gyro, m.accel));
                    return Some(self.stopped());
                }
            }
        }
        let dt_us = ecart as u32;
        let reste = if ecart >= 2 * periode {
            self.missed_ticks(dt_us)?
        } else {
            dt_us
        };
        self.imu = Some((m.imu_us, m.gyro, m.accel));
        let mut radio = input.radio_valide();
        if let Some(last) = &mut self.radio_precedente {
            last.age_us = last.age_us.saturating_add(ecart as i64);
            if let Some(r) = &mut radio {
                if r.age_us > last.age_us || (r.age_us == last.age_us && r.axes != last.axes) {
                    radio = None;
                } else if r.age_us == last.age_us {
                    r.throttle = last.throttle;
                    r.enabled &= last.enabled;
                }
            }
        }
        if let Some(r) = radio {
            self.radio_precedente = Some(r);
        }
        let valide = self.garde.check_imu(&mut input, dt_us);
        let was_idle = self.garde.idle();
        let level = !was_idle
            || (!self.tilted
                && small_tilt(self.attitude.angles())
                && self.safety.can_arm(m.accel)
                && self.battery.can_arm_with(voltage_v));
        let mut d = self.garde.at(
            input,
            radio,
            valide,
            level,
            self.gaz_descente,
            [dt_us, periode as u32],
        );
        if was_idle && d.request.is_some() {
            self.safety.on_arm(m.accel, valide);
        }
        let mut g = if valide { input.gyro } else { [0.; 3] };
        let regime_suivi = self.bande.is_some()
            && self
                .capteurs
                .filtrer::<F>(&mut g, m.temps_us, m.rpm, self.bande);
        let mut safety_window: Option<(u32, f32)> = None;
        if valide {
            g = self.filtre.filter::<F>(g)?;
            let remaining_us = reste;
            for (s, x) in self.somme.iter_mut().zip(g) {
                *s += x * remaining_us as f32;
            }
            self.fenetre_us += dt_us;
            let window = Self::N * periode as u32;
            if self.fenetre_us >= window {
                let (dt, weight) = if self.fenetre_us == window {
                    (window as f32 * 1e-6, 1. / window as f32)
                } else {
                    delayed_timing(self.fenetre_us, 1.)
                };
                let fresh = self.correction_us != Some(m.imu_us);
                self.correction_us = Some(m.imu_us);
                let rates = self.somme.map(|x| x * weight);
                let rest = d.mode == Mode::Idle;
                let updated = self
                    .attitude
                    .update(rates, fresh.then_some(input.accel), dt, rest);
                if d.request.is_none() {
                    self.tilted |= updated.is_none();
                    self.at_rest(rates, input.accel)?;
                } else {
                    updated?;
                }
                safety_window = Some((self.fenetre_us, dt));
                self.fenetre_us = 0;
                self.somme = [0.; 3];
            }
        } else {
            self.fenetre_us = 0;
            self.somme = [0.; 3];
        }
        let angles = self.attitude.angles();
        g = self.attitude.unbias(g);
        let moteurs = if let Some(r) = d.request {
            let (dt, hz) = if dt_us == periode as u32 {
                (periode as f32 * 1e-6, F as f32)
            } else {
                delayed_timing(dt_us, 1e6)
            };
            let throttle = self.battery.step(voltage_v, dt_us, dt, false, r.throttle);
            let law_in = LawInput {
                target: r.axes,
                angles,
                raw_gyro: if valide { input.gyro } else { [0.; 3] },
                filt_gyro: g,
                bias: self.attitude.bias,
                rpm: m.rpm.map(|(_, rpm)| rpm),
                throttle,
                dt_us,
                dt,
                hz,
                imu_fresh: valide && imu_fresh,
                prev_motors: self.prev_motors,
                takeoff_confirmed: self.safety.takeoff_confirmed,
            };
            let out = self.law.step(&law_in)?;
            if let Some((w_us, w_dt)) = safety_window {
                if self
                    .safety
                    .step(r.axes, angles, g, input.accel, out, throttle, w_us, w_dt)
                    .is_some()
                {
                    d = self.garde.trip();
                    self.law.reset();
                    [0.; 4]
                } else {
                    out
                }
            } else {
                out
            }
        } else {
            let dt = if dt_us == periode as u32 {
                periode as f32 * 1e-6
            } else {
                dt_us as f32 * 1e-6
            };
            self.battery
                .step(voltage_v, dt_us, dt, d.mode == Mode::Idle, 0.);
            self.safety.idle(input.accel, valide, dt);
            self.law.reset();
            [0.; 4]
        };
        self.prev_motors = moteurs;
        Some(Sortie {
            moteurs,
            angles,
            gyro: g,
            mode: d.mode,
            assisted: d.assisted,
            regime_suivi,
        })
    }
}
