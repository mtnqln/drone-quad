//! Fixed-point integer controller proof for Round 3 winning gains.
//!
//! 1. Derives and verifies exact overflow-free `i32` integer formulas matching
//!    `software/fixed/src/control.rs` units (millionths, `dt` in µs `125..=5000`,
//!    `|target[0..2]| <= 650_000`, `|target[2]| <= 4_500_000`, `|tilt| <= 128_000_000`,
//!    `|gyro| <= 127_020_000`, `|e| <= 133_000_000`, `|integral| <= 200_000`, `|d| <= 65_000`).
//! 2. Verifies against exact `i64` rational math across worst-case boundaries and
//!    1,000,000 random tuples per drone (2,000,000 total) with checked `i32`/`u32` ops.
//! 3. Runs 90 `crossfire.rs`-style flights on `petit-drone` (seed 210, 300/400/500 g,
//!    calm/gust/radio-loss/invalid-accel/frozen-gyro across 1/2/4/8 kHz slow-bus,
//!    2 kHz split-accel, and 2 kHz fast-bus) comparing the integer `Controller` against
//!    `f32` `Vol::with_gains`.
//! 4. Runs contest 2 kHz flights (`Gust` + `Step` + `DescentReal`, 24 flights/group on
//!    both `grand-drone` and `petit-drone`, seed `FIXED_BASE = 0xF100_0000`) comparing
//!    `Present` (`CascadeGains::PRESENT`), `PresentTuned` (`f32`), and `FixedInt` (`i32`).
//!
//! Run:
//!   cargo run --offline --release -j 2 --package contest --example fixed_proof

use contest::{
    fleets::{FlightSpec, Group},
    present::{CascadeGains, TunedCascadeLaw},
    shell::{ControlLaw, LawInput, Shell},
    sim::{run_fleet, ControllerKind, FlightResult},
    stats::{composite_score_point_real, DroneGroupResults},
};
use controle::{guard, Gains as VolGains, Mesures as VolMesures, Profil, Vol};
use simu::{
    boucle::{simuler, Essai},
    capteurs::{Injecteur, Panne, TypePanne::*},
    controleur::{
        bande_regime, Consigne, Controleur, Mesures as SimMesures, Mode as SimMode, Sortie,
    },
    effects::Gusts,
    modele::Etat,
    params::ParamsDrone,
    params_generes::{GRAND_DRONE, GRAVITE_M_S2, PETIT_DRONE},
    pilote::Pilote,
};
use std::sync::{
    atomic::{AtomicU32, AtomicU64, Ordering},
    Arc,
};

const FIXED_BASE: u64 = 0xF100_0000;

/// Exact rational representation of cascade PID gains matching `fixed/src/control.rs`.
#[derive(Clone, Copy, Debug)]
struct FixedGains {
    name: &'static str,
    angle_num: i32,
    angle_den: i32,
    kp_num: i32,
    kp_den: i32,
    ki_num: i32,
    ki_den: i32,
    kd_us: i32,
    max_diff: i32,
    yaw_kp_num: i32,
    yaw_kp_den: i32,
    yaw_ki_num: i32,
    yaw_ki_den: i32,
    f32_gains: CascadeGains,
}

impl FixedGains {
    const DEFAULT: Self = Self {
        name: "default (control.rs)",
        angle_num: 9,
        angle_den: 2,
        kp_num: 3,
        kp_den: 25,
        ki_num: 1,
        ki_den: 25,
        kd_us: 3000,
        max_diff: 108_334,
        yaw_kp_num: 1,
        yaw_kp_den: 4,
        yaw_ki_num: 1,
        yaw_ki_den: 20,
        f32_gains: CascadeGains::PRESENT,
    };

    /// `grand-drone`: `3.45, 0.16, 0.28, 0.0019, 0.72, 0.35`.
    const GRAND_DRONE: Self = Self {
        name: "grand-drone",
        angle_num: 69,
        angle_den: 20,
        kp_num: 4,
        kp_den: 25,
        ki_num: 7,
        ki_den: 25,
        kd_us: 1900,
        max_diff: 171_053, // ceil(65_000 * 5000 / 1900)
        yaw_kp_num: 18,
        yaw_kp_den: 25,
        yaw_ki_num: 7,
        yaw_ki_den: 20,
        f32_gains: CascadeGains {
            angle_kp: 3.45,
            kp: 0.16,
            ki: 0.28,
            kd: 0.0019,
            yaw_kp: 0.72,
            yaw_ki: 0.35,
            d_clamp: 0.065,
        },
    };

    /// `petit-drone`: `3.05, 0.16, 0.28, 0.0016, 0.85, 0.35`.
    const PETIT_DRONE: Self = Self {
        name: "petit-drone",
        angle_num: 61,
        angle_den: 20,
        kp_num: 4,
        kp_den: 25,
        ki_num: 7,
        ki_den: 25,
        kd_us: 1600,
        max_diff: 203_125, // ceil(65_000 * 5000 / 1600)
        yaw_kp_num: 17,
        yaw_kp_den: 20,
        yaw_ki_num: 7,
        yaw_ki_den: 20,
        f32_gains: CascadeGains {
            angle_kp: 3.05,
            kp: 0.16,
            ki: 0.28,
            kd: 0.0016,
            yaw_kp: 0.85,
            yaw_ki: 0.35,
            d_clamp: 0.065,
        },
    };

    fn for_drone(p: &ParamsDrone) -> Self {
        if p.nom == "grand-drone" {
            Self::GRAND_DRONE
        } else {
            Self::PETIT_DRONE
        }
    }

    fn vol_gains(self) -> VolGains {
        let g = self.f32_gains;
        VolGains {
            angle_kp: g.angle_kp,
            kp: g.kp,
            ki: g.ki,
            kd: g.kd,
            yaw_kp: g.yaw_kp,
            yaw_ki: g.yaw_ki,
        }
    }

    fn max_rp_effort(self) -> i32 {
        let p_max = (133_000_000_i64 * i64::from(self.kp_num) / i64::from(self.kp_den)) as i32;
        let i_max = (200_000_i64 * i64::from(self.ki_num) / i64::from(self.ki_den)) as i32;
        p_max + i_max + 65_000
    }

    fn max_yaw_effort(self) -> i32 {
        let p_max =
            (133_000_000_i64 * i64::from(self.yaw_kp_num) / i64::from(self.yaw_kp_den)) as i32;
        let i_max = (200_000_i64 * i64::from(self.yaw_ki_num) / i64::from(self.yaw_ki_den)) as i32;
        p_max + i_max
    }
}

/// Exact `i32` split multiply-divide matching `(i64::from(x) * num / den) as i32`.
/// Works because Rust integer division truncates toward zero so `q = x / den` and
/// `r = x % den` share the sign of `x` (or are zero).
#[inline(always)]
fn mul_div_i32(x: i32, num: i32, den: i32) -> i32 {
    (x / den) * num + (x % den) * num / den
}

/// Checked variant that panics on any `i32` overflow and tracks the largest intermediate magnitude.
fn mul_div_checked(x: i32, num: i32, den: i32, peak: &mut i32) -> i32 {
    let q = x.checked_div(den).expect("div overflow");
    let qn = q.checked_mul(num).expect("q*num overflow");
    let r = x.checked_rem(den).expect("rem overflow");
    let rn = r.checked_mul(num).expect("r*num overflow");
    let rnd = rn.checked_div(den).expect("rn/den overflow");
    let sum = qn.checked_add(rnd).expect("sum overflow");
    for v in [q, qn, r, rn, rnd, sum] {
        let a = v.checked_abs().expect("abs overflow");
        if a > *peak {
            *peak = a;
        }
    }
    sum
}

/// Mirror of `software/fixed/src/control.rs::integrate` (`dt` in `125..=5000`, `|e| <= 133e6`).
#[inline(always)]
fn integrate(e: i32, dt: u32) -> i32 {
    if dt == 500 {
        return e / 2000;
    }
    if dt == 250 {
        return e / 4000;
    }
    let us = dt as i32;
    ((e / 1000) * us + (e % 1000) * us / 1000) / 1000
}

fn integrate_checked(e: i32, dt: u32, peak: &mut i32) -> i32 {
    if dt == 500 {
        let v = e.checked_div(2000).expect("div 2000");
        *peak = (*peak).max(v.abs());
        return v;
    }
    if dt == 250 {
        let v = e.checked_div(4000).expect("div 4000");
        *peak = (*peak).max(v.abs());
        return v;
    }
    let us = dt as i32;
    let q = e.checked_div(1000).expect("e/1000");
    let qus = q.checked_mul(us).expect("q*us");
    let r = e.checked_rem(1000).expect("e%1000");
    let rus = r.checked_mul(us).expect("r*us");
    let rusd = rus.checked_div(1000).expect("r*us/1000");
    let sum = qus.checked_add(rusd).expect("sum");
    let out = sum.checked_div(1000).expect("sum/1000");
    for v in [q, qus, r, rus, rusd, sum, out] {
        *peak = (*peak).max(v.abs());
    }
    out
}

#[inline(always)]
fn derivative(g: FixedGains, diff: i32, dt: u32) -> i32 {
    (diff.clamp(-g.max_diff, g.max_diff) * g.kd_us / dt.max(1) as i32).clamp(-65_000, 65_000)
}

fn derivative_checked(g: FixedGains, diff: i32, dt: u32, peak: &mut i32) -> i32 {
    let c = diff.clamp(-g.max_diff, g.max_diff);
    let prod = c.checked_mul(g.kd_us).expect("diff*kd_us overflow");
    let q = prod
        .checked_div(dt.max(1) as i32)
        .expect("derivative div overflow");
    *peak = (*peak).max(prod.abs()).max(q.abs());
    q.clamp(-65_000, 65_000)
}

/// Mirror of `software/fixed/src/control.rs::scale` (base-64 long division).
#[inline(always)]
fn scale(x: i32, cap: i32, span: i32) -> i32 {
    let n = u64::from(x.unsigned_abs()) * cap as u64;
    let d = (span as u32).max(1);
    let hi = (n >> 12) as u32;
    let mid = (hi % d) * 64 + ((n as u32 >> 6) & 63);
    let lo = (mid % d) * 64 + (n as u32 & 63);
    x.signum() * ((hi / d) * 4096 + (mid / d) * 64 + lo / d) as i32
}

fn scale_checked(x: i32, cap: i32, span: i32, peak_u32: &mut u32) -> i32 {
    let n = u64::from(x.unsigned_abs()) * cap as u64;
    let d = (span as u32).max(1);
    let hi64 = n >> 12;
    assert!(hi64 <= u64::from(u32::MAX), "scale hi overflow u32: {hi64}");
    let hi = hi64 as u32;
    let mid = (hi % d)
        .checked_mul(64)
        .and_then(|v| v.checked_add((n as u32 >> 6) & 63))
        .expect("scale mid overflow u32");
    let lo = (mid % d)
        .checked_mul(64)
        .and_then(|v| v.checked_add(n as u32 & 63))
        .expect("scale lo overflow u32");
    let q = (hi / d)
        .checked_mul(4096)
        .and_then(|v| v.checked_add((mid / d).checked_mul(64)?))
        .and_then(|v| v.checked_add(lo / d))
        .expect("scale q overflow u32");
    *peak_u32 = (*peak_u32).max(hi).max(mid).max(lo).max(q);
    x.signum() * i32::try_from(q).expect("scale q overflow i32")
}

#[inline(always)]
fn rates_fixed(g: FixedGains, target: [i32; 3], tilt: [i32; 3]) -> [i32; 3] {
    let axis = |i: usize| {
        mul_div_i32(target[i] - tilt[i], g.angle_num, g.angle_den).clamp(-4_000_000, 4_000_000)
    };
    [axis(0), axis(1), target[2]]
}

fn mix(t: i32, [mut x, mut y, z]: [i32; 3]) -> ([i32; 3], [u16; 4], bool) {
    let span = x.abs() + y.abs();
    let cap = t.max(150_000).max((t + span) / 2).min(500_000);
    if span > cap {
        x = scale(x, cap, span);
        y = y.signum() * (cap - x.abs());
    }
    let width = span.min(cap);
    let mid = t.clamp(width, 1_000_000 - width);
    let [a, b, c, d] = [mid - x + y, mid - x - y, mid + x + y, mid + x - y];
    let room = if z >= 0 {
        (1_000_000 - a.max(d)).min(b.min(c))
    } else {
        a.min(d).min(1_000_000 - b.max(c))
    };
    let room = room.max(0);
    let yaw = z.clamp(-room, room);
    let limited = span > cap || mid != t || t == width || t == 1_000_000 - width || z.abs() >= room;
    (
        [x, y, yaw],
        [a + yaw, b - yaw, c - yaw, d + yaw].map(|m| ((m + 250) / 500) as u16),
        limited,
    )
}

/// Mirror of `software/fixed/src/control.rs::Controller`, parameterized by `FixedGains`.
#[derive(Clone, Copy)]
struct FixedController {
    gains: FixedGains,
    integral: [i32; 3],
    previous: Option<[i32; 3]>,
}

impl FixedController {
    fn new(gains: FixedGains) -> Self {
        Self {
            gains,
            integral: [0; 3],
            previous: None,
        }
    }

    fn reset(&mut self) {
        self.integral = [0; 3];
        self.previous = None;
    }

    fn step(&mut self, rates: [i32; 3], gyro: [i32; 3], throttle: i32, dt: u32) -> [u16; 4] {
        let g = self.gains;
        let mut next = [0; 3];
        let effort = std::array::from_fn(|i| {
            let e = rates[i] - gyro[i];
            if throttle >= 80_000 {
                next[i] = (self.integral[i] + integrate(e, dt)).clamp(-200_000, 200_000);
            }
            if i == 2 {
                mul_div_i32(e, g.yaw_kp_num, g.yaw_kp_den)
                    + mul_div_i32(next[i], g.yaw_ki_num, g.yaw_ki_den)
            } else {
                let diff = self.previous.map_or(0, |p| gyro[i] - p[i]);
                let d = derivative(g, diff, dt);
                mul_div_i32(e, g.kp_num, g.kp_den) + mul_div_i32(next[i], g.ki_num, g.ki_den) - d
            }
        });
        self.previous = Some(gyro);
        let (_, motors, limited) = mix(throttle, effort);
        for (old, new) in self.integral.iter_mut().zip(next) {
            if !limited || new.abs() < old.abs() {
                *old = new;
            } else if old.signum() != new.signum() {
                *old = 0;
            }
        }
        motors
    }
}

/// Convert `f32` value to millionths (`i32`), matching `fixed` units.
#[inline(always)]
fn to_urad(x: f32) -> i32 {
    (x * 1_000_000.0).round() as i32
}

/// `ControlLaw` wrapper around `FixedController` running inside `Shell<F, FixedLaw>`.
struct FixedLaw {
    ctrl: FixedController,
}

impl FixedLaw {
    fn new(gains: FixedGains) -> Self {
        Self {
            ctrl: FixedController::new(gains),
        }
    }
}

impl ControlLaw for FixedLaw {
    fn reset(&mut self) {
        self.ctrl.reset();
    }

    fn step(&mut self, inp: &LawInput) -> Option<[f32; 4]> {
        let target = inp.target.map(to_urad);
        let tilt = inp.angles.map(to_urad);
        let gyro = inp.filt_gyro.map(to_urad);
        let throttle = to_urad(inp.throttle);
        let rates = rates_fixed(self.ctrl.gains, target, tilt);
        let motors = self.ctrl.step(rates, gyro, throttle, inp.dt_us);
        Some(motors.map(|m| f32::from(m) / 2000.0))
    }
}

/// Shadow wrapper running `TunedCascadeLaw` (`f32`) AND `FixedController` (`i32`)
/// on the exact same `LawInput` stream to measure pure fixed-point quantization diff.
struct LockstepLaw {
    f32_law: TunedCascadeLaw,
    i32_ctrl: FixedController,
    max_motor_diff_counts: Arc<AtomicU32>,
    steps: Arc<AtomicU64>,
}

impl LockstepLaw {
    fn new(gains: FixedGains, max_diff: Arc<AtomicU32>, steps: Arc<AtomicU64>) -> Self {
        Self {
            f32_law: TunedCascadeLaw::new(gains.f32_gains),
            i32_ctrl: FixedController::new(gains),
            max_motor_diff_counts: max_diff,
            steps,
        }
    }
}

impl ControlLaw for LockstepLaw {
    fn reset(&mut self) {
        self.f32_law.reset();
        self.i32_ctrl.reset();
    }

    fn step(&mut self, inp: &LawInput) -> Option<[f32; 4]> {
        let f_out = self.f32_law.step(inp)?;
        let target = inp.target.map(to_urad);
        let tilt = inp.angles.map(to_urad);
        let gyro = inp.filt_gyro.map(to_urad);
        let throttle = to_urad(inp.throttle);
        let rates = rates_fixed(self.i32_ctrl.gains, target, tilt);
        let i_out = self.i32_ctrl.step(rates, gyro, throttle, inp.dt_us);
        let mut local_max = 0u32;
        for k in 0..4 {
            let fc = (f_out[k] * 2000.0).round() as i32;
            let ic = i32::from(i_out[k]);
            local_max = local_max.max((fc - ic).unsigned_abs());
        }
        self.max_motor_diff_counts
            .fetch_max(local_max, Ordering::Relaxed);
        self.steps.fetch_add(1, Ordering::Relaxed);
        Some(f_out)
    }
}

// =========================================================================
// Part 1: Exact i32 arithmetic proof vs i64 rational math
// =========================================================================

fn xorshift32(state: &mut u32) -> u32 {
    let mut s = *state;
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    *state = s;
    s
}

fn rand_range(state: &mut u32, lo: i32, hi: i32) -> i32 {
    let span = ((i64::from(hi) - i64::from(lo)) as u64) + 1;
    let r = (u64::from(xorshift32(state)) % span) as i64;
    (i64::from(lo) + r) as i32
}

fn verify_arithmetic_for(g: FixedGains, seed: u32) {
    println!("--- {} ---", g.name);
    // 1. Prove max_diff is minimal and saturates at dt = 5000 us without overflowing i32.
    let below = i64::from(g.max_diff - 1) * i64::from(g.kd_us) / 5000;
    let at = i64::from(g.max_diff) * i64::from(g.kd_us) / 5000;
    let prod = i64::from(g.max_diff) * i64::from(g.kd_us);
    assert!(below < 65_000, "max_diff not minimal: below={below}");
    assert!(at >= 65_000, "max_diff too small: at={at}");
    assert!(prod <= i64::from(i32::MAX), "max_diff*kd_us overflows i32");
    println!(
        "  max_diff = {} (below: {} < 65000, at: {} >= 65000, max_diff*kd_us = {} <= i32::MAX)",
        g.max_diff, below, at, prod
    );
    println!(
        "  direct overflow check: |128_650_000 * {}| = {} ({}), |133_000_000 * {}| = {} ({}), |133_000_000 * {}| = {} ({})",
        g.angle_num,
        128_650_000_i64 * i64::from(g.angle_num),
        if 128_650_000_i64 * i64::from(g.angle_num) > i64::from(i32::MAX) { "OVERFLOWS i32" } else { "fits" },
        g.kp_num,
        133_000_000_i64 * i64::from(g.kp_num),
        if 133_000_000_i64 * i64::from(g.kp_num) > i64::from(i32::MAX) { "OVERFLOWS i32" } else { "fits" },
        g.yaw_kp_num,
        133_000_000_i64 * i64::from(g.yaw_kp_num),
        if 133_000_000_i64 * i64::from(g.yaw_kp_num) > i64::from(i32::MAX) { "OVERFLOWS i32" } else { "fits" },
    );

    let max_rp = g.max_rp_effort();
    let max_yaw = g.max_yaw_effort();
    let max_span = max_rp.checked_mul(2).expect("max_span fits i32");
    let max_t_plus_span = 1_000_000_i32
        .checked_add(max_span)
        .expect("t + span fits i32");
    println!(
        "  effort bounds: |rp| <= {max_rp}, span <= {max_span}, t+span <= {max_t_plus_span}, |yaw| <= {max_yaw}"
    );

    let mut peak_angle = 0i32;
    let mut peak_rp_p = 0i32;
    let mut peak_rp_i = 0i32;
    let mut peak_yaw_p = 0i32;
    let mut peak_yaw_i = 0i32;
    let mut peak_int = 0i32;
    let mut peak_deriv = 0i32;
    let mut peak_scale_u32 = 0u32;

    let mut check = |a: i32, e: i32, integ: i32, diff: i32, dt: u32, x: i32, y: i32, cap: i32| {
        // Angle outer loop: |target - tilt| <= 128_650_000
        let ang = mul_div_checked(a, g.angle_num, g.angle_den, &mut peak_angle);
        let ang_w = (i64::from(a) * i64::from(g.angle_num) / i64::from(g.angle_den)) as i32;
        assert_eq!(ang, ang_w, "angle mismatch a={a}");

        // Roll/pitch P
        let rpp = mul_div_checked(e, g.kp_num, g.kp_den, &mut peak_rp_p);
        let rpp_w = (i64::from(e) * i64::from(g.kp_num) / i64::from(g.kp_den)) as i32;
        assert_eq!(rpp, rpp_w, "rp_p mismatch e={e}");

        // Roll/pitch I
        let rpi = mul_div_checked(integ, g.ki_num, g.ki_den, &mut peak_rp_i);
        let rpi_w = (i64::from(integ) * i64::from(g.ki_num) / i64::from(g.ki_den)) as i32;
        assert_eq!(rpi, rpi_w, "rp_i mismatch integ={integ}");

        // Yaw P
        let yp = mul_div_checked(e, g.yaw_kp_num, g.yaw_kp_den, &mut peak_yaw_p);
        let yp_w = (i64::from(e) * i64::from(g.yaw_kp_num) / i64::from(g.yaw_kp_den)) as i32;
        assert_eq!(yp, yp_w, "yaw_p mismatch e={e}");

        // Yaw I
        let yi = mul_div_checked(integ, g.yaw_ki_num, g.yaw_ki_den, &mut peak_yaw_i);
        let yi_w = (i64::from(integ) * i64::from(g.yaw_ki_num) / i64::from(g.yaw_ki_den)) as i32;
        assert_eq!(yi, yi_w, "yaw_i mismatch integ={integ}");

        // Integral increment
        let inc = integrate_checked(e, dt, &mut peak_int);
        let inc_w = (i64::from(e) * i64::from(dt) / 1_000_000) as i32;
        assert_eq!(inc, inc_w, "integrate mismatch e={e} dt={dt}");

        // Derivative
        let d = derivative_checked(g, diff, dt, &mut peak_deriv);
        let d_w = (i64::from(diff) * i64::from(g.kd_us) / i64::from(dt.max(1)))
            .clamp(-65_000, 65_000) as i32;
        assert_eq!(d, d_w, "derivative mismatch diff={diff} dt={dt}");

        // Mixer scale
        let span = x.abs() + y;
        if span > cap {
            let s = scale_checked(x, cap, span, &mut peak_scale_u32);
            let s_w = (i64::from(x) * i64::from(cap) / i64::from(span)) as i32;
            assert_eq!(s, s_w, "scale mismatch x={x} cap={cap} span={span}");
        }
    };

    // 2. Exhaustive worst-case boundary values.
    let a_vals = [
        -128_650_000,
        -128_000_000,
        -1_311_476,
        -1_311_475,
        -1_159_421,
        -1_159_420,
        -20,
        -19,
        -1,
        0,
        1,
        19,
        20,
        1_159_420,
        1_159_421,
        1_311_475,
        1_311_476,
        128_000_000,
        128_650_000,
    ];
    let e_vals = [
        -133_000_000,
        -131_520_000,
        -25,
        -24,
        -20,
        -19,
        -1,
        0,
        1,
        19,
        20,
        24,
        25,
        131_520_000,
        133_000_000,
    ];
    let i_vals = [
        -200_000, -199_999, -25, -20, -1, 0, 1, 20, 25, 199_999, 200_000,
    ];
    let diff_vals = [
        i32::MIN,
        -g.max_diff - 1,
        -g.max_diff,
        -g.max_diff + 1,
        -1,
        0,
        1,
        g.max_diff - 1,
        g.max_diff,
        g.max_diff + 1,
        i32::MAX,
    ];
    let dt_vals = [125u32, 250, 500, 1000, 2000, 2500, 4999, 5000];
    let x_vals = [
        -max_rp,
        -max_rp + 1,
        -500_001,
        -1,
        0,
        1,
        500_001,
        max_rp - 1,
        max_rp,
    ];
    let y_vals = [0, 500_000, max_rp];
    let cap_vals = [150_000, 325_000, 500_000];

    for &dt in &dt_vals {
        for &a in &a_vals {
            check(
                a,
                133_000_000,
                200_000,
                g.max_diff,
                dt,
                max_rp,
                max_rp,
                500_000,
            );
        }
        for &e in &e_vals {
            check(
                -128_650_000,
                e,
                -200_000,
                -g.max_diff,
                dt,
                -max_rp,
                max_rp,
                500_000,
            );
        }
        for &integ in &i_vals {
            check(128_650_000, -133_000_000, integ, 0, dt, max_rp, 0, 500_000);
        }
        for &diff in &diff_vals {
            check(0, 0, 0, diff, dt, 0, 0, 150_000);
        }
        for &x in &x_vals {
            for &y in &y_vals {
                for &cap in &cap_vals {
                    check(0, 0, 0, 0, dt, x, y, cap);
                }
            }
        }
    }

    // 3. 1,000,000 random tuples.
    let mut rng = seed;
    for _ in 0..1_000_000 {
        let a = rand_range(&mut rng, -128_650_000, 128_650_000);
        let e = rand_range(&mut rng, -133_000_000, 133_000_000);
        let integ = rand_range(&mut rng, -200_000, 200_000);
        let diff = if (xorshift32(&mut rng) & 15) == 0 {
            rand_range(&mut rng, -1_000_000, 1_000_000)
        } else {
            rand_range(&mut rng, -g.max_diff - 10, g.max_diff + 10)
        };
        let dt = rand_range(&mut rng, 125, 5000) as u32;
        let x = rand_range(&mut rng, -max_rp, max_rp);
        let y = rand_range(&mut rng, 0, max_rp);
        let cap = rand_range(&mut rng, 150_000, 500_000);
        check(a, e, integ, diff, dt, x, y, cap);
    }

    // Also verify direct e*kp fits when kp_num=4 (grand & petit).
    assert!(133_000_000_i64 * i64::from(g.kp_num) <= i64::from(i32::MAX));
    assert!(200_000_i64 * i64::from(g.ki_num) <= i64::from(i32::MAX));
    assert!(200_000_i64 * i64::from(g.yaw_ki_num) <= i64::from(i32::MAX));

    println!(
        "  peaks (i32 max=2147483647, u32 max=4294967295): angle={peak_angle}, rp_p={peak_rp_p}, rp_i={peak_rp_i}, yaw_p={peak_yaw_p}, yaw_i={peak_yaw_i}, int={peak_int}, deriv={peak_deriv}, scale_u32={peak_scale_u32}"
    );
    println!(
        "  OK: boundaries + 1,000,000 random tuples match exact i64 bit-for-bit, 0 overflows."
    );
}

// =========================================================================
// Part 2: 90 crossfire-style flights on petit-drone (seed 210)
// =========================================================================

struct VolCtrl<const F: u32> {
    vol: Vol<F>,
    accel_hold_us: Option<u64>,
    held_accel: Option<[f64; 3]>,
}

impl<const F: u32> VolCtrl<F> {
    fn new(drone: &ParamsDrone, gains: VolGains, split: bool) -> Self {
        let profil = Profil {
            gaz_descente: (drone.commande_equilibre() * 0.744) as f32,
            angles: [0.0; 3],
            drag: (drone.trainee_lineaire_n_s_m / drone.masse_totale_kg) as f32,
            frequence: drone.filtre_coupe_bande_hz as f32,
            bande: None,
        };
        let vol = Vol::initialiser(profil)
            .and_then(|v| v.with_gains(gains))
            .expect("Vol init")
            .with_soft_descent();
        Self {
            vol,
            accel_hold_us: split.then_some(2000),
            held_accel: None,
        }
    }
}

impl<const F: u32> Controleur for VolCtrl<F> {
    fn pas(&mut self, m: &SimMesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let mut accel = m.accel;
        if let Some(period) = self.accel_hold_us {
            if m.temps_us.is_multiple_of(period) || self.held_accel.is_none() {
                self.held_accel = Some(m.accel);
            }
            accel = self.held_accel.unwrap();
        }
        let req = |c: Consigne| guard::Request {
            age_us: c.age_us,
            enabled: c.active,
            axes: c.axes.map(|x| x as f32),
            throttle: c.gaz as f32,
        };
        let s = self.vol.pas(
            VolMesures {
                temps_us: m.temps_us,
                imu_us: m.imu_us,
                gyro: m.gyro.map(|x| x as f32),
                accel: accel.map(|x| x as f32),
                rpm: None,
                aide_demandee: false,
            },
            radio.map(req),
            aide.map(req),
        );
        Sortie {
            moteurs: s.moteurs.map(f64::from),
            angles: s.angles.map(f64::from),
            mode: match s.mode {
                guard::Mode::Idle => SimMode::Repos,
                guard::Mode::Pilot => SimMode::Pilote,
                guard::Mode::Descent => SimMode::Descente,
                guard::Mode::Cut => SimMode::Coupure,
                guard::Mode::Stop => SimMode::Arret,
            },
            aide_suivie: s.assisted,
            regime_suivi: s.regime_suivi,
        }
    }
}

struct ShellFlightCtrl<const F: u32, C: ControlLaw> {
    shell: Shell<F, C>,
    accel_hold_us: Option<u64>,
    held_accel: Option<[f64; 3]>,
}

impl<const F: u32, C: ControlLaw> ShellFlightCtrl<F, C> {
    fn new(drone: &ParamsDrone, law: C, split: bool) -> Self {
        let profil = Profil {
            gaz_descente: (drone.commande_equilibre() * 0.744) as f32,
            angles: [0.0; 3],
            drag: (drone.trainee_lineaire_n_s_m / drone.masse_totale_kg) as f32,
            frequence: drone.filtre_coupe_bande_hz as f32,
            bande: None,
        };
        let shell = Shell::initialiser(profil, law)
            .expect("Shell init")
            .with_soft_descent();
        Self {
            shell,
            accel_hold_us: split.then_some(2000),
            held_accel: None,
        }
    }
}

impl<const F: u32, C: ControlLaw> Controleur for ShellFlightCtrl<F, C> {
    fn pas(&mut self, m: &SimMesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let mut accel = m.accel;
        if let Some(period) = self.accel_hold_us {
            if m.temps_us.is_multiple_of(period) || self.held_accel.is_none() {
                self.held_accel = Some(m.accel);
            }
            accel = self.held_accel.unwrap();
        }
        let req = |c: Consigne| guard::Request {
            age_us: c.age_us,
            enabled: c.active,
            axes: c.axes.map(|x| x as f32),
            throttle: c.gaz as f32,
        };
        let s = self.shell.pas(
            VolMesures {
                temps_us: m.temps_us,
                imu_us: m.imu_us,
                gyro: m.gyro.map(|x| x as f32),
                accel: accel.map(|x| x as f32),
                rpm: None,
                aide_demandee: false,
            },
            radio.map(req),
            aide.map(req),
        );
        Sortie {
            moteurs: s.moteurs.map(f64::from),
            angles: s.angles.map(f64::from),
            mode: match s.mode {
                guard::Mode::Idle => SimMode::Repos,
                guard::Mode::Pilot => SimMode::Pilote,
                guard::Mode::Descent => SimMode::Descente,
                guard::Mode::Cut => SimMode::Coupure,
                guard::Mode::Stop => SimMode::Arret,
            },
            aide_suivie: s.assisted,
            regime_suivi: s.regime_suivi,
        }
    }
}

#[derive(Default)]
struct CrossfireStats {
    flights: usize,
    crashes_f32: usize,
    crashes_i32: usize,
    max_lockstep_counts: u32,
    max_closed_counts: u32,
    max_angle_diff_deg: f64,
    peak_tilt_i32_deg: f64,
    max_impact_i32: f64,
    max_cut_us: u64,
    lockstep_steps: u64,
}

fn run_one_crossfire<const F: u32>(
    imu_hz: u32,
    split: bool,
    grams: i32,
    gust: bool,
    fault: Option<simu::capteurs::TypePanne>,
    seconds: u64,
    stats: &mut CrossfireStats,
) {
    const FAULT_US: u64 = 3_000_000;
    let drone = &PETIT_DRONE;
    let gains = FixedGains::PETIT_DRONE;
    let mut run = Essai::new(drone, Etat::default(), seconds * 1_000_000, 210);
    run.imu_hz = imu_hz;
    run.retard = (F / imu_hz) as usize;
    run.regime_perdu = Some((0, u64::MAX));
    run.gusts = gust.then_some(Gusts::STRONG);
    if let Some(f) = fault {
        let end = if f == PerteRadio {
            u64::MAX
        } else {
            FAULT_US + 200_000
        };
        run.injecteur = Injecteur::new(&[Panne::new(f, FAULT_US, end)]);
    }
    run.physique.poussee_max_moteur = f64::from(grams) * 0.001 * GRAVITE_M_S2;
    let mut pilot = Pilote::new(drone, Some(2.0));
    pilot.equilibre = drone.poids_n() / (4.0 * run.physique.poussee_max_moteur);

    // 1. f32 Vol::with_gains reference flight
    let mut vol_ctrl = VolCtrl::<F>::new(drone, gains.vol_gains(), split);
    let mut f32_trace: Vec<([u16; 4], [f64; 3], SimMode)> = Vec::new();
    let mut f32_off = None;
    let mut f32_bad = false;
    let end_f32 = simuler(&run, F, &mut vol_ctrl, &pilot, None, |t| {
        let mode = t.sortie.mode;
        if t.t_us < FAULT_US || fault.is_none() {
            if mode != SimMode::Pilote {
                f32_bad = true;
            }
            if t.t_us >= 1_000_000 && t.apres.au_sol {
                f32_bad = true;
            }
        } else if fault == Some(PerteRadio) {
            if mode == SimMode::Coupure || f32_off.is_some() {
                if !t.avant.au_sol || mode != SimMode::Coupure {
                    f32_bad = true;
                }
                f32_off.get_or_insert(t.t_us - FAULT_US);
            } else if mode != SimMode::Descente {
                f32_bad = true;
            }
        } else if mode == SimMode::Arret || f32_off.is_some() {
            if mode != SimMode::Arret {
                f32_bad = true;
            }
            f32_off.get_or_insert(t.t_us - FAULT_US);
        } else if mode != SimMode::Pilote {
            f32_bad = true;
        }
        let counts = t.sortie.moteurs.map(|m| (m * 2000.0).round() as u16);
        f32_trace.push((counts, t.avant.angles(), mode));
    })
    .expect("f32 sim ok");
    match fault {
        None => {
            if (end_f32.position[2] - 2.0).abs() >= 0.15 {
                f32_bad = true;
            }
        }
        Some(PerteRadio) => {
            if !end_f32.au_sol || !f32_off.is_some_and(|o| (3_000_000..=10_000_000).contains(&o)) {
                f32_bad = true;
            }
        }
        Some(GyroFige) => {
            if !f32_off.is_some_and(|o| (46_000..=50_000).contains(&o)) {
                f32_bad = true;
            }
        }
        _ => {
            if f32_off != Some(0) {
                f32_bad = true;
            }
        }
    }

    // 2. Lockstep check: verify Shell<F, TunedCascadeLaw> == Vol::with_gains and measure
    // pure fixed-point Controller quantization diff on the identical LawInput stream.
    let lock_max = Arc::new(AtomicU32::new(0));
    let lock_steps = Arc::new(AtomicU64::new(0));
    let mut lock_ctrl = ShellFlightCtrl::<F, LockstepLaw>::new(
        drone,
        LockstepLaw::new(gains, Arc::clone(&lock_max), Arc::clone(&lock_steps)),
        split,
    );
    let mut lock_idx = 0usize;
    simuler(&run, F, &mut lock_ctrl, &pilot, None, |t| {
        let (fc, _, fm) = f32_trace[lock_idx];
        let lc = t.sortie.moteurs.map(|m| (m * 2000.0).round() as u16);
        assert_eq!(
            t.sortie.mode, fm,
            "Shell vs Vol mode mismatch at F={F} grams={grams} t={}",
            t.t_us
        );
        assert_eq!(
            lc, fc,
            "Shell vs Vol motor mismatch at F={F} grams={grams} t={}",
            t.t_us
        );
        lock_idx += 1;
    })
    .expect("lockstep sim ok");

    // 3. Closed-loop integer Controller flight inside Shell<F, FixedLaw>
    let mut i32_ctrl = ShellFlightCtrl::<F, FixedLaw>::new(drone, FixedLaw::new(gains), split);
    let mut idx = 0usize;
    let mut i32_off = None;
    let mut i32_bad = false;
    let end_i32 = simuler(&run, F, &mut i32_ctrl, &pilot, None, |t| {
        let mode = t.sortie.mode;
        let (fc, f_ang, _fm) = f32_trace[idx];
        idx += 1;
        let ic = t.sortie.moteurs.map(|m| (m * 2000.0).round() as u16);
        for k in 0..4 {
            let d = (i32::from(ic[k]) - i32::from(fc[k])).unsigned_abs();
            stats.max_closed_counts = stats.max_closed_counts.max(d);
        }
        let i_ang = t.avant.angles();
        for k in 0..2 {
            let ad = (i_ang[k] - f_ang[k]).abs().to_degrees();
            stats.max_angle_diff_deg = stats.max_angle_diff_deg.max(ad);
        }
        if t.t_us < FAULT_US || fault.is_none() {
            if mode != SimMode::Pilote {
                i32_bad = true;
            }
            if t.t_us >= 1_000_000 && t.apres.au_sol {
                i32_bad = true;
            }
            let tilt = t.apres.cos_inclinaison().acos().to_degrees();
            stats.peak_tilt_i32_deg = stats.peak_tilt_i32_deg.max(tilt);
            if tilt >= 9.0 {
                i32_bad = true;
            }
        } else if fault == Some(PerteRadio) {
            if !t.avant.au_sol && t.apres.au_sol {
                stats.max_impact_i32 = stats.max_impact_i32.max(-t.avant.vitesse[2]);
            }
            if mode == SimMode::Coupure || i32_off.is_some() {
                if !t.avant.au_sol || mode != SimMode::Coupure {
                    i32_bad = true;
                }
                i32_off.get_or_insert(t.t_us - FAULT_US);
            } else if mode != SimMode::Descente {
                i32_bad = true;
            }
        } else if mode == SimMode::Arret || i32_off.is_some() {
            if mode != SimMode::Arret {
                i32_bad = true;
            }
            i32_off.get_or_insert(t.t_us - FAULT_US);
        } else if mode != SimMode::Pilote {
            i32_bad = true;
        }
    })
    .expect("i32 sim ok");
    match fault {
        None => {
            if (end_i32.position[2] - 2.0).abs() >= 0.15 {
                i32_bad = true;
            }
        }
        Some(PerteRadio) => {
            if let Some(o) = i32_off {
                stats.max_cut_us = stats.max_cut_us.max(o);
                if !end_i32.au_sol || !(3_000_000..=10_000_000).contains(&o) {
                    i32_bad = true;
                }
            } else {
                i32_bad = true;
            }
        }
        Some(GyroFige) => {
            if !i32_off.is_some_and(|o| (46_000..=50_000).contains(&o)) {
                i32_bad = true;
            }
        }
        _ => {
            if i32_off != Some(0) {
                i32_bad = true;
            }
        }
    }

    stats.flights += 1;
    stats.crashes_f32 += usize::from(f32_bad);
    stats.crashes_i32 += usize::from(i32_bad);
    stats.max_lockstep_counts = stats
        .max_lockstep_counts
        .max(lock_max.load(Ordering::Relaxed));
    stats.lockstep_steps += lock_steps.load(Ordering::Relaxed);
}

fn run_crossfire_suite() {
    println!("\n=== PART 2: 90 crossfire.rs-style flights (petit-drone, seed 210) ===");
    println!(
        "{:<16} {:>7} {:>7} {:>7} {:>9} {:>9} {:>9} {:>9} {:>8}",
        "config",
        "flights",
        "f32_bad",
        "i32_bad",
        "lock_cnt",
        "cl_cnt",
        "d_ang_deg",
        "peak_deg",
        "imp_m/s"
    );
    let scenarios = [
        (false, None, 5u64),
        (true, None, 11),
        (false, Some(PerteRadio), 14),
        (false, Some(GyroFige), 4),
        (false, Some(AccelInvalide), 4),
    ];
    let mut total = CrossfireStats::default();
    let run_cfg = |label: &str, f_hz: u32, imu_hz: u32, split: bool, total: &mut CrossfireStats| {
        let mut s = CrossfireStats::default();
        for grams in [300, 400, 500] {
            for &(gust, fault, sec) in &scenarios {
                match f_hz {
                    1000 => {
                        run_one_crossfire::<1000>(imu_hz, split, grams, gust, fault, sec, &mut s)
                    }
                    2000 => {
                        run_one_crossfire::<2000>(imu_hz, split, grams, gust, fault, sec, &mut s)
                    }
                    4000 => {
                        run_one_crossfire::<4000>(imu_hz, split, grams, gust, fault, sec, &mut s)
                    }
                    8000 => {
                        run_one_crossfire::<8000>(imu_hz, split, grams, gust, fault, sec, &mut s)
                    }
                    _ => unreachable!(),
                }
            }
        }
        println!(
            "{:<16} {:>7} {:>7} {:>7} {:>9} {:>9} {:>9.4} {:>9.2} {:>8.2}",
            label,
            s.flights,
            s.crashes_f32,
            s.crashes_i32,
            s.max_lockstep_counts,
            s.max_closed_counts,
            s.max_angle_diff_deg,
            s.peak_tilt_i32_deg,
            s.max_impact_i32
        );
        total.flights += s.flights;
        total.crashes_f32 += s.crashes_f32;
        total.crashes_i32 += s.crashes_i32;
        total.max_lockstep_counts = total.max_lockstep_counts.max(s.max_lockstep_counts);
        total.max_closed_counts = total.max_closed_counts.max(s.max_closed_counts);
        total.max_angle_diff_deg = total.max_angle_diff_deg.max(s.max_angle_diff_deg);
        total.peak_tilt_i32_deg = total.peak_tilt_i32_deg.max(s.peak_tilt_i32_deg);
        total.max_impact_i32 = total.max_impact_i32.max(s.max_impact_i32);
        total.max_cut_us = total.max_cut_us.max(s.max_cut_us);
        total.lockstep_steps += s.lockstep_steps;
    };

    // Note: Vol<F> supports 400|1000|2000|4000|8000 Hz (not 500 Hz).
    // 6 configs * 3 masses * 5 scenarios = 90 flights (all seed 210).
    run_cfg("1000Hz imu=500", 1000, 500, false, &mut total);
    run_cfg("2000Hz imu=500", 2000, 500, false, &mut total);
    run_cfg("4000Hz imu=500", 4000, 500, false, &mut total);
    run_cfg("8000Hz imu=500", 8000, 500, false, &mut total);
    run_cfg("2000Hz split", 2000, 2000, true, &mut total);
    run_cfg("2000Hz imu=2k", 2000, 2000, false, &mut total);

    println!(
        "{:<16} {:>7} {:>7} {:>7} {:>9} {:>9} {:>9.4} {:>9.2} {:>8.2}  (cut_max={} us, lock_steps={})",
        "TOTAL",
        total.flights,
        total.crashes_f32,
        total.crashes_i32,
        total.max_lockstep_counts,
        total.max_closed_counts,
        total.max_angle_diff_deg,
        total.peak_tilt_i32_deg,
        total.max_impact_i32,
        total.max_cut_us,
        total.lockstep_steps
    );
    assert_eq!(total.flights, 90);
}

// =========================================================================
// Part 3: Contest 2 kHz flights (Gust + Step + DescentReal, 24/group)
// =========================================================================

type TickTrace = Vec<([u16; 4], [f64; 3])>;

fn run_contest_spec_with_law<C: ControlLaw>(
    spec: &FlightSpec,
    law: C,
) -> (FlightResult, TickTrace) {
    let p = spec.essai.drone;
    let fraction = if p.nom == "grand-drone" { 0.746 } else { 0.744 };
    let profil = Profil {
        gaz_descente: (p.commande_equilibre() * fraction) as f32,
        angles: spec.essai.depart.angles().map(|x| x as f32),
        drag: (p.trainee_lineaire_n_s_m / p.masse_totale_kg) as f32,
        frequence: p.filtre_coupe_bande_hz as f32,
        bande: bande_regime(p, 2000),
    };
    let shell = Shell::<2000, C>::initialiser(profil, law)
        .expect("Shell init")
        .with_soft_descent();
    struct Adapter<C: ControlLaw> {
        shell: Shell<2000, C>,
        tension_v: Option<f32>,
    }
    impl<C: ControlLaw> Controleur for Adapter<C> {
        fn tension(&mut self, v: Option<f64>) {
            self.tension_v = v.map(|x| x as f32);
        }
        fn pas(
            &mut self,
            m: &SimMesures,
            radio: Option<Consigne>,
            aide: Option<Consigne>,
        ) -> Sortie {
            let req = |c: Consigne| guard::Request {
                age_us: c.age_us,
                enabled: c.active,
                axes: c.axes.map(|x| x as f32),
                throttle: c.gaz as f32,
            };
            let s = self.shell.pas_battery(
                VolMesures {
                    temps_us: m.temps_us,
                    imu_us: m.imu_us,
                    gyro: m.gyro.map(|x| x as f32),
                    accel: m.accel.map(|x| x as f32),
                    rpm: m.regime.map(|r| (m.temps_us, r as f32)),
                    aide_demandee: m.aide_demandee,
                },
                radio.map(req),
                aide.map(req),
                self.tension_v,
            );
            Sortie {
                moteurs: s.moteurs.map(f64::from),
                angles: s.angles.map(f64::from),
                mode: match s.mode {
                    guard::Mode::Idle => SimMode::Repos,
                    guard::Mode::Pilot => SimMode::Pilote,
                    guard::Mode::Descent => SimMode::Descente,
                    guard::Mode::Cut => SimMode::Coupure,
                    guard::Mode::Stop => SimMode::Arret,
                },
                aide_suivie: s.assisted,
                regime_suivi: s.regime_suivi,
            }
        }
    }
    let mut ctrl = Adapter {
        shell,
        tension_v: None,
    };
    let mut trace = Vec::new();
    let mut crashed = false;
    let mut err_sq = 0.0;
    let mut err_n = 0u64;
    let mut wobble_sq = 0.0;
    let mut wobble_n = 0u64;
    let mut peak_signed = [f64::NEG_INFINITY; 4];
    let mut saw_angle = [false; 4];
    let mut base_omega: [Option<f64>; 4] = [None; 4];
    let mut step_samples: [Vec<(u64, f64)>; 4] = Default::default();
    let mut step_from: [Option<f64>; 4] = [None; 4];
    let mut step_halfway: [Option<u64>; 4] = [None; 4];
    let group = spec.group;

    let res = simuler(&spec.essai, 2000, &mut ctrl, &spec.pilote, None, |t| {
        if matches!(t.sortie.mode, SimMode::Arret | SimMode::Coupure)
            || (!t.avant.au_sol && t.apres.au_sol)
        {
            crashed = true;
        }
        let angles = t.avant.angles();
        if angles[0].abs().max(angles[1].abs()) > 70.0_f64.to_radians() {
            crashed = true;
        }
        trace.push((
            t.sortie.moteurs.map(|m| (m * 2000.0).round() as u16),
            angles,
        ));
        if t.t_us < 500_000 {
            return;
        }
        if !matches!(t.sortie.mode, SimMode::Arret | SimMode::Coupure) && !t.avant.au_sol {
            let er = angles[0] - t.radio.axes[0];
            let ep = angles[1] - t.radio.axes[1];
            err_sq += er * er + ep * ep;
            err_n += 1;
        }
        if group == Some(Group::Step) {
            for (i, edge) in spec.step_edges.iter().enumerate() {
                if edge.end_us <= edge.start_us || t.t_us < edge.start_us {
                    continue;
                }
                if t.t_us <= edge.start_us + 400_000 {
                    let b = *base_omega[i].get_or_insert(t.avant.omega[edge.axis]);
                    step_samples[i]
                        .push((t.t_us - edge.start_us, (t.avant.omega[edge.axis] - b).abs()));
                    let now = if edge.axis < 2 {
                        angles[edge.axis]
                    } else {
                        t.avant.omega[edge.axis]
                    };
                    let from = *step_from[i].get_or_insert(now);
                    let way = edge.target - from;
                    if step_halfway[i].is_none() && (now - from) * way.signum() >= 0.5 * way.abs() {
                        step_halfway[i] = Some(t.t_us - edge.start_us);
                    }
                }
                if t.t_us <= edge.end_us && edge.axis < 2 {
                    let signed = edge.target.signum() * angles[edge.axis];
                    if !saw_angle[i] || signed > peak_signed[i] {
                        peak_signed[i] = signed;
                        saw_angle[i] = true;
                    }
                }
            }
        }
        if group == Some(Group::DescentReal) && !t.avant.au_sol && t.avant.vitesse[2] < -1.5 {
            let [wx, wy, wz] = t.avant.omega;
            wobble_sq += (wx * wx + wy * wy + wz * wz) / 3.0;
            wobble_n += 1;
        }
    });
    if res.is_err() {
        crashed = true;
    }
    let err_deg = if err_n > 0 {
        (err_sq / err_n as f64).sqrt().to_degrees()
    } else {
        90.0
    };
    let (mut d_sum, mut d_old_sum, mut d_cnt, mut o_sum, mut o_cnt) = (0.0, 0.0, 0.0, 0.0, 0.0);
    if group == Some(Group::Step) {
        for (i, edge) in spec.step_edges.iter().enumerate() {
            if edge.end_us > edge.start_us {
                let peak = step_samples[i]
                    .iter()
                    .map(|&(_, d)| d)
                    .fold(0.0_f64, f64::max);
                let delay_old = if peak <= 0.1 {
                    200.0
                } else {
                    step_samples[i]
                        .iter()
                        .find(|&&(_, d)| d >= 0.5 * peak)
                        .map_or(200.0, |&(t_rel, _)| t_rel as f64 * 1e-3)
                };
                d_sum += step_halfway[i].map_or(400.0, |t| t as f64 * 1e-3);
                d_old_sum += delay_old;
                d_cnt += 1.0;
                if edge.axis < 2 && edge.target.abs() >= 1e-9 && saw_angle[i] {
                    o_sum +=
                        100.0 * (peak_signed[i] - edge.target.abs()).max(0.0) / edge.target.abs();
                    o_cnt += 1.0;
                }
            }
        }
    }
    let wobble_rad_s = if wobble_n > 0 {
        (wobble_sq / wobble_n as f64).sqrt()
    } else {
        0.0
    };
    (
        FlightResult {
            crashed,
            gust_err_deg: err_deg,
            delay_ms: if d_cnt > 0.0 { d_sum / d_cnt } else { 0.0 },
            delay_old_ms: if d_cnt > 0.0 { d_old_sum / d_cnt } else { 0.0 },
            overshoot_pct: if o_cnt > 0.0 { o_sum / o_cnt } else { 0.0 },
            wobble_rad_s,
            angle_err_deg: err_deg,
            ..FlightResult::default()
        },
        trace,
    )
}

fn run_contest_suite() {
    const PER_GROUP: u64 = 24;
    let groups = [Group::Gust, Group::Step, Group::DescentReal];
    println!(
        "\n=== PART 3: Contest 2 kHz flights (Gust+Step+DescentReal, {PER_GROUP}/group, seed=0x{FIXED_BASE:08X}) ==="
    );
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        let gains = FixedGains::for_drone(drone);
        let specs = FlightSpec::fleet(drone, FIXED_BASE, &groups, PER_GROUP, 2000);
        let base_flat = run_fleet(&specs, ControllerKind::Present, 2000, 2);
        let f32_flat = run_fleet(
            &specs,
            ControllerKind::PresentTuned(gains.f32_gains),
            2000,
            2,
        );

        let lock_max = Arc::new(AtomicU32::new(0));
        let lock_steps = Arc::new(AtomicU64::new(0));
        let mut max_closed_counts = 0u32;
        let mut max_angle_diff_deg = 0.0f64;
        let mut i32_flat = Vec::with_capacity(specs.len());

        for spec in &specs {
            let (_, f_trace) = run_contest_spec_with_law(
                spec,
                LockstepLaw::new(gains, Arc::clone(&lock_max), Arc::clone(&lock_steps)),
            );
            let (i_res, i_trace) = run_contest_spec_with_law(spec, FixedLaw::new(gains));
            for ((fc, fa), (ic, ia)) in f_trace.iter().zip(i_trace.iter()) {
                for k in 0..4 {
                    let d = (i32::from(ic[k]) - i32::from(fc[k])).unsigned_abs();
                    max_closed_counts = max_closed_counts.max(d);
                }
                for k in 0..2 {
                    let ad = (ia[k] - fa[k]).abs().to_degrees();
                    max_angle_diff_deg = max_angle_diff_deg.max(ad);
                }
            }
            i32_flat.push(i_res);
        }

        let base = DroneGroupResults::from_flat(&groups, PER_GROUP as usize, base_flat);
        let f32_r = DroneGroupResults::from_flat(&groups, PER_GROUP as usize, f32_flat);
        let i32_r = DroneGroupResults::from_flat(&groups, PER_GROUP as usize, i32_flat);

        let s_f32 = composite_score_point_real(&f32_r, &base);
        let s_i32 = composite_score_point_real(&i32_r, &base);
        println!("--- {} (2 kHz, {} flights) ---", drone.nom, specs.len());
        println!(
            "  {:<14} {:>7} {:>8} {:>9} {:>9} {:>9} {:>8}",
            "controller", "S_real", "gust_deg", "delay_ms", "over_pct", "wob_rad/s", "crashes"
        );
        for (name, r, s) in [
            ("Present", &base, 1.0),
            ("PresentTuned", &f32_r, s_f32),
            ("FixedInt", &i32_r, s_i32),
        ] {
            println!(
                "  {:<14} {:>7.4} {:>8.3} {:>9.2} {:>9.2} {:>9.4} {:>8}",
                name,
                s,
                r.mean_gust_err(),
                r.mean_delay_ms(),
                r.mean_overshoot_pct(),
                r.mean_wobble_real(),
                r.total_crashes()
            );
        }
        println!(
            "  FixedInt vs f32: lockstep_max_diff={} counts (of 2000, {} steps), closed_loop_max_diff={} counts, max_angle_diff={:.4} deg, S_real_diff={:+.5}",
            lock_max.load(Ordering::Relaxed),
            lock_steps.load(Ordering::Relaxed),
            max_closed_counts,
            max_angle_diff_deg,
            s_i32 - s_f32
        );
    }
}

fn main() {
    println!("=== PART 1: Exact i32 arithmetic proof vs i64 rational math ===");
    verify_arithmetic_for(FixedGains::DEFAULT, 210);
    verify_arithmetic_for(FixedGains::GRAND_DRONE, 0xA11C_E001);
    verify_arithmetic_for(FixedGains::PETIT_DRONE, 0xB0B_0002);

    run_crossfire_suite();
    run_contest_suite();
}
