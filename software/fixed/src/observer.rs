//! Midpoint ZYX integration and drag observer, equations from vol/observer.
//! Q24 [-128,128). Products fit 2^62, division numerators fit 2^55.
//! All narrowing saturates. Covariance uses 32 × tilt and 128 × bias to
//! retain the small drift terms. Drag fit sums are normalized by 50.
use core::ops::{Add, Mul, Neg, Sub};

#[derive(Default, Copy, Clone, PartialOrd, Ord, PartialEq, Eq)]
struct Q(i32);
const ONE: Q = Q(1 << 24);
const ZERO: Q = Q(0);
const PI: Q = Q(52707179);
const HALF_PI: Q = Q(26353589);
const G: Q = q(9_810_000);

#[inline(always)]
fn narrow(x: i64) -> Q {
    let lo = x as i32;
    if i64::from(lo) == x {
        Q(lo)
    } else {
        Q(i32::MAX ^ ((x >> 63) as i32))
    }
}
// Constants and inputs in millionths, |x| <= 128e6.
const fn q(x: i32) -> Q {
    // 2^24 / 10^6 = 2^18 / 15625. The remainder times 2^18 fits u32.
    let a = x.unsigned_abs();
    let frac = (((a % 15625) << 18) + 7812) / 15625;
    let mag = (((a / 15625) << 18) | frac) as i32;
    Q(if x < 0 { mag.wrapping_neg() } else { mag })
}

const DT_2000: Q = q(2000);
const DT_2500: Q = q(2500);
const SMOOTH_2000: Q = Q((((DT_2000.0 as u64) << 24) / ((q(70000).0 + DT_2000.0) as u64)) as i32);
const SMOOTH_2500: Q = Q((((DT_2500.0 as u64) << 24) / ((q(70000).0 + DT_2500.0) as u64)) as i32);

/// Exact `q(a * 5000)` for `|a| <= 25599` (2^24 / 200 = 83886 + 2/25).
#[inline(always)]
fn q_accel(a: i32) -> Q {
    debug_assert!(a.abs() <= 25599);
    let r = a * 2
        + if a < 0 {
            -12
        } else if a > 0 {
            12
        } else {
            0
        };
    Q(a * 83886 + r / 25)
}

/// Unsigned 64/32 division where the quotient is known to fit in `u32`
/// (`(n >> 32) < d`). Normalizing makes `high >= 32768`, so each digit
/// estimate is at most 2 above the true digit and never below.
pub(crate) fn div_u64_u32_fit(n: u64, d: u32) -> u32 {
    if n <= u32::MAX as u64 {
        n as u32 / d
    } else if d <= 65535 {
        let hi = (n >> 16) as u32;
        let lo = (hi % d) << 16 | (n as u32 & 65535);
        ((hi / d) << 16) | (lo / d)
    } else {
        let shift = d.leading_zeros() & 15;
        let dn = d << shift;
        let high = (dn >> 16) | 0x8000;
        let rest = n << shift;
        let mut q1 = ((rest >> 32) as u32) / high;
        let mut r1 = (rest >> 16) as i64 - (u64::from(q1) * u64::from(dn)) as i64;
        if r1 < 0 {
            q1 -= 1;
            r1 += i64::from(dn);
            if r1 < 0 {
                q1 -= 1;
                r1 += i64::from(dn);
            }
        }
        let rem0 = ((r1 as u64) << 16) | (rest & 0xffff);
        let mut q0 = (r1 as u32) / high;
        let r0 = rem0 as i64 - (u64::from(q0) * u64::from(dn)) as i64;
        if r0 < 0 {
            q0 -= 1;
            if r0 + i64::from(dn) < 0 {
                q0 -= 1;
            }
        }
        (q1 << 16) | q0
    }
}

/// Saturating signed 64/32 division toward zero, for rare fallback paths.
pub(crate) fn divide_i32(n: i64, d: i32) -> i32 {
    divide(n, d).0
}

// Truncate toward zero, then saturate. Two quotient digits in base 65536.
// Normalizing makes the top half of d at least 32768. Ignoring the low
// half overestimates each digit by at most two. Correct before advancing.
fn divide(n: i64, d: i32) -> Q {
    let negative = (n < 0) != (d < 0);
    let n = n.unsigned_abs();
    let d = d.unsigned_abs();
    if (n >> 32) as u32 >= d {
        return Q(if negative { i32::MIN } else { i32::MAX });
    }
    let value = div_u64_u32_fit(n, d);
    if negative {
        Q((value.min(1 << 31) as i32).wrapping_neg())
    } else {
        Q(value.min(i32::MAX as u32) as i32)
    }
}
pub(super) fn average(sum: i64, us: u32) -> i32 {
    if us == 2500 {
        if let Ok(n) = i32::try_from(sum) {
            return n / 2500;
        }
    }
    divide(sum, us as i32).0
}
impl Add for Q {
    type Output = Self;
    fn add(self, b: Self) -> Self {
        Q(self.0.saturating_add(b.0))
    }
}
impl Sub for Q {
    type Output = Self;
    fn sub(self, b: Self) -> Self {
        Q(self.0.saturating_sub(b.0))
    }
}
impl Neg for Q {
    type Output = Self;
    fn neg(self) -> Self {
        Q(self.0.saturating_neg())
    }
}
impl Mul for Q {
    type Output = Self;
    fn mul(self, b: Self) -> Self {
        narrow((i64::from(self.0) * i64::from(b.0) + (1 << 23)) >> 24)
    }
}
impl Q {
    /// Product where the rounded Q24 result is proven to fit in `i32`.
    #[inline(always)]
    fn mul_fit(self, b: Self) -> Self {
        let p = (i64::from(self.0) * i64::from(b.0) + (1 << 23)) >> 24;
        debug_assert!(i64::from(p as i32) == p);
        Q(p as i32)
    }
    fn micro(self) -> i32 {
        ((i64::from(self.0) * 1_000_000 + (1 << 23)) >> 24) as i32
    }
    fn abs(self) -> Self {
        Q(self.0.saturating_abs())
    }
    fn ratio(self, den: Self) -> Self {
        if den == ZERO {
            return ZERO;
        }
        divide(i64::from(self.0) << 24, den.0)
    }
    #[cold]
    #[inline(never)]
    fn wrap_slow(self) -> Self {
        let tau = PI + PI;
        let mut a = Q(self.0 % tau.0);
        if a >= PI {
            a = a - tau;
        }
        if a < -PI {
            a = a + tau;
        }
        a
    }
    #[inline(always)]
    fn wrap(self) -> Self {
        if (self.0.wrapping_add(PI.0) as u32) < (PI.0 as u32 * 2) {
            return self;
        }
        self.wrap_slow()
    }
    #[inline(always)]
    fn trig(self) -> (Self, Self) {
        let t = self.wrap();
        let mut a = Q(t.0.saturating_abs());
        let neg = a.0 > HALF_PI.0;
        if neg {
            a = Q(PI.0 - a.0);
        }
        let swap = a.0 > q(785398).0;
        if swap {
            a = Q(HALF_PI.0 - a.0);
        }
        let z = a.mul_fit(a);
        let c = Q(ONE.0
            + z.mul_fit(Q(q(-500000).0
                + z.mul_fit(Q(
                    699051 + z.mul_fit(Q(-23302 + z.mul_fit(Q(416)).0)).0
                ))
                .0))
                .0);
        let s = a.mul_fit(Q(ONE.0
            + z.mul_fit(Q(-2796203 + z.mul_fit(Q(139810 - z.mul_fit(Q(3329)).0)).0))
                .0));
        let (c, s) = if swap { (s, c) } else { (c, s) };
        (
            if neg { Q(-c.0) } else { c },
            if t.0 < 0 { Q(-s.0) } else { s },
        )
    }
}

// Only used on the ground, when near 1 g. Inputs at most 2010 counts × 1024.
fn atan(y: i32, x: i32) -> Q {
    let (a, b) = (y.abs(), x.abs());
    let mut t = Q(a.min(b)).ratio(Q(a.max(b)));
    let mut result = ZERO;
    if t > q(414214) {
        result = q(785398);
        t = (t - ONE).ratio(t + ONE);
    }
    let mut term = t;
    for n in 0..9 {
        result = result + Q(term.0 / (2 * n + 1));
        term = term * (-t * t);
    }
    if a > b {
        result = HALF_PI - result;
    }
    if x < 0 {
        result = PI - result;
    }
    if y < 0 {
        -result
    } else {
        result
    }
}

fn advance(angles: [Q; 3], [p, q_rate, w]: [Q; 3], dt: Q) -> Option<([Q; 3], [Q; 2])> {
    let (cr, sr) = angles[0].trig();
    let (ct, st) = angles[1].trig();
    if ct == ZERO || ct.abs() < q(100) {
        return None;
    }
    let yaw = divide(i64::from((sr * q_rate + cr * w).0) * i64::from(dt.0), ct.0);
    let delta = [
        p.mul_fit(dt) + st * yaw,
        (cr * q_rate - sr * w).mul_fit(dt),
        yaw,
    ];
    Some((
        core::array::from_fn(|i| angles[i] + delta[i]),
        [-st, sr.mul_fit(ct)],
    ))
}

const START: [Q; 8] = [
    q(100_000_000),
    ZERO,
    q(1_638_400),
    q(3_686_400),
    ZERO,
    ZERO,
    ZERO,
    ZERO,
];
pub(crate) struct Observer {
    angle: [Q; 3],
    angles_urad: [i32; 3],
    bias: [Q; 2],
    bias_urad: [i32; 2],
    force: [Q; 2],
    gap: [Q; 2],
    noise: Q,
    cov: [Q; 8],
    first: Q,
    drag: Q,
    slow: [Q; 2],
    push: [Q; 2],
    sums: [Q; 2],
    wait: u32,
}

impl Observer {
    pub fn new(drag: u16) -> Self {
        let k = q(i32::from(drag) * 1000);
        Self {
            angle: [ZERO; 3],
            angles_urad: [0; 3],
            bias: [ZERO; 2],
            bias_urad: [0; 2],
            force: [ZERO; 2],
            gap: [ZERO; 2],
            noise: q(300000),
            cov: START,
            first: k,
            drag: k,
            slow: [ZERO; 2],
            push: [ZERO; 2],
            sums: [ZERO; 2],
            wait: 500000,
        }
    }
    #[inline(always)]
    pub fn angles(&self) -> [i32; 3] {
        self.angles_urad
    }
    #[inline(always)]
    pub fn bias_urad(&self) -> [i32; 2] {
        self.bias_urad
    }
    pub fn unbias(&self, mut gyro: [i32; 3]) -> [i32; 3] {
        gyro[0] -= self.bias_urad[0];
        gyro[1] -= self.bias_urad[1];
        gyro
    }

    pub fn gravity(&mut self, acc: [i32; 3], drag: u16) -> bool {
        let [x, y, z] = acc;
        let yz = i64::from(y) * i64::from(y) + i64::from(z) * i64::from(z);
        if (3640000..=4040000).contains(&(yz + i64::from(x) * i64::from(x))) {
            let angles = [
                atan(y, z),
                atan(-x * 1024, ((yz as u64) << 20).isqrt() as i32),
                self.angle[2],
            ];
            *self = Self::new(drag);
            self.angle = angles;
            self.angles_urad = angles.map(Q::micro);
            return true;
        }
        false
    }

    #[cold]
    #[inline(never)]
    fn rest_update(&mut self, raw: [i32; 3], acc: Option<[i32; 3]>, gravity: [Q; 2], dt: Q) {
        let [_, _, mut tt, mut bb, ..] = self.cov;
        if let Some([x, y, z]) = acc {
            tt = START[2];
            bb = START[3];
            let square = [x, y, z]
                .map(|a| i64::from(a) * i64::from(a))
                .into_iter()
                .sum::<i64>();
            if (3079556..4619333).contains(&square) {
                let part = Q(dt.0 + dt.0);
                let gain = part.ratio(G);
                self.angle[0] = self.angle[0] + gain.mul_fit(q_accel(y) - gravity[1]);
                self.angle[1] = self.angle[1] + gain.mul_fit(gravity[0] - q_accel(x));
                if raw.iter().all(|w| w.abs() < 40000) {
                    for (b, w) in self.bias.iter_mut().zip(raw) {
                        *b = (*b + part.mul_fit(q(w * 128) - *b)).clamp(q(-2560000), q(2560000));
                    }
                    tt = self.cov[2] + part.mul_fit(q(25600) - self.cov[2]);
                    bb = self.cov[3] + part.mul_fit(q(16384) - self.cov[3]);
                }
            }
        }
        self.cov = START;
        self.cov[2] = tt;
        self.cov[3] = bb;
        self.force = gravity;
        self.slow = gravity;
        self.push = [ZERO; 2];
        self.gap = [ZERO; 2];
        self.noise = q(300000);
    }

    pub fn update(
        &mut self,
        raw: [i32; 3],
        acc: Option<[i32; 3]>,
        us: u32,
        rest: bool,
    ) -> Option<()> {
        debug_assert!(us <= 7500);
        let dt = match us {
            2000 => DT_2000,
            2500 => DT_2500,
            _ => q(us as i32),
        };
        let gyro = self.unbias(raw).map(q);
        let (mid, _) = advance(self.angle, gyro, Q(dt.0 / 2))?;
        let (next, up) = advance(mid, gyro, dt)?;
        // Use the midpoint slope from the original position.
        self.angle = core::array::from_fn(|i| self.angle[i] + (next[i] - mid[i]));
        self.angle[2] = self.angle[2].wrap();
        let gravity = up.map(|u| u.mul_fit(G));
        if rest {
            self.rest_update(raw, acc, gravity, dt);
        } else {
            self.fly(gyro[2], gravity, acc, dt, us);
        }
        self.angles_urad = self.angle.map(Q::micro);
        self.bias_urad = self.bias.map(|b| b.micro() / 128);
        Some(())
    }

    fn fly(&mut self, yaw: Q, g: [Q; 2], acc: Option<[i32; 3]>, dt: Q, us: u32) {
        let vv = self.cov[0];
        let vt = self.cov[1];
        let vb = self.cov[4];
        let vb2 = self.cov[5];
        let part = if acc.is_some() {
            dt.ratio((q(100000) + self.noise + vv.mul_fit(dt)).max(q(100000)))
        } else {
            ZERO
        };
        let [speed, tilt, bias, cross] = [vv, vt, vb, vb2].map(|v| v.mul_fit(part));
        let f = self.force;
        let change = [g[0] - f[0], g[1] - f[1]];
        let turn = yaw.mul_fit(dt);
        let kd = self.drag.mul_fit(dt);
        self.force = [
            f[0] + kd.mul_fit(change[0]) + turn.mul_fit(f[1]),
            f[1] + kd.mul_fit(change[1]) - turn.mul_fit(f[0]),
        ];
        if let Some(a) = acc {
            let smooth = match us {
                2000 => SMOOTH_2000,
                2500 => SMOOTH_2500,
                _ => dt.ratio(Q(q(70000).0 + dt.0)),
            };
            for i in 0..2 {
                let residual = q_accel(a[i].clamp(-25599, 25599)) - f[i];
                self.force[i] = self.force[i] + (speed - kd) * residual;
                self.gap[i] = self.gap[i] + smooth.mul_fit(residual - self.gap[i]);
            }
        }
        let [x, y] = self.gap.map(|v| v.ratio(self.drag));
        for (angle, err) in self.angle.iter_mut().zip([y, -x]) {
            *angle = *angle + Q((tilt * err).0 / 32);
        }
        let [r, p] = self.bias;
        self.bias = [r - bias * y + cross * x, p + bias * x + cross * y]
            .map(|b| b.clamp(q(-2560000), q(2560000)));
        let square = (x * x + y * y).min(q(12_000_000));
        let alpha = if square > self.noise {
            q(10_000_000)
        } else {
            q(400000)
        };
        self.noise = self.noise + dt.mul_fit(alpha).mul_fit(square - self.noise);
        let doubt = q(160000).mul_fit(change[0] * change[0] + change[1] * change[1]);
        let k = q(306563); // g / 32
        let h = q(250000);
        let drift = q(4096);
        let tt = self.cov[2];
        let bb = self.cov[3];
        let tb = self.cov[6];
        let tb2 = self.cov[7];
        self.cov = [
            vv + dt.mul_fit(Q(k.0 + k.0).mul_fit(vt) + doubt + q(200000).mul_fit(self.noise))
                - speed * vv,
            vt + dt.mul_fit(k.mul_fit(tt) + h.mul_fit(vb)) - speed * vt,
            tt + dt.mul_fit(q(500000).mul_fit(tb) + drift) - tilt * vt,
            bb + dt.mul_fit(drift) - bias * vb - cross * vb2,
            vb + dt.mul_fit(k).mul_fit(tb) + turn.mul_fit(vb2) - speed * vb,
            vb2 + dt.mul_fit(k).mul_fit(tb2) - turn.mul_fit(vb) - speed * vb2,
            tb + dt.mul_fit(h).mul_fit(bb) + turn.mul_fit(tb2) - tilt * vb,
            tb2 - turn.mul_fit(tb) - tilt * vb2,
        ];
        self.learn(g, turn, dt, us);
    }

    fn learn(&mut self, g: [Q; 2], turn: Q, dt: Q, us: u32) {
        let f = [self.force[0] + self.gap[0], self.force[1] + self.gap[1]];
        if self.wait > 0 {
            self.wait = self.wait.saturating_sub(us);
            self.slow = f;
            self.push = [ZERO; 2];
            return;
        }
        let [sx, sy] = self.slow;
        let [px, py] = self.push;
        let [x, y] = [f[0] - sx, f[1] - sy];
        let part = dt.mul_fit(q(400000));
        let forget = Q(ONE.0 - dt.mul_fit(q(5000)).0);
        let weight = dt.mul_fit(q(20000));
        self.sums = [
            self.sums[0].mul_fit(forget) + weight.mul_fit(x * px + y * py),
            self.sums[1].mul_fit(forget) + weight.mul_fit(px * px + py * py),
        ];
        self.slow = [
            sx + part.mul_fit(x) + turn.mul_fit(sy),
            sy + part.mul_fit(y) - turn.mul_fit(sx),
        ];
        self.push = [
            px + dt.mul_fit(g[0] - f[0]) + turn.mul_fit(py) - part.mul_fit(px),
            py + dt.mul_fit(g[1] - f[1]) - turn.mul_fit(px) - part.mul_fit(py),
        ];
        self.drag = (self.first + self.sums[0])
            .ratio(ONE + self.sums[1])
            .max(self.first.mul_fit(q(200000)))
            .min(self.first * q(4000000));
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    #[test]
    fn gyro_window_average_matches_wide_division() {
        for us in [2000, 2500, 2501, 5000, 7499] {
            for x in [
                0,
                127000000 * i64::from(us),
                2147483647,
                2147483648,
                2147483649,
            ] {
                for n in [x, -x] {
                    assert_eq!(average(n, us), (n / i64::from(us)) as i32);
                }
            }
        }
    }

    #[test]
    fn exact_conversions_and_division() {
        let check = |x: i32, d: i32| {
            let old = ((i64::from(x) << 24) + 500000 * i64::from(x.signum())) / 1_000_000;
            assert_eq!(q(x).0, old as i32);
            let n = i64::from(x) << 24;
            let expected = n.checked_div(i64::from(d)).unwrap_or(0);
            assert_eq!(Q(x).ratio(Q(d)).0, narrow(expected).0);
            if d != 0 {
                for n in [n, i64::from(x) * 125829, i64::from(x)] {
                    assert_eq!(divide(n, d).0, narrow(n / i64::from(d)).0, "{n} / {d}");
                }
            }
        };
        let edges = [
            0,
            1,
            -1,
            15625,
            -15625,
            65535,
            65536,
            65537,
            -65537,
            1 << 24,
            127999999,
            -128000000,
            i32::MIN,
            i32::MAX,
        ];
        for x in edges {
            for d in edges {
                check(x, d);
            }
        }
        let mut seed = 252u32;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed as i32
        };
        for _ in 0..1_000_000 {
            check(
                next() >> (next() as u32 % 28),
                next() >> (next() as u32 % 28),
            );
        }
    }
    /// Quotients made of extreme digits, remainders 0, 1, half, d - 2 and d - 1, both signs. Also
    /// how far the first guess of a digit is: at most 2 above, never below. The reason:
    /// rest / (high * 65536) - rest / d = rest * low / (high * 65536 * d) < low / high < 2,
    /// because rest < d * 65536, low < 65536 and high >= 32768.
    #[test]
    fn division_at_every_edge() {
        let mut divisors = std::vec![1u32 << 31];
        for shift in 0..31 {
            for near in [-3i64, -2, -1, 0, 1, 2, 3] {
                for more in [0, 0x7fff, 0xffff] {
                    let d = (1i64 << shift) + near + (more << shift >> 16);
                    divisors.extend(u32::try_from(d).ok().filter(|d| *d > 0));
                }
            }
        }
        let digits = [
            0u32, 1, 2, 0x7ffe, 0x7fff, 0x8000, 0x8001, 0xfffd, 0xfffe, 0xffff,
        ];
        let (mut worst, mut count) = (0, 0);
        for &d in &divisors {
            for q in digits.iter().flat_map(|a| digits.map(|b| a << 16 | b)) {
                for r in [0, 1, d / 2, d.saturating_sub(2), d - 1] {
                    let n = u64::from(q) * u64::from(d) + u64::from(r.min(d - 1));
                    let norm = d << d.leading_zeros();
                    let mut rest = u128::from(n) << d.leading_zeros();
                    for bits in [16, 0] {
                        let digit = (rest >> bits) / u128::from(norm);
                        let guess = (rest >> (bits + 16)) / u128::from(norm >> 16);
                        worst = worst.max(guess.checked_sub(digit).unwrap());
                        rest -= (digit * u128::from(norm)) << bits;
                    }
                    let Ok(n) = i64::try_from(n) else { continue };
                    for (n, d) in [(n, i64::from(d)), (-n, i64::from(d)), (n, -i64::from(d))] {
                        let Ok(small) = i32::try_from(d) else {
                            continue;
                        };
                        assert_eq!(divide(n, small).0, narrow(n / d).0, "{n} / {d}");
                        count += 1;
                    }
                }
            }
        }
        assert_eq!(worst, 2);
        assert!(count > 500_000, "{count}");
        for n in [i64::MIN, i64::MIN + 1, i64::MAX] {
            for d in [i32::MIN, -65536, -1, 1, 65535, 65536, i32::MAX] {
                let wide = i128::from(n) / i128::from(d);
                let expected = wide.clamp(i32::MIN.into(), i32::MAX.into()) as i32;
                assert_eq!(divide(n, d).0, expected, "{n} / {d}");
            }
        }
    }

    #[test]
    fn small_conversions_at_every_edge() {
        let old = |x: i32| ((i64::from(x) << 24) + 500000 * i64::from(x.signum())) / 1_000_000;
        // One step before, on and after each change of the whole part, up to the largest input.
        for part in 0..8192 {
            for near in [-7813, -7812, -1, 0, 1, 7812, 7813] {
                let x = (part * 15625 + near).min(127_999_999);
                assert_eq!([q(x).0, q(-x).0].map(i64::from), [old(x), old(-x)]);
            }
        }
        for us in 2000..=7500 {
            for n in [
                i64::from(i32::MAX),
                127_000_000 * i64::from(us),
                i64::from(us),
            ] {
                for n in (n - 1..=n + 1).flat_map(|n| [n, -n]) {
                    assert_eq!(i64::from(average(n, us)), n / i64::from(us));
                }
            }
        }
    }

    #[test]
    fn fast_narrow_wrap_trig_and_mul_fit_match_reference() {
        for x in [
            i64::MIN,
            i64::from(i32::MIN) - 1,
            i64::from(i32::MIN),
            i64::from(i32::MIN) + 1,
            -1,
            0,
            1,
            i64::from(i32::MAX) - 1,
            i64::from(i32::MAX),
            i64::from(i32::MAX) + 1,
            i64::MAX,
        ] {
            assert_eq!(
                narrow(x).0,
                x.clamp(i32::MIN.into(), i32::MAX.into()) as i32
            );
        }
        for a in [i32::MIN, i32::MIN + 1, -1, 0, 1, i32::MAX - 1, i32::MAX] {
            for b in [-(1 << 24) + 1, -1, 0, 1, (1 << 24) - 1] {
                assert_eq!(Q(a).mul_fit(Q(b)).0, (Q(a) * Q(b)).0);
            }
        }
        let tau = PI + PI;
        let old_wrap = |v: Q| {
            let mut a = Q(v.0 % tau.0);
            if a >= PI {
                a = a - tau;
            }
            if a < -PI {
                a = a + tau;
            }
            a
        };
        let old_trig = |v: Q| {
            let t = old_wrap(v);
            let mut a = t.abs();
            let neg = a > HALF_PI;
            if neg {
                a = PI - a;
            }
            let swap = a > q(785398);
            if swap {
                a = HALF_PI - a;
            }
            let z = a * a;
            let c = ONE + z * (q(-500000) + z * (Q(699051) + z * (Q(-23302) + z * Q(416))));
            let s = a * (ONE + z * (Q(-2796203) + z * (Q(139810) - z * Q(3329))));
            let (c, s) = if swap { (s, c) } else { (c, s) };
            (if neg { -c } else { c }, if t < ZERO { -s } else { s })
        };
        for x in [
            i32::MIN,
            i32::MIN + 1,
            -tau.0 - 1,
            -tau.0,
            -tau.0 + 1,
            -PI.0 - 1,
            -PI.0,
            -PI.0 + 1,
            -HALF_PI.0 - 1,
            -HALF_PI.0,
            -HALF_PI.0 + 1,
            -1,
            0,
            1,
            q(785398).0 - 1,
            q(785398).0,
            q(785398).0 + 1,
            HALF_PI.0 - 1,
            HALF_PI.0,
            HALF_PI.0 + 1,
            PI.0 - 1,
            PI.0,
            PI.0 + 1,
            tau.0 - 1,
            tau.0,
            tau.0 + 1,
            i32::MAX,
        ] {
            assert_eq!(Q(x).wrap().0, old_wrap(Q(x)).0, "wrap {x}");
            let (c1, s1) = Q(x).trig();
            let (c2, s2) = old_trig(Q(x));
            assert_eq!((c1.0, s1.0), (c2.0, s2.0), "trig {x}");
        }
        let mut x = -PI.0;
        while x < PI.0 {
            let (c1, s1) = Q(x).trig();
            let (c2, s2) = old_trig(Q(x));
            assert_eq!((c1.0, s1.0), (c2.0, s2.0), "sweep {x}");
            x = x.saturating_add(16_384);
        }
    }

    #[test]
    fn q_accel_and_constants_match_exact() {
        for a in -25599..=25599 {
            assert_eq!(q_accel(a).0, q(a * 5000).0, "a={a}");
        }
        assert_eq!(DT_2000.0, q(2000).0);
        assert_eq!(DT_2500.0, q(2500).0);
        assert_eq!(SMOOTH_2000.0, DT_2000.ratio(Q(q(70000).0 + DT_2000.0)).0);
        assert_eq!(SMOOTH_2500.0, DT_2500.ratio(Q(q(70000).0 + DT_2500.0)).0);
    }
}
