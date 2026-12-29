//! Small functions, compiled for the board and for the PC. Both must give the same bits.
macro_rules! proofs {
    ($($name:ident($a:ident, $b:ident, $c:ident, $d:ident) $body:block)*) => {
        $(
            #[no_mangle]
            #[inline(never)]
            pub extern "C" fn $name($a: u32, $b: u32, $c: u32, $d: u32) -> u64 $body
        )*
        #[allow(dead_code)]
        pub type Proof = extern "C" fn(u32, u32, u32, u32) -> u64;
        #[allow(dead_code)]
        pub const ALL: &[(&str, Proof)] = &[$((stringify!($name), $name as Proof)),*];
    };
}

fn pair(low: u32, high: u32) -> u64 {
    u64::from(high) << 32 | u64::from(low)
}
// The bits of a NaN may differ, not the fact.
fn float(x: f32) -> u32 {
    if x.is_nan() {
        0x7fc0_0000
    } else {
        x.to_bits()
    }
}
fn double(x: f64) -> u64 {
    if x.is_nan() {
        0x7ff8 << 48
    } else {
        x.to_bits()
    }
}
fn hide<T>(x: T) -> T {
    core::hint::black_box(x)
}

/// All forms that move the base register. Returns the last word read and the total move.
#[cfg(target_arch = "arm")]
fn indexed(m: &mut [u32; 4], x: u32) -> (u32, u32) {
    let start = m.as_mut_ptr() as u32;
    let mut end = start;
    let last: u32;
    unsafe {
        core::arch::asm!(
            "strb {x}, [{p}], #1", "strb {x}, [{p}, #4]!", "strh {x}, [{p}], #3",
            "strh {x}, [{p}, #-2]!", "ldr {y}, [{p}, #2]!", "str {y}, [{p}], #4",
            "ldr {y}, [{p}], #-8", "ldr {z}, [{p}, #-4]!", "eor {y}, {y}, {z}, ror #3",
            "ldrb {z}, [{p}], #3", "add {y}, {y}, {z}", "ldrsh {z}, [{p}, #-1]!", "eor {y}, {y}, {z}",
            "ldrsh {z}, [{p}], #6", "add {y}, {y}, {z}", "ldrsh {z}, [{p}, #-2]", "eor {y}, {y}, {z}",
            p = inout(reg) end, x = in(reg) x, y = out(reg) last, z = out(reg) _,
        );
    }
    (last, end.wrapping_sub(start))
}
#[cfg(not(target_arch = "arm"))]
fn indexed(m: &mut [u32; 4], x: u32) -> (u32, u32) {
    let mut b = [0; 16];
    for (to, word) in b.as_chunks_mut::<4>().0.iter_mut().zip(*m) {
        *to = word.to_le_bytes();
    }
    let word = |b: &[u8; 16], i: usize| u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
    (b[0], b[5]) = (x as u8, x as u8);
    // Halfwords at 5 then, after +3 -2, at 6. Word at 8, then 12, then back to 0. At last byte 0 and halfword 2.
    b[5..7].copy_from_slice(&(x as u16).to_le_bytes());
    b[6..8].copy_from_slice(&(x as u16).to_le_bytes());
    let last = (word(&b, 12) ^ word(&b, 0).rotate_right(3)).wrapping_add(b[0].into());
    // Halfword 2 twice, then 6 seen from 8.
    let half = |i: usize| i16::from_le_bytes([b[i], b[i + 1]]) as i32 as u32;
    let last = (last ^ half(2)).wrapping_add(half(2)) ^ half(6);
    for (to, from) in m.iter_mut().zip(b.as_chunks::<4>().0) {
        *to = u32::from_le_bytes(*from);
    }
    (last, 8)
}

/// Operands shifted by a constant, with the carry in and out.
#[cfg(target_arch = "arm")]
fn shifted(a: u32, b: u32) -> u32 {
    let o: u32;
    unsafe {
        core::arch::asm!(
            "ands {t}, {a}, {b}, lsl #5", "adc {o}, {t}, #0",
            "bic {t}, {a}, {b}, asr #9", "eor {o}, {o}, {t}",
            "orr {t}, {a}, {b}, asr #9", "add {o}, {o}, {t}",
            "add {t}, {a}, {b}, asr #31", "eor {o}, {o}, {t}",
            "sub {t}, {a}, {b}, asr #4", "add {o}, {o}, {t}",
            "adds {t}, {a}, {b}", "adc {o}, {o}, {b}, asr #3",
            "subs {t}, {a}, {b}", "sbcs {t}, {o}, {b}, asr #3", "adc {o}, {t}, #0",
            "it mi", "addmi {o}, {o}, #9", "it vs", "addvs {o}, {o}, #17",
            "sxth.w {t}, {a}", "eor {o}, {o}, {t}", "uxth.w {t}, {b}", "add {o}, {o}, {t}",
            "bics.w {t}, {a}, {b}", "it eq", "addeq {o}, {o}, #3", "eor {o}, {o}, {t}",
            a = in(reg) a, b = in(reg) b, t = out(reg) _, o = out(reg) o,
        );
    }
    o
}
#[cfg(not(target_arch = "arm"))]
fn shifted(a: u32, b: u32) -> u32 {
    let asr = |n: u32| (b as i32 >> n) as u32;
    let mut o = (a & b << 5).wrapping_add(b >> 27 & 1);
    o ^= a & !asr(9);
    o = o.wrapping_add(a | asr(9));
    o ^= a.wrapping_add(asr(31));
    o = o.wrapping_add(a.wrapping_sub(asr(4)));
    let carry = u32::from(a.checked_add(b).is_none());
    o = o.wrapping_add(asr(3)).wrapping_add(carry);
    // o - (b >> 3) - 1 if a < b: once unsigned for the carry, once signed for the overflow.
    let borrow = a < b;
    let wide = i64::from(o) - i64::from(asr(3)) - i64::from(borrow);
    let signed = i64::from(o as i32) - i64::from(b as i32 >> 3) - i64::from(borrow);
    let x = wide as u32;
    o = x.wrapping_add(u32::from(wide >= 0));
    o = o.wrapping_add(if x >> 31 != 0 { 9 } else { 0 });
    o = o.wrapping_add(if i32::try_from(signed).is_err() {
        17
    } else {
        0
    });
    o ^= a as i16 as i32 as u32;
    o = o.wrapping_add(b & 0xffff);
    o.wrapping_add(if a & !b == 0 { 3 } else { 0 }) ^ (a & !b)
}

/// Signed saturation, with both shifts.
#[cfg(target_arch = "arm")]
fn saturated(x: u32, y: u32) -> u32 {
    let (a, b, c, d): (u32, u32, u32, u32);
    unsafe {
        core::arch::asm!(
            "ssat {a}, #16, {x}", "ssat {b}, #9, {y}, lsl #3",
            "ssat {c}, #5, {x}, asr #20", "ssat {d}, #32, {y}, asr #1",
            x = in(reg) x, y = in(reg) y,
            a = out(reg) a, b = out(reg) b, c = out(reg) c, d = out(reg) d,
        );
    }
    a ^ b.rotate_left(8) ^ c.rotate_left(16) ^ d.rotate_left(24)
}
#[cfg(not(target_arch = "arm"))]
fn saturated(x: u32, y: u32) -> u32 {
    let a = (x as i32).clamp(-32768, 32767);
    let b = ((y << 3) as i32).clamp(-256, 255);
    let c = (x as i32 >> 20).clamp(-16, 15);
    let d = y as i32 >> 1;
    [(a, 0), (b, 8), (c, 16), (d, 24)]
        .iter()
        .fold(0, |s, &(v, n)| s ^ (v as u32).rotate_left(n))
}

/// 16-bit stores at a base plus a register.
#[cfg(target_arch = "arm")]
fn registers(m: &mut [u32; 2], x: u32, y: u32) -> u32 {
    let last: u32;
    unsafe {
        core::arch::asm!(
            "movs r3, #4", "str r1, [r0, r3]", "movs r3, #2", "strh r2, [r0, r3]",
            "movs r3, #1", "strb r1, [r0, r3]", "ldr r3, [r0, r3]",
            in("r0") m.as_mut_ptr(), in("r1") x, in("r2") y, out("r3") last,
        );
    }
    last
}
#[cfg(not(target_arch = "arm"))]
fn registers(m: &mut [u32; 2], x: u32, y: u32) -> u32 {
    m[1] = x;
    m[0] = m[0] & 0xff | (x & 0xff) << 8 | y << 16;
    m[0] >> 8 | m[1] << 24
}

/// The compiler seldom writes CBNZ in short functions, so it is written here.
#[cfg(target_arch = "arm")]
fn seven_if_zero(x: u32, mut y: u32) -> u32 {
    unsafe {
        core::arch::asm!("cbnz r0, 2f", "adds r1, #7", "2:", in("r0") x, inout("r1") y);
    }
    y
}
#[cfg(not(target_arch = "arm"))]
fn seven_if_zero(x: u32, y: u32) -> u32 {
    y.wrapping_add(if x == 0 { 7 } else { 0 })
}

#[repr(C)]
#[derive(Clone, Copy)]
struct Mixed {
    byte: i8,
    half: i16,
    word: u32,
    bytes: [u8; 6],
    halves: [u16; 5],
    words: [u32; 9],
}

static TABLE: [i16; 16] = [
    3, -7, 1200, -32768, 32767, 0, 5, -1, 77, -4096, 9, 21, -300, 2, 8, 11,
];
static WORDS: [u64; 4] = [
    0x0123_4567_89ab_cdef,
    1,
    0xffff_0000_ffff_0000,
    0x8000_0000_0000_0001,
];

proofs! {
    p_add64(a, b, c, d) { pair(a, b).wrapping_add(pair(c, d)) }
    p_sub64(a, b, c, d) { pair(a, b).wrapping_sub(pair(c, d)) }
    p_mul64(a, b, c, d) { pair(a, b).wrapping_mul(pair(c, d)) }
    p_div64(a, b, c, d) { pair(a, b).checked_div(pair(c, d >> (a & 31))).unwrap_or(7) }
    p_rem64(a, b, c, d) { (pair(a, b) as i64).checked_rem(pair(c, d) as i64).unwrap_or(7) as u64 }
    p_neg64(a, b, c, d) { (pair(a, b) as i64).wrapping_neg() as u64 ^ pair(d, c) }
    p_shift64(a, b, c, d) {
        let x = pair(a, b);
        (x << (c & 63)) ^ (x >> (d & 63)) ^ ((x as i64) >> (c >> 8 & 63)) as u64
    }
    p_order64(a, b, c, d) {
        let (x, y) = (pair(a, b), pair(c, d));
        let signed = (x as i64) < (y as i64);
        pair(u32::from(x < y) | u32::from(signed) << 1, u32::from(x == y) | u32::from(x > y) << 1)
    }
    p_mix(a, b, c, d) {
        pair((a & !b | c) ^ d, (a | !b) & (c ^ !d)) ^ pair(!(a & 0xff00), b & !0x00ff_00ff | 0x4400)
    }
    p_carry(a, b, c, d) {
        let (x, one) = a.overflowing_add(b);
        let (y, two) = c.overflowing_sub(d);
        pair(x.wrapping_add(u32::from(two)), y ^ u32::from(one) << 5)
    }
    p_checked(a, b, c, d) {
        let (a, b, c, d) = (a as i32, b as i32, c as i32, d as i32);
        let x = a.checked_add(b).unwrap_or(5).saturating_sub(c);
        let y = c.checked_mul(d).or(a.checked_sub(d)).unwrap_or(-9).saturating_add(b);
        pair(x as u32, y as u32)
    }
    p_accumulate(a, b, c, d) {
        let u = u64::from(a) * u64::from(b);
        let u = u.wrapping_add(u64::from(c) * u64::from(d));
        let s = i64::from(a as i32) * i64::from(c as i32);
        let s = s.wrapping_add(i64::from(b as i32) * i64::from(d as i32));
        u ^ s as u64
    }
    p_multiply(a, b, c, d) {
        pair(a.wrapping_mul(b).wrapping_add(c), c.wrapping_sub(a.wrapping_mul(d)))
    }
    p_scale(a, b, c, d) {
        // The Q31 product of an integer kernel, with rounding.
        let q = |x: u32, y: u32| (i64::from(x as i32) * i64::from(y as i32) + (1 << 30) >> 31) as u32;
        pair(q(a, b), q(c, d))
    }
    p_divide(a, b, c, d) {
        let u = a.checked_div(b >> (c & 31)).unwrap_or(1);
        let s = (c as i32).checked_div(d as i32 >> (a & 31)).unwrap_or(2);
        pair(u, s as u32)
    }
    p_remainder(a, b, c, d) {
        let u = a.checked_rem(b >> (c & 31)).unwrap_or(1);
        let s = (c as i32).checked_rem(d as i32 >> (a & 31)).unwrap_or(2);
        pair(u, s as u32)
    }
    p_shift(a, b, c, d) {
        let x = a.checked_shl(b & 63).unwrap_or(3) ^ (c as i32 >> (d & 31)) as u32;
        let y = b.checked_shr(a & 63).unwrap_or(4).wrapping_add(c.rotate_right(d));
        pair(x, y)
    }
    p_shift_fixed(a, b, c, d) {
        let x = a.wrapping_add(b << 5) ^ (c as i32 >> 7) as u32 ^ d.rotate_right(13);
        let y = a.wrapping_sub(b >> 9) & !(c << 3) | (d >> 1);
        pair(x, y.wrapping_sub(x << 2))
    }
    p_count(a, b, c, d) {
        pair(a.leading_zeros() + b.trailing_zeros() * 64, c.count_ones() ^ d.reverse_bits())
    }
    p_reverse(a, b, c, d) {
        let half = u32::from((b as u16).swap_bytes());
        let sign = i32::from((c as i16).swap_bytes()) as u32;
        let both = d.swap_bytes().rotate_right(16);
        pair(a.swap_bytes() ^ half, sign ^ both)
    }
    p_fields(a, b, c, d) {
        let x = a >> 5 & 0x7ff | b << 11 & 0x3f_f800;
        let y = (c << 9) as i32 >> 20;
        pair(x ^ (d & !0x000f_ff00), (y as u32).wrapping_add(d >> 28))
    }
    p_extend(a, b, c, d) {
        let x = (a as i8 as i32).wrapping_mul(b as i16 as i32);
        let y = u32::from(c as u8).wrapping_add(u32::from(d as u16)).wrapping_mul(3);
        pair(x as u32, y ^ (a >> 8) as i8 as i32 as u32 ^ u32::from((b >> 16) as u8))
    }
    p_memory(a, b, c, d) {
        let mut m = hide(Mixed {
            byte: a as i8,
            half: b as i16,
            word: c,
            bytes: d.to_le_bytes().map(|x| x ^ 1).iter().chain(&[9, 8]).fold([0; 6], |mut s, &x| {
                s.rotate_left(1);
                s[5] = x;
                s
            }),
            halves: [a as u16, (a >> 16) as u16, b as u16, 7, 9],
            words: [a, b, c, d, a ^ b, b ^ c, c ^ d, 5, 6],
        });
        let i = (a % 9) as usize;
        let j = (b % 5) as usize;
        m.words[i] = m.words[(i + 4) % 9].wrapping_add(m.half as i32 as u32);
        m.halves[j] ^= m.halves[(j + 2) % 5];
        m.bytes[j] = m.bytes[j + 1].wrapping_sub(3);
        let n = hide(m);
        let signed = hide([n.half, n.halves[1] as i16, n.halves[j] as i16]);
        let small = hide([n.byte, n.bytes[2] as i8, n.bytes[j] as i8]);
        let mut x = signed[(c % 3) as usize] as i32 as u32 ^ small[(d % 3) as usize] as i32 as u32;
        for w in n.words {
            x = x.rotate_left(5) ^ w;
        }
        let y = n.bytes.iter().fold(n.word, |s, &b| s.wrapping_mul(31).wrapping_add(b.into()));
        pair(x, y ^ n.halves.iter().fold(0, |s, &h| s << 3 ^ u32::from(h)))
    }
    p_unaligned(a, b, c, d) {
        let mut m = hide([0u8; 20]);
        let i = (d % 8) as usize;
        m[i..i + 4].copy_from_slice(&a.to_le_bytes());
        m[i + 5..i + 7].copy_from_slice(&(b as u16).to_be_bytes());
        m[i + 8..i + 12].copy_from_slice(&c.to_be_bytes());
        let m = hide(m);
        let word = |i: usize| u32::from_le_bytes([m[i], m[i + 1], m[i + 2], m[i + 3]]);
        let half = i16::from_le_bytes([m[i + 5], m[i + 6]]);
        pair(word(i) ^ word(i + 2), word(i + 7).wrapping_add(half as i32 as u32))
    }
    p_table(a, b, c, d) {
        let x = i32::from(TABLE[(a & 15) as usize]) - i32::from(TABLE[(b & 15) as usize]);
        WORDS[(c & 3) as usize].wrapping_add(WORDS[(d & 3) as usize]) ^ x as u64
    }
    p_choice(a, b, c, d) {
        let x = match a & 15 {
            0 => b.wrapping_mul(c),
            1 => b ^ d.rotate_left(3),
            2 => c.wrapping_sub(d) / 3,
            3 => (b as i32 / 10) as u32,
            4 => b.leading_zeros(),
            5 => hide(d).wrapping_add(1),
            6 => c | 0x10,
            7 => hide(b) & hide(c),
            8 => d % 1000,
            _ => return pair(b, a),
        };
        pair(x, x >> 3)
    }
    p_conditions(a, b, c, d) {
        let (s, t) = (a as i32, b as i32);
        let mut x = if s < t { c } else { d };
        x = x.wrapping_add(if a < b { 3 } else { 0xffff_fff0 });
        x ^= if s <= t - (t & 1) { 0x55 } else { 0x0aa0 };
        x = if a > d { x << 1 } else { !x };
        if s < 0 { x = x.wrapping_sub(b) }
        if s >= t && a != c { x |= 1 }
        if c >= d { x ^= 0x8000 }
        pair(x, s.clamp(-1000, 1000) as u32 ^ t.max(d as i32) as u32 ^ b.min(c))
    }
    p_pointer(a, b, c, d) {
        let steps: [fn(u32, u32) -> u32; 3] = [u32::wrapping_mul, u32::wrapping_sub, |x, y| x ^ y];
        let [f, g] = hide([steps[(c % 3) as usize], steps[(d % 3) as usize]]);
        pair(f(a, b), g(b, c))
    }
    p_halves(a, b, c, d) {
        let mut h = hide([a as u16, b as u16, c as u16, d as u16]);
        let p = hide(&mut h);
        p[1] = p[1].wrapping_add(p[0]);
        p[3] ^= p[2];
        let h = hide(&h);
        pair(u32::from(h[0]) << 16 | u32::from(h[1]), u32::from(h[2]) << 16 | u32::from(h[3]))
    }
    p_list(a, b, c, d) {
        // Walk a chain until zero.
        let chain = hide([a & 7, b & 7, c & 7, d & 7, a >> 8 & 7, b >> 8 & 7, c >> 8 & 7, 0]);
        let (mut at, mut steps) = (chain[(d >> 8 & 7) as usize], 0);
        while at != 0 && steps < 20 {
            if chain[at as usize] != 0 {
                steps += hide(1);
            }
            at = chain[at as usize];
            steps += 1;
        }
        pair(at, steps)
    }
    p_shifted(a, b, c, d) { pair(shifted(a, b), shifted(c, d)) }
    p_saturated(a, b, c, d) { pair(saturated(a, b), saturated(c, d)) }
    p_registers(a, b, c, d) {
        let mut m = hide([a, b]);
        let last = registers(&mut m, c, d);
        pair(hide(m)[0] ^ last, m[1])
    }
    p_indexed(a, b, c, d) {
        let mut m = hide([a, b, c, d]);
        let (last, moved) = indexed(&mut m, b ^ c);
        let m = hide(m);
        pair(m[0] ^ m[1].rotate_left(9) ^ m[2].rotate_left(20), m[3] ^ last ^ moved)
    }
    p_not_zero(a, b, c, d) {
        pair(seven_if_zero(a & 3, b), seven_if_zero(c, d))
    }
    p_sort(a, b, c, d) {
        let mut v = [a, b, c, d, a ^ c, b ^ d, a.wrapping_add(d), 12, a % 100, d % 7];
        for i in 1..v.len() {
            let mut j = i;
            while j > 0 && v[j - 1] > v[j] {
                v.swap(j - 1, j);
                j -= 1;
            }
        }
        v.iter().fold(0, |s: u64, &x| s.wrapping_mul(1_000_003) ^ u64::from(x))
    }
    p_copy(a, b, c, d) {
        let mut v = hide([a, b, c, d, !a, !b, !c, !d, a, c, b, d]);
        let (from, to, n) = ((a % 6) as usize, (b % 6) as usize, (c % 7) as usize);
        v.copy_within(from..from + n, to);
        let w = hide(v);
        w.iter().fold(0, |s: u64, &x| s.rotate_left(7) ^ u64::from(x))
    }
    p_crc(a, b, c, d) {
        let mut crc = !0u32;
        for word in [a, b, c, d] {
            for byte in word.to_le_bytes() {
                crc ^= u32::from(byte);
                for _ in 0..8 {
                    crc = crc >> 1 ^ if crc & 1 != 0 { 0xedb8_8320 } else { 0 };
                }
            }
        }
        pair(crc, !crc)
    }
    p_root(a, b, c, d) {
        let (mut x, mut root) = (pair(a, b), 0);
        let mut bit = 1u64 << 62;
        while bit != 0 {
            if x >= root + bit {
                x -= root + bit;
                root = (root >> 1) + bit;
            } else {
                root >>= 1;
            }
            bit >>= 2;
        }
        root ^ u64::from(c ^ d) << 32
    }
    p_float_add(a, b, c, d) {
        let f = f32::from_bits;
        pair(float(f(a) + f(b)), float(f(c) - f(d)))
    }
    p_float_multiply(a, b, c, d) {
        let f = f32::from_bits;
        pair(float(f(a) * f(b)), float(f(c) / f(d)))
    }
    p_float_order(a, b, c, d) {
        let (a, b, c, d) = (f32::from_bits(a), f32::from_bits(b), f32::from_bits(c), f32::from_bits(d));
        let x = u32::from(a < b) | u32::from(a <= c) << 1 | u32::from(b == d) << 2 | u32::from(c > d) << 3;
        pair(x | u32::from(a >= d) << 4 | u32::from(a.is_nan()) << 5, float(b.abs().sqrt_like(c)))
    }
    p_float_convert(a, b, c, d) {
        let x = f32::from_bits(a) as i32 as u32 ^ f32::from_bits(b) as u32;
        pair(x, float(c as i32 as f32 + d as f32))
    }
    p_double(a, b, c, d) {
        let (x, y) = (f64::from_bits(pair(a, b)), f64::from_bits(pair(c, d)));
        double(x * y + x) ^ double(x / y - y) ^ u64::from(float(x as f32)) ^ u64::from(x < y)
    }
    p_extra(a, b, c, d) {
        pair(extra(a, b, c), d)
    }
}

/// Extra Thumb-2 encodings emitted by optimized integer kernels.
#[cfg(target_arch = "arm")]
fn extra(a: u32, b: u32, c: u32) -> u32 {
    let mut buf = [0u8; 4];
    let o: u32;
    let idx = c & 3;
    let ptr = buf.as_mut_ptr();
    unsafe {
        core::arch::asm!(
            "adds.w r3, r0, r1",
            "adcs {t1}, r0, #7",
            "it cs",
            "addcs {t1}, {t1}, #19",
            "orrs.w {t2}, r0, r1, asr #5",
            "it eq",
            "addeq {t2}, {t2}, #29",
            "eors.w {t3}, r0, r1, asr #5",
            "it mi",
            "addmi {t3}, {t3}, #31",
            "adds.w {t4}, r0, r1, lsr #5",
            "it cs",
            "addcs {t4}, {t4}, #41",
            "rsb.w r3, r0, r1, lsr #5",
            "tst.n r0, r1",
            "it ne",
            "addne r3, r3, #43",
            "asrs.n r0, r1, #3",
            "add r3, r3, r0",
            "strb.n r0, [{ptr}, #1]",
            "tbh [pc, {idx}, lsl #1]",
            "20:",
            ".hword (21f - 20b) / 2",
            ".hword (22f - 20b) / 2",
            ".hword (23f - 20b) / 2",
            ".hword (24f - 20b) / 2",
            "21:",
            "add r3, r3, #11",
            "b 25f",
            "22:",
            "add r3, r3, #23",
            "b 25f",
            "23:",
            "add r3, r3, #37",
            "b 25f",
            "24:",
            "add r3, r3, #53",
            "25:",
            "eor r3, r3, {t1}",
            "add r3, r3, {t2}",
            "eor r3, r3, {t3}",
            "add r3, r3, {t4}",
            inlateout("r0") a => _,
            in("r1") b,
            idx = in(reg) idx,
            ptr = in(reg) ptr,
            out("r3") o,
            t1 = out(reg) _,
            t2 = out(reg) _,
            t3 = out(reg) _,
            t4 = out(reg) _,
        );
    }
    o.wrapping_add(u32::from(buf[1]))
}
#[cfg(not(target_arch = "arm"))]
fn extra(a: u32, b: u32, c: u32) -> u32 {
    let asr5 = (b as i32 >> 5) as u32;
    let lsr5 = b >> 5;
    let (sum0, c0) = a.overflowing_add(b);
    let _ = sum0;
    let (mut t1, c1) = a.overflowing_add(7);
    let (t1b, c2) = t1.overflowing_add(u32::from(c0));
    t1 = t1b;
    if c1 || c2 {
        t1 = t1.wrapping_add(19);
    }
    let mut t2 = a | asr5;
    if t2 == 0 {
        t2 = t2.wrapping_add(29);
    }
    let mut t3 = a ^ asr5;
    if t3 >> 31 != 0 {
        t3 = t3.wrapping_add(31);
    }
    let (mut t4, c4) = a.overflowing_add(lsr5);
    if c4 {
        t4 = t4.wrapping_add(41);
    }
    let mut r3 = lsr5.wrapping_sub(a);
    if a & b != 0 {
        r3 = r3.wrapping_add(43);
    }
    let r0 = (b as i32 >> 3) as u32;
    r3 = r3.wrapping_add(r0);
    let buf1 = r0 as u8;
    r3 = r3.wrapping_add([11, 23, 37, 53][(c & 3) as usize]);
    r3 = (r3 ^ t1).wrapping_add(t2);
    r3 = (r3 ^ t3).wrapping_add(t4);
    r3.wrapping_add(u32::from(buf1))
}

trait SqrtLike {
    fn sqrt_like(self, other: f32) -> f32;
}
impl SqrtLike for f32 {
    // Three Newton steps: a chain of float operations on ordinary values.
    fn sqrt_like(self, other: f32) -> f32 {
        let mut x = 1.0 + self * 0.5;
        for _ in 0..3 {
            x = 0.5 * (x + self / x);
        }
        x.clamp(-1e6, 1e6) + other * 0.001
    }
}
