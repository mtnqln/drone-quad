//! `#![no_std] #![no_main]` Cortex-M3 cycle probe for the three research prototypes.
//! Compiled with `sh software/research/probe/build.sh "$PWD/software/build/research-m3"`.
#![no_std]
#![no_main]

#[path = "../src/fixed_math.rs"]
#[allow(dead_code)]
mod fixed_math;

use fixed_math::{AdaptiveFixed, AnfFixed, FtcFixed, KfFixed};

static mut ANF: Option<AnfFixed> = None;
static mut ADAPT: Option<AdaptiveFixed> = None;
static mut FTC: Option<FtcFixed> = None;
static mut KF: Option<KfFixed> = None;

#[no_mangle]
#[inline(never)]
pub unsafe extern "C" fn setup() -> u32 {
    let anf = &mut *core::ptr::addr_of_mut!(ANF);
    *anf = Some(AnfFixed::new_2khz(
        262_313_168, // cos(2*pi*68/2000) in Q28
        183_707_136, // cos(2*pi*260/2000)
        266_492_256, // cos(2*pi*38/2000)
        241_591_910, // alpha_f = 0.90
        265_751_101, // lambda = 0.990
        265_751_101, // gamma = 0.990
        227_203_752, // r^2 = 0.92^2 = 0.8464
        240_443_520, // hp_alpha for 35 Hz at 2 kHz
        1_000,
    ));
    let adapt = &mut *core::ptr::addr_of_mut!(ADAPT);
    *adapt = Some(AdaptiveFixed {
        one_m_alpha_m: 332_219, // 1 - exp(-0.0005/0.025) Q24
        one_m_alpha_f: 50_256,  // 1 - exp(-6*0.0005) Q24
        dt_q24: 8_389,          // 0.0005 Q24
        b_q24: [100_000_000, 100_000_000, 5_000_000],
        inv_b_q24: [27_307, 27_307, 524_288],
        damp_q24: [4_220_000, 4_220_000, 2_144_000],
        a_s_q24: -335_544_320,  // -20.0 Q24
        adapt_gain_q24: 129_986_560, // ~1990 / 256 in Q16
        u_max_q24: [3_355_443, 3_355_443, 1_677_722],
        u_act: [0; 3],
        w_hat: [0; 3],
        h_hat: [0; 3],
        u_ad: [0; 3],
    });
    let ftc = &mut *core::ptr::addr_of_mut!(FTC);
    *ftc = Some(FtcFixed {
        q: [1 << 24, 0, 0, 0],
        half_dt_q24: 4_194,
        kp_q24: 5_872_026, // 0.35 Q24
        kd_q24: 1_006_633, // 0.06 Q24
        gyro_x_gain_q24: 26_000,
        gyro_y_gain_q24: -26_000,
        base_throttle_q24: 5_552_208, // 0.95 * hover (grand) Q24
    });
    let kf = &mut *core::ptr::addr_of_mut!(KF);
    *kf = Some(KfFixed::new(131, [102_400, 102_400, 16_384], [628_000, 628_000, 28_800]));
    1
}

/// Args: `[gx, gy, gz, eff_x, eff_y, az, u_norm, fail_idx]` (all Q16 except fail_idx).
#[no_mangle]
#[inline(never)]
pub unsafe extern "C" fn step_anf(words: *const u32, count: u32) -> u32 {
    let anf = &mut *core::ptr::addr_of_mut!(ANF);
    let (Some(a), true) = (anf, count >= 3) else {
        return 0;
    };
    let g = [*words as i32, *words.add(1) as i32, *words.add(2) as i32];
    a.step(g)[0] as u32
}

#[no_mangle]
#[inline(never)]
pub unsafe extern "C" fn step_adaptive(words: *const u32, count: u32) -> u32 {
    let adapt = &mut *core::ptr::addr_of_mut!(ADAPT);
    let (Some(a), true) = (adapt, count >= 5) else {
        return 0;
    };
    // Shift Q16 -> Q24 (<< 8).
    let g = [
        (*words as i32) << 8,
        (*words.add(1) as i32) << 8,
        (*words.add(2) as i32) << 8,
    ];
    let eff = [
        (*words.add(3) as i32) << 8,
        (*words.add(4) as i32) << 8,
        0,
    ];
    a.step(g, eff, false)[0] as u32
}

#[no_mangle]
#[inline(never)]
pub unsafe extern "C" fn step_ftc(words: *const u32, count: u32) -> u32 {
    let ftc = &mut *core::ptr::addr_of_mut!(FTC);
    let (Some(f), true) = (ftc, count >= 8) else {
        return 0;
    };
    let g = [
        (*words as i32) << 8,
        (*words.add(1) as i32) << 8,
        (*words.add(2) as i32) << 8,
    ];
    let fail = (*words.add(7) & 3) as u8;
    let m = f.step(g, Some(fail));
    m[0] as u32 + ((m[1] as u32) << 16)
}

#[no_mangle]
#[inline(never)]
pub unsafe extern "C" fn step_kf(words: *const u32, count: u32) -> u32 {
    let kf = &mut *core::ptr::addr_of_mut!(KF);
    let (Some(k), true) = (kf, count >= 7) else {
        return 0;
    };
    let z = [*words as i32, *words.add(1) as i32, *words.add(5) as i32];
    let u = *words.add(6) as i32;
    k.step(z, [u, u, u, u]);
    k.k[0] as u32
}

#[no_mangle]
#[inline(never)]
pub unsafe extern "C" fn sizes(out: *mut u32) -> u32 {
    if out.is_null() {
        return 0;
    }
    *out = core::mem::size_of::<AnfFixed>() as u32;
    *out.add(1) = core::mem::size_of::<AdaptiveFixed>() as u32;
    *out.add(2) = core::mem::size_of::<FtcFixed>() as u32;
    *out.add(3) = core::mem::size_of::<KfFixed>() as u32;
    4
}

#[no_mangle]
pub unsafe extern "C" fn _start(words: *const u32, count: u32) -> u32 {
    setup();
    step_anf(words, count)
        ^ step_adaptive(words, count)
        ^ step_ftc(words, count)
        ^ step_kf(words, count)
        ^ sizes(core::ptr::null_mut())
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {
        core::hint::spin_loop()
    }
}
