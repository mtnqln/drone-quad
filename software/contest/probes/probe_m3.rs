//! Bare-metal Cortex-M3 (`thumbv7m-none-eabi`) tick probe for `software/m3` cycle measurement.
//!
//! Compile once per controller with `--cfg 'ctrl="present"'` (etc.).
//! ABI matches `software/m3/probe/tick.rs`: `setup(words, count)` and `step(words, count)`.
#![no_std]
#![no_main]

use core::hint::black_box;
use controle::{guard::Request, Mesures, Profil, Sortie};

#[cfg(ctrl = "present")]
type Law = contest::present::PresentLaw;
#[cfg(ctrl = "predictor")]
type Law = contest::present::TunedCascadeLaw;
#[cfg(ctrl = "stick")]
type Law = contest::present::TunedCascadeLaw<true>;
#[cfg(ctrl = "classic")]
type Law = contest::classic::ClassicLaw;
#[cfg(ctrl = "indi")]
type Law = contest::indi::IndiLaw;
#[cfg(ctrl = "indi_adapt")]
type Law = contest::indi::IndiAdaptLaw;

#[cfg(not(any(
    ctrl = "present",
    ctrl = "predictor",
    ctrl = "stick",
    ctrl = "classic",
    ctrl = "indi",
    ctrl = "indi_adapt"
)))]
type Law = contest::present::PresentLaw;

fn make_law(notch_hz: f32) -> Law {
    let prior = contest::indi::DronePrior::new([614.0, 614.0, 32.1], 0.025, notch_hz, Some([40.0, 120.0]));
    #[cfg(ctrl = "predictor")]
    {
        let _ = prior;
        return contest::present::predictor_gains();
    }
    #[cfg(ctrl = "stick")]
    {
        let _ = prior;
        let gains = contest::present::CascadeGains::PRESENT;
        return contest::present::TunedCascadeLaw::with_stick(gains, 0.02);
    }
    #[cfg(ctrl = "classic")]
    {
        let _ = prior;
        return contest::classic::ClassicLaw::new(contest::classic::ClassicParams::DEFAULT);
    }
    #[cfg(ctrl = "indi")]
    {
        return contest::indi::IndiLaw::new(prior, contest::indi::IndiParams::DEFAULT);
    }
    #[cfg(ctrl = "indi_adapt")]
    {
        return contest::indi::IndiAdaptLaw::new(prior, contest::indi::IndiParams::DEFAULT_ADAPT);
    }
    #[cfg(not(any(
        ctrl = "predictor",
        ctrl = "stick",
        ctrl = "classic",
        ctrl = "indi",
        ctrl = "indi_adapt"
    )))]
    {
        let _ = prior;
        contest::present::present()
    }
}

static mut KERNEL: Option<contest::shell::Shell<8000, Law>> = None;
static mut OUTPUT: [u32; 13] = [0; 13];

#[no_mangle]
#[inline(never)]
pub fn tick(
    kernel: &mut contest::shell::Shell<8000, Law>,
    sample: &Mesures,
    pilot: Option<Request>,
) -> Sortie {
    kernel.pas(*sample, pilot, None)
}

/// Words: descent throttle, drag, filter frequency, three angles, all f32.
/// # Safety
/// Pointer must reference `count` valid initialized `u32` words.
#[no_mangle]
#[inline(never)]
pub unsafe extern "C" fn setup(words: *const u32, count: u32) -> u32 {
    if count != 6 {
        return 0;
    }
    let f = |i| f32::from_bits(*words.add(i));
    let kernel = &mut *core::ptr::addr_of_mut!(KERNEL);
    *kernel = contest::shell::Shell::initialiser(
        Profil {
            gaz_descente: f(0),
            drag: f(1),
            frequence: f(2),
            angles: [f(3), f(4), f(5)],
            bande: Some([40.0, 120.0]),
        },
        make_law(f(2)),
    )
    .map(|k| k.with_soft_descent());
    u32::from(kernel.is_some())
}

/// Words: time in us, gyro(3), accel(3), radio_present, radio_on, throttle, axes(3).
/// Returns pointer to 4 motors, 3 angles, 3 gyro, mode, assisted, rpm_tracked.
/// # Safety
/// Pointer must reference `count` valid initialized `u32` words.
#[no_mangle]
#[inline(never)]
pub unsafe extern "C" fn step(words: *const u32, count: u32) -> *const u32 {
    let kernel = &mut *core::ptr::addr_of_mut!(KERNEL);
    let (Some(kernel), 13) = (kernel, count) else {
        return core::ptr::null();
    };
    let word = |i| *words.add(i);
    let vector = |i| [i, i + 1, i + 2].map(|idx| f32::from_bits(word(idx)));
    let t_us = word(0).into();
    let sample = Mesures {
        temps_us: t_us,
        imu_us: t_us,
        gyro: vector(1),
        accel: vector(4),
        rpm: Some((t_us, 4400.0)),
        aide_demandee: false,
    };
    let radio = (word(7) != 0).then(|| Request {
        age_us: 0,
        enabled: word(8) != 0,
        throttle: f32::from_bits(word(9)),
        axes: vector(10),
    });
    let f: fn(&mut contest::shell::Shell<8000, Law>, &Mesures, Option<Request>) -> Sortie =
        black_box(tick);
    let s = f(kernel, &sample, radio);
    let output = &mut *core::ptr::addr_of_mut!(OUTPUT);
    let floats = s.moteurs.iter().chain(&s.angles).chain(&s.gyro);
    for (to, x) in output.iter_mut().zip(floats) {
        *to = x.to_bits();
    }
    output[10..].copy_from_slice(&[s.mode as u32, s.assisted.into(), s.regime_suivi.into()]);
    output.as_ptr()
}

#[no_mangle]
pub unsafe extern "C" fn _start(words: *const u32, count: u32) -> *const u32 {
    setup(words, count);
    step(words, count)
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {
        core::hint::spin_loop()
    }
}
