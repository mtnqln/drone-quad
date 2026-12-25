//! The present 8 kHz tick of `vol/tools/tick.rs`, unchanged, with a start and a list of inputs.
#![no_std]
#![no_main]
use controle::{guard::Request, Mesures, Profil, Sortie, Vol};
use core::hint::black_box;

#[allow(unused_attributes)]
#[path = "../../vol/tools/tick.rs"]
mod present;

static mut KERNEL: Option<Vol<8000>> = None;
static mut OUTPUT: [u32; 13] = [0; 13];

/// Words: descent throttle, drag, filter frequency, three angles, all f32.
#[no_mangle]
#[inline(never)]
pub unsafe extern "C" fn setup(words: *const u32, count: u32) -> u32 {
    if count != 6 {
        return 0;
    }
    let f = |i| f32::from_bits(*words.add(i));
    let kernel = &mut *core::ptr::addr_of_mut!(KERNEL);
    *kernel = Vol::initialiser(Profil {
        gaz_descente: f(0),
        drag: f(1),
        frequence: f(2),
        angles: [f(3), f(4), f(5)],
        bande: None,
    });
    u32::from(kernel.is_some())
}

/// Words: time in µs, gyro, acceleration, radio present, radio on, throttle, axes.
/// Returns the address of 4 motors, 3 angles, 3 gyro, mode, assist, RPM filter.
#[no_mangle]
#[inline(never)]
pub unsafe extern "C" fn step(words: *const u32, count: u32) -> *const u32 {
    let kernel = &mut *core::ptr::addr_of_mut!(KERNEL);
    let (Some(kernel), 13) = (kernel, count) else {
        return core::ptr::null();
    };
    let word = |i| *words.add(i);
    let vector = |i| [i, i + 1, i + 2].map(|i| f32::from_bits(word(i)));
    let sample = Mesures {
        temps_us: word(0).into(),
        imu_us: word(0).into(),
        gyro: vector(1),
        accel: vector(4),
        rpm: None,
        aide_demandee: false,
    };
    let radio = (word(7) != 0).then(|| Request {
        age_us: 0,
        enabled: word(8) != 0,
        throttle: f32::from_bits(word(9)),
        axes: vector(10),
    });
    // Hidden, so that the compiler keeps `tick` as a function of its own.
    let tick: fn(&mut Vol<8000>, &Mesures, Option<Request>) -> Sortie = black_box(present::tick);
    let s = tick(kernel, &sample, radio);
    let output = &mut *core::ptr::addr_of_mut!(OUTPUT);
    let floats = s.moteurs.iter().chain(&s.angles).chain(&s.gyro);
    for (to, x) in output.iter_mut().zip(floats) {
        *to = x.to_bits();
    }
    output[10..].copy_from_slice(&[s.mode as u32, s.assisted.into(), s.regime_suivi.into()]);
    output.as_ptr()
}

/// Keeps both functions in the program.
#[no_mangle]
pub unsafe extern "C" fn _start(words: *const u32, count: u32) -> *const u32 {
    setup(words, count);
    step(words, count)
}
