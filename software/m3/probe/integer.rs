//! The integer kernel of `fixed`, with a start and a list of inputs.
#![no_std]
#![no_main]
use fixed::{Command, Kernel, Output, Sample, Settings};

static mut KERNEL: Option<Kernel> = None;
static mut OUTPUT: [u32; 13] = [0; 13];

/// Words: loop rate, descent thrust, drag, soft descent.
#[no_mangle]
#[inline(never)]
pub unsafe extern "C" fn setup(words: *const u32, count: u32) -> u32 {
    if count != 4 {
        return 0;
    }
    let word = |i| *words.add(i);
    let kernel = &mut *core::ptr::addr_of_mut!(KERNEL);
    *kernel = Some(Kernel::new(&Settings {
        hz: word(0),
        descent: word(1) as u16,
        drag_milli: word(2) as u16,
        soft_descent: word(3) != 0,
    }));
    1
}

#[no_mangle]
#[inline(never)]
pub fn tick(kernel: &mut Kernel, sample: &Sample, radio: Option<Command>) -> Output {
    kernel.step(sample, radio)
}

/// Words: time and IMU time in µs, gyro, acceleration, bits (gyro valid, acceleration valid,
/// battery read, radio present, radio on), battery in mV, radio age, axes, throttle.
/// Returns the address of 4 motors, armed, mode, reason, level, fault, angles present, 3 angles.
#[no_mangle]
#[inline(never)]
pub unsafe extern "C" fn step(words: *const u32, count: u32) -> *const u32 {
    let kernel = &mut *core::ptr::addr_of_mut!(KERNEL);
    let (Some(kernel), 15) = (kernel, count) else {
        return core::ptr::null();
    };
    let word = |i| *words.add(i);
    let vector = |i| [i, i + 1, i + 2].map(|i| word(i) as i16);
    let bit = |i: u32| word(8) >> i & 1 != 0;
    let sample = Sample {
        time_us: word(0).into(),
        imu_us: word(1).into(),
        gyro: vector(2),
        accel: vector(5),
        gyro_valid: bit(0),
        accel_valid: bit(1),
        battery_mv: bit(2).then(|| word(9) as u16),
    };
    let radio = bit(3).then(|| Command {
        age_us: word(10).into(),
        enabled: bit(4),
        axes: vector(11),
        throttle: word(14) as u16,
    });
    let s = tick(kernel, &sample, radio);
    let output = &mut *core::ptr::addr_of_mut!(OUTPUT);
    let [a, b, c, d] = s.motors.map(u32::from);
    let [x, y, z] = s.angles_urad.unwrap_or_default().map(|x| x as u32);
    let present = s.angles_urad.is_some().into();
    let reason = s.reason.map_or(0, |r| r as u32 + 1);
    let (mode, level, fault) = (s.mode as u32, s.level as u32, s.fault as u32);
    *output = [a, b, c, d, s.armed.into(), mode, reason, level, fault, present, x, y, z];
    output.as_ptr()
}

/// Keeps both functions in the program.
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
