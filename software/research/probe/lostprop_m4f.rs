//! Cortex-M4F probe of the lost propeller code: the same `board.rs` as in the simulation.
#![no_std]
#![no_main]
#[path = "../src/lostprop/board.rs"]
#[allow(dead_code)]
mod board;
use board::{SpinDescent, Watch};

#[no_mangle]
#[inline(never)]
pub fn watch_read(w: &mut Watch, messages: &[Option<f32>; 4]) {
    w.read(*messages, 0.000125);
}
#[no_mangle]
#[inline(never)]
pub fn watch_step(w: &mut Watch, v: &[f32; 9]) -> usize {
    w.step([v[0], v[1], v[2]], v[3], v[4], [v[5], v[6], v[7], v[8]], 0.002)
        .unwrap_or(4)
}
#[no_mangle]
#[inline(never)]
pub fn descent_step(
    d: &mut SpinDescent,
    v: &[f32; 6],
    messages: &[Option<f32>; 4],
    out: &mut [f32; 4],
) -> bool {
    let Some(m) = d.step([v[0], v[1], v[2]], [v[3], v[4], v[5]], *messages, 0.000125) else {
        return false;
    };
    *out = m;
    true
}
#[no_mangle]
pub static SIZES: [usize; 2] = [
    core::mem::size_of::<Watch>(),
    core::mem::size_of::<SpinDescent>(),
];
#[no_mangle]
pub fn _start(w: &mut Watch, d: &mut SpinDescent, v: &[f32; 9], m: &[Option<f32>; 4]) -> usize {
    let mut out = [0.; 4];
    watch_read(w, m);
    let six = [v[0], v[1], v[2], v[3], v[4], v[5]];
    watch_step(w, v) + usize::from(descent_step(d, &six, m, &mut out)) + SIZES[out[0] as usize & 1]
}
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {
        core::hint::spin_loop()
    }
}
