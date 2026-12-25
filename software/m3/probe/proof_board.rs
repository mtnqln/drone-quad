//! `proof.rs` as a program for the board.
#![no_std]
#![no_main]
#![allow(clippy::precedence)]
mod proof;

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {
        core::hint::spin_loop()
    }
}

/// Keeps every function in the program.
#[no_mangle]
pub extern "C" fn _start(a: u32, b: u32, c: u32, d: u32) -> u64 {
    let i = core::hint::black_box(a) as usize % proof::ALL.len();
    proof::ALL[i].1(a, b, c, d)
}
