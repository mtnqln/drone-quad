//! OneShot125 hardware motor output on TIM3 (4 channels, One-Pulse Mode + PWM mode 2).
//!
//! **Compiled ONLY when `--features motors` is enabled.**
//! In One-Pulse Mode (`CR1.OPM = 1`) with PWM mode 2 (`OCxM = 111`), all outputs rest LOW at
//! `CNT = 0`, emit a single pulse from `CCR` to `ARR`, and return LOW automatically when the
//! counter stops — so a stalled loop never repeats an old pulse or leaves a pin HIGH.

use super::*;
use board_f103::{pins::MOTOR_PINS, TIM3_PSC};
use drivers::oneshot125::Timing;

/// Initializes TIM3 in One-Pulse Mode with all four outputs parked LOW (`off_compare`).
pub fn init(timing: Timing) {
    // Enable TIM3 clock on APB1 (bit 1).
    RCC.modify(0x1c, 0, 1 << 1);
    let _ = RCC.read(0x1c);

    TIM3.write(0x00, 0); // CEN = 0 while configuring
    TIM3.write(0x28, u32::from(TIM3_PSC));
    TIM3.write(0x2c, u32::from(timing.arr()));

    let off = u32::from(timing.off_compare());
    TIM3.write(0x34, off);
    TIM3.write(0x38, off);
    TIM3.write(0x3c, off);
    TIM3.write(0x40, off);

    // PWM mode 2 (OCxM = 111) + preload enable (OCxPE = 1) on CH1..CH4 (RM0008 §15.4.7–8).
    TIM3.write(0x18, 0x7878);
    TIM3.write(0x1c, 0x7878);
    // Enable CH1..CH4 active-high outputs (CC1E..CC4E).
    TIM3.write(0x20, 0x1111);
    // ARPE (bit 7) + OPM One-Pulse Mode (bit 3); counter stays stopped.
    TIM3.write(0x00, (1 << 7) | (1 << 3));
    TIM3.write(0x14, 1); // UG: latch shadow registers while outputs stay LOW

    // Switch motor pads to TIM3 AF push-pull only after TIM3 is parked LOW.
    for &pin in &MOTOR_PINS {
        gpio_mode(pin, GPIO_AF_PP_50MHZ);
    }
}

/// Fires one synchronized OneShot125 pulse across all four motors.
/// Returns `false` if the previous pulse is still running (caller must treat as a fault).
pub fn emit(compares: [u16; 4]) -> bool {
    if TIM3.read(0x00) & 1 != 0 {
        return false;
    }
    TIM3.write(0x34, u32::from(compares[0]));
    TIM3.write(0x38, u32::from(compares[1]));
    TIM3.write(0x3c, u32::from(compares[2]));
    TIM3.write(0x40, u32::from(compares[3]));
    TIM3.write(0x14, 1); // UG: reset CNT=0 and latch compare registers
    TIM3.modify(0x00, 0, 1); // CEN=1: emit single pulse, hardware clears CEN at UEV
    true
}

/// Immediately disables TIM3 and forces all four motor pads LOW as GPIO push-pull outputs.
pub fn stop() {
    TIM3.write(0x00, 0);
    TIM3.write(0x20, 0);
    inactive_motors();
}
