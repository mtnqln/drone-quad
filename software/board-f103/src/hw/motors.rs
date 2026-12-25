//! Synchronized OneShot125 hardware motor output on TIM1 (PA8 CH1, PA11 CH4) and
//! TIM4 (PB6 CH1, PB7 CH2) in One-Pulse Mode + PWM mode 2.
//!
//! **Compiled ONLY when `--features motors` is enabled.**
//! Both timers run at 36 MHz (`MOTOR_TIM_PSC = 1`), rest LOW at `CNT = 0`, emit one pulse
//! from `CCR` to `ARR`, and stop automatically (`OPM = 1`). TIM1 also enables `BDTR.MOE`
//! (with `OSSR | OSSI` so idle stays LOW) and clears `MOE` first on stop. Unused motor pads
//! `PB8` and `PB9` stay driven LOW as GPIO push-pull outputs.

use super::*;
use board_f103::{pins::MOTOR_PINS, MOTOR_TIM_PSC};
use drivers::oneshot125::Timing;

/// Initializes TIM1 (M1/M2) and TIM4 (M3/M4) in One-Pulse Mode parked LOW (`off_compare`).
pub fn init(timing: Timing) {
    // Enable TIM1 on APB2 (bit 11) and TIM4 on APB1 (bit 2) (RM0008 §7.3.7–8).
    RCC.modify(0x18, 0, 1 << 11);
    RCC.modify(0x1c, 0, 1 << 2);
    let _ = RCC.read(0x1c);

    let psc = u32::from(MOTOR_TIM_PSC);
    let arr = u32::from(timing.arr());
    let off = u32::from(timing.off_compare());

    // TIM1 (advanced-control timer, RM0008 §14.4): CH1 (PA8) and CH4 (PA11).
    TIM1.write(0x00, 0); // CEN = 0
    TIM1.write(0x44, 0); // BDTR.MOE = 0 while configuring
    TIM1.write(0x04, 0); // CR2: OIS1=0, OIS4=0 (idle LOW)
    TIM1.write(0x28, psc);
    TIM1.write(0x2c, arr);
    TIM1.write(0x30, 0); // RCR = 0 (single pulse in OPM)
    TIM1.write(0x34, off); // CCR1 (M1: PA8)
    TIM1.write(0x40, off); // CCR4 (M2: PA11)
    TIM1.write(0x18, 0x0078); // CCMR1: CH1 PWM2 + preload
    TIM1.write(0x1c, 0x7800); // CCMR2: CH4 PWM2 + preload
    TIM1.write(0x20, 0x1001); // CCER: CC1E | CC4E active-high
    TIM1.write(0x00, (1 << 7) | (1 << 3)); // ARPE | OPM
    TIM1.write(0x14, 1); // UG: latch shadow registers while outputs stay LOW
    TIM1.write(0x44, (1 << 15) | (1 << 11) | (1 << 10)); // BDTR: MOE | OSSR | OSSI

    // TIM4 (general-purpose timer, RM0008 §15.4): CH1 (PB6) and CH2 (PB7).
    TIM4.write(0x00, 0); // CEN = 0
    TIM4.write(0x28, psc);
    TIM4.write(0x2c, arr);
    TIM4.write(0x34, off); // CCR1 (M3: PB6)
    TIM4.write(0x38, off); // CCR2 (M4: PB7)
    TIM4.write(0x18, 0x7878); // CCMR1: CH1 & CH2 PWM2 + preload
    TIM4.write(0x1c, 0); // CCMR2: CH3 & CH4 unused (PB8/PB9 stay GPIO LOW)
    TIM4.write(0x20, 0x0011); // CCER: CC1E | CC2E active-high
    TIM4.write(0x00, (1 << 7) | (1 << 3)); // ARPE | OPM
    TIM4.write(0x14, 1); // UG

    // Switch only the four active motor pads to AF push-pull after both timers are parked LOW.
    for &pin in &MOTOR_PINS {
        gpio_mode(pin, GPIO_AF_PP_50MHZ);
    }
}

/// Fires one synchronized OneShot125 pulse across TIM1 (M1, M2) and TIM4 (M3, M4).
/// Returns `false` if either timer is still running (caller must stop and halt).
pub fn emit(compares: [u16; 4]) -> bool {
    if (TIM1.read(0x00) & 1 != 0) || (TIM4.read(0x00) & 1 != 0) {
        return false;
    }
    TIM1.write(0x34, u32::from(compares[0]));
    TIM1.write(0x40, u32::from(compares[1]));
    TIM4.write(0x34, u32::from(compares[2]));
    TIM4.write(0x38, u32::from(compares[3]));
    TIM1.write(0x14, 1); // UG: reset CNT=0 and latch CCR1/CCR4
    TIM4.write(0x14, 1); // UG: reset CNT=0 and latch CCR1/CCR2
    free(|_| {
        TIM1.modify(0x00, 0, 1);
        TIM4.modify(0x00, 0, 1);
    });
    true
}

/// Immediately disables TIM1 (clearing MOE first) and TIM4, then forces all six possible
/// motor pins (PA8, PA11, PB6, PB7, PB8, PB9) LOW as GPIO push-pull outputs.
pub fn stop() {
    TIM1.write(0x44, 0); // BDTR.MOE = 0 immediately
    TIM1.write(0x00, 0);
    TIM1.write(0x20, 0);
    TIM4.write(0x00, 0);
    TIM4.write(0x20, 0);
    inactive_motors();
}
