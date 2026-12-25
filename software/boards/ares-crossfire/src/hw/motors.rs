//! Synchronized OneShot125 hardware motor output driven by `pins::ACTIVE_MOTORS` (four outputs
//! chosen out of the six Naze32 PWM pads `PA8, PA11, PB6, PB7, PB8, PB9`).
//!
//! **Compiled ONLY when `--features motors` is enabled.**
//! Both timers run at 36 MHz (`MOTOR_TIM_PSC = 1`), rest LOW at `CNT = 0`, emit one pulse
//! from `CCR` to `ARR`, and stop automatically (`OPM = 1`). Only the timer(s) and channels
//! required by `pins::ACTIVE_MOTORS` are enabled (e.g. TIM1 + TIM4 for standard `[0, 1, 2, 3]`,
//! or TIM4 alone for `SERVO_TILT` `[2, 3, 4, 5]` on `PB6..PB9`). Unused pads stay GPIO LOW.

use super::*;
use board_f103::{
    pins::{ccr_offset, timer_masks, TimerMask, ACTIVE_MOTORS, ACTIVE_MOTOR_OUTPUTS, MOTOR_PINS},
    MOTOR_TIM_PSC,
};
use drivers::oneshot125::Timing;

const T1_MASK: TimerMask = timer_masks(ACTIVE_MOTORS, 1);
const T4_MASK: TimerMask = timer_masks(ACTIVE_MOTORS, 4);

/// Initializes the timer(s) selected by `pins::ACTIVE_MOTORS` in One-Pulse Mode parked LOW.
pub fn init(timing: Timing) {
    let psc = u32::from(MOTOR_TIM_PSC);
    let arr = u32::from(timing.arr());
    let off = u32::from(timing.off_compare());

    if T1_MASK.used {
        // Enable TIM1 on APB2 (bit 11, RM0008 §7.3.7).
        RCC.modify(0x18, 0, 1 << 11);
        let _ = RCC.read(0x18);
        TIM1.write(0x00, 0); // CEN = 0
        TIM1.write(0x44, 0); // BDTR.MOE = 0 while configuring
        TIM1.write(0x04, 0); // CR2: idle LOW
        TIM1.write(0x28, psc);
        TIM1.write(0x2c, arr);
        TIM1.write(0x30, 0); // RCR = 0 (single pulse in OPM)
        for ch in 1..=4u8 {
            TIM1.write(ccr_offset(ch), off);
        }
        TIM1.write(0x18, T1_MASK.ccmr1);
        TIM1.write(0x1c, T1_MASK.ccmr2);
        TIM1.write(0x20, T1_MASK.ccer);
        TIM1.write(0x00, (1 << 7) | (1 << 3)); // ARPE | OPM
        TIM1.write(0x14, 1); // UG: latch shadow registers while outputs stay LOW
        TIM1.write(0x44, (1 << 15) | (1 << 11) | (1 << 10)); // BDTR: MOE | OSSR | OSSI
    }

    if T4_MASK.used {
        // Enable TIM4 on APB1 (bit 2, RM0008 §7.3.8).
        RCC.modify(0x1c, 0, 1 << 2);
        let _ = RCC.read(0x1c);
        TIM4.write(0x00, 0); // CEN = 0
        TIM4.write(0x28, psc);
        TIM4.write(0x2c, arr);
        for ch in 1..=4u8 {
            TIM4.write(ccr_offset(ch), off);
        }
        TIM4.write(0x18, T4_MASK.ccmr1);
        TIM4.write(0x1c, T4_MASK.ccmr2);
        TIM4.write(0x20, T4_MASK.ccer);
        TIM4.write(0x00, (1 << 7) | (1 << 3)); // ARPE | OPM
        TIM4.write(0x14, 1); // UG
    }

    // Switch only the four selected motor pads to AF push-pull; the other two stay GPIO LOW.
    for &pin in &MOTOR_PINS {
        gpio_mode(pin, GPIO_AF_PP_50MHZ);
    }
}

/// True if any active motor timer is still outputting the previous OneShot125 pulse.
#[inline]
pub fn is_busy() -> bool {
    (T1_MASK.used && (TIM1.read(0x00) & 1 != 0)) || (T4_MASK.used && (TIM4.read(0x00) & 1 != 0))
}

/// Attempts to fire one synchronized OneShot125 pulse across the four outputs selected by
/// `pins::ACTIVE_MOTORS`. Returns `false` if a previous pulse is still running (caller skips
/// and counts it via `PulseTracker`, stopping only after `MAX_GAP_US`).
pub fn try_emit(compares: [u16; 4]) -> bool {
    if is_busy() {
        return false;
    }
    let mut i = 0;
    while i < 4 {
        let out = ACTIVE_MOTOR_OUTPUTS[i];
        let tim = if out.timer == 1 { TIM1 } else { TIM4 };
        tim.write(ccr_offset(out.channel), u32::from(compares[i]));
        i += 1;
    }
    if T1_MASK.used {
        TIM1.write(0x14, 1); // UG: reset CNT=0 and latch CCRs
    }
    if T4_MASK.used {
        TIM4.write(0x14, 1);
    }
    free(|_| {
        if T1_MASK.used {
            TIM1.modify(0x00, 0, 1);
        }
        if T4_MASK.used {
            TIM4.modify(0x00, 0, 1);
        }
    });
    true
}

/// Immediately disables active motor timer(s) (clearing TIM1 MOE first) and forces all six
/// possible motor pins (PA8, PA11, PB6, PB7, PB8, PB9) LOW as GPIO push-pull outputs.
pub fn stop() {
    if T1_MASK.used {
        TIM1.write(0x44, 0); // BDTR.MOE = 0 immediately
        TIM1.write(0x00, 0);
        TIM1.write(0x20, 0);
    }
    if T4_MASK.used {
        TIM4.write(0x00, 0);
        TIM4.write(0x20, 0);
    }
    inactive_motors();
}
