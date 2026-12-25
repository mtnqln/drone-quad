#![no_std]
#![forbid(unsafe_code)]
//! Pure, hardware-independent STM32F103 board logic (HSE crystal detection, configurable loop-rate
//! budgets for 1000/2000/4000 Hz, I2C bus-time bounds, OneShot125 skip/bounded-stop guard, DWT
//! phase cycle tracking, NVIC interrupt priorities, fast/slow mailbox, S-BUS input, integer rest
//! check, load stats, and ground/flight fault supervisor). Tested on PC.

pub mod kernel;
pub mod pins;
pub mod sbus_in;

use drivers::{
    icm42688::Rotation,
    mpu6xxx::{
        Config as ImuConfig, Fault as ImuFault, I2cBus, Mpu6xxx, Sample as ImuSample,
        ACCEL_HZ as IMU_ACCEL_HZ, GYRO_ODR_US, I2C_ACCEL_BYTES, I2C_ACCEL_STATUS_BYTES,
        I2C_GYRO_BYTES,
    },
    oneshot125::{Timing as MotorTiming, MAX_COMMAND, MAX_US as ONESHOT_MAX_US},
};
use kernel::{
    Command, Kernel, Output, Sample, Settings, SlowInput, SlowOutput, FLAG_ACCEL_FRESH,
    FLAG_ACCEL_OK, FLAG_FAULT, FLAG_FRESH, FLAG_GYRO_OK, FLAG_IMU_FAULT, FLAG_MISSED_SLOT,
};
use sbus_in::SbusInput;

/// Target system clock: 72 MHz from either 8 MHz HSE × 9 or 12 MHz HSE × 6 (ST RM0008 §7.2–7.3).
pub const SYSCLK_HZ: u32 = 72_000_000;
pub const AHB_HZ: u32 = SYSCLK_HZ;
pub const APB1_HZ: u32 = SYSCLK_HZ / 2;
pub const APB2_HZ: u32 = SYSCLK_HZ;
/// APB1 timers run at 2 × PCLK1 when PPRE1 != /1; APB2 timers run at PCLK2 (ST RM0008 §7.2).
pub const TIM_APB1_HZ: u32 = APB1_HZ * 2;
pub const TIM_APB2_HZ: u32 = APB2_HZ;

/// Flash ACR: prefetch buffer enabled (bit 4) + 2 wait states for 48 < SYSCLK <= 72 MHz (RM0008 §3.3.3).
pub const FLASH_ACR: u32 = 1 << 4 | 2;

/// Detected external crystal frequency on PD0/PD1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HseClock {
    /// 8 MHz HSE crystal -> PLL ×9 = 72 MHz (PLLMUL = 0111).
    Mhz8,
    /// 12 MHz HSE crystal -> PLL ×6 = 72 MHz (PLLMUL = 0100).
    Mhz12,
}

impl HseClock {
    pub const fn hz(self) -> u32 {
        match self {
            Self::Mhz8 => 8_000_000,
            Self::Mhz12 => 12_000_000,
        }
    }

    pub const fn pll_mul(self) -> u32 {
        match self {
            Self::Mhz8 => 9,
            Self::Mhz12 => 6,
        }
    }

    /// `RCC_CFGR`: PPRE1=/2 (4<<8), PPRE2=/1 (0<<11), ADCPRE=/6 (2<<14), PLLSRC=HSE (1<<16),
    /// PLLMUL = ×9 (7<<18) or ×6 (4<<18) (ST RM0008 §7.3.2).
    pub const fn rcc_cfgr(self) -> u32 {
        let mul_bits = match self {
            Self::Mhz8 => 7,
            Self::Mhz12 => 4,
        };
        (4 << 8) | (2 << 14) | (1 << 16) | (mul_bits << 18)
    }
}

/// Minimum reference cycles required before accepting a crystal measurement.
pub const MIN_CAL_TICKS: u32 = 4_000;

/// Picks 8 MHz (PLL ×9) or 12 MHz (PLL ×6) by comparing HSE ticks against internal 8 MHz HSI
/// ticks over the same reference interval. Refuses any other crystal frequency.
pub const fn select_hse(hsi_ticks: u32, hse_ticks: u32) -> Option<HseClock> {
    if hsi_ticks < MIN_CAL_TICKS || hse_ticks < MIN_CAL_TICKS {
        return None;
    }
    let ratio_milli = (hse_ticks as u64 * 1000) / (hsi_ticks as u64);
    if ratio_milli >= 930 && ratio_milli <= 1070 {
        Some(HseClock::Mhz8)
    } else if ratio_milli >= 1400 && ratio_milli <= 1600 {
        Some(HseClock::Mhz12)
    } else {
        None
    }
}

/// Main fast flight loop rate: changeable to `1000`, `2000`, or `4000` Hz.
/// Kept at `1000` Hz by default until the issue 210 integer kernel is ready; all slot,
/// I2C, rest, slow-part, and watchdog budgets are computed from it and checked at compile time.
pub const LOOP_HZ: u32 = 1000;
/// Lower-priority slow kernel & accelerometer cadence (500 Hz).
pub const SLOW_HZ: u32 = IMU_ACCEL_HZ;

/// I2C2 Fast Mode clock (STM32F103 max spec per ST DS5319 §5.3.16 / RM0008 §26.6).
pub const I2C_CLOCK_HZ: u32 = 400_000;
/// Conservative START + ReSTART + STOP + IRQ latency margin per I2C register read (µs, estimate).
pub const I2C_OVERHEAD_US: u64 = 10;
/// Minimum CPU headroom required inside a slot for S-BUS + fast kernel + OneShot125 setup (µs, estimate).
pub const MIN_FAST_CPU_US: u64 = 50;
/// Optional 9-clock open-drain I2C stuck-bus recovery duration (µs).
pub const I2C_RECOVER_US: u64 = 105;
/// Busy-wait cap for I2C2 STOP/BUSY release (µs).
pub const I2C_BUSY_WAIT_US: u64 = 30;

/// Exact ceiling wire time (µs) for an I2C register read of `len` bytes at 400 kHz:
/// `ADDR_W` + `REG` + `ADDR_R` + `len` bytes = `(3 + len) * 9` SCL clocks.
pub const fn i2c_read_wire_us(len: usize) -> u64 {
    let clocks = 9 * (3 + len as u64);
    (clocks * 1_000_000).div_ceil(I2C_CLOCK_HZ as u64)
}

/// 6-byte gyro-only wire time (`GYRO_XOUT_H`, `0x43..=0x48`): 81 SCL clocks = 202.5 µs (203 ceil).
pub const I2C_GYRO_WIRE_US: u64 = i2c_read_wire_us(I2C_GYRO_BYTES);
/// 6-byte accelerometer-only wire time (`ACCEL_XOUT_H`, `0x3B..=0x40`): 81 SCL clocks = 202.5 µs.
pub const I2C_ACCEL_WIRE_US: u64 = i2c_read_wire_us(I2C_ACCEL_BYTES);
/// 7-byte `INT_STATUS` + accelerometer wire time (`0x3A..=0x40`): 90 SCL clocks = 225.0 µs.
pub const I2C_ACCEL_STATUS_WIRE_US: u64 = i2c_read_wire_us(I2C_ACCEL_STATUS_BYTES);
/// Estimated real bus time including START/ReSTART/STOP and IRQ overhead (µs, estimate).
pub const I2C_GYRO_EST_US: u64 = I2C_GYRO_WIRE_US + I2C_OVERHEAD_US;
pub const I2C_ACCEL_STATUS_EST_US: u64 = I2C_ACCEL_STATUS_WIRE_US + I2C_OVERHEAD_US;

/// Complete timing and watchdog budget derived from `loop_hz` (`1000`, `2000`, or `4000` Hz).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LoopBudget {
    pub loop_hz: u32,
    pub period_us: u64,
    pub period_cycles: u32,
    pub max_gap_us: u64,
    pub rest_samples: u32,
    pub slow_div: u16,
    pub tim3_psc: u16,
    pub tim3_arr: u16,
    pub i2c_transfer_budget_us: u64,
    pub i2c_slot_budget_us: u64,
    pub gyro_slot_headroom_us: u64,
    pub accel_slot_headroom_us: u64,
    pub iwdg_run_pr: u32,
    pub iwdg_run_rlr: u32,
    /// True if a 6-byte gyro read at 400 kHz leaves at least `MIN_FAST_CPU_US`.
    pub gyro_fits_i2c_400khz: bool,
    /// True if gyro (every slot), 500 Hz accel, `MIN_FAST_CPU_US`, and a 250 µs OneShot125 pulse
    /// all fit inside `period_us` on 400 kHz I2C2.
    pub full_loop_fits_i2c_400khz: bool,
}

impl LoopBudget {
    /// Worst-case (shortest) IWDG reset time in µs at maximum 60 kHz LSI (ST DS5319 §5.3.9).
    pub const fn min_iwdg_us(&self) -> u64 {
        let prescaler = 4u64 << self.iwdg_run_pr;
        (self.iwdg_run_rlr as u64 + 1) * prescaler * 1000 / 60
    }
}

/// Computes every board timing, I2C, slow-loop, and watchdog budget from `loop_hz`.
/// Supports `1000`, `2000`, and `4000` Hz; returns `None` for any other rate.
pub const fn budget_for(loop_hz: u32) -> Option<LoopBudget> {
    match loop_hz {
        1000 | 2000 | 4000 => {}
        _ => return None,
    }
    let period_us = 1_000_000 / loop_hz as u64;
    let period_cycles = SYSCLK_HZ / loop_hz;
    let max_gap_us = period_us + drivers::mpu6xxx::MAX_AGE_US;
    // 100 ms still rest window regardless of loop rate.
    let rest_samples = loop_hz / 10;
    let slow_div = (loop_hz / SLOW_HZ) as u16;
    let tim3_psc = (TIM_APB1_HZ / 1_000_000 - 1) as u16;
    let tim3_arr = (period_us - 1) as u16;

    let gyro_slot_headroom_us = period_us.saturating_sub(I2C_GYRO_EST_US);
    let accel_slot_headroom_us =
        period_us.saturating_sub(I2C_GYRO_EST_US + I2C_ACCEL_STATUS_EST_US);
    let gyro_fits_i2c_400khz = gyro_slot_headroom_us >= MIN_FAST_CPU_US;
    let full_loop_fits_i2c_400khz =
        accel_slot_headroom_us >= MIN_FAST_CPU_US && period_us > ONESHOT_MAX_US as u64;

    // Per-slot I2C transfer ceiling: leave at least MIN_FAST_CPU_US for fast loop, capped at 600 µs.
    let max_i2c = period_us.saturating_sub(MIN_FAST_CPU_US);
    let i2c_transfer_budget_us = if max_i2c > 600 { 600 } else { max_i2c };
    let i2c_slot_budget_us = if i2c_transfer_budget_us + I2C_RECOVER_US < period_us {
        i2c_transfer_budget_us + I2C_RECOVER_US
    } else {
        i2c_transfer_budget_us
    };

    // IWDG PR=0 (/4, 7.5–15 kHz over 30–60 kHz LSI): survive max_gap_us + period_us + 2 ms margin
    // even at worst-case 60 kHz LSI.
    let iwdg_run_pr = 0;
    let min_needed_us = max_gap_us + period_us + 2_000;
    let iwdg_run_rlr = (min_needed_us * 60).div_ceil(4000) as u32;

    Some(LoopBudget {
        loop_hz,
        period_us,
        period_cycles,
        max_gap_us,
        rest_samples,
        slow_div,
        tim3_psc,
        tim3_arr,
        i2c_transfer_budget_us,
        i2c_slot_budget_us,
        gyro_slot_headroom_us,
        accel_slot_headroom_us,
        iwdg_run_pr,
        iwdg_run_rlr,
        gyro_fits_i2c_400khz,
        full_loop_fits_i2c_400khz,
    })
}

/// Active compile-time budget for [`LOOP_HZ`].
pub const BUDGET: LoopBudget = match budget_for(LOOP_HZ) {
    Some(b) => b,
    None => panic!("LOOP_HZ must be 1000, 2000, or 4000"),
};

pub const PERIOD_US: u64 = BUDGET.period_us;
/// Maximum allowed gap in flight before stopping motors (matches F405 `PERIOD + MAX_AGE_US`).
pub const MAX_GAP_US: u64 = BUDGET.max_gap_us;
/// Throttle threshold (5% of 1000) above which flight fault rules apply, matching F405 (0.05).
pub const FLIGHT_THROTTLE: u16 = 50;
/// Still, near-level samples required before flight (100 ms wall time at `LOOP_HZ`).
pub const REST_SAMPLES: u32 = BUDGET.rest_samples;
/// Number of fast loops per 500 Hz slow-part tick.
pub const SLOW_DIV: u16 = BUDGET.slow_div;

/// TIM2 prescaler: 72 MHz / (71 + 1) = 1 MHz (1 µs/tick).
pub const TIM2_PSC: u16 = (TIM_APB1_HZ / 1_000_000 - 1) as u16;
/// TIM3 prescaler and auto-reload for the `LOOP_HZ` fast-loop timer interrupt.
pub const TIM3_PSC: u16 = BUDGET.tim3_psc;
pub const TIM3_ARR: u16 = BUDGET.tim3_arr;
/// TIM1 (APB2 72 MHz) and TIM4 (APB1×2 72 MHz) prescaler: /2 = 36 MHz for OneShot125
/// (125 µs = 4500 ticks, 250 µs = 9000 ticks).
pub const MOTOR_TIM_PSC: u16 = 1;
pub const MOTOR_TIM_CLOCK_HZ: u32 = TIM_APB2_HZ / (MOTOR_TIM_PSC as u32 + 1);

/// USART2 S-BUS registers on APB1 = 36 MHz (ST RM0008 §27.6.3–5):
/// 100,000 baud exact (`36_000_000 / 100_000 = 360`), 8 data + even parity (`M=1, PCE=1, PS=0`),
/// 2 stop bits (`STOP=10`). STM32F103 cannot invert RX in hardware.
pub const USART2_SBUS_BRR: u32 = APB1_HZ / 100_000;
pub const USART2_SBUS_CR1: u32 = (1 << 13) | (1 << 12) | (1 << 10) | (1 << 5) | (1 << 2);
pub const USART2_SBUS_CR2: u32 = 2 << 12;

/// I2C2 Fast Mode (400 kHz) on APB1 = 36 MHz (ST RM0008 §26.6):
/// FREQ = 36 MHz, CCR = 36M / (3 * 400k) = 30 with F/S=1 (bit 15), DUTY=0 (1:2), TRISE = 11.
pub const I2C2_FREQ_MHZ: u32 = APB1_HZ / 1_000_000;
pub const I2C2_CCR_400KHZ: u32 = (1 << 15) | (APB1_HZ / (3 * I2C_CLOCK_HZ));
pub const I2C2_TRISE_400KHZ: u32 = 11;

pub const I2C_TRANSFER_BUDGET_US: u64 = BUDGET.i2c_transfer_budget_us;
pub const I2C_SLOT_BUDGET_US: u64 = BUDGET.i2c_slot_budget_us;

/// Per-transfer I2C timeout in µs at 400 kHz (120 µs overhead + 30 µs/byte, capped at slot budget).
pub const fn transfer_timeout_us(len: usize) -> u64 {
    let t = 120 + 30 * len as u64;
    if t > I2C_TRANSFER_BUDGET_US {
        I2C_TRANSFER_BUDGET_US
    } else {
        t
    }
}

/// Independent watchdog (IWDG, LSI nominal 40 kHz, range 30–60 kHz per ST DS5319 §5.3.9):
/// - Boot: PR=3 (/32, ~1.25 kHz), RLR=1000 -> ~800 ms nominal (533–1067 ms) for HSE/IMU startup.
/// - Run: computed from `LOOP_HZ` to survive `MAX_GAP_US + PERIOD_US` even at 60 kHz LSI.
pub const IWDG_BOOT_PR: u32 = 3;
pub const IWDG_BOOT_RLR: u32 = 1000;
pub const IWDG_RUN_PR: u32 = BUDGET.iwdg_run_pr;
pub const IWDG_RUN_RLR: u32 = BUDGET.iwdg_run_rlr;

// Compile-time checks for the selected LOOP_HZ budget.
const _: () = assert!(TIM_APB1_HZ == TIM_APB2_HZ);
const _: () = assert!(BUDGET.period_us == 1_000_000 / LOOP_HZ as u64);
const _: () = assert!(BUDGET.slow_div as u32 * SLOW_HZ == LOOP_HZ);
const _: () = assert!(BUDGET.gyro_fits_i2c_400khz);
const _: () = assert!(BUDGET.full_loop_fits_i2c_400khz);
const _: () = assert!(BUDGET.i2c_transfer_budget_us > I2C_GYRO_WIRE_US);
const _: () = assert!(BUDGET.i2c_slot_budget_us < BUDGET.period_us);
const _: () = assert!(BUDGET.min_iwdg_us() > BUDGET.max_gap_us + BUDGET.period_us);

/// Cortex-M3 NVIC / SCB interrupt priority table (STM32F103 implements 4 bits: `0..=15`).
/// Lower numeric value = higher preemption priority (`PRIGROUP = 3`, 4 preemption / 0 subpriority).
pub mod prio {
    /// `SCB.AIRCR` `PRIGROUP = 3`: all 4 priority bits are preemption priority (ST PM0056 §4.4.5).
    pub const PRIGROUP_4_PREEMPT: u32 = 3;
    pub const AIRCR_PRIGROUP_VALUE: u32 = (0x05fa << 16) | (PRIGROUP_4_PREEMPT << 8);

    /// Highest maskable: 1 MHz `TIM2` wrap IRQ (tiny, never loses a 65.536 ms rollover).
    pub const TIM2: u8 = 1;
    /// Sensor bus: `I2C2_EV` and `I2C2_ER` (preempts fast loop so I2C transfers complete cleanly).
    pub const I2C2: u8 = 2;
    /// Radio input: `USART2` S-BUS RX byte IRQ (100,000 baud, 120 µs/byte).
    pub const USART2: u8 = 3;
    /// Fast flight loop: `TIM3` update IRQ at `LOOP_HZ` (gyro + fast kernel + OneShot125 + 500 Hz accel).
    pub const FAST_LOOP: u8 = 5;
    /// Slow flight part: `PendSV` at 500 Hz (preemptible anywhere by `TIM2`, `I2C2`, `USART2`, `TIM3`).
    pub const SLOW_LOOP: u8 = 12;

    /// Encodes a 4-bit STM32F103 priority (`0..=15`) into an 8-bit NVIC `IPR` / SCB `SHPR` byte.
    pub const fn encode(level: u8) -> u8 {
        (level & 0x0f) << 4
    }

    /// Proves strict priority ordering and valid 4-bit STM32F103 range.
    pub const fn priorities_ok() -> bool {
        TIM2 > 0
            && TIM2 < I2C2
            && I2C2 < USART2
            && USART2 < FAST_LOOP
            && FAST_LOOP < SLOW_LOOP
            && SLOW_LOOP <= 15
    }

    const _: () = assert!(priorities_ok());
}

/// Combines the 32-bit wrap count, 16-bit `TIM2.CNT`, and pending `TIM2.SR.UIF` flag into a
/// monotonic 64-bit microsecond timestamp (handles wrap occurring while IRQs are masked).
pub const fn combine_timer(high: u32, cnt: u16, uif: bool) -> u64 {
    let adjusted = if uif && cnt < 0x8000 {
        high.wrapping_add(1)
    } else {
        high
    };
    ((adjusted as u64) << 16) | (cnt as u64)
}

/// Aligns a timestamp down to the current loop slot boundary.
pub const fn slot(now_us: u64) -> u64 {
    now_us - now_us % PERIOD_US
}

/// Advances the logical `PERIOD_US` slot timestamp from a periodic `TIM3` IRQ without letting
/// small IRQ entry jitter (±`PERIOD_US/4`) cross a modulo boundary and fake a missed slot.
pub const fn advance_slot(last_slot_us: u64, raw_now_us: u64, last_raw_us: u64) -> u64 {
    if raw_now_us < last_raw_us {
        return last_slot_us;
    }
    let dt = raw_now_us - last_raw_us;
    let steps = (dt + PERIOD_US / 2) / PERIOD_US;
    let steps = if steps == 0 { 1 } else { steps };
    last_slot_us + steps * PERIOD_US
}

/// True if work finished within the current loop slot.
pub const fn healthy(start_us: u64, end_us: u64) -> bool {
    end_us >= start_us && end_us - start_us < PERIOD_US
}

/// Action to take when launching a OneShot125 pulse.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EmitAction {
    /// Motor timer(s) are free and within `max_gap_us`: launch the pulse now.
    Emit,
    /// Previous pulse is still running, still within `max_gap_us`: skip this launch and count it.
    Skip,
    /// Too long without a new pulse (or hardware timer stuck busy before first launch): stop motors.
    Stop,
}

/// Pure OneShot125 launch decision: skips a colliding busy pulse and stops only after
/// `max_gap_us` without a new pulse (matching the F405 frame-gap policy).
pub const fn decide_emit(
    timer_busy: bool,
    now_us: u64,
    last_emit_us: Option<u64>,
    max_gap_us: u64,
) -> EmitAction {
    match last_emit_us {
        Some(prev) => {
            if now_us < prev || now_us - prev > max_gap_us {
                EmitAction::Stop
            } else if timer_busy {
                EmitAction::Skip
            } else {
                EmitAction::Emit
            }
        }
        None => {
            if timer_busy {
                EmitAction::Stop
            } else {
                EmitAction::Emit
            }
        }
    }
}

/// Tracks OneShot125 launch timestamps and skipped launches (pure, testable at 1/2/4 kHz).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PulseTracker {
    last_emit_us: Option<u64>,
    skips: u32,
}

impl PulseTracker {
    pub const fn new() -> Self {
        Self {
            last_emit_us: None,
            skips: 0,
        }
    }

    /// Evaluates whether to emit, skip (incrementing `skips`), or stop on bounded gap expiry.
    pub fn step(&mut self, timer_busy: bool, now_us: u64, max_gap_us: u64) -> EmitAction {
        let action = decide_emit(timer_busy, now_us, self.last_emit_us, max_gap_us);
        match action {
            EmitAction::Emit => self.last_emit_us = Some(now_us),
            EmitAction::Skip => self.skips = self.skips.saturating_add(1),
            EmitAction::Stop => {}
        }
        action
    }

    /// Records a skipped launch when a race between `is_busy()` and `try_emit()` occurs.
    pub fn record_skip(&mut self, now_us: u64, max_gap_us: u64) -> EmitAction {
        self.step(true, now_us, max_gap_us)
    }

    pub const fn skips(&self) -> u32 {
        self.skips
    }

    pub const fn last_emit_us(&self) -> Option<u64> {
        self.last_emit_us
    }

    pub const fn expired(&self, now_us: u64, max_gap_us: u64) -> bool {
        match self.last_emit_us {
            Some(prev) => now_us < prev || now_us - prev > max_gap_us,
            None => false,
        }
    }
}

/// Peak and mean loop work duration tracker (microseconds), integer-only (matching F405 `Load`).
#[derive(Default, Clone, Copy, Debug, PartialEq, Eq)]
pub struct Load {
    pub max: u32,
    pub mean: u32,
    sum: u64,
    n: u32,
}

impl Load {
    pub fn record(&mut self, us: u32) {
        if us > self.max {
            self.max = us;
        }
        if self.n == u32::MAX {
            self.n = 0;
            self.sum = 0;
        }
        self.n += 1;
        self.sum += u64::from(us);
        self.mean = (self.sum / u64::from(self.n)) as u32;
    }
}

/// Worst-case Cortex-M3 DWT `CYCCNT` cycle counts around sensor, kernel, output, and accel phases.
#[derive(Default, Clone, Copy, Debug, PartialEq, Eq)]
pub struct PhaseCycles {
    pub sensor_max: u32,
    pub kernel_max: u32,
    pub output_max: u32,
    pub accel_max: u32,
}

impl PhaseCycles {
    pub fn record_sensor(&mut self, start: u32, end: u32) {
        let cyc = end.wrapping_sub(start);
        if cyc > self.sensor_max {
            self.sensor_max = cyc;
        }
    }

    pub fn record_kernel(&mut self, start: u32, end: u32) {
        let cyc = end.wrapping_sub(start);
        if cyc > self.kernel_max {
            self.kernel_max = cyc;
        }
    }

    pub fn record_output(&mut self, start: u32, end: u32) {
        let cyc = end.wrapping_sub(start);
        if cyc > self.output_max {
            self.output_max = cyc;
        }
    }

    pub fn record_accel(&mut self, start: u32, end: u32) {
        let cyc = end.wrapping_sub(start);
        if cyc > self.accel_max {
            self.accel_max = cyc;
        }
    }
}

/// Single-producer / single-consumer mailbox between the fast loop (`TIM3`) and the 500 Hz
/// slow part (`PendSV`). Each side copies small value structs under a tiny boundary critical
/// section so `PendSV` holds no lock during computation and may be interrupted anywhere.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SlowMailbox {
    pending: Option<SlowInput>,
    output: SlowOutput,
    seq: u32,
    overruns: u32,
    slow_steps: u32,
}

impl SlowMailbox {
    pub const fn new() -> Self {
        Self {
            pending: None,
            output: SlowOutput::ZERO,
            seq: 0,
            overruns: 0,
            slow_steps: 0,
        }
    }

    /// Called ONLY by the fast loop (`TIM3`) to enqueue a 500 Hz input for `PendSV`.
    pub fn post_from_fast(
        &mut self,
        accel: [i16; 3],
        gyro: [i16; 3],
        time_us: u64,
        flags: u8,
        command: Option<Command>,
    ) -> u32 {
        if self.pending.is_some() {
            self.overruns = self.overruns.saturating_add(1);
        }
        self.seq = self.seq.wrapping_add(1);
        self.pending = Some(SlowInput {
            accel,
            gyro,
            time_us,
            flags,
            command,
            seq: self.seq,
        });
        self.seq
    }

    /// Called ONLY at `PendSV` entry to take the pending input by value before running slow math.
    pub fn take_for_slow(&mut self) -> Option<SlowInput> {
        self.pending.take()
    }

    /// Called ONLY at `PendSV` exit to publish the completed `SlowOutput` for the fast loop.
    pub fn publish_from_slow(&mut self, out: SlowOutput) {
        self.output = out;
        self.slow_steps = self.slow_steps.saturating_add(1);
    }

    /// Called ONLY by the fast loop (`TIM3`) to snapshot the latest `SlowOutput` by value.
    pub const fn latest_for_fast(&self) -> SlowOutput {
        self.output
    }

    pub const fn overruns(&self) -> u32 {
        self.overruns
    }

    pub const fn slow_steps(&self) -> u32 {
        self.slow_steps
    }
}

/// Integer-only still & near-level ground calibration check (matching F405 `Rest`).
/// Raw scales: ±2000 deg/s (16.384 LSB/(deg/s)), ±16 g (2048 LSB/g). Assumed thresholds.
#[derive(Default, Clone, Copy, Debug)]
pub struct Rest {
    first: [i16; 3],
    last: Option<u64>,
    count: u32,
}

impl Rest {
    /// Returns `true` once `REST_SAMPLES` distinct still, near-level readings have been seen.
    pub fn add(&mut self, s: ImuSample) -> bool {
        let [ax, ay, az] = s.accel;
        let norm2 = i64::from(ax) * i64::from(ax)
            + i64::from(ay) * i64::from(ay)
            + i64::from(az) * i64::from(az);
        let gap_bad = self
            .last
            .is_some_and(|t| s.date_us < t || s.date_us - t > drivers::mpu6xxx::MAX_AGE_US);
        let gyro_bad = s.gyro.iter().any(|&v| v.unsigned_abs() > 50);
        // ~0.92 g..1.05 g squared around 2048^2 = 4_194_304, upright near level.
        let accel_bad = !(3_950_000..=4_450_000).contains(&norm2)
            || az <= 1880
            || ax.unsigned_abs() > 420
            || ay.unsigned_abs() > 420;
        let drift_bad = self.count > 0 && (0..3).any(|i| self.first[i].abs_diff(s.accel[i]) > 75);

        if gap_bad || gyro_bad || accel_bad || drift_bad {
            *self = Self::default();
            return false;
        }
        if self.last == Some(s.date_us) {
            return false;
        }
        if self.count == 0 {
            self.first = s.accel;
        }
        self.last = Some(s.date_us);
        self.count += 1;
        if self.count < REST_SAMPLES {
            return false;
        }
        *self = Self::default();
        true
    }
}

/// One byte from USART2 RX with its error mark.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RxByte {
    pub byte: u8,
    pub damaged: bool,
}

/// 64-byte interrupt-fed RX ring buffer (USART SR error mask `0x0F` = PE|FE|NE|ORE, RXNE = `0x20`).
pub struct Ring {
    bytes: [u8; 64],
    damaged: u64,
    head: usize,
    len: usize,
    pub lost: u32,
}

impl Default for Ring {
    fn default() -> Self {
        Self::new()
    }
}

impl Ring {
    pub const fn new() -> Self {
        Self {
            bytes: [0; 64],
            damaged: 0,
            head: 0,
            len: 0,
            lost: 0,
        }
    }

    pub fn receive(&mut self, status: u32, byte: u8) {
        let err = status & 0x0f != 0;
        if err {
            self.lost = self.lost.saturating_add(1);
        }
        if status & 0x20 != 0 {
            self.store(byte, err);
        }
    }

    fn store(&mut self, byte: u8, damaged: bool) {
        if self.len == 64 {
            self.lost = self.lost.saturating_add(1);
            self.damaged |= 1 << ((self.head + 63) % 64);
            return;
        }
        let pos = (self.head + self.len) % 64;
        self.bytes[pos] = byte;
        self.damaged = (self.damaged & !(1 << pos)) | (u64::from(damaged) << pos);
        self.len += 1;
    }

    pub fn take(&mut self) -> Option<RxByte> {
        if self.len == 0 {
            return None;
        }
        let item = RxByte {
            byte: self.bytes[self.head],
            damaged: (self.damaged >> self.head) & 1 != 0,
        };
        self.head = (self.head + 1) % 64;
        self.len -= 1;
        Some(item)
    }
}

/// Result of one board loop tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TickOutput {
    /// Four OneShot125 pulse widths in timer ticks (always within `min..=max`, stop on fault).
    pub pulses: [u16; 4],
    /// Four PWM-mode-2 compare register values (guaranteed >= 1, never holds idle high).
    pub compares: [u16; 4],
    /// Whether the board is armed and emitting non-stop commands.
    pub armed: bool,
    /// Whether flight fault rules are active (armed throttle > 5% or descent).
    pub flying: bool,
    /// True if a fault stopped the board on this tick.
    pub fault: bool,
    /// True on a healthy on-time tick with a fresh sample (or during IMU startup).
    pub feed_watchdog: bool,
    /// True in flight when a fresh sample produced valid motor commands.
    pub flight_progress: bool,
    /// IMU fault observed on this tick, if any (even when sample was held in flight).
    pub imu_fault: Option<ImuFault>,
}

impl TickOutput {
    /// Ground/normal watchdog feed rule (matching F405 `Output::can_feed`).
    pub const fn can_feed(&self, timely: bool, missed: bool) -> bool {
        timely && !missed && self.feed_watchdog
    }

    /// Full watchdog feed rule (matching F405 `Output::watchdog`):
    /// on ground requires an on-time healthy slot; in flight also feeds after a fresh valid
    /// step whose work finished within `MAX_GAP_US`. Held samples, failed IMU reads and stops
    /// never feed the watchdog.
    pub const fn watchdog(&self, timely: bool, missed: bool, work_us: u64) -> bool {
        self.can_feed(timely, missed) || (self.flight_progress && work_us <= MAX_GAP_US)
    }
}

/// Outcome of the post-emit 500 Hz `INT_STATUS` + accelerometer read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AccelStep {
    /// Not due on this tick (or skipped because gyro already failed).
    NotDue,
    /// Fresh 500 Hz accel reading ready to post to the lower-priority slow part (`PendSV`).
    Ready(SlowInput),
    /// Transient accel fault in flight (within `MAX_AGE_US`): keep flying, do not feed watchdog.
    Held(ImuFault),
    /// Ground fault or expired `MAX_AGE_US`: flight stopped and kernel notified.
    Stopped(ImuFault),
}

/// Board supervisor combining MPU-6050/6500 (6 B gyro every loop + 7 B status/accel at 500 Hz),
/// S-BUS, integer `Rest`, fast flight kernel and OneShot125 safety limits, with F405-style ground
/// vs flight/descent fault handling.
pub struct Supervisor<K: Kernel> {
    settings: Settings,
    imu: Mpu6xxx,
    sbus: SbusInput,
    rest: Rest,
    kernel: K,
    timing: MotorTiming,
    last_us: Option<u64>,
    last_imu_date: Option<u64>,
    ready: bool,
    flying: bool,
    need_disarm: bool,
    needs_reset: bool,
    latched_fault: bool,
}

impl<K: Kernel> Supervisor<K> {
    pub fn new(settings: Settings) -> Option<Self> {
        let rot = Rotation::new(settings.rotation)?;
        let imu_cfg = ImuConfig::new(settings.loop_hz, settings.imu_addr, rot)?;
        let timing = MotorTiming::new(MOTOR_TIM_CLOCK_HZ)?;
        Some(Self {
            settings,
            imu: Mpu6xxx::new(imu_cfg),
            sbus: SbusInput::new(),
            rest: Rest::default(),
            kernel: K::new(&settings),
            timing,
            last_us: None,
            last_imu_date: None,
            ready: false,
            flying: false,
            need_disarm: true,
            needs_reset: false,
            latched_fault: false,
        })
    }

    pub const fn default_settings() -> Settings {
        Settings {
            loop_hz: LOOP_HZ,
            imu_addr: pins::IMU_ADDR,
            rotation: pins::IMU_ROTATION,
        }
    }

    pub const fn timing(&self) -> MotorTiming {
        self.timing
    }

    pub const fn ready(&self) -> bool {
        self.ready
    }

    pub const fn flying(&self) -> bool {
        self.flying
    }

    pub const fn accel_due(&self) -> bool {
        self.imu.accel_due()
    }

    pub fn kernel(&self) -> &K {
        &self.kernel
    }

    pub fn sbus(&self) -> &SbusInput {
        &self.sbus
    }

    /// Drains up to 64 received serial bytes and updates the S-BUS silence timer.
    pub fn drain_sbus(&mut self, now_us: u64, mut next: impl FnMut() -> Option<RxByte>) {
        for _ in 0..64 {
            let Some(rx) = next() else {
                self.sbus.quiet(now_us);
                return;
            };
            self.sbus.push(rx.byte, rx.damaged, now_us);
        }
    }

    /// Latches a fatal hardware fault.
    pub fn force_fault(&mut self) {
        self.latched_fault = true;
    }

    /// Called when the bounded OneShot125 pulse gap expired: stops flight safely and notifies kernel.
    pub fn output_expired(&mut self, now_us: u64) {
        if self.ready {
            let _ = self.kernel.step(&Sample::invalid(now_us, 0), None);
        }
        self.stop_flight();
    }

    /// Called when work exceeded one slot or a ground launch was skipped: stops on ground,
    /// keeps flying in flight (matching F405).
    pub fn overrun(&mut self) {
        if !self.flying {
            if self.ready {
                let t = self.last_us.unwrap_or(0);
                let _ = self
                    .kernel
                    .step(&Sample::invalid(t, FLAG_MISSED_SLOT), None);
            }
            self.stop_flight();
        }
    }

    fn stop_flight(&mut self) {
        self.flying = false;
        self.ready = false;
        self.need_disarm = true;
        self.needs_reset = true;
        self.rest = Rest::default();
    }

    fn stopped_output(
        &self,
        fault: bool,
        feed_watchdog: bool,
        imu_fault: Option<ImuFault>,
    ) -> TickOutput {
        let pulses = self.timing.pulses(Output::STOPPED.motors, false, true);
        let compares = pulses.map(|p| self.timing.pwm2_compare(p));
        TickOutput {
            pulses,
            compares,
            armed: false,
            flying: false,
            fault,
            feed_watchdog,
            flight_progress: false,
            imu_fault,
        }
    }

    /// Sensor fast phase (for DWT timing): advances IMU startup or reads only the 6-byte gyro.
    pub fn poll_gyro_only(
        &mut self,
        bus: &mut impl I2cBus,
        now_us: u64,
    ) -> Result<ImuSample, ImuFault> {
        self.imu.poll_gyro(bus, now_us)
    }

    /// Kernel fast phase (for DWT timing): runs ground/flight checks, fast `Kernel::step`, and
    /// OneShot125 pulse computation using the gyro reading from [`Self::poll_gyro_only`].
    pub fn step_with_gyro(
        &mut self,
        imu_res: Result<ImuSample, ImuFault>,
        now_us: u64,
        slow_out: SlowOutput,
    ) -> TickOutput {
        let gap = self
            .last_us
            .replace(now_us)
            .map_or(Some(PERIOD_US), |prev| now_us.checked_sub(prev));
        let gap_ok = matches!(gap, Some(PERIOD_US..=MAX_GAP_US));
        let missed_slot = gap != Some(PERIOD_US);
        let tick_fault = self.imu.last_fault();

        if tick_fault == Some(ImuFault::Starting) && !self.ready {
            let feed = gap_ok && !missed_slot && !self.latched_fault;
            return self.stopped_output(self.latched_fault, feed, tick_fault);
        }

        let (imu_sample, age_ok, fresh) = match imu_res {
            Ok(s) => {
                let age = now_us.checked_sub(s.date_us);
                let age_ok = matches!(age, Some(0..=drivers::mpu6xxx::MAX_AGE_US));
                let fresh = tick_fault.is_none()
                    && age == Some(GYRO_ODR_US)
                    && self.last_imu_date != Some(s.date_us);
                self.last_imu_date = Some(s.date_us);
                (Some(s), age_ok, fresh)
            }
            Err(_) => (None, false, false),
        };

        // Ground rest calibration before flight kernel runs.
        if !self.ready {
            if self.latched_fault
                || !gap_ok
                || missed_slot
                || tick_fault.is_some()
                || !age_ok
                || !fresh
            {
                self.rest = Rest::default();
                return self.stopped_output(true, false, tick_fault);
            }
            if let Some(s) = imu_sample {
                if self.rest.add(s) {
                    self.ready = true;
                    if self.needs_reset {
                        self.kernel = K::new(&self.settings);
                        self.needs_reset = false;
                    }
                }
            }
            return self.stopped_output(false, true, None);
        }

        // Active flight/ground state: determine whether this tick must stop.
        let fatal =
            self.latched_fault || slow_out.fault || !gap_ok || !age_ok || imu_sample.is_none();
        let ground_fault = !self.flying && (missed_slot || tick_fault.is_some() || !fresh);
        let must_stop = fatal || ground_fault;

        // Always build a Sample with current `now_us` (true elapsed time) and explicit fault flags
        // so the kernel never has a fault or elapsed time hidden from it.
        let mut flags = 0u8;
        let (gyro, accel) = if let Some(s) = imu_sample.filter(|_| age_ok) {
            flags |= FLAG_GYRO_OK | FLAG_ACCEL_OK;
            if fresh {
                flags |= FLAG_FRESH;
            }
            if s.accel_fresh {
                flags |= FLAG_ACCEL_FRESH;
            }
            (s.gyro, s.accel)
        } else {
            ([0; 3], [0; 3])
        };
        if tick_fault.is_some() {
            flags |= FLAG_IMU_FAULT;
        }
        if missed_slot || !gap_ok {
            flags |= FLAG_MISSED_SLOT;
        }
        if must_stop {
            flags |= FLAG_FAULT;
        }
        let sample = Sample::new(gyro, accel, now_us, flags);

        let raw_cmd = self.sbus.command(now_us);
        if self.need_disarm && matches!(raw_cmd, Some(c) if !c.arm && c.throttle <= FLIGHT_THROTTLE)
        {
            self.need_disarm = false;
        }
        let cmd = if self.need_disarm {
            raw_cmd.map(|c| Command { arm: false, ..c })
        } else {
            raw_cmd
        };

        let out = self.kernel.step(&sample, cmd);
        let out_valid = out.motors.iter().all(|&m| m <= MAX_COMMAND);

        if must_stop || !out_valid {
            self.stop_flight();
            return self.stopped_output(true, false, tick_fault);
        }

        let effective = if out.armed {
            self.flying = self.flying || raw_cmd.is_none_or(|c| c.throttle > FLIGHT_THROTTLE);
            out
        } else {
            self.flying = false;
            Output::STOPPED
        };

        let pulses = self.timing.pulses(effective.motors, effective.armed, false);
        let compares = pulses.map(|p| self.timing.pwm2_compare(p));
        let feed_watchdog = !missed_slot && tick_fault.is_none() && fresh;
        let flight_progress = self.flying && tick_fault.is_none() && fresh;

        TickOutput {
            pulses,
            compares,
            armed: effective.armed,
            flying: self.flying,
            fault: false,
            feed_watchdog,
            flight_progress,
            imu_fault: tick_fault,
        }
    }

    /// Post-emit 500 Hz phase: reads 7-byte `INT_STATUS` + accelerometer (`0x3A..=0x40`) after
    /// the motor pulse has already been launched so accel I2C time adds zero delay to gyro->motor.
    pub fn poll_accel_after_emit(
        &mut self,
        bus: &mut impl I2cBus,
        now_us: u64,
        gyro_tick: &TickOutput,
    ) -> AccelStep {
        if gyro_tick.fault || gyro_tick.imu_fault.is_some() || !self.imu.accel_due() {
            return AccelStep::NotDue;
        }
        let res = self.imu.poll_accel(bus, now_us);
        let af = self.imu.last_fault();
        match (res, af) {
            (Ok(s), None) => {
                let flags = FLAG_GYRO_OK | FLAG_ACCEL_OK | FLAG_FRESH | FLAG_ACCEL_FRESH;
                AccelStep::Ready(SlowInput {
                    accel: s.accel,
                    gyro: s.gyro,
                    time_us: now_us,
                    flags,
                    command: self.sbus.command(now_us),
                    seq: 0,
                })
            }
            (Ok(_), Some(fault)) if self.flying => AccelStep::Held(fault),
            (_, Some(fault)) => {
                if self.ready {
                    let _ = self
                        .kernel
                        .step(&Sample::invalid(now_us, FLAG_IMU_FAULT), None);
                }
                self.stop_flight();
                AccelStep::Stopped(fault)
            }
            (Err(fault), None) => {
                if self.ready {
                    let _ = self
                        .kernel
                        .step(&Sample::invalid(now_us, FLAG_IMU_FAULT), None);
                }
                self.stop_flight();
                AccelStep::Stopped(fault)
            }
        }
    }

    /// Combined single-call step for host tests: runs gyro -> fast kernel -> 500 Hz accel check.
    pub fn step(&mut self, bus: &mut impl I2cBus, now_us: u64) -> TickOutput {
        let imu_res = self.poll_gyro_only(bus, now_us);
        let mut out = self.step_with_gyro(imu_res, now_us, SlowOutput::ZERO);
        match self.poll_accel_after_emit(bus, now_us, &out) {
            AccelStep::NotDue | AccelStep::Ready(_) => out,
            AccelStep::Held(fault) => {
                out.feed_watchdog = false;
                out.flight_progress = false;
                out.imu_fault = Some(fault);
                out
            }
            AccelStep::Stopped(fault) => self.stopped_output(true, false, Some(fault)),
        }
    }
}
