#![no_std]
#![forbid(unsafe_code)]
//! Pure, hardware-independent STM32F103 board logic (clock/register values, 16-bit timer wrap,
//! serial RX ring, S-BUS input, and fault-stopping loop supervisor). Tested on PC.

pub mod kernel;
pub mod pins;
pub mod sbus_in;

use drivers::{
    icm42688::Rotation,
    mpu6xxx::{Config as ImuConfig, Fault as ImuFault, I2cBus, Mpu6xxx},
    oneshot125::{Timing as MotorTiming, MAX_COMMAND},
};
use kernel::{Kernel, Output, Sample, Settings};
use sbus_in::SbusInput;

/// 8 MHz HSE × 9 PLL = 72 MHz SYSCLK (ST RM0008 §7.2–7.3).
pub const PLL_MUL: u32 = 9;
pub const SYSCLK_HZ: u32 = pins::HSE_HZ * PLL_MUL;
pub const AHB_HZ: u32 = SYSCLK_HZ;
pub const APB1_HZ: u32 = SYSCLK_HZ / 2;
pub const APB2_HZ: u32 = SYSCLK_HZ;
/// APB1 timers run at 2 × PCLK1 when PPRE1 != /1 (ST RM0008 §7.2).
pub const TIM_APB1_HZ: u32 = APB1_HZ * 2;

/// Flash ACR: prefetch buffer enabled (bit 4) + 2 wait states for 48 < SYSCLK <= 72 MHz (RM0008 §3.3.3).
pub const FLASH_ACR: u32 = 1 << 4 | 2;
/// RCC_CFGR: PPRE1=/2 (4<<8), PPRE2=/1 (0<<11), ADCPRE=/6 (2<<14), PLLSRC=HSE (1<<16), PLLMUL=×9 (7<<18).
pub const RCC_CFGR: u32 = (4 << 8) | (2 << 14) | (1 << 16) | (7 << 18);

/// Main flight loop rate: 1 kHz (1000 µs slot fits 400 kHz I2C burst + integer kernel + OneShot125).
pub const LOOP_HZ: u32 = 1000;
pub const PERIOD_US: u64 = 1_000_000 / LOOP_HZ as u64;
/// Maximum allowed gap between slots before stopping motors.
pub const MAX_GAP_US: u64 = 3000;

/// TIM2 prescaler: 72 MHz / (71 + 1) = 1 MHz (1 µs/tick).
pub const TIM2_PSC: u16 = (TIM_APB1_HZ / 1_000_000 - 1) as u16;
/// TIM3 prescaler: 72 MHz / (1 + 1) = 36 MHz for OneShot125 (125 µs = 4500 ticks, 250 µs = 9000 ticks).
pub const TIM3_PSC: u16 = 1;
pub const TIM3_CLOCK_HZ: u32 = TIM_APB1_HZ / (TIM3_PSC as u32 + 1);

/// USART2 S-BUS registers on APB1 = 36 MHz (ST RM0008 §27.6.3–5):
/// 100,000 baud exact (`36_000_000 / 100_000 = 360`), 8 data + even parity (`M=1, PCE=1, PS=0`), 2 stop bits (`STOP=10`).
/// STM32F103 cannot invert RX in hardware: external inverter required.
pub const USART2_SBUS_BRR: u32 = APB1_HZ / 100_000;
pub const USART2_SBUS_CR1: u32 = (1 << 13) | (1 << 12) | (1 << 10) | (1 << 5) | (1 << 2);
pub const USART2_SBUS_CR2: u32 = 2 << 12;

/// I2C1 Fast Mode (400 kHz) on APB1 = 36 MHz (ST RM0008 §26.6):
/// FREQ = 36 MHz, CCR = 36M / (3 * 400k) = 30 with F/S=1 (bit 15), DUTY=0 (1:2), TRISE = 36*0.3 + 1 = 11.
pub const I2C1_FREQ_MHZ: u32 = APB1_HZ / 1_000_000;
pub const I2C1_CCR_400KHZ: u32 = (1 << 15) | (APB1_HZ / (3 * 400_000));
pub const I2C1_TRISE_400KHZ: u32 = 11;

/// Independent watchdog (IWDG, LSI nominal 40 kHz, range 30–60 kHz per ST DS5319 §5.3.9):
/// - Boot: PR=3 (/32, ~1.25 kHz), RLR=1000 -> ~800 ms nominal (533–1067 ms) for IMU startup.
/// - Run:  PR=0 (/4, ~10 kHz),   RLR=100  -> ~10 ms nominal (6.7–13.3 ms) so a stalled loop resets fast.
pub const IWDG_BOOT_PR: u32 = 3;
pub const IWDG_BOOT_RLR: u32 = 1000;
pub const IWDG_RUN_PR: u32 = 0;
pub const IWDG_RUN_RLR: u32 = 100;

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
    /// Four OneShot125 pulse widths in `TIM3` ticks (always within `min..=max`, stop on fault).
    pub pulses: [u16; 4],
    /// Four `TIM3` PWM-mode-2 compare register values (guaranteed >= 1, never holds idle high).
    pub compares: [u16; 4],
    /// Whether the board is armed and emitting non-stop commands.
    pub armed: bool,
    /// True if any fault forced the motors to the stop pulse.
    pub fault: bool,
    /// True if the loop is healthy enough to feed the hardware watchdog.
    pub feed_watchdog: bool,
    /// Last IMU fault if any.
    pub imu_fault: Option<ImuFault>,
}

/// Board supervisor combining MPU-6050/6500, S-BUS, flight kernel and OneShot125 safety limits.
pub struct Supervisor<K: Kernel> {
    imu: Mpu6xxx,
    sbus: SbusInput,
    kernel: K,
    timing: MotorTiming,
    last_us: Option<u64>,
    last_imu_date: Option<u64>,
    latched_fault: bool,
}

impl<K: Kernel> Supervisor<K> {
    pub fn new(settings: Settings) -> Option<Self> {
        let rot = Rotation::new(settings.rotation)?;
        let imu_cfg = ImuConfig::new(settings.loop_hz, settings.imu_addr, rot)?;
        let timing = MotorTiming::new(TIM3_CLOCK_HZ)?;
        Some(Self {
            imu: Mpu6xxx::new(imu_cfg),
            sbus: SbusInput::new(),
            kernel: K::new(&settings),
            timing,
            last_us: None,
            last_imu_date: None,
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

    /// Forces the supervisor into fault state (stops motors on the next tick).
    pub fn force_fault(&mut self) {
        self.latched_fault = true;
    }

    /// Runs one board loop step: poll IMU, run kernel, clamp/guard OneShot125 pulses.
    /// Any IMU fault, timing overrun, invalid output or latched fault forces the stop pulse.
    pub fn step(&mut self, bus: &mut impl I2cBus, now_us: u64) -> TickOutput {
        let timing_ok = match self.last_us {
            None => true,
            Some(prev) => matches!(now_us.checked_sub(prev), Some(1..=MAX_GAP_US)),
        };
        self.last_us = Some(now_us);

        let imu_res = self.imu.poll(bus, now_us);
        let (sample, imu_fault) = match imu_res {
            Ok(s) => {
                let fresh = self.last_imu_date != Some(s.date_us);
                self.last_imu_date = Some(s.date_us);
                (Sample::valid(s.gyro, s.accel, s.date_us, fresh), None)
            }
            Err(f) => (Sample::invalid(now_us), Some(f)),
        };

        let cmd = self.sbus.command(now_us);
        let out = self.kernel.step(&sample, cmd);

        let out_valid = out.motors.iter().all(|&m| m <= MAX_COMMAND);
        let fault = self.latched_fault || !timing_ok || imu_fault.is_some() || !out_valid;
        if !timing_ok || !out_valid {
            self.latched_fault = true;
        }

        let effective = if fault { Output::STOPPED } else { out };
        let pulses = self
            .timing
            .pulses(effective.motors, effective.armed, fault);
        let compares = pulses.map(|p| self.timing.pwm2_compare(p));

        // Feed watchdog during normal startup (`Fault::Starting`) or healthy flight ticks.
        // Do NOT feed on latched fault or timing overrun so IWDG resets a broken loop.
        let starting = imu_fault == Some(ImuFault::Starting);
        let feed_watchdog = timing_ok && !self.latched_fault && (starting || !fault);

        TickOutput {
            pulses,
            compares,
            armed: effective.armed && !fault,
            fault,
            feed_watchdog,
            imu_fault,
        }
    }
}
