#![no_std]
#![forbid(unsafe_code)]
//! Pure, hardware-independent STM32F103 board logic (HSE crystal detection, clock/register math,
//! 16-bit timer wrap, serial RX ring, S-BUS input, integer rest check, load stats, and
//! ground/flight fault supervisor). Tested on PC.

pub mod kernel;
pub mod pins;
pub mod sbus_in;

use drivers::{
    icm42688::Rotation,
    mpu6xxx::{Config as ImuConfig, Fault as ImuFault, I2cBus, Mpu6xxx, Sample as ImuSample},
    oneshot125::{Timing as MotorTiming, MAX_COMMAND},
};
use kernel::{
    Command, Kernel, Output, Sample, Settings, FLAG_ACCEL_OK, FLAG_FAULT, FLAG_FRESH, FLAG_GYRO_OK,
    FLAG_IMU_FAULT, FLAG_MISSED_SLOT,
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

/// Main flight loop rate: 1 kHz (1000 µs slot).
pub const LOOP_HZ: u32 = 1000;
pub const PERIOD_US: u64 = 1_000_000 / LOOP_HZ as u64;
/// Maximum allowed gap in flight before stopping motors (matches F405 `PERIOD + MAX_AGE_US`).
pub const MAX_GAP_US: u64 = PERIOD_US + drivers::mpu6xxx::MAX_AGE_US;
/// Throttle threshold (5% of 1000) above which flight fault rules apply, matching F405 (0.05).
pub const FLIGHT_THROTTLE: u16 = 50;
/// Still, near-level samples required before flight (100 ms at 1 kHz, same wall time as F405).
pub const REST_SAMPLES: u32 = 100;

/// TIM2 prescaler: 72 MHz / (71 + 1) = 1 MHz (1 µs/tick).
pub const TIM2_PSC: u16 = (TIM_APB1_HZ / 1_000_000 - 1) as u16;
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
pub const I2C2_CCR_400KHZ: u32 = (1 << 15) | (APB1_HZ / (3 * 400_000));
pub const I2C2_TRISE_400KHZ: u32 = 11;

/// Bounded I2C budget inside one 1000 µs slot (leaves >= 295 µs for S-BUS + kernel + OneShot125):
/// - Normal 1-byte INT_STATUS (~95 µs) + 14-byte burst (~388 µs) = ~483 µs.
/// - Per-slot transfer budget cap = 600 µs; optional 9-clock bus recovery = 105 µs.
pub const I2C_BUSY_WAIT_US: u64 = 30;
pub const I2C_TRANSFER_BUDGET_US: u64 = 600;
pub const I2C_RECOVER_US: u64 = 105;
pub const I2C_SLOT_BUDGET_US: u64 = I2C_TRANSFER_BUDGET_US + I2C_RECOVER_US;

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
/// - Run:  PR=0 (/4, ~10 kHz),   RLR=100  -> ~10.1 ms nominal (6.7–13.5 ms), survives
///   `MAX_GAP_US + PERIOD_US` (4.5 ms) even at 60 kHz LSI while resetting a stalled loop quickly.
pub const IWDG_BOOT_PR: u32 = 3;
pub const IWDG_BOOT_RLR: u32 = 1000;
pub const IWDG_RUN_PR: u32 = 0;
pub const IWDG_RUN_RLR: u32 = 100;

const _: () = assert!(TIM_APB1_HZ == TIM_APB2_HZ);
const _: () = assert!(I2C_SLOT_BUDGET_US < PERIOD_US - 250);
const _: () = assert!((IWDG_RUN_RLR + 1) as u64 * 4 * 1000 > 60 * (MAX_GAP_US + PERIOD_US));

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

/// True if work finished within the current loop slot.
pub const fn healthy(start_us: u64, end_us: u64) -> bool {
    end_us >= start_us && end_us - start_us < PERIOD_US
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

/// Board supervisor combining MPU-6050/6500, S-BUS, integer `Rest`, flight kernel and OneShot125
/// safety limits, with F405-style ground vs flight/descent fault handling.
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

    /// Latches a fatal hardware fault (e.g. motor timer failure).
    pub fn force_fault(&mut self) {
        self.latched_fault = true;
    }

    /// Called when work exceeded one slot: stops on the ground, keeps flying in flight (like F405).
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

    /// Runs one board loop step: poll IMU, check ground/flight fault rules, always report faults
    /// and elapsed time to the kernel, and guard OneShot125 pulses.
    pub fn step(&mut self, bus: &mut impl I2cBus, now_us: u64) -> TickOutput {
        let gap = self
            .last_us
            .replace(now_us)
            .map_or(Some(PERIOD_US), |prev| now_us.checked_sub(prev));
        let gap_ok = matches!(gap, Some(PERIOD_US..=MAX_GAP_US));
        let missed_slot = gap != Some(PERIOD_US);

        let imu_res = self.imu.poll(bus, now_us);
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
                    && age == Some(PERIOD_US)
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
        let fatal = self.latched_fault || !gap_ok || !age_ok || imu_sample.is_none();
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
}
