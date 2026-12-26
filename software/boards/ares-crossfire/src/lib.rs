#![no_std]
#![forbid(unsafe_code)]
//! Everything of the board that also runs on the PC: the flight chain, the start-up, the pins and
//! the clock arithmetic. Registers are in `hw`, only in the image.

pub mod boot;
pub mod chain;
pub mod pins;
pub mod report;
pub mod sbus_in;

use drivers::{mpu6xxx, oneshot125::Timing};

/// Target system clock: 72 MHz from either 8 MHz HSE × 9 or 12 MHz HSE × 6 (ST RM0008 §7.2–7.3).
pub const SYSCLK_HZ: u32 = 72_000_000;
/// Internal clock, -2 to +2.5 % (see `select_hse`).
pub const HSI_HZ: u32 = 8_000_000;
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
///
/// A right crystal is exact, so the window only covers the HSI: -2 to +2.5 % from -40 to 105 °C
/// (DS5319 §5.3.7, *not read again here*), and 0.5 % for the measurement. A cold or warm HSI can still
/// hide a crystal up to 5 % fast. The marking on the crystal must be checked.
pub const fn select_hse(hsi_ticks: u32, hse_ticks: u32) -> Option<HseClock> {
    if hsi_ticks < MIN_CAL_TICKS || hse_ticks < MIN_CAL_TICKS {
        return None;
    }
    let ratio_milli = (hse_ticks as u64 * 1000) / (hsi_ticks as u64);
    if ratio_milli >= 970 && ratio_milli <= 1026 {
        Some(HseClock::Mhz8)
    } else if ratio_milli >= 1455 && ratio_milli <= 1539 {
        Some(HseClock::Mhz12)
    } else {
        None
    }
}

/// Fast part, and slow part behind it.
pub const LOOP_HZ: u32 = 2000;
pub const PERIOD_US: u64 = 1_000_000 / LOOP_HZ as u64;

/// Fastest I²C clock of the chip (DS5319 §5.3.16).
pub const I2C_CLOCK_HZ: u32 = 400_000;
/// Wire time of a reading: two addresses, the register and `len` bytes, 9 clocks each.
pub const fn read_us(len: usize) -> u64 {
    (9 * (3 + len as u64) * 1_000_000).div_ceil(I2C_CLOCK_HZ as u64)
}
/// Time after the tick when a reading is given up. The end of an acceleration may pass the tick a
/// little. The gyro then follows, and must leave time for a pulse and a repair of the bus.
pub const fn late_us(read: chain::Read) -> u64 {
    match read {
        chain::Read::Accel => 70,
        chain::Read::Gyro => 350,
    }
}
const _: () = assert!(
    late_us(chain::Read::Gyro) > late_us(chain::Read::Accel) + read_us(mpu6xxx::GYRO.1) + 50
        && late_us(chain::Read::Gyro) + 100 < PERIOD_US
        && start_us(chain::Read::Gyro) > late_us(chain::Read::Accel)
);
/// Latest time after the tick for the start of a reading: it must end before its limit. An
/// acceleration ends after the next tick. 20 µs: twice the estimate for START, STOP and interrupts.
pub const fn start_us(read: chain::Read) -> u64 {
    let (limit, len) = match read {
        chain::Read::Gyro => (0, mpu6xxx::GYRO.1),
        chain::Read::Accel => (PERIOD_US, mpu6xxx::ACCEL.1),
    };
    limit + late_us(read) - read_us(len) - 20
}
/// The chain counts its ticks this much early. So a clock that is behind the timer by up to 2 µs
/// still sees every tick and every limit at its own event.
pub const CLOCK_LAG_US: u64 = 2;

/// TIM2 and TIM3 prescaler: 72 MHz / (71 + 1) = 1 MHz (1 µs/tick).
pub const TIM_US_PSC: u16 = (TIM_APB1_HZ / 1_000_000 - 1) as u16;
pub const TIM3_ARR: u16 = (PERIOD_US - 1) as u16;
/// TIM1 (APB2 72 MHz) and TIM4 (APB1×2 72 MHz) prescaler: /2 = 36 MHz for OneShot125
/// (125 µs = 4500 ticks, 250 µs = 9000 ticks).
pub const MOTOR_TIM_PSC: u16 = 1;
pub const MOTOR_TIM_CLOCK_HZ: u32 = TIM_APB2_HZ / (MOTOR_TIM_PSC as u32 + 1);
pub const MOTOR_TIMING: Timing = Timing {
    min: (MOTOR_TIM_CLOCK_HZ / 8_000) as u16,
    max: (MOTOR_TIM_CLOCK_HZ / 4_000) as u16,
};
const _: () = assert!(TIM_APB1_HZ == TIM_APB2_HZ);

/// USART2 S-BUS registers on APB1 = 36 MHz (ST RM0008 §27.6.3–5):
/// 100,000 baud exact (`36_000_000 / 100_000 = 360`), 8 data + even parity (`M=1, PCE=1, PS=0`),
/// 2 stop bits (`STOP=10`). STM32F103 cannot invert RX in hardware.
pub const USART2_SBUS_BRR: u32 = APB1_HZ / 100_000;
pub const USART2_SBUS_CR1: u32 = (1 << 13) | (1 << 12) | (1 << 10) | (1 << 5) | (1 << 2);
pub const USART2_SBUS_CR2: u32 = 2 << 12;

/// USART1 to the USB chip: 115,200 baud, 8 data bits, no parity, one stop bit. UE and TE only, so the
/// receiver stays off (RM0008 §27.6.4).
pub const USART1_CR1: u32 = 1 << 13 | 1 << 3;
pub const fn usart1_brr(clock_hz: u32) -> u32 {
    (clock_hz + 57_600) / 115_200
}

/// I2C2 Fast Mode (400 kHz) on APB1 = 36 MHz (ST RM0008 §26.6):
/// FREQ = 36 MHz, CCR = 36M / (3 * 400k) = 30 with F/S=1 (bit 15), DUTY=0 (1:2), TRISE = 11.
pub const I2C2_FREQ_MHZ: u32 = APB1_HZ / 1_000_000;
pub const I2C2_CCR_400KHZ: u32 = (1 << 15) | (APB1_HZ / (3 * I2C_CLOCK_HZ));
pub const I2C2_TRISE_400KHZ: u32 = 11;

/// Independent watchdog (IWDG, LSI nominal 40 kHz, range 30–60 kHz per ST DS5319 §5.3.9):
/// - Boot: PR=3 (/32, ~1.25 kHz), RLR=1000 -> ~800 ms nominal (533–1067 ms) for HSE/IMU startup.
/// - Run: 5.6 ms at 60 kHz, 8.4 ms at 40 kHz, 11.2 ms at 30 kHz. The kernel stops first, after 3 ms.
pub const IWDG_BOOT_PR: u32 = 3;
pub const IWDG_BOOT_RLR: u32 = 1000;
/// Limits of the waits of the start, in looks at a register: 5 to 15 cycles each, 20 in the count.
/// Together they end before the watchdog, see `the_waits_of_the_start...` in `tests/board.rs`.
/// Crystal: 0.13 to 0.25 s, on a bus without extra cycles.
pub const HSE_WAIT: u32 = 200_000;
/// 6 to 19 ms at 8 MHz. The slowest parts, PLL and RTC, take 0.2 ms (DS5319 §5.3.8, RM0008 §18.4).
pub const CLOCK_WAIT: u32 = 10_000;
/// 32 ticks of the RTC take 2.1 to 4.3 ms.
pub const COUNT_WAIT: u32 = 30_000;
/// The watchdog takes a new prescaler after up to 6 of its old ticks: 6.4 ms from /32 at 30 kHz (assumed).
pub const DOG_WAIT: u32 = 120_000;
pub const IWDG_RUN_PR: u32 = 0;
pub const IWDG_RUN_RLR: u32 = 83;

/// Cortex-M3 NVIC / SCB interrupt priority table (STM32F103 implements 4 bits: `0..=15`).
/// Lower numeric value = higher preemption priority (`PRIGROUP = 3`, 4 preemption / 0 subpriority).
pub mod prio {
    /// `SCB.AIRCR` `PRIGROUP = 3`: all 4 priority bits are preemption priority (ST PM0056 §4.4.5).
    pub const PRIGROUP_4_PREEMPT: u32 = 3;
    pub const AIRCR_PRIGROUP_VALUE: u32 = (0x05fa << 16) | (PRIGROUP_4_PREEMPT << 8);

    /// 1 MHz clock wrap, a few instructions.
    pub const TIM2: u8 = 1;
    /// I2C2 events and errors. They only touch the bus.
    pub const I2C2: u8 = 2;
    /// One S-BUS byte every 120 µs.
    pub const USART2: u8 = 3;
    /// TIM3 and DMA1 channel 5: the whole flight chain, so it never interrupts itself.
    /// The slow part is the main thread, below every interrupt.
    pub const CHAIN: u8 = 5;

    /// Encodes a 4-bit STM32F103 priority (`0..=15`) into an 8-bit NVIC `IPR` / SCB `SHPR` byte.
    pub const fn encode(level: u8) -> u8 {
        (level & 0x0f) << 4
    }

    const _: () = assert!(0 < TIM2 && TIM2 < I2C2 && I2C2 < USART2 && USART2 < CHAIN && CHAIN < 16);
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

/// One byte from USART2 RX with its error mark.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RxByte {
    pub byte: u8,
    pub damaged: bool,
}

/// 64-entry interrupt-fed RX ring buffer (USART SR error mask `0x0F` = PE|FE|NE|ORE, RXNE = `0x20`).
pub struct Ring {
    bytes: [RxByte; 64],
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
            bytes: [RxByte {
                byte: 0,
                damaged: false,
            }; 64],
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
            self.bytes[(self.head + 63) % 64].damaged = true;
            return;
        }
        let pos = (self.head + self.len) % 64;
        self.bytes[pos] = RxByte { byte, damaged };
        self.len += 1;
    }

    pub fn take(&mut self) -> Option<RxByte> {
        if self.len == 0 {
            return None;
        }
        let item = self.bytes[self.head];
        self.head = (self.head + 1) % 64;
        self.len -= 1;
        Some(item)
    }
}
