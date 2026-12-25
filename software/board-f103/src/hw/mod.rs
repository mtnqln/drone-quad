//! Minimal STM32F103C8/CB register access written from ST RM0008 (medium-density) and DS5319.
//! No GPL code, no external PAC crate. Fault handlers and panic force all motor pins LOW.

use board_f103::{
    combine_timer,
    pins::{Pin, Port, LED, MOTOR_PINS},
    FLASH_ACR, IWDG_BOOT_PR, IWDG_BOOT_RLR, IWDG_RUN_PR, IWDG_RUN_RLR, RCC_CFGR, TIM2_PSC,
};
use core::cell::Cell;
use cortex_m::interrupt::{free, InterruptNumber, Mutex};
use cortex_m_rt::{exception, ExceptionFrame};

pub mod i2c;
#[cfg(feature = "motors")]
pub mod motors;
pub mod serial;

/// Raw MMIO peripheral block (word-aligned 32-bit registers).
#[derive(Clone, Copy)]
pub(super) struct Block(pub usize);

impl Block {
    #[inline]
    pub(super) fn read(self, offset: usize) -> u32 {
        // SAFETY: callers only pass valid, word-aligned STM32F103 peripheral register offsets
        // from ST RM0008 after enabling the peripheral's RCC clock.
        unsafe { ((self.0 + offset) as *const u32).read_volatile() }
    }

    #[inline]
    pub(super) fn write(self, offset: usize, value: u32) {
        // SAFETY: same MMIO contract as `read`; no Rust references are formed to registers.
        unsafe { ((self.0 + offset) as *mut u32).write_volatile(value) }
    }

    #[inline]
    pub(super) fn modify(self, offset: usize, clear: u32, set: u32) {
        self.write(offset, (self.read(offset) & !clear) | set);
    }

    pub(super) fn wait(self, offset: usize, mask: u32, want: u32, limit: u32) -> Option<()> {
        (0..limit)
            .any(|_| self.read(offset) & mask == want)
            .then_some(())
    }
}

// Peripheral base addresses (ST RM0008 §3.3, Table 3).
pub(super) const TIM2: Block = Block(0x4000_0000);
#[cfg(feature = "motors")]
pub(super) const TIM3: Block = Block(0x4000_0400);
const IWDG: Block = Block(0x4000_3000);
pub(super) const USART2: Block = Block(0x4000_4400);
pub(super) const I2C1: Block = Block(0x4000_5400);
const AFIO: Block = Block(0x4001_0000);
const GPIO: [Block; 3] = [Block(0x4001_0800), Block(0x4001_0c00), Block(0x4001_1000)];
pub(super) const RCC: Block = Block(0x4002_1000);
const FLASH: Block = Block(0x4002_2000);

// STM32F103 GPIO 4-bit CRL/CRH mode codes (ST RM0008 §9.2.1–2).
pub(super) const GPIO_IN_PULL: u32 = 0x8;
pub(super) const GPIO_OUT_PP_2MHZ: u32 = 0x2;
pub(super) const GPIO_OUT_OD_2MHZ: u32 = 0x6;
#[cfg(feature = "motors")]
pub(super) const GPIO_AF_PP_50MHZ: u32 = 0xb;
pub(super) const GPIO_AF_OD_50MHZ: u32 = 0xf;

pub(super) fn gpio_mode(pin: Pin, cfg_bits: u32) {
    let g = GPIO[pin.port as usize];
    let reg = if pin.num < 8 { 0x00 } else { 0x04 };
    let shift = u32::from(pin.num % 8) * 4;
    g.modify(reg, 0xf << shift, (cfg_bits & 0xf) << shift);
}

pub(super) fn gpio_write(pin: Pin, high: bool) {
    let g = GPIO[pin.port as usize];
    let bit = u32::from(pin.num) + if high { 0 } else { 16 };
    g.write(0x10, 1 << bit);
}

pub(super) fn gpio_read(pin: Pin) -> bool {
    let g = GPIO[pin.port as usize];
    g.read(0x08) & (1 << u32::from(pin.num)) != 0
}

/// STM32F103 medium-density NVIC IRQ numbers used by this board (ST RM0008 Table 63).
#[derive(Clone, Copy)]
#[repr(u16)]
pub(super) enum Irq {
    Tim2 = 28,
    I2c1Ev = 31,
    I2c1Er = 32,
    Usart2 = 38,
}

// SAFETY: enum discriminants match ST RM0008 Table 63 medium-density vector positions.
unsafe impl InterruptNumber for Irq {
    fn number(self) -> u16 {
        self as u16
    }
}

/// Immediately forces all four motor pins LOW as push-pull outputs.
pub fn inactive_motors() {
    // Enable AFIO, GPIOA, GPIOB, GPIOC clocks so motor pads can be driven immediately.
    RCC.modify(0x18, 0, (1 << 4) | (1 << 3) | (1 << 2) | 1);
    let _ = RCC.read(0x18);
    for &pin in &MOTOR_PINS {
        gpio_write(pin, false);
        gpio_mode(pin, GPIO_OUT_PP_2MHZ);
    }
}

/// Sets the assumed active-low status LED on PC13.
pub fn set_led(on: bool) {
    gpio_write(LED, !on);
}

/// Safe halt: masks IRQs, forces all motor pins LOW, and spins until IWDG resets the chip.
pub fn halt() -> ! {
    cortex_m::interrupt::disable();
    #[cfg(feature = "motors")]
    motors::stop();
    inactive_motors();
    set_led(true);
    cortex_m::asm::dsb();
    loop {
        cortex_m::asm::nop();
    }
}

static TIMER_HIGH: Mutex<Cell<u32>> = Mutex::new(Cell::new(0));

/// Initializes GPIO (motors LOW), IWDG, 72 MHz HSE PLL clock, TIM2 1 MHz clock, I2C1 and USART2.
pub fn init() -> Option<()> {
    inactive_motors();
    gpio_write(LED, true); // active-low LED off
    gpio_mode(LED, GPIO_OUT_PP_2MHZ);

    // Start independent watchdog early with boot timeout (~800 ms) before clock switch.
    start_watchdog(IWDG_BOOT_PR, IWDG_BOOT_RLR)?;

    // Flash 2 wait states + prefetch buffer before raising SYSCLK to 72 MHz (RM0008 §3.3.3).
    FLASH.write(0x00, FLASH_ACR);
    FLASH.wait(0x00, 0x17, FLASH_ACR, 1_000)?;

    // Start 8 MHz HSE crystal (RM0008 §7.3.1).
    RCC.modify(0x00, 0, 1 << 16);
    RCC.wait(0x00, 1 << 17, 1 << 17, 500_000)?;

    // Configure PLL (HSE × 9 = 72 MHz), APB1 = /2 (36 MHz), APB2 = /1 (72 MHz).
    RCC.write(0x04, RCC_CFGR);
    RCC.modify(0x00, 0, 1 << 24); // PLLON
    RCC.wait(0x00, 1 << 25, 1 << 25, 500_000)?;

    // Switch SYSCLK to PLL.
    RCC.modify(0x04, 3, 2);
    RCC.wait(0x04, 0xc, 0x8, 10_000)?;

    // Disable JTAG, keep SWD enabled on PA13/PA14 (RM0008 §9.4.2; all other remaps = 0).
    AFIO.write(0x04, 2 << 24);

    // Enable TIM2, USART2, I2C1 on APB1 (TIM3 is only enabled under feature `motors`).
    RCC.modify(0x1c, 0, (1 << 21) | (1 << 17) | 1);
    let _ = RCC.read(0x1c);

    // TIM2: 72 MHz / 72 = 1 MHz 16-bit free-running counter with wrap IRQ.
    TIM2.write(0x28, u32::from(TIM2_PSC));
    TIM2.write(0x2c, 0xffff);
    TIM2.write(0x14, 1); // UG: load PSC/ARR
    TIM2.write(0x10, 0); // clear UIF caused by UG
    TIM2.write(0x0c, 1); // UIE
    TIM2.write(0x00, 1); // CEN
                         // SAFETY: TIM2 ISR only touches TIM2.SR and critical-section-guarded TIMER_HIGH.
    unsafe { cortex_m::peripheral::NVIC::unmask(Irq::Tim2) };

    i2c::init();
    serial::init();
    Some(())
}

/// Monotonic 64-bit microsecond timestamp derived from 16-bit TIM2 + wrap IRQ.
pub fn micros() -> u64 {
    free(|cs| {
        let hi = TIMER_HIGH.borrow(cs).get();
        let cnt = TIM2.read(0x24) as u16;
        let uif = TIM2.read(0x10) & 1 != 0;
        combine_timer(hi, cnt, uif)
    })
}

fn start_watchdog(pr: u32, rlr: u32) -> Option<()> {
    IWDG.write(0x00, 0xcccc);
    IWDG.write(0x00, 0x5555);
    IWDG.write(0x04, pr & 7);
    IWDG.write(0x08, rlr & 0xfff);
    IWDG.wait(0x0c, 3, 0, 200_000)?;
    IWDG.write(0x00, 0xaaaa);
    Some(())
}

/// Shortens IWDG to ~10 ms nominal once IMU startup has finished.
pub fn shorten_watchdog() -> Option<()> {
    start_watchdog(IWDG_RUN_PR, IWDG_RUN_RLR)
}

pub fn feed_watchdog() {
    IWDG.write(0x00, 0xaaaa);
}

// --- Vector table for STM32F103 medium-density (43 IRQs, ST RM0008 Table 63) ---

extern "C" {
    fn DefaultHandler();
}

#[no_mangle]
unsafe extern "C" fn TIM2_IRQ() {
    if TIM2.read(0x10) & 1 != 0 {
        TIM2.write(0x10, 0);
        free(|cs| {
            let cell = TIMER_HIGH.borrow(cs);
            cell.set(cell.get().wrapping_add(1));
        });
    }
}

#[derive(Clone, Copy)]
#[repr(C)]
pub union Vector {
    handler: unsafe extern "C" fn(),
    _reserved: u32,
}

#[link_section = ".vector_table.interrupts"]
#[no_mangle]
pub static __INTERRUPTS: [Vector; 43] = {
    let mut table = [Vector {
        handler: DefaultHandler,
    }; 43];
    table[Irq::Tim2 as usize] = Vector { handler: TIM2_IRQ };
    table[Irq::I2c1Ev as usize] = Vector {
        handler: i2c::I2C1_EV_IRQ,
    };
    table[Irq::I2c1Er as usize] = Vector {
        handler: i2c::I2C1_ER_IRQ,
    };
    table[Irq::Usart2 as usize] = Vector {
        handler: serial::USART2_IRQ,
    };
    table
};

// Keep Port import used for clarity on host/target parity.
const _: Port = Port::A;

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    halt()
}

#[exception]
unsafe fn HardFault(_: &ExceptionFrame) -> ! {
    halt()
}

#[exception]
unsafe fn DefaultHandler(_: i16) {
    halt()
}

#[exception]
unsafe fn NonMaskableInt() {
    halt()
}
