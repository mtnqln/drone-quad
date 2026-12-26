//! Minimal STM32F103C8/CB register access written from ST RM0008 (medium-density), DS5319,
//! and PM0056 (Cortex-M3 NVIC, SCB, DWT). No GPL code, no external PAC crate.
//! Every possible motor pin is held LOW from the first instructions and in every fault/panic handler.

use board_f103::{
    chain::{Io, Read},
    combine_timer, late_us,
    pins::{pad_mask, pad_setup, Pin, Port, LED},
    prio,
    report::{count_resets, Cause, Stop, GOOD_RUN_US, MAX_RESETS},
    select_hse, HseClock, CLOCK_WAIT, COUNT_WAIT, DOG_WAIT, FLASH_ACR, HSE_WAIT, HSI_HZ,
    IWDG_BOOT_PR, IWDG_BOOT_RLR, IWDG_RUN_PR, IWDG_RUN_RLR, SYSCLK_HZ, TIM3_ARR, TIM_US_PSC,
};
use core::cell::Cell;
use cortex_m::interrupt::{free, InterruptNumber, Mutex};
use cortex_m_rt::{exception, ExceptionFrame};
use drivers::mpu6xxx::{ACCEL, GYRO};

pub mod bus;
#[cfg(feature = "motors")]
pub mod motors;
pub mod serial;
pub mod usb;

/// Raw MMIO peripheral block (word-aligned 32-bit registers).
#[derive(Clone, Copy)]
pub(super) struct Block(pub usize);

impl Block {
    #[inline]
    pub(super) fn read(self, offset: usize) -> u32 {
        // SAFETY: callers only pass valid, word-aligned STM32F103 peripheral register offsets
        // from ST RM0008 / PM0056 after enabling the peripheral's RCC clock.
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

    /// The error gives the register, see `Stop`.
    pub(super) fn wait(self, offset: usize, mask: u32, want: u32, limit: u32) -> Result<(), Stop> {
        (0..limit)
            .any(|_| self.read(offset) & mask == want)
            .then_some(())
            .ok_or(self.silent(offset))
    }

    fn silent(self, offset: usize) -> Stop {
        Stop(Cause::Clock, ((self.0 + offset) & 0xffff) as i32)
    }
}

// Peripheral base addresses (ST RM0008 §3.3 Table 3 & Cortex-M3 SCS/DWT/NVIC).
pub(super) const TIM2: Block = Block(0x4000_0000);
pub(super) const TIM3: Block = Block(0x4000_0400);
#[cfg(feature = "motors")]
pub(super) const TIM4: Block = Block(0x4000_0800);
const RTC: Block = Block(0x4000_2800);
const IWDG: Block = Block(0x4000_3000);
pub(super) const USART2: Block = Block(0x4000_4400);
pub(super) const I2C2: Block = Block(0x4000_5800);
const PWR: Block = Block(0x4000_7000);
const AFIO: Block = Block(0x4001_0000);
const GPIO: [Block; 3] = [Block(0x4001_0800), Block(0x4001_0c00), Block(0x4001_1000)];
#[cfg(feature = "motors")]
pub(super) const TIM1: Block = Block(0x4001_2c00);
pub(super) const DMA1: Block = Block(0x4002_0000);
pub(super) const RCC: Block = Block(0x4002_1000);
const FLASH: Block = Block(0x4002_2000);
const DWT: Block = Block(0xe000_1000);
const SYST: Block = Block(0xe000_e010);
const NVIC_IPR: Block = Block(0xe000_e400);
const SCB: Block = Block(0xe000_ed00);

// STM32F103 GPIO 4-bit CRL/CRH mode codes (ST RM0008 §9.2.1–2).
pub(super) const GPIO_IN_PULL: u32 = 0x8;
pub(super) const GPIO_OUT_PP_2MHZ: u32 = 0x2;
pub(super) const GPIO_OUT_OD_2MHZ: u32 = 0x6;
#[cfg(feature = "motors")]
pub(super) const GPIO_AF_PP_50MHZ: u32 = 0xb;
pub(super) const GPIO_AF_PP_2MHZ: u32 = 0xa;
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
    Dma1Ch5 = 15,
    Tim2 = 28,
    Tim3 = 29,
    I2c2Ev = 33,
    I2c2Er = 34,
    Usart2 = 38,
}

// SAFETY: enum discriminants match ST RM0008 Table 63 medium-density vector positions.
unsafe impl InterruptNumber for Irq {
    fn number(self) -> u16 {
        self as u16
    }
}

/// Sets the 4-bit STM32F103 NVIC priority (`0..=15`, lower = higher urgency) for `irq`.
pub(super) fn set_irq_priority(irq: Irq, level: u8) {
    let n = irq as usize;
    let word_off = (n / 4) * 4;
    let shift = (n % 4) * 8;
    NVIC_IPR.modify(
        word_off,
        0xff << shift,
        u32::from(prio::encode(level)) << shift,
    );
}

/// 4 preemption / 0 subpriority bits (`PRIGROUP = 3`).
fn init_priorities() {
    SCB.write(0x0c, prio::AIRCR_PRIGROUP_VALUE);
    cortex_m::asm::dsb();
}

/// Enables the Cortex-M3 32-bit DWT cycle counter (`CYCCNT` at 72 MHz, ARMv7-M §C1.6/C1.8).
fn init_dwt() {
    SCB.modify(0xfc, 0, 1 << 24); // DEMCR.TRCENA = 1
    DWT.write(0x04, 0); // DWT.CYCCNT = 0
    DWT.modify(0x00, 0, 1); // DWT.CTRL.CYCCNTENA = 1
}

/// Current 32-bit Cortex-M3 DWT cycle counter (`72 MHz` -> 13.89 ns/cycle, wraps every ~59.65 s).
#[inline]
pub fn cycles() -> u32 {
    DWT.read(0x04)
}

/// What the flight chain sees of the hardware.
pub struct Hardware;

impl Io for Hardware {
    fn now_us(&self) -> u64 {
        micros()
    }
    fn start(&mut self, read: Read) -> bool {
        let (register, len) = match read {
            Read::Gyro => GYRO,
            Read::Accel => ACCEL,
        };
        bus::start(register, None, len)
    }
    fn recover(&mut self) {
        bus::recover();
    }
    #[cfg(feature = "motors")]
    fn motors(&mut self, values: [u16; 4]) -> bool {
        motors::send(values)
    }
    /// The default image has no motor code.
    #[cfg(not(feature = "motors"))]
    fn motors(&mut self, _: [u16; 4]) -> bool {
        true
    }
    fn feed(&mut self) {
        feed_watchdog();
    }
}

// The six possible motor pads become low outputs. The reset code calls this before the RAM is ready,
// so it is in assembly, and `halt` calls it first. The level is written before the mode (RM0008 §9.2.6),
// and three stores in a row take all pads from the timers. The other pins of ports A and B become inputs.
core::arch::global_asm!(
    ".section .text.__pre_init, \"ax\", %progbits",
    ".global __pre_init",
    ".type __pre_init, %function",
    ".thumb_func",
    "__pre_init:",
    "ldr r0, =0x40021018", // RCC_APB2ENR: ports A and B
    "ldr r1, [r0]",
    "orr r1, r1, #12",
    "str r1, [r0]",
    "ldr r1, [r0]",
    "ldr r0, =0x40010800", // GPIOA, and GPIOB 0x400 after it
    "ldr r1, ={am}",
    "ldr r2, ={bm}",
    "str r1, [r0, #0x14]", // BRR
    "str.w r2, [r0, #0x414]",
    "ldr r1, ={ah}",
    "ldr r2, ={bl}",
    "ldr r3, ={bh}",
    "str r1, [r0, #4]",
    "str.w r2, [r0, #0x400]",
    "str.w r3, [r0, #0x404]",
    "ldr r1, ={al}", // no motor there today
    "str r1, [r0]",
    "bx lr",
    ".ltorg",
    am = const pad_mask(Port::A),
    bm = const pad_mask(Port::B),
    al = const pad_setup(Port::A, false),
    ah = const pad_setup(Port::A, true),
    bl = const pad_setup(Port::B, false),
    bh = const pad_setup(Port::B, true),
);

/// Sets the assumed active-low status LED on PB4 (JTAG disabled, SWD enabled).
pub fn set_led(on: bool) {
    gpio_write(LED, !on);
}

/// Takes every motor pad low first. A running pulse is cut. The README gives how long it can become
/// when the crystal stops. The LED goes on, and the USB line works on the internal clock.
fn all_low() {
    // SAFETY: register writes only. The motor timers no longer own a pad after it.
    unsafe { __pre_init() };
    cortex_m::interrupt::disable();
    RCC.modify(0x18, 0, 1); // the stop can come before `init`
    let _ = RCC.read(0x18);
    AFIO.write(0x04, 2 << 24);
    gpio_mode(LED, GPIO_OUT_PP_2MHZ);
    set_led(true);
    usb::slow_down();
}

/// One line tells the PC why, then the watchdog resets the chip.
pub fn halt(stop: Stop) -> ! {
    all_low();
    let k = kept();
    k.write(8, stop.0 as u32);
    k.write(12, stop.1 as u32);
    usb::say(stop);
    loop {
        cortex_m::asm::nop();
    }
}

/// Count of the resets, its complement, number of the last reason and its detail. A reset by the watchdog
/// does not change the RAM (*not verified*: else the board starts again for ever, as without this).
#[link_section = ".uninit.resets"]
static mut KEPT: core::mem::MaybeUninit<[u32; 4]> = core::mem::MaybeUninit::uninit();

fn kept() -> Block {
    Block(core::ptr::addr_of!(KEPT) as usize)
}

fn forget() {
    let k = kept();
    k.write(0, 0);
    k.write(4, !0);
    k.write(8, !0);
}

/// Call sometimes in the loop: a long run without a reset starts the count again.
pub fn good_run(now_us: u64) {
    if now_us >= GOOD_RUN_US {
        forget();
    }
}

/// First step of the program. After too many resets by the watchdog it does not return: pads low, no
/// watchdog, and the reasons go to the PC about every second. Only unplugging or the reset pin ends it.
pub fn count_reset(csr: u32) {
    let k = kept();
    let n = count_resets(csr, [k.read(0), k.read(4)]);
    if n == 0 {
        forget();
        return;
    }
    k.write(0, n);
    k.write(4, !n);
    if n < MAX_RESETS {
        return;
    }
    all_low();
    let last = Cause::ALL.get(k.read(8) as usize);
    loop {
        usb::say(Stop(Cause::ResetLoop, n as i32));
        if let Some(&cause) = last {
            usb::say(Stop(cause, k.read(12) as i32));
        }
        for _ in 0..8 {
            // The option bytes can start the watchdog without the program.
            feed_watchdog();
            cortex_m::asm::delay(HSI_HZ / 32);
        }
    }
}

static TIMER_HIGH: Mutex<Cell<u32>> = Mutex::new(Cell::new(0));

/// Measures SYSCLK cycles over `rtc_ticks` ticks of RTC clocked from LSI (~10 kHz at PRL=3).
fn count_sysclk_over_rtc(rtc_ticks: u16) -> Option<u32> {
    let initial = RTC.read(0x1c) as u16;
    let mut synced = None;
    for _ in 0..CLOCK_WAIT {
        let cur = RTC.read(0x1c) as u16;
        if cur != initial {
            synced = Some(cur);
            break;
        }
    }
    let start_rtc = synced?;
    let t0 = SYST.read(0x08) & 0x00ff_ffff;
    for _ in 0..COUNT_WAIT {
        let cur = RTC.read(0x1c) as u16;
        if cur.wrapping_sub(start_rtc) >= rtc_ticks {
            let t1 = SYST.read(0x08) & 0x00ff_ffff;
            return Some(t0.wrapping_sub(t1) & 0x00ff_ffff);
        }
    }
    None
}

/// Measures HSE against internal 8 MHz HSI before starting the PLL (RM0008 §7.2, §18.4).
/// Gives 8 MHz (PLL ×9) or 12 MHz (PLL ×6); refuses anything else.
fn detect_hse() -> Result<HseClock, Stop> {
    // Enable LSI (already running if IWDG started) and wait LSIRDY.
    RCC.modify(0x24, 0, 1);
    RCC.wait(0x24, 1 << 1, 1 << 1, CLOCK_WAIT)?;

    // Enable PWR and BKP clocks on APB1, unlock backup domain, reset it, select LSI for RTC.
    RCC.modify(0x1c, 0, (1 << 28) | (1 << 27));
    let _ = RCC.read(0x1c);
    PWR.modify(0x00, 0, 1 << 8); // DBP = 1
    RCC.write(0x20, 1 << 16); // BDRST = 1
    RCC.write(0x20, 0);
    RCC.write(0x20, (2 << 8) | (1 << 15)); // RTCSEL = LSI (10), RTCEN = 1

    // Sync RTC registers and set prescaler PRL = 3 (LSI / 4 ~ 10 kHz -> ~100 us/tick).
    RTC.modify(0x04, 1 << 3, 0); // clear RSF
    RTC.wait(0x04, 1 << 3, 1 << 3, CLOCK_WAIT)?;
    RTC.wait(0x04, 1 << 5, 1 << 5, CLOCK_WAIT)?; // RTOFF
    RTC.modify(0x04, 0, 1 << 4); // CNF = 1
    RTC.write(0x08, 0); // PRLH
    RTC.write(0x0c, 3); // PRLL
    RTC.write(0x18, 0); // CNTH
    RTC.write(0x1c, 0); // CNTL
    RTC.modify(0x04, 1 << 4, 0); // CNF = 0
    RTC.wait(0x04, 1 << 5, 1 << 5, CLOCK_WAIT)?; // RTOFF

    // Start 24-bit SysTick on HCLK.
    SYST.write(0x00, 0);
    SYST.write(0x04, 0x00ff_ffff);
    SYST.write(0x08, 0);
    SYST.write(0x00, 5); // CLKSOURCE = HCLK | ENABLE

    // 1. Measure internal 8 MHz HSI over 32 RTC ticks (~3.2 ms).
    let hsi_ticks = count_sysclk_over_rtc(32).ok_or(RTC.silent(0x1c))?;

    // 2. Start HSE crystal and switch SYSCLK directly to HSE (PLL still OFF).
    RCC.modify(0x00, 0, 1 << 16); // HSEON
    RCC.wait(0x00, 1 << 17, 1 << 17, HSE_WAIT)
        .map_err(|_| Cause::CrystalSilent)?;
    feed_watchdog();
    RCC.modify(0x04, 3, 1); // SW = HSE
    RCC.wait(0x04, 0xc, 0x4, CLOCK_WAIT)?;

    // 3. Measure HSE over the same 32 RTC ticks (LSI cancels out).
    let hse_ticks = count_sysclk_over_rtc(32).ok_or(RTC.silent(0x1c))?;

    // 4. Return SYSCLK to HSI before configuring PLL, and clean up SysTick/RTC.
    RCC.modify(0x04, 3, 0); // SW = HSI
    RCC.wait(0x04, 0xc, 0x0, CLOCK_WAIT)?;
    SYST.write(0x00, 0);
    RCC.write(0x20, 0); // disable RTC
    PWR.modify(0x00, 1 << 8, 0);

    let khz = u64::from(hse_ticks) * u64::from(HSI_HZ / 1000) / u64::from(hsi_ticks.max(1));
    select_hse(hsi_ticks, hse_ticks).ok_or(Stop(Cause::CrystalSpeed, khz as i32))
}

/// Initializes GPIO (all possible motors LOW), NVIC priorities, DWT, IWDG, measured HSE -> 72 MHz PLL,
/// TIM2 (1 MHz clock), I2C2, and USART2. Returns the detected crystal.
pub fn init() -> Result<HseClock, Stop> {
    // AFIO and ports A, B, C. The motor pads are low since the reset code.
    RCC.modify(0x18, 0, 1 << 4 | 1 << 3 | 1 << 2 | 1);
    let _ = RCC.read(0x18);
    init_priorities();

    // Disable JTAG, keep SWD on PA13/PA14 (RM0008 §9.4.2) before touching PB4 LED.
    AFIO.write(0x04, 2 << 24);
    gpio_write(LED, true); // active-low LED off
    gpio_mode(LED, GPIO_OUT_PP_2MHZ);

    // Start independent watchdog early with boot timeout (~800 ms) before clock switch.
    start_watchdog(IWDG_BOOT_PR, IWDG_BOOT_RLR)?;

    // Flash 2 wait states + prefetch buffer before raising SYSCLK to 72 MHz (RM0008 §3.3.3).
    FLASH.write(0x00, FLASH_ACR);
    FLASH.wait(0x00, 0x17, FLASH_ACR, 1_000)?;

    // Measure HSE vs HSI and pick PLL ×9 (8 MHz) or ×6 (12 MHz); refuse anything else.
    let hse = detect_hse()?;
    feed_watchdog();

    // Configure PLL for exact 72 MHz, APB1 = /2 (36 MHz), APB2 = /1 (72 MHz).
    RCC.write(0x04, hse.rcc_cfgr());
    // PLLON, and CSSON: if the crystal stops, the chip continues on HSI and calls the NMI, which halts.
    RCC.modify(0x00, 0, 1 << 24 | 1 << 19);
    RCC.wait(0x00, 1 << 25, 1 << 25, CLOCK_WAIT)?;

    // Switch SYSCLK to PLL.
    RCC.modify(0x04, 3, 2);
    RCC.wait(0x04, 0xc, 0x8, CLOCK_WAIT)?;

    init_dwt();

    // Enable TIM2 (bit 0), TIM3 (bit 1), USART2 (bit 17), I2C2 (bit 22) on APB1.
    // TIM1 and TIM4 are ONLY enabled under `--features motors`.
    RCC.modify(0x1c, 0, (1 << 22) | (1 << 17) | (1 << 1) | 1);
    let _ = RCC.read(0x1c);

    // TIM2: 72 MHz / 72 = 1 MHz 16-bit free-running counter with highest-priority wrap IRQ.
    TIM2.write(0x28, u32::from(TIM_US_PSC));
    TIM2.write(0x2c, 0xffff);
    TIM2.write(0x14, 1); // UG: load PSC/ARR
    TIM2.write(0x10, 0); // clear UIF caused by UG
    TIM2.write(0x0c, 3); // UIE, and CC1IE for `wake_soon`, else one more interrupt per wrap
    TIM2.write(0x00, 1); // CEN
    set_irq_priority(Irq::Tim2, prio::TIM2);
    // SAFETY: TIM2 ISR only touches TIM2.SR and critical-section-guarded TIMER_HIGH.
    unsafe { cortex_m::peripheral::NVIC::unmask(Irq::Tim2) };

    bus::init();
    serial::init();
    usb::init(SYSCLK_HZ);
    Ok(hse)
}

/// Starts TIM3: a tick every period, and two events just after each `late_us`.
/// The clock of `Board::begin` was read just before and has the same source, so it is never behind this timer.
pub fn start_chain() {
    TIM3.write(0x00, 0);
    TIM3.write(0x28, u32::from(TIM_US_PSC));
    TIM3.write(0x2c, u32::from(TIM3_ARR));
    TIM3.write(0x34, late_us(Read::Accel) as u32 + 1); // CCR1
    TIM3.write(0x38, late_us(Read::Gyro) as u32 + 1); // CCR2
    TIM3.write(0x14, 1); // UG: load PSC/ARR
    TIM3.write(0x10, 0); // clear UIF caused by UG
    TIM3.write(0x0c, 7); // UIE, CC1IE, CC2IE
    for irq in [Irq::Tim3, Irq::Dma1Ch5] {
        set_irq_priority(irq, prio::CHAIN);
        cortex_m::peripheral::NVIC::unpend(irq); // left by the start-up
                                                 // SAFETY: the board is ready, and only these two handlers and masked code use it.
        unsafe { cortex_m::peripheral::NVIC::unmask(irq) };
    }
    TIM3.write(0x00, 1); // CEN
}

/// Clears the events of TIM3. The chain reads the clock after it, so no event is missed.
pub fn clear_chain_timer() {
    TIM3.write(0x10, 0);
    let _ = TIM3.read(0x10);
}

/// Why the chip started, then clears it for the next time.
pub fn reset_flags() -> u32 {
    let flags = RCC.read(0x24);
    RCC.modify(0x24, 0, 1 << 24);
    flags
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

fn start_watchdog(pr: u32, rlr: u32) -> Result<(), Stop> {
    IWDG.write(0x00, 0xcccc);
    IWDG.write(0x00, 0x5555);
    IWDG.write(0x04, pr & 7);
    IWDG.write(0x08, rlr & 0xfff);
    IWDG.wait(0x0c, 3, 0, DOG_WAIT)?;
    IWDG.write(0x00, 0xaaaa);
    Ok(())
}

/// Shortens IWDG to the `LOOP_HZ` run budget once IMU startup has finished.
pub fn shorten_watchdog() -> Result<(), Stop> {
    start_watchdog(IWDG_RUN_PR, IWDG_RUN_RLR)
}

pub fn feed_watchdog() {
    IWDG.write(0x00, 0xaaaa);
}

// --- Vector table for STM32F103 medium-density (43 IRQs, ST RM0008 Table 63) ---

extern "C" {
    fn __pre_init();
    fn DefaultHandler();
    fn TIM3_IRQ();
    fn DMA1_CH5_IRQ();
}

#[no_mangle]
unsafe extern "C" fn TIM2_IRQ() {
    // Clears only what it saw.
    let flags = TIM2.read(0x10);
    TIM2.write(0x10, !flags);
    if flags & 1 != 0 {
        free(|cs| {
            let cell = TIMER_HIGH.borrow(cs);
            cell.set(cell.get().wrapping_add(1));
        });
    }
    if flags & 2 != 0 {
        bus::go_on();
    }
}

/// Calls `bus::go_on` in 4 to 5 µs. Under the mask, so that the counter cannot pass the date before it is
/// written.
pub(super) fn wake_soon(_: &cortex_m::interrupt::CriticalSection) {
    TIM2.write(0x34, (TIM2.read(0x24) + 5) & 0xffff);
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
    table[Irq::Dma1Ch5 as usize] = Vector {
        handler: DMA1_CH5_IRQ,
    };
    table[Irq::Tim2 as usize] = Vector { handler: TIM2_IRQ };
    table[Irq::Tim3 as usize] = Vector { handler: TIM3_IRQ };
    table[Irq::I2c2Ev as usize] = Vector {
        handler: bus::I2C2_EV_IRQ,
    };
    table[Irq::I2c2Er as usize] = Vector {
        handler: bus::I2C2_ER_IRQ,
    };
    table[Irq::Usart2 as usize] = Vector {
        handler: serial::USART2_IRQ,
    };
    table
};

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    halt(Cause::Software.into())
}

#[exception]
unsafe fn HardFault(_: &ExceptionFrame) -> ! {
    halt(Cause::Processor.into())
}

#[exception]
unsafe fn DefaultHandler(_: i16) {
    halt(Cause::Processor.into())
}

#[exception]
unsafe fn NonMaskableInt() {
    halt(Cause::CrystalStopped.into())
}
