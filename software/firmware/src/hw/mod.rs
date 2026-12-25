//! Single-core, reset entry only. PAC bases, byte offsets and fields per RM0090.
//! Only USART2 has an IRQ owner. Fault handlers never return.
use firmware::{board::*, *};
use stm32f4::stm32f405 as chip;
#[cfg(not(feature = "motor-test"))]
pub mod flash;
mod inputs;
pub mod sectors;
pub mod text;
pub use inputs::{lost, receive, start_rx, Adc, Spi};
#[cfg(feature = "motors")]
pub mod output;

#[derive(Clone, Copy)]
struct Block(*const u8);
impl Block {
    fn read(self, offset: usize) -> u32 {
        // SAFETY: private callers use aligned word registers of enabled peripherals.
        unsafe { self.0.wrapping_add(offset).cast::<u32>().read_volatile() }
    }
    fn write(self, offset: usize, value: u32) {
        // SAFETY: same address contract as read. No Rust references to MMIO.
        unsafe {
            self.0
                .wrapping_add(offset)
                .cast_mut()
                .cast::<u32>()
                .write_volatile(value)
        }
    }
    fn field(self, o: usize, mask: u32, bits: u32) {
        self.write(o, self.read(o) & !mask | bits)
    }
    fn wait(self, o: usize, mask: u32, bits: u32, n: u32) -> Option<()> {
        (0..n).any(|_| self.read(o) & mask == bits).then_some(())
    }
}
const RCC: Block = Block(chip::RCC::ptr().cast());
const WD: Block = Block(chip::IWDG::ptr().cast());
const TIMER: Block = Block(chip::TIM2::ptr().cast());
const GPIO: [Block; 3] = [
    Block(chip::GPIOA::ptr().cast()),
    Block(chip::GPIOB::ptr().cast()),
    Block(chip::GPIOC::ptr().cast()),
];
fn mode((port, n): Pin, v: u32) {
    GPIO[port as usize].field(0, 3 << (2 * n), v << (2 * n))
}
fn level((port, n): Pin, high: bool) {
    GPIO[port as usize].write(24, 1 << (n + if high { 0 } else { 16 }))
}
fn alternate(pin: Pin, af: u32) {
    let (port, n) = pin;
    let g = GPIO[port as usize];
    let shift = n % 8 * 4;
    g.field(32 + 4 * (n / 8) as usize, 15 << shift, af << shift);
    g.field(8, 3 << (2 * n), 2 << (2 * n));
    mode(pin, 2);
}
fn inactive() {
    RCC.field(0x30, 0, 7);
    RCC.read(0x30);
    for &p in &PINS[..4] {
        level(p, false);
        mode(p, 1)
    }
}
pub fn halt() -> ! {
    cortex_m::interrupt::disable();
    inactive();
    cortex_m::asm::dsb();
    loop {
        cortex_m::asm::nop()
    }
}
pub fn init() -> Option<()> {
    inactive();
    WD.write(0, 0xcccc); // Default /4, 4095 through boot. No feed during calibration.
    RCC.field(0x40, 0, 1 << 28 | 1 << 17 | 1 << 15 | 1); // PWR, USART2, SPI3, TIM2
    RCC.field(0x44, 0, 1 << 8);
    RCC.read(0x44);
    Block(chip::PWR::ptr().cast()).field(0, 0, 1 << 14);
    let flash = Block(chip::FLASH::ptr().cast());
    // 5 wait states at 2.7–3.6 V, instruction and data cache, prefetch. Supply not verified.
    flash.write(0, 0x705);
    flash.wait(0, 0x70f, 0x705, 1000)?;
    RCC.field(0, 0, 1 << 16);
    RCC.wait(0, 1 << 17, 1 << 17, 500_000)?;
    RCC.write(4, PLL_M | PLL_N << 6 | 1 << 22 | PLL_Q << 24);
    RCC.write(8, 5 << 10 | 4 << 13); // APB1 /4, APB2 /2
    RCC.field(0, 0, 1 << 24);
    RCC.wait(0, 1 << 25, 1 << 25, 500_000)?;
    RCC.field(8, 3, 2);
    RCC.wait(8, 12, 8, 10000)?;
    let mut core = cortex_m::Peripherals::take()?;
    core.DCB.enable_trace();
    core.DWT.enable_cycle_counter();
    const _: () = assert!(CLOCK_TIMER == 2);
    TIMER.write(0x28, PSC);
    TIMER.write(0x14, 1);
    TIMER.write(0, 1);
    inputs::init();
    Some(())
}
pub fn micros() -> u32 {
    TIMER.read(0x24)
}
pub fn cycles() -> u32 {
    cortex_m::peripheral::DWT::cycle_count()
}
pub fn shorten_watchdog() -> Option<()> {
    WD.write(0, 0x5555);
    WD.write(8, WATCHDOG_RELOAD);
    WD.wait(12, 3, 0, 100_000)
}
/// Only before an erase. A restart brings the short limit back.
fn lengthen_watchdog() -> Option<()> {
    feed();
    WD.write(0, 0x5555);
    WD.write(4, SAVE_DIVIDER);
    WD.write(8, SAVE_RELOAD);
    WD.wait(12, 3, 0, 1_000_000)?;
    feed();
    (WD.read(4) & 7 == SAVE_DIVIDER && WD.read(8) & 0xfff == SAVE_RELOAD).then_some(())
}
pub fn restart() -> ! {
    cortex_m::peripheral::SCB::sys_reset()
}
pub fn feed() {
    WD.write(0, 0xaaaa)
}
// Debugger snapshots. Only main writes, no Rust readers.
static mut STATS: [u32; 11] = [0; 11];
pub fn publish(
    load: &Load,
    raw: [u16; 2],
    fifo: u32,
    dropped: u32,
    log_state: u32,
    battery_state: u32,
) {
    unsafe {
        let base = core::ptr::addr_of_mut!(STATS).cast::<u32>();
        base.cast::<[u32; 9]>().write_volatile([
            load.max,
            load.mean,
            raw[0].into(),
            raw[1].into(),
            0,
            lost(),
            fifo,
            dropped,
            log_state,
        ]);
        base.add(10).write_volatile(battery_state);
    }
}
/// Written only when it changes, never in flight.
pub fn publish_arming(code: u32) {
    unsafe {
        core::ptr::addr_of_mut!(STATS)
            .cast::<u32>()
            .add(9)
            .write_volatile(code)
    }
}
pub fn overrun() {
    unsafe {
        core::ptr::addr_of_mut!(STATS)
            .cast::<u32>()
            .add(4)
            .write_volatile(1)
    }
}
use cortex_m_rt::{exception, ExceptionFrame};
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
