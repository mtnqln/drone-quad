use super::*;
use chip::interrupt;
use core::cell::RefCell;
use cortex_m::interrupt::{free, Mutex};
use drivers::icm42688::Bus;
const SPI: Block = Block(chip::SPI3::ptr().cast());
const UART: Block = Block(chip::USART2::ptr().cast());
const ADC1: Block = Block(chip::ADC1::ptr().cast());
static RX: Mutex<RefCell<Ring>> = Mutex::new(RefCell::new(Ring::new()));
pub(super) fn init() {
    level(PINS[7], true);
    mode(PINS[7], 1);
    for &pin in &PINS[4..7] {
        alternate(pin, SPI_AF)
    }
    SPI.write(0, 1 << 9 | 1 << 8 | 1 << 6 | 1 << 3 | 1 << 2); // software NSS, master mode 0, /4
    for (p, _) in ADC {
        mode(p, 3)
    }
    Block(chip::ADC_COMMON::ptr().cast()).write(4, 1 << 16); // /4
    ADC1.write(12, 4 | 4 << 3); // 84 cycles for channels 10 and 11, impedance not verified
    ADC1.write(8, 1);
}
pub fn start_rx() {
    alternate(PINS[8], RX_AF);
    UART.write(8, BRR);
    UART.write(12, 1 << 13 | 1 << 5 | 1 << 2);
    // SAFETY: ring initialized, shared only under interrupt mask.
    unsafe { cortex_m::peripheral::NVIC::unmask(chip::Interrupt::USART2) }
}
#[interrupt]
fn USART2() {
    let status = UART.read(0);
    let b = UART.read(4) as u8;
    free(|cs| RX.borrow(cs).borrow_mut().receive(status, b));
}
pub fn receive() -> Option<u8> {
    free(|cs| RX.borrow(cs).borrow_mut().pop())
}
pub fn lost() -> u32 {
    free(|cs| RX.borrow(cs).borrow().lost)
}
pub fn adc() -> Option<[u16; 2]> {
    let mut raw = [0; 2];
    for (v, (_, channel)) in raw.iter_mut().zip(ADC) {
        ADC1.write(0x34, channel);
        ADC1.write(8, 1 << 30 | 1);
        ADC1.wait(0, 2, 2, 500)?;
        *v = ADC1.read(0x4c) as u16;
    }
    Some(raw)
}
#[derive(Default)]
pub struct Spi {
    pub failed: bool,
}
impl Spi {
    fn transfer(&mut self, addr: u8, data: &mut [u8]) -> Option<()> {
        level(PINS[7], false);
        let result = (|| {
            for b in core::iter::once(&mut { addr }).chain(data) {
                SPI.wait(8, 2, 2, 128)?;
                SPI.write(12, u32::from(*b));
                SPI.wait(8, 1, 1, 128)?;
                *b = SPI.read(12) as u8;
            }
            SPI.wait(8, 0xf0, 0, 128)
        })();
        level(PINS[7], true);
        self.failed |= result.is_none();
        result
    }
}
impl Bus for Spi {
    fn read(&mut self, r: u8, out: &mut [u8]) -> Option<()> {
        out.fill(0);
        self.transfer(r | 128, out)
    }
    fn write(&mut self, r: u8, v: u8) -> Option<()> {
        self.transfer(r, &mut [v])
    }
}
