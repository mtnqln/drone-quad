//! Interrupt-driven USART2 RX for S-BUS (100,000 baud, 8E2).
//!
//! STM32F103 USART cannot invert RX in hardware (RM0008 §27.6): requires an external inverter
//! so that `PA3` idles HIGH (~3.3 V) between frames.

use super::*;
use board_f103::{pins::SBUS_RX, Ring, RxByte, USART2_SBUS_BRR, USART2_SBUS_CR1, USART2_SBUS_CR2};
use core::cell::RefCell;

static RX: Mutex<RefCell<Ring>> = Mutex::new(RefCell::new(Ring::new()));

pub(super) fn init() {
    // Input with pull-up so an unconnected line idles HIGH and produces no noise.
    gpio_write(SBUS_RX, true);
    gpio_mode(SBUS_RX, GPIO_IN_PULL);
    USART2.write(0x08, USART2_SBUS_BRR);
    USART2.write(0x10, USART2_SBUS_CR2);
    USART2.write(0x0c, USART2_SBUS_CR1);
    set_irq_priority(Irq::Usart2, prio::USART2);
    // SAFETY: RX ring is initialized and shared only inside critical sections.
    unsafe { cortex_m::peripheral::NVIC::unmask(Irq::Usart2) };
}

#[no_mangle]
pub(super) unsafe extern "C" fn USART2_IRQ() {
    let status = USART2.read(0x00);
    let byte = USART2.read(0x04) as u8;
    free(|cs| RX.borrow(cs).borrow_mut().receive(status, byte));
}

pub fn receive() -> Option<RxByte> {
    free(|cs| RX.borrow(cs).borrow_mut().take())
}

pub fn lost() -> u32 {
    free(|cs| RX.borrow(cs).borrow().lost)
}
