//! Text to the PC through USART1 and the USB chip. No interrupt, no DMA, nothing is received.

use super::*;
use board_f103::{
    pins::BOOTLOADER_TX,
    report::{Line, Stop},
    usart1_brr, USART1_CR1,
};

const USART1: Block = Block(0x4001_3800);
/// Transmit register empty.
const TXE: u32 = 1 << 7;

pub(super) fn init(clock_hz: u32) {
    RCC.modify(0x18, 0, 1 << 14);
    let _ = RCC.read(0x18);
    USART1.write(0x0c, 0);
    USART1.write(0x08, usart1_brr(clock_hz));
    USART1.write(0x0c, USART1_CR1);
    // After the USART, whose line is high at rest.
    gpio_mode(BOOTLOADER_TX, GPIO_AF_PP_2MHZ);
}

pub fn ready() -> bool {
    USART1.read(0x00) & TXE != 0
}

/// Only when `ready`.
pub fn send(byte: u8) {
    USART1.write(0x04, byte.into());
}

/// Only when the pads are low and nothing else runs. Goes back to the internal 8 MHz, the only clock
/// that is known here. Every wait ends.
pub(super) fn slow_down() {
    RCC.modify(0x04, 3, 0);
    let _ = RCC.wait(0x04, 0xc, 0, 1_000);
    init(HSI_HZ);
}

/// After `slow_down`.
pub(super) fn say(stop: Stop) {
    for byte in Line::stop(stop) {
        let _ = USART1.wait(0x00, TXE, TXE, 10_000);
        send(byte);
    }
}
