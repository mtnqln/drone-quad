//! Board facts from https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h
//! AF choices from STM32F405xx datasheet, DMA2 update routes from RM0090.
//! Board revision, routes and CW180 in our body axes are not verified.
pub const HSE: u32 = 8_000_000;
pub const ROTATION: [[i8; 3]; 3] = [[-1, 0, 0], [0, -1, 0], [0, 0, 1]];
pub type Pin = (u32, u32); // A=0, B=1, C=2
pub const PINS: [Pin; 11] = [
    (0, 8),
    (0, 9),
    (0, 10),
    (2, 8), // M1..4
    (1, 3),
    (1, 4),
    (1, 5),
    (0, 15), // SPI3 clock, input, output, select
    (0, 3),  // USART2 RX, assumed non-inverted
    (2, 1),  // voltage
    (2, 0),  // current
];
pub const ADC: [(Pin, u32); 2] = [(PINS[9], 11), (PINS[10], 10)];
pub const SPI_AF: u32 = 6;
pub const RX_AF: u32 = 7;
pub const CLOCK_TIMER: u32 = 2;
pub struct Bank {
    pub timer: u32,
    pub stream: u32,
    pub channel: u32,
    pub af: u32,
    /// Motor index on CCR1, CCR2, CCR3. None keeps the channel disabled.
    pub outputs: [Option<usize>; 3],
}
pub const BANKS: [Bank; 2] = [
    Bank {
        timer: 1,
        stream: 5,
        channel: 6,
        af: 1,
        outputs: [Some(0), Some(1), Some(2)],
    },
    Bank {
        timer: 8,
        stream: 1,
        channel: 7,
        af: 3,
        outputs: [None, None, Some(3)],
    },
];
