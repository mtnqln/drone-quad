//! STM32F103C8/CB (LQFP48) pin map for the Ares Crossfire flight board.
//!
//! **Every pin, clock, address and orientation below is a hypothesis (`not verified`).**
//! Nothing has been traced or measured on the real board. Check every trace with a multimeter
//! in continuity mode (unpowered) before building or flashing the `motors` image.
//!
//! Hardware sources (no GPL firmware code):
//! - ST DS5319 (STM32F103x8 / STM32F103xB medium-density datasheet), Table 5 (LQFP48 pinout)
//! - ST RM0008 (STM32F10xxx reference manual), §9.3 (AFIO), §15 (TIM2/TIM3), §26 (I2C), §27 (USART)
//! - ST AN2606 (STM32 system memory boot mode), Table 4 (USART1 bootloader pins)
//! - InvenSense RM-MPU-6000A-00 rev 4.2 / RM-MPU-6500A-00 rev 2.1 (I2C address AD0=0)

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Port {
    A = 0,
    B = 1,
    C = 2,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin {
    pub port: Port,
    pub num: u8,
}

impl Pin {
    pub const fn new(port: Port, num: u8) -> Self {
        Self { port, num }
    }
}

/// External crystal frequency on PD0/PD1 (OSC_IN/OSC_OUT).
/// Source: ST DS5319 §5.3.6 (4 to 16 MHz HSE; 8 MHz is common on F103 boards). Not verified.
pub const HSE_HZ: u32 = 8_000_000;

/// Motor 1 output: PA6 = TIM3_CH1 (default AF, TIM3_REMAP = 00).
/// Source: ST DS5319 Table 5 (LQFP48 pin 16). Not verified.
pub const MOTOR_1: Pin = Pin::new(Port::A, 6);

/// Motor 2 output: PA7 = TIM3_CH2 (default AF, TIM3_REMAP = 00).
/// Source: ST DS5319 Table 5 (LQFP48 pin 17). Not verified.
pub const MOTOR_2: Pin = Pin::new(Port::A, 7);

/// Motor 3 output: PB0 = TIM3_CH3 (default AF, TIM3_REMAP = 00).
/// Source: ST DS5319 Table 5 (LQFP48 pin 18). Not verified.
pub const MOTOR_3: Pin = Pin::new(Port::B, 0);

/// Motor 4 output: PB1 = TIM3_CH4 (default AF, TIM3_REMAP = 00).
/// Source: ST DS5319 Table 5 (LQFP48 pin 19). Not verified.
pub const MOTOR_4: Pin = Pin::new(Port::B, 1);

/// All four OneShot125 motor outputs (M1..M4 order). Not verified.
pub const MOTOR_PINS: [Pin; 4] = [MOTOR_1, MOTOR_2, MOTOR_3, MOTOR_4];

/// IMU I2C1 clock: PB6 = I2C1_SCL (default AF, I2C1_REMAP = 0).
/// Source: ST DS5319 Table 5 (LQFP48 pin 42). Not verified.
pub const I2C_SCL: Pin = Pin::new(Port::B, 6);

/// IMU I2C1 data: PB7 = I2C1_SDA (default AF, I2C1_REMAP = 0).
/// Source: ST DS5319 Table 5 (LQFP48 pin 43). Not verified.
pub const I2C_SDA: Pin = Pin::new(Port::B, 7);

/// IMU 7-bit I2C address (AD0 pin tied low).
/// Source: InvenSense RM-MPU-6000A-00 §9.2, RM-MPU-6500A-00 §6.3. Not verified.
pub const IMU_ADDR: u8 = 0x68;

/// IMU orientation in body axes (forward, left, up).
/// Source: assumption (identity). Not verified.
pub const IMU_ROTATION: [[i8; 3]; 3] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];

/// S-BUS serial input: PA3 = USART2_RX (default AF, USART2_REMAP = 0).
/// STM32F103 USART cannot invert RX in hardware (RM0008 §27.6): needs an external inverter.
/// Source: ST DS5319 Table 5 (LQFP48 pin 13). Not verified.
pub const SBUS_RX: Pin = Pin::new(Port::A, 3);

/// Reserved for ST ROM USART1 bootloader TX: PA9 = USART1_TX.
/// Source: ST AN2606 Table 4, DS5319 Table 5 (LQFP48 pin 30). Not verified.
pub const BOOTLOADER_TX: Pin = Pin::new(Port::A, 9);

/// Reserved for ST ROM USART1 bootloader RX: PA10 = USART1_RX.
/// Source: ST AN2606 Table 4, DS5319 Table 5 (LQFP48 pin 31). Not verified.
pub const BOOTLOADER_RX: Pin = Pin::new(Port::A, 10);

/// Reserved for SWD debug (SWDIO): PA13.
/// Source: ST RM0008 §9.3.5, DS5319 Table 5 (LQFP48 pin 34). Not verified.
pub const SWDIO: Pin = Pin::new(Port::A, 13);

/// Reserved for SWD debug (SWCLK): PA14.
/// Source: ST RM0008 §9.3.5, DS5319 Table 5 (LQFP48 pin 37). Not verified.
pub const SWCLK: Pin = Pin::new(Port::A, 14);

/// Status LED (assumed active-low): PC13.
/// Source: ST DS5319 Table 5 (LQFP48 pin 2; PC13..15 only exist on Port C). Not verified.
pub const LED: Pin = Pin::new(Port::C, 13);

/// 1 MHz microsecond timebase timer (16-bit with wrap IRQ).
/// Source: ST RM0008 §15. Not verified.
pub const CLOCK_TIMER: u8 = 2;

/// OneShot125 motor output timer (4 channels, One-Pulse Mode).
/// Source: ST RM0008 §15.3.10. Not verified.
pub const MOTOR_TIMER: u8 = 3;

/// All claimed or reserved pins on LQFP48.
pub const ALL_PINS: [Pin; 12] = [
    MOTOR_1,
    MOTOR_2,
    MOTOR_3,
    MOTOR_4,
    I2C_SCL,
    I2C_SDA,
    SBUS_RX,
    BOOTLOADER_TX,
    BOOTLOADER_RX,
    SWDIO,
    SWCLK,
    LED,
];

/// Checks that every pin exists on STM32F103C8/CB LQFP48, no two pins collide, and timers differ.
pub const fn resources_ok() -> bool {
    let mut i = 0;
    while i < ALL_PINS.len() {
        let p = ALL_PINS[i];
        let valid = match p.port {
            Port::A | Port::B => p.num < 16,
            // LQFP48 only bonds PC13, PC14, PC15 (ST DS5319 Table 5).
            Port::C => p.num >= 13 && p.num < 16,
        };
        if !valid {
            return false;
        }
        let mut j = 0;
        while j < i {
            let q = ALL_PINS[j];
            if p.port as u8 == q.port as u8 && p.num == q.num {
                return false;
            }
            j += 1;
        }
        i += 1;
    }
    CLOCK_TIMER != MOTOR_TIMER
}

const _: () = assert!(resources_ok());
