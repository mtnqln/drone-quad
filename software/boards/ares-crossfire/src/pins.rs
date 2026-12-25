//! STM32F103C8/CB (LQFP48) Naze32-compatible pin map for the Ares Crossfire flight board.
//!
//! **Every pin, clock, address and orientation below is a hypothesis (`not verified`).**
//! USB-to-UART is confirmed as a CP2102, suggesting a Naze32-compatible layout, but the case
//! has not been opened to read the MCU/crystal markings or trace any pad. Check every pad
//! unpowered with a multimeter before flashing `--features motors`.
//!
//! **Motor output selection (`ACTIVE_MOTORS`):** on Naze32 boards, motor order and pads depend
//! on the original firmware settings. Standard quad uses `PWM1..PWM4` (`PA8, PA11, PB6, PB7`,
//! indices `[0, 1, 2, 3]`). When `SERVO_TILT` was enabled on the original board, `PWM1`/`PWM2`
//! (`PA8`/`PA11`) drive gimbal servos and the four ESCs sit on `PWM3..PWM6` (`PB6, PB7, PB8, PB9`,
//! indices `[2, 3, 4, 5]`). Change only [`ACTIVE_MOTORS`] to select any four of the six outputs.
//!
//! Published hardware sources (zero GPL firmware code):
//! - Naze32 Rev5 hardware notes: <https://juju.nz/michaelh/note/naze32/>
//! - OpenNaze Rev6 open-hardware schematic: <https://github.com/jaygreco/OpenNaze> (`Naze32.sch`)
//! - Naze32 Rev6 hardware guide: <https://www.dronetrest.com/t/naze-32-revision-6-flight-controller-guide/1605>
//! - Naze32 Rev6 pinout & Arduino hardware notes: <https://karooza.net/programming-naze32-with-arduino/>
//! - ST DS5319 (STM32F103x8/xB LQFP48 Table 5), ST RM0008 (AFIO, TIM1/2/3/4, I2C2, USART1/2), ST AN2606 Table 4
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

/// Hardware mapping of one Naze32 PWM output pad to its STM32F103 timer and channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MotorOutput {
    pub pin: Pin,
    /// Timer number: `1` (TIM1) or `4` (TIM4).
    pub timer: u8,
    /// 1-based timer channel (`1..=4`).
    pub channel: u8,
}

/// PWM-mode-2 register masks derived for one timer from a 4-of-6 motor selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TimerMask {
    pub used: bool,
    pub ccmr1: u32,
    pub ccmr2: u32,
    pub ccer: u32,
}

/// Motor output 1 (PWM1): PA8 = TIM1_CH1 (default AF, TIM1_REMAP = 00).
/// Sources: OpenNaze `Naze32.sch` (`PWM1 -> T1C1`, LQFP48 pad 29), ST DS5319 Table 5. Not verified.
pub const MOTOR_1: Pin = Pin::new(Port::A, 8);

/// Motor output 2 (PWM2): PA11 = TIM1_CH4 (default AF, TIM1_REMAP = 00).
/// Sources: OpenNaze `Naze32.sch` (`PWM2 -> T1C4`, LQFP48 pad 32), ST DS5319 Table 5. Not verified.
pub const MOTOR_2: Pin = Pin::new(Port::A, 11);

/// Motor output 3 (PWM3): PB6 = TIM4_CH1 (default AF, TIM4_REMAP = 0).
/// Sources: `juju.nz/michaelh/note/naze32/` (pin 42 -> PWM3), OpenNaze `Naze32.sch` (`PWM3 -> T4C1`),
/// ST DS5319 Table 5. Not verified.
pub const MOTOR_3: Pin = Pin::new(Port::B, 6);

/// Motor output 4 (PWM4): PB7 = TIM4_CH2 (default AF, TIM4_REMAP = 0).
/// Sources: `juju.nz/michaelh/note/naze32/` (pin 43 -> PWM4), OpenNaze `Naze32.sch` (`PWM4 -> T4C2`),
/// ST DS5319 Table 5. Not verified.
pub const MOTOR_4: Pin = Pin::new(Port::B, 7);

/// Motor/servo output 5 (PWM5): PB8 = TIM4_CH3 (used as ESC output when `SERVO_TILT` is on).
/// Sources: OpenNaze `Naze32.sch` (`PWM5 -> T4C3`, LQFP48 pad 45), ST DS5319 Table 5. Not verified.
pub const MOTOR_5: Pin = Pin::new(Port::B, 8);

/// Motor/servo output 6 (PWM6): PB9 = TIM4_CH4 (used as ESC output when `SERVO_TILT` is on).
/// Sources: OpenNaze `Naze32.sch` (`PWM6 -> T4C4`, LQFP48 pad 46), ST DS5319 Table 5. Not verified.
pub const MOTOR_6: Pin = Pin::new(Port::B, 9);

/// All six Naze32 PWM outputs (`PWM1..PWM6`) with their STM32F103 timer/channel assignments.
/// All six pads are driven LOW from the first entry instructions; unused outputs stay LOW. Not verified.
pub const MOTOR_OUTPUTS: [MotorOutput; 6] = [
    MotorOutput {
        pin: MOTOR_1,
        timer: 1,
        channel: 1,
    },
    MotorOutput {
        pin: MOTOR_2,
        timer: 1,
        channel: 4,
    },
    MotorOutput {
        pin: MOTOR_3,
        timer: 4,
        channel: 1,
    },
    MotorOutput {
        pin: MOTOR_4,
        timer: 4,
        channel: 2,
    },
    MotorOutput {
        pin: MOTOR_5,
        timer: 4,
        channel: 3,
    },
    MotorOutput {
        pin: MOTOR_6,
        timer: 4,
        channel: 4,
    },
];

/// Single constant selecting four motor outputs out of the six (`0..6` indexing `MOTOR_OUTPUTS`)
/// in kernel `M1..M4` order:
/// - Standard Naze32 quad: `[0, 1, 2, 3]` -> `PA8, PA11, PB6, PB7` (`TIM1_CH1/4`, `TIM4_CH1/2`).
/// - With `SERVO_TILT` on original board: `[2, 3, 4, 5]` -> `PB6, PB7, PB8, PB9` (`TIM4_CH1..4`).
///
/// Not verified on the Crossfire board.
pub const ACTIVE_MOTORS: [usize; 4] = [0, 1, 2, 3];

/// Validates that a 4-of-6 motor output selection has indices `< 6` and no duplicates.
pub const fn motor_selection_ok(sel: [usize; 4]) -> bool {
    let mut i = 0;
    while i < 4 {
        if sel[i] >= MOTOR_OUTPUTS.len() {
            return false;
        }
        let mut j = 0;
        while j < i {
            if sel[i] == sel[j] {
                return false;
            }
            j += 1;
        }
        i += 1;
    }
    true
}

/// Resolves a 4-of-6 motor selection into its four `MotorOutput` descriptors.
pub const fn active_outputs(sel: [usize; 4]) -> [MotorOutput; 4] {
    [
        MOTOR_OUTPUTS[sel[0]],
        MOTOR_OUTPUTS[sel[1]],
        MOTOR_OUTPUTS[sel[2]],
        MOTOR_OUTPUTS[sel[3]],
    ]
}

/// Resolves a 4-of-6 motor selection into its four GPIO pins.
pub const fn motor_pins(sel: [usize; 4]) -> [Pin; 4] {
    let out = active_outputs(sel);
    [out[0].pin, out[1].pin, out[2].pin, out[3].pin]
}

/// Computes PWM-mode-2 + preload `CCMR1`, `CCMR2`, and active-high `CCER` masks for `timer`
/// (`1` = TIM1, `4` = TIM4) from a 4-of-6 motor selection.
pub const fn timer_masks(sel: [usize; 4], timer: u8) -> TimerMask {
    let mut used = false;
    let mut ccmr1 = 0u32;
    let mut ccmr2 = 0u32;
    let mut ccer = 0u32;
    let mut i = 0;
    while i < 4 {
        let out = MOTOR_OUTPUTS[sel[i]];
        if out.timer == timer {
            used = true;
            match out.channel {
                1 => {
                    ccmr1 |= 0x0078;
                    ccer |= 0x0001;
                }
                2 => {
                    ccmr1 |= 0x7800;
                    ccer |= 0x0010;
                }
                3 => {
                    ccmr2 |= 0x0078;
                    ccer |= 0x0100;
                }
                4 => {
                    ccmr2 |= 0x7800;
                    ccer |= 0x1000;
                }
                _ => {}
            }
        }
        i += 1;
    }
    TimerMask {
        used,
        ccmr1,
        ccmr2,
        ccer,
    }
}

/// `CCR1..CCR4` byte offset on STM32F103 TIM1/TIM4 (ST RM0008 §14.4.13–16, §15.4.13–16).
pub const fn ccr_offset(channel: u8) -> usize {
    match channel {
        1 => 0x34,
        2 => 0x38,
        3 => 0x3c,
        4 => 0x40,
        _ => 0x34,
    }
}

/// Active quadcopter OneShot125 motor outputs derived from [`ACTIVE_MOTORS`]. Not verified.
pub const ACTIVE_MOTOR_OUTPUTS: [MotorOutput; 4] = active_outputs(ACTIVE_MOTORS);

/// Active quadcopter OneShot125 motor pins derived from [`ACTIVE_MOTORS`]. Not verified.
pub const MOTOR_PINS: [Pin; 4] = motor_pins(ACTIVE_MOTORS);

/// All six Naze32 PWM motor outputs held LOW from the first instructions of the default image.
/// Sources: OpenNaze `Naze32.sch` (`JP1` PWM1..PWM6), `juju.nz/michaelh/note/naze32/`. Not verified.
pub const POSSIBLE_MOTOR_PINS: [Pin; 6] = [MOTOR_1, MOTOR_2, MOTOR_3, MOTOR_4, MOTOR_5, MOTOR_6];

/// The possible motor pins of a port, one bit each.
pub const fn pad_mask(port: Port) -> u32 {
    let mut mask = 0;
    let mut i = 0;
    while i < POSSIBLE_MOTOR_PINS.len() {
        let pin = POSSIBLE_MOTOR_PINS[i];
        if pin.port as u8 == port as u8 {
            mask |= 1 << pin.num;
        }
        i += 1;
    }
    mask
}

/// `CRL` (or `CRH` if `high`) of a port with its possible motor pins as 2 MHz push-pull outputs.
/// The other pins keep the reset value, a floating input (RM0008 §9.2.1).
pub const fn pad_setup(port: Port, high: bool) -> u32 {
    let mut value = 0x4444_4444;
    let mut i = 0;
    while i < POSSIBLE_MOTOR_PINS.len() {
        let pin = POSSIBLE_MOTOR_PINS[i];
        if pin.port as u8 == port as u8 && (pin.num >= 8) == high {
            let shift = pin.num as u32 % 8 * 4;
            value = value & !(0xf << shift) | 2 << shift;
        }
        i += 1;
    }
    value
}

/// IMU I2C2 clock: PB10 = I2C2_SCL (no remap on STM32F103).
/// Sources: `juju.nz/michaelh/note/naze32/` (pin 21 -> SCL), OpenNaze `Naze32.sch` (`I2C2_SCL`),
/// `karooza.net` (PB10 SCL), ST DS5319 Table 5. Not verified.
pub const I2C_SCL: Pin = Pin::new(Port::B, 10);

/// IMU I2C2 data: PB11 = I2C2_SDA (no remap on STM32F103).
/// Sources: `juju.nz/michaelh/note/naze32/` (pin 22 -> SDA), OpenNaze `Naze32.sch` (`I2C2_SDA`),
/// `karooza.net` (PB11 SDA), ST DS5319 Table 5. Not verified.
pub const I2C_SDA: Pin = Pin::new(Port::B, 11);

/// IMU interrupt line (reserved input, never driven): PC13.
/// Source: OpenNaze `Naze32.sch` (`MPU_INT -> PC13`, LQFP48 pad 2). Not verified.
pub const IMU_INT: Pin = Pin::new(Port::C, 13);

/// IMU 7-bit I2C address (AD0 pin tied low).
/// Sources: OpenNaze `Naze32.sch` (`U3.AD0 -> GND`), `karooza.net` (`0x68`),
/// InvenSense RM-MPU-6000A-00 §9.2 / RM-MPU-6500A-00 §6.3. Not verified.
pub const IMU_ADDR: u8 = 0x68;

/// IMU orientation in body axes (forward, left, up).
/// Source: assumption (identity). Not verified.
pub const IMU_ROTATION: [[i8; 3]; 3] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];

/// S-BUS serial input: PA3 = USART2_RX (RC_CH4, default AF, USART2_REMAP = 0).
/// STM32F103 cannot invert RX in hardware (RM0008 §27.6): Rev5 needs an external inverter;
/// Rev6 adds an onboard XOR inverter controlled by PB2 (dronetrest.com, OpenNaze `IC1`).
/// Sources: `juju.nz/michaelh/note/naze32/` (pin 13 -> RC_CH4), OpenNaze `Naze32.sch` (`UA2_RX`),
/// ST DS5319 Table 5. Not verified.
pub const SBUS_RX: Pin = Pin::new(Port::A, 3);

/// Reserved USART2 TX on RC header (RC_CH3): PA2.
/// Sources: `juju.nz/michaelh/note/naze32/` (pin 12 -> RC_CH3), OpenNaze `Naze32.sch` (`UA2_TX`),
/// ST DS5319 Table 5. Not verified.
pub const USART2_TX: Pin = Pin::new(Port::A, 2);

/// Reserved for CP2102 USB-UART and ST ROM USART1 bootloader TX: PA9 = USART1_TX.
/// Sources: `juju.nz/michaelh/note/naze32/` (pin 30 -> CP2102), OpenNaze `Naze32.sch`,
/// `dronetrest.com`, ST AN2606 Table 4. Not verified.
pub const BOOTLOADER_TX: Pin = Pin::new(Port::A, 9);

/// Reserved for CP2102 USB-UART and ST ROM USART1 bootloader RX: PA10 = USART1_RX.
/// Sources: `juju.nz/michaelh/note/naze32/` (pin 31 -> CP2102), OpenNaze `Naze32.sch`,
/// `dronetrest.com`, ST AN2606 Table 4. Not verified.
pub const BOOTLOADER_RX: Pin = Pin::new(Port::A, 10);

/// Reserved for SWD debug (SWDIO): PA13.
/// Sources: OpenNaze `Naze32.sch`, ST RM0008 §9.3.5, DS5319 Table 5 (pad 34). Not verified.
pub const SWDIO: Pin = Pin::new(Port::A, 13);

/// Reserved for SWD debug (SWCLK): PA14.
/// Sources: OpenNaze `Naze32.sch`, ST RM0008 §9.3.5, DS5319 Table 5 (pad 37). Not verified.
pub const SWCLK: Pin = Pin::new(Port::A, 14);

/// Status LED0 (active-low, sinks current; requires JTAG off / SWD on): PB4.
/// Sources: OpenNaze `Naze32.sch` (`LED0 -> PB4`, pad 40), `karooza.net` (`PB4` LED0). Not verified.
pub const LED: Pin = Pin::new(Port::B, 4);

/// Status LED1 (active-low, sinks current; requires JTAG off / SWD on): PB3.
/// Sources: OpenNaze `Naze32.sch` (`LED1 -> PB3`, pad 39), `karooza.net` (`PB3` LED1). Not verified.
pub const LED_ALT: Pin = Pin::new(Port::B, 3);

/// 1 MHz microsecond timebase timer (16-bit with wrap IRQ).
/// Source: ST RM0008 §15. Not verified.
pub const CLOCK_TIMER: u8 = 2;

/// Periodic `LOOP_HZ` fast-loop timer (internal update IRQ, no GPIO pins).
/// Source: ST RM0008 §15. Not verified.
pub const FAST_LOOP_TIMER: u8 = 3;

/// OneShot125 motor timers: TIM1 (`PA8` CH1, `PA11` CH4) and TIM4 (`PB6..PB9` CH1..CH4).
/// Sources: OpenNaze `Naze32.sch`, ST RM0008 §14–15. Not verified.
pub const MOTOR_TIMERS: [u8; 2] = [1, 4];

pub const SENSOR_PINS: [Pin; 3] = [I2C_SCL, I2C_SDA, IMU_INT];
pub const RADIO_PINS: [Pin; 2] = [SBUS_RX, USART2_TX];
pub const SERIAL_PINS: [Pin; 2] = [BOOTLOADER_TX, BOOTLOADER_RX];
pub const DEBUG_PINS: [Pin; 2] = [SWDIO, SWCLK];
pub const LED_PINS: [Pin; 2] = [LED, LED_ALT];

/// All claimed or reserved pins on LQFP48.
pub const ALL_PINS: [Pin; 17] = [
    MOTOR_1,
    MOTOR_2,
    MOTOR_3,
    MOTOR_4,
    MOTOR_5,
    MOTOR_6,
    I2C_SCL,
    I2C_SDA,
    IMU_INT,
    SBUS_RX,
    USART2_TX,
    BOOTLOADER_TX,
    BOOTLOADER_RX,
    SWDIO,
    SWCLK,
    LED,
    LED_ALT,
];

const fn same_pin(a: Pin, b: Pin) -> bool {
    a.port as u8 == b.port as u8 && a.num == b.num
}

const fn is_possible_motor(p: Pin) -> bool {
    let mut i = 0;
    while i < POSSIBLE_MOTOR_PINS.len() {
        if same_pin(p, POSSIBLE_MOTOR_PINS[i]) {
            return true;
        }
        i += 1;
    }
    false
}

/// Proves that no sensor, radio, serial, debug or LED pin is a possible motor pin.
pub const fn no_motor_pin_overlap() -> bool {
    let groups: [&[Pin]; 5] = [
        &SENSOR_PINS,
        &RADIO_PINS,
        &SERIAL_PINS,
        &DEBUG_PINS,
        &LED_PINS,
    ];
    let mut g = 0;
    while g < groups.len() {
        let mut i = 0;
        while i < groups[g].len() {
            if is_possible_motor(groups[g][i]) {
                return false;
            }
            i += 1;
        }
        g += 1;
    }
    true
}

/// Checks that every pin exists on STM32F103C8/CB LQFP48, no two pins collide,
/// no non-motor pin overlaps a possible motor pin, `ACTIVE_MOTORS` selects 4 distinct outputs,
/// and clock, fast-loop, and motor timers are all distinct.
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
            if same_pin(p, ALL_PINS[j]) {
                return false;
            }
            j += 1;
        }
        i += 1;
    }
    no_motor_pin_overlap()
        && motor_selection_ok(ACTIVE_MOTORS)
        && MOTOR_TIMERS[0] != MOTOR_TIMERS[1]
        && CLOCK_TIMER != MOTOR_TIMERS[0]
        && CLOCK_TIMER != MOTOR_TIMERS[1]
        && FAST_LOOP_TIMER != CLOCK_TIMER
        && FAST_LOOP_TIMER != MOTOR_TIMERS[0]
        && FAST_LOOP_TIMER != MOTOR_TIMERS[1]
}

const _: () = assert!(resources_ok());
