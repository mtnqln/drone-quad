//! Board facts from https://raw.githubusercontent.com/betaflight/config/master/configs/GEPR/GEPRCF405/config.h
//! AF choices from STM32F405xx datasheet, DMA2 update routes from RM0090.
//! Board revision, routes and CW180 in our body axes are not verified.
pub const HSE: u32 = 8_000_000;
/// Same as `SETTINGS.sensor`. The firmware uses the setting.
pub const ROTATION: [[i8; 3]; 3] = [[-1, 0, 0], [0, -1, 0], [0, 0, 1]];
/// Hardware defaults passed to `settings::Settings::load_with`.
pub const SETTINGS: settings::Board = settings::Board {
    sensor: 0x892,
    ..settings::Board::GENERIC
};
pub const NAME: &str = "GEPRC F405";
pub const RX_PAD: &str = "PA3";
pub const SBUS_NEEDS_INVERTER: bool = true;
pub const CAN_REVERSE_MOTORS: bool = false;
pub const MOTOR_TEST_IMAGE: &str = "firmware-DRONE-motor-test";
pub const README: &str = "software/boards/geprc-f405/README.md";
pub const BENCH_DOC: &str = "software/boards/geprc-f405/BENCH.md";
pub type Pin = (u32, u32); // A=0, B=1, C=2
/// The two last sectors of the 1 MiB flash, 128 KiB each: number and address (RM0090, from memory, not verified).
/// `memory.x` keeps the image out of them.
pub const SETTINGS_SECTORS: [(u32, u32); 2] = [(10, 0x080c_0000), (11, 0x080e_0000)];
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
/// Assumed 12-bit ADC reference (3.3 V) and VBAT voltage divider (11:1).
/// **Not verified on the board** (`adc_tension` range is unknown in `electronique.yaml`).
pub const ADC_VREF_V: f32 = 3.3;
pub const VBAT_DIVIDER: f32 = 11.0;
pub const ADC_MAX: u16 = 4095;

/// Converts raw 12-bit VBAT ADC counts to volts using the unverified assumed scale.
/// Returns `None` when the reading is missing (`u16::MAX` or above 12-bit range).
pub fn vbat_volts(raw: u16) -> Option<f32> {
    (raw <= ADC_MAX).then(|| f32::from(raw) * (ADC_VREF_V * VBAT_DIVIDER / f32::from(ADC_MAX)))
}
pub const SPI_AF: u32 = 6;
pub const RX_AF: u32 = 7;
/// USB OTG FS DM (PA11) and DP (PA12), AF10. PA8 (SOF), PA9 (VBUS) and PA10 (ID) are motor pads.
pub const USB_PINS: [Pin; 2] = [(0, 11), (0, 12)];
pub const USB_AF: u32 = 10;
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

// Bench assumption, not verified. Count magnets before using the filter.
pub const MOTOR_POLES: u8 = 14;
// TIM1_CH4 compare request, DMA2, RM0090 mapping not verified on board.
pub const RX_TIMER: u32 = 1;
pub const RX_STREAM: u32 = 4;
pub const RX_CHANNEL: u32 = 6;
pub const fn resources_ok() -> bool {
    let mut i = 0;
    while i < PINS.len() {
        let mut j = 0;
        while j < i {
            if PINS[i].0 == PINS[j].0 && PINS[i].1 == PINS[j].1 {
                return false;
            }
            j += 1;
        }
        i += 1;
    }
    let mut i = 0;
    while i < USB_PINS.len() {
        let mut j = 0;
        while j < PINS.len() {
            if USB_PINS[i].0 == PINS[j].0 && USB_PINS[i].1 == PINS[j].1 {
                return false;
            }
            j += 1;
        }
        let mut k = 0;
        while k < i {
            if USB_PINS[i].0 == USB_PINS[k].0 && USB_PINS[i].1 == USB_PINS[k].1 {
                return false;
            }
            k += 1;
        }
        i += 1;
    }
    let [a, b] = BANKS;
    CLOCK_TIMER != a.timer
        && CLOCK_TIMER != b.timer
        && a.timer != b.timer
        && RX_TIMER == a.timer
        && a.stream != b.stream
        && a.stream != RX_STREAM
        && b.stream != RX_STREAM
}
const _: () = assert!(resources_ok());

// SPI2 SCK, MISO, MOSI and flash CS, from the public pin map. Not verified on board.
// None turns the flight log off.
pub const FLASH_PINS: Option<[Pin; 4]> = Some([(1, 13), (1, 14), (1, 15), (1, 12)]);

pub fn flash_pins_ok(pins: [Pin; 4]) -> bool {
    pins.iter().enumerate().all(|(i, pin)| {
        pin.0 < 3
            && pin.1 < 16
            && !PINS.contains(pin)
            && !USB_PINS.contains(pin)
            && !pins[..i].contains(pin)
    })
}

/// Stream flags shifted to FE at bit zero. None means a failed transfer.
pub fn flash_dma_done(rx: u32, tx: u32, rx_enabled: bool, tx_enabled: bool) -> Option<bool> {
    if (rx | tx) & 0x0d != 0 {
        return None;
    }
    if rx_enabled || tx_enabled {
        return Some(false);
    }
    (rx & tx & 0x20 != 0).then_some(true)
}

#[cfg(test)]
mod flash_tests {
    use super::*;

    #[test]
    fn reject_shared_or_unavailable_pins() {
        let mut pins = [(0, 0), (0, 1), (0, 2), (0, 4)];
        assert!(flash_pins_ok(pins));
        for pin in PINS
            .into_iter()
            .chain(USB_PINS)
            .chain([pins[0], (3, 0), (0, 16)])
        {
            pins[3] = pin;
            assert!(!flash_pins_ok(pins));
        }
    }

    #[test]
    fn the_flash_has_its_own_pins() {
        assert!(FLASH_PINS.is_some_and(flash_pins_ok));
    }

    #[test]
    fn both_streams_must_finish_cleanly() {
        assert_eq!(flash_dma_done(0, 0, true, true), Some(false));
        assert_eq!(flash_dma_done(0x20, 0x20, false, false), Some(true));
        for error in [1, 4, 8] {
            assert_eq!(flash_dma_done(0x20 | error, 0x20, false, false), None);
            assert_eq!(flash_dma_done(0x20, 0x20 | error, false, false), None);
        }
        assert_eq!(flash_dma_done(0x20, 0, false, false), None);
        assert_eq!(flash_dma_done(0, 0x20, true, false), Some(false));
    }
}
