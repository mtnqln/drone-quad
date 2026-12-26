//! Ports A, B, C and the pin settings of AFIO. RM0008 rev 21 §9.

/// What drives a pin from the chip.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Drive {
    Float,
    Low,
    High,
    /// A weak resistor.
    PullLow,
    PullHigh,
    /// An alternate function whose output is not specified here.
    Unknown,
}

#[derive(Clone)]
pub struct Pins {
    /// CRL, CRH and ODR of ports A, B, C.
    config: [[u32; 2]; 3],
    odr: [u32; 3],
    swj: u32,
}

impl Default for Pins {
    fn default() -> Self {
        Self {
            config: [[0x4444_4444; 2]; 3],
            odr: [0; 3],
            swj: 0,
        }
    }
}

impl Pins {
    /// CNF and MODE of a pin.
    pub fn mode(&self, port: usize, pin: u32) -> u32 {
        self.config[port][(pin / 8) as usize] >> (pin % 8 * 4) & 15
    }
    /// An alternate function drives the pin.
    pub fn alternate(&self, port: usize, pin: u32) -> bool {
        let mode = self.mode(port, pin);
        mode & 3 != 0 && mode & 8 != 0
    }
    /// Table 20. `function`: the output of the peripheral, for an alternate function.
    pub fn drive(&self, port: usize, pin: u32, function: Drive) -> Drive {
        let mode = self.mode(port, pin);
        let high = self.odr[port] >> pin & 1 != 0;
        let level = match (mode & 3, mode >> 2) {
            (0, 2) => {
                return if high {
                    Drive::PullHigh
                } else {
                    Drive::PullLow
                }
            }
            (0, _) => return Drive::Float,
            (_, 0 | 1) => {
                if high {
                    Drive::High
                } else {
                    Drive::Low
                }
            }
            _ => function,
        };
        if mode & 4 != 0 && level == Drive::High {
            Drive::Float
        } else {
            level
        }
    }

    /// `level`: of the pin, from everything that is connected.
    pub fn read(&self, port: usize, offset: u32, level: impl Fn(u32) -> bool) -> Option<u32> {
        Some(match offset {
            0x00 | 0x04 => self.config[port][(offset / 4) as usize],
            // An analog input reads 0.
            0x08 => (0..16)
                .filter(|&pin| self.mode(port, pin) != 0 && level(pin))
                .fold(0, |x, pin| x | 1 << pin),
            0x0c => self.odr[port],
            _ => return None,
        })
    }
    pub fn write(&mut self, port: usize, offset: u32, x: u32) -> Option<()> {
        let odr = &mut self.odr[port];
        match offset {
            0x00 | 0x04 => self.config[port][(offset / 4) as usize] = x,
            0x0c => *odr = x & 0xffff,
            // Set wins over reset.
            0x10 => *odr = *odr & !(x >> 16) | x & 0xffff,
            0x14 => *odr &= !x,
            _ => return None,
        }
        Some(())
    }
    /// Pins that the debug port keeps: PB3 and PB4 until JTAG is off (§9.3.5).
    pub fn debug_owns(&self, port: usize, pin: u32) -> bool {
        port == 1 && (pin == 3 && self.swj < 2 || pin == 4 && self.swj == 0)
            || port == 0 && (pin == 13 || pin == 14) && self.swj < 4
            || port == 0 && pin == 15 && self.swj < 2
    }
    /// AFIO_MAPR (§9.4.2). SWJ_CFG is write only. No remap is modelled.
    pub fn write_map(&mut self, offset: u32, x: u32) -> Option<()> {
        self.swj = x >> 24 & 7;
        (offset == 4 && x & !(7 << 24) == 0 && matches!(self.swj, 0 | 1 | 2 | 4)).then_some(())
    }
}
