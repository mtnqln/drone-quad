//! Interrupt-driven STM32F103 I2C1 master (400 kHz Fast Mode) with 9-clock bus recovery.
//! Sources: ST RM0008 §26.3.3 (1-byte, 2-byte, N-byte master RX/TX sequences) and §26.6.

use super::*;
use board_f103::{
    pins::{I2C_SCL, I2C_SDA},
    I2C1_CCR_400KHZ, I2C1_FREQ_MHZ, I2C1_TRISE_400KHZ,
};
use core::cell::RefCell;
use drivers::mpu6xxx::{BusError, I2cBus};

const MAX_LEN: usize = 16;
/// Bounded wait per I2C register transfer (400 kHz 14-byte burst takes ~385 µs).
const TIMEOUT_US: u64 = 1500;
/// Bounded wait for a prior STOP condition to clear SR2.BUSY (~3 µs at 400 kHz).
const BUSY_WAIT_US: u64 = 50;
/// Maximum consecutive EV IRQ entries without state progress before declaring a stuck bus.
const MAX_IRQ_SPINS: u16 = 256;

// CR1 bits (RM0008 §26.6.1)
const CR1_PE: u32 = 1 << 0;
const CR1_START: u32 = 1 << 8;
const CR1_STOP: u32 = 1 << 9;
const CR1_ACK: u32 = 1 << 10;
const CR1_POS: u32 = 1 << 11;

// CR2 interrupt bits (RM0008 §26.6.2)
const CR2_ITERREN: u32 = 1 << 8;
const CR2_ITEVTEN: u32 = 1 << 9;
const CR2_ITBUFEN: u32 = 1 << 10;

// SR1 flags (RM0008 §26.6.6)
const SR1_SB: u32 = 1 << 0;
const SR1_ADDR: u32 = 1 << 1;
const SR1_BTF: u32 = 1 << 2;
const SR1_RXNE: u32 = 1 << 6;
const SR1_TXE: u32 = 1 << 7;
const SR1_BERR: u32 = 1 << 8;
const SR1_ARLO: u32 = 1 << 9;
const SR1_AF: u32 = 1 << 10;
const SR1_OVR: u32 = 1 << 11;
const SR1_ERR_MASK: u32 = SR1_BERR | SR1_ARLO | SR1_AF | SR1_OVR;

// SR2 flags (RM0008 §26.6.7)
const SR2_BUSY: u32 = 1 << 1;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Idle,
    WriteAddr,
    WriteReg,
    WriteVal,
    WriteStop,
    ReadRestart,
    ReadAddr,
    ReadData,
    Done,
    Failed(BusError),
}

struct State {
    phase: Phase,
    addr: u8,
    reg: u8,
    val: u8,
    is_read: bool,
    buf: [u8; MAX_LEN],
    len: usize,
    pos: usize,
    spins: u16,
}

impl State {
    const fn new() -> Self {
        Self {
            phase: Phase::Idle,
            addr: 0,
            reg: 0,
            val: 0,
            is_read: false,
            buf: [0; MAX_LEN],
            len: 0,
            pos: 0,
            spins: 0,
        }
    }
}

static STATE: Mutex<RefCell<State>> = Mutex::new(RefCell::new(State::new()));

pub(super) fn init() {
    configure_pins_af();
    configure_peripheral();
    // SAFETY: STATE is initialized and only accessed under critical sections.
    unsafe {
        cortex_m::peripheral::NVIC::unmask(Irq::I2c1Ev);
        cortex_m::peripheral::NVIC::unmask(Irq::I2c1Er);
    }
}

fn configure_pins_af() {
    gpio_mode(I2C_SCL, GPIO_AF_OD_50MHZ);
    gpio_mode(I2C_SDA, GPIO_AF_OD_50MHZ);
}

fn configure_peripheral() {
    I2C1.write(0x00, 0); // PE = 0 while configuring
    I2C1.write(0x04, I2C1_FREQ_MHZ);
    I2C1.write(0x1c, I2C1_CCR_400KHZ);
    I2C1.write(0x20, I2C1_TRISE_400KHZ);
    I2C1.write(0x00, CR1_PE);
}

fn disable_irqs() {
    I2C1.modify(0x04, CR2_ITERREN | CR2_ITEVTEN | CR2_ITBUFEN, 0);
}

#[no_mangle]
pub(super) unsafe extern "C" fn I2C1_EV_IRQ() {
    free(|cs| {
        let mut s = STATE.borrow(cs).borrow_mut();
        let sr1 = I2C1.read(0x14);
        let mut progressed = true;
        match s.phase {
            Phase::WriteAddr if sr1 & SR1_SB != 0 => {
                I2C1.write(0x10, u32::from(s.addr) << 1);
                s.phase = Phase::WriteReg;
            }
            Phase::WriteReg if sr1 & SR1_ADDR != 0 => {
                let _ = I2C1.read(0x18); // clear ADDR
                I2C1.write(0x10, u32::from(s.reg));
                if s.is_read {
                    // Wait for BTF before sending repeated START.
                    I2C1.modify(0x04, CR2_ITBUFEN, 0);
                    s.phase = Phase::ReadRestart;
                } else {
                    s.phase = Phase::WriteVal;
                }
            }
            Phase::WriteVal if sr1 & SR1_TXE != 0 => {
                I2C1.write(0x10, u32::from(s.val));
                I2C1.modify(0x04, CR2_ITBUFEN, 0);
                s.phase = Phase::WriteStop;
            }
            Phase::WriteStop if sr1 & SR1_BTF != 0 => {
                I2C1.modify(0x00, 0, CR1_STOP);
                disable_irqs();
                s.phase = Phase::Done;
            }
            Phase::ReadRestart if sr1 & SR1_BTF != 0 => {
                I2C1.modify(0x00, 0, CR1_START);
                s.phase = Phase::ReadAddr;
            }
            Phase::ReadAddr if sr1 & SR1_SB != 0 => {
                I2C1.write(0x10, (u32::from(s.addr) << 1) | 1);
                s.phase = Phase::ReadData;
            }
            Phase::ReadData if sr1 & SR1_ADDR != 0 => match s.len {
                1 => {
                    // RM0008 §26.3.3 single-byte RX: clear ACK, clear ADDR, set STOP, wait RXNE.
                    I2C1.modify(0x00, CR1_ACK, 0);
                    let _ = I2C1.read(0x18);
                    I2C1.modify(0x00, 0, CR1_STOP);
                    I2C1.modify(0x04, 0, CR2_ITBUFEN);
                }
                2 => {
                    // RM0008 §26.3.3 2-byte RX: set POS, clear ACK, clear ADDR, wait BTF.
                    I2C1.modify(0x00, CR1_ACK, CR1_POS);
                    let _ = I2C1.read(0x18);
                    I2C1.modify(0x04, CR2_ITBUFEN, 0);
                }
                _ => {
                    // RM0008 §26.3.3 N-byte RX (N >= 3): ACK on, clear ADDR, enable RXNE.
                    I2C1.modify(0x00, CR1_POS, CR1_ACK);
                    let _ = I2C1.read(0x18);
                    I2C1.modify(0x04, 0, CR2_ITBUFEN);
                }
            },
            Phase::ReadData => {
                let rem = s.len.saturating_sub(s.pos);
                if rem == 1 && sr1 & SR1_RXNE != 0 {
                    let idx = s.pos;
                    s.buf[idx] = I2C1.read(0x10) as u8;
                    s.pos = idx + 1;
                    disable_irqs();
                    s.phase = Phase::Done;
                } else if rem == 2 && sr1 & SR1_BTF != 0 {
                    I2C1.modify(0x00, CR1_POS, CR1_STOP);
                    let idx = s.pos;
                    s.buf[idx] = I2C1.read(0x10) as u8;
                    s.buf[idx + 1] = I2C1.read(0x10) as u8;
                    s.pos = idx + 2;
                    disable_irqs();
                    s.phase = Phase::Done;
                } else if rem == 3 && sr1 & SR1_BTF != 0 {
                    I2C1.modify(0x00, CR1_ACK, 0);
                    let idx = s.pos;
                    s.buf[idx] = I2C1.read(0x10) as u8;
                    s.pos = idx + 1;
                    // Keep ITBUFEN off so next trigger is BTF at rem == 2.
                } else if rem > 3 && sr1 & SR1_RXNE != 0 {
                    let idx = s.pos;
                    s.buf[idx] = I2C1.read(0x10) as u8;
                    s.pos = idx + 1;
                    if s.len - s.pos == 3 {
                        I2C1.modify(0x04, CR2_ITBUFEN, 0);
                    }
                } else {
                    progressed = false;
                }
            }
            Phase::Idle | Phase::Done | Phase::Failed(_) => {
                disable_irqs();
            }
            _ => {
                progressed = false;
            }
        }
        if progressed {
            s.spins = 0;
        } else {
            s.spins = s.spins.saturating_add(1);
            if s.spins >= MAX_IRQ_SPINS {
                disable_irqs();
                I2C1.modify(0x00, CR1_POS, CR1_STOP);
                s.phase = Phase::Failed(BusError::Stuck);
            }
        }
    });
}

#[no_mangle]
pub(super) unsafe extern "C" fn I2C1_ER_IRQ() {
    free(|cs| {
        let sr1 = I2C1.read(0x14);
        I2C1.write(0x14, sr1 & !SR1_ERR_MASK);
        disable_irqs();
        I2C1.modify(0x00, CR1_POS, CR1_STOP);
        let err = if sr1 & SR1_AF != 0 {
            BusError::Nack
        } else if sr1 & SR1_ARLO != 0 {
            BusError::Arbitration
        } else {
            BusError::Stuck
        };
        STATE.borrow(cs).borrow_mut().phase = Phase::Failed(err);
    });
}

/// Hardware I2C1 bus handle implementing `drivers::mpu6xxx::I2cBus`.
#[derive(Default)]
pub struct I2c1Bus;

impl I2c1Bus {
    fn wait_bus_free() -> Result<(), BusError> {
        let start = micros();
        while I2C1.read(0x18) & SR2_BUSY != 0 || I2C1.read(0x00) & CR1_STOP != 0 {
            if micros().wrapping_sub(start) > BUSY_WAIT_US {
                return Err(BusError::Stuck);
            }
        }
        Ok(())
    }

    fn run(
        &mut self,
        addr: u8,
        reg: u8,
        val: u8,
        is_read: bool,
        len: usize,
    ) -> Result<(), BusError> {
        if is_read && (len == 0 || len > MAX_LEN) {
            return Err(BusError::Nack);
        }
        Self::wait_bus_free()?;
        free(|cs| {
            let mut s = STATE.borrow(cs).borrow_mut();
            s.addr = addr;
            s.reg = reg;
            s.val = val;
            s.is_read = is_read;
            s.len = len;
            s.pos = 0;
            s.spins = 0;
            s.phase = Phase::WriteAddr;
            I2C1.modify(0x00, CR1_POS, CR1_PE | CR1_ACK | CR1_START);
            I2C1.modify(0x04, 0, CR2_ITERREN | CR2_ITEVTEN | CR2_ITBUFEN);
        });
        let start = micros();
        loop {
            let phase = free(|cs| STATE.borrow(cs).borrow().phase);
            match phase {
                Phase::Done => {
                    free(|cs| STATE.borrow(cs).borrow_mut().phase = Phase::Idle);
                    return Ok(());
                }
                Phase::Failed(err) => {
                    free(|cs| STATE.borrow(cs).borrow_mut().phase = Phase::Idle);
                    return Err(err);
                }
                _ => {
                    if micros().wrapping_sub(start) > TIMEOUT_US {
                        free(|cs| {
                            disable_irqs();
                            I2C1.modify(0x00, CR1_POS, CR1_STOP);
                            STATE.borrow(cs).borrow_mut().phase = Phase::Idle;
                        });
                        let stuck = !gpio_read(I2C_SDA) || !gpio_read(I2C_SCL);
                        return Err(if stuck {
                            BusError::Stuck
                        } else {
                            BusError::Timeout
                        });
                    }
                }
            }
        }
    }
}

fn delay_us(us: u64) {
    let start = micros();
    while micros().wrapping_sub(start) < us {
        cortex_m::asm::nop();
    }
}

impl I2cBus for I2c1Bus {
    fn read(&mut self, addr: u8, register: u8, out: &mut [u8]) -> Result<(), BusError> {
        self.run(addr, register, 0, true, out.len())?;
        free(|cs| {
            let s = STATE.borrow(cs).borrow();
            out.copy_from_slice(&s.buf[..out.len()]);
        });
        Ok(())
    }

    fn write(&mut self, addr: u8, register: u8, value: u8) -> Result<(), BusError> {
        self.run(addr, register, value, false, 0)
    }

    fn recover(&mut self) -> Result<(), BusError> {
        free(|cs| {
            disable_irqs();
            I2C1.write(0x00, 0); // disable I2C1
            STATE.borrow(cs).borrow_mut().phase = Phase::Idle;
        });
        // Bit-bang up to 9 SCL pulses + STOP as open-drain GPIO to release a wedged slave.
        gpio_write(I2C_SCL, true);
        gpio_write(I2C_SDA, true);
        gpio_mode(I2C_SCL, GPIO_OUT_OD_2MHZ);
        gpio_mode(I2C_SDA, GPIO_OUT_OD_2MHZ);
        delay_us(5);
        for _ in 0..9 {
            if gpio_read(I2C_SDA) {
                break;
            }
            gpio_write(I2C_SCL, false);
            delay_us(5);
            gpio_write(I2C_SCL, true);
            delay_us(5);
        }
        // Generate STOP: SDA low -> SCL high -> SDA high.
        gpio_write(I2C_SDA, false);
        delay_us(5);
        gpio_write(I2C_SCL, true);
        delay_us(5);
        gpio_write(I2C_SDA, true);
        delay_us(5);

        // Peripheral reset via RCC.APB1RSTR bit 21 (I2C1RST, RM0008 §7.3.5).
        RCC.modify(0x10, 0, 1 << 21);
        RCC.modify(0x10, 1 << 21, 0);
        configure_pins_af();
        configure_peripheral();

        if I2C1.read(0x18) & SR2_BUSY != 0 || !gpio_read(I2C_SDA) {
            Err(BusError::Stuck)
        } else {
            Ok(())
        }
    }
}
