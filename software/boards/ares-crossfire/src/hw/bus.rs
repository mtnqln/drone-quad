//! I2C2 master (PB10, PB11) at 400 kHz. A reading costs five short interrupts and one from the
//! DMA. Nothing here waits, except `repair` and `Blocking`, both only for the main thread.
//!
//! Sources: RM0008 rev 21 §26.3.3, §26.3.7 and table 78 (I2C2_RX is DMA1 channel 5). ES096 rev 15
//! §2.8: the DMA reads the bytes, so no event of a reception has a deadline (§2.8.1, §2.8.2). The
//! others hold SCL low. A start that never comes is given up by `Board::late` (§2.8.4).
use super::*;
use board_f103::{
    pins::{I2C_SCL, I2C_SDA, IMU_ADDR},
    I2C2_CCR_400KHZ, I2C2_FREQ_MHZ, I2C2_TRISE_400KHZ,
};
use drivers::mpu6xxx::{BusError, I2cBus};

const CR1: usize = 0x00;
const CR2: usize = 0x04;
const DR: usize = 0x10;
const SR1: usize = 0x14;
const SR2: usize = 0x18;

const PE: u32 = 1;
const START: u32 = 1 << 8;
const STOP: u32 = 1 << 9;
const ACK: u32 = 1 << 10;
const SWRST: u32 = 1 << 15;

const ERRORS: u32 = 1 << 8;
const EVENTS: u32 = 1 << 9;
const DMA: u32 = 1 << 11;
const LAST: u32 = 1 << 12;

const SB: u32 = 1;
const ADDR: u32 = 1 << 1;
const BTF: u32 = 1 << 2;
const BUSY: u32 = 1 << 1;

// DMA1 channel 5 (RM0008 §13.4).
const DMA_ISR: usize = 0x00;
const DMA_IFCR: usize = 0x04;
const DMA_CCR: usize = 0x58;
const DMA_CNDTR: usize = 0x5c;
const DMA_CPAR: usize = 0x60;
const DMA_CMAR: usize = 0x64;
const DMA_DONE: u32 = 1 << 17;
const DMA_ERROR: u32 = 1 << 19;
const DMA_FLAGS: u32 = 0xf << 16;
/// Bytes from the peripheral to increasing addresses, with the end and error interrupts.
const DMA_READ: u32 = 1 << 7 | 1 << 3 | 1 << 1 | 1;

/// Useless interrupts in a row before the bus counts as dead. Some come while a START is sent.
const SPINS: u8 = 100;

#[derive(Clone, Copy, PartialEq)]
enum Phase {
    Idle,
    Start,
    Address,
    Register,
    Value,
    Restart,
    ReadAddress,
    Read,
    /// The last byte came. SCL stays low until a START or a STOP.
    Held,
    Written,
    Failed,
    /// Waits for `repair`.
    Broken,
}

#[derive(Clone, Copy)]
struct Transfer {
    phase: Phase,
    register: u8,
    value: Option<u8>,
    spins: u8,
}

static STATE: Mutex<Cell<Transfer>> = Mutex::new(Cell::new(Transfer {
    phase: Phase::Broken,
    register: 0,
    value: None,
    spins: 0,
}));

/// Written by the DMA from `start` to the end of the transfer, read only after it.
static mut BYTES: [u8; 8] = [0; 8];

fn set_phase(phase: Phase) {
    free(|cs| {
        let s = STATE.borrow(cs);
        s.set(Transfer { phase, ..s.get() });
    });
}

pub(super) fn init() {
    RCC.modify(0x14, 0, 1); // DMA1
    let _ = RCC.read(0x14);
    DMA1.write(DMA_CPAR, (I2C2.0 + DR) as u32);
    for irq in [Irq::I2c2Ev, Irq::I2c2Er] {
        set_irq_priority(irq, prio::I2C2);
        // SAFETY: the handlers only touch I2C2 and STATE, inside critical sections.
        unsafe { cortex_m::peripheral::NVIC::unmask(irq) };
    }
    repair();
}

/// Reads `len` bytes, 2 to 8, or writes `value`. False: the bus is not free.
pub fn start(register: u8, value: Option<u8>, len: usize) -> bool {
    free(|cs| {
        let s = STATE.borrow(cs);
        // CR1 must not change while a START or a STOP is under way (RM0008 §26.6.1).
        let ready = match s.get().phase {
            Phase::Held => true,
            Phase::Idle => I2C2.read(SR2) & BUSY == 0 && I2C2.read(CR1) & (START | STOP) == 0,
            _ => false,
        };
        if !ready {
            return false;
        }
        s.set(Transfer {
            phase: Phase::Start,
            register,
            value,
            spins: 0,
        });
        DMA1.write(DMA_CCR, 0);
        DMA1.write(DMA_IFCR, DMA_FLAGS);
        if value.is_none() {
            DMA1.write(DMA_CMAR, core::ptr::addr_of!(BYTES) as u32);
            DMA1.write(DMA_CNDTR, len.clamp(2, 8) as u32);
            DMA1.write(DMA_CCR, DMA_READ);
        }
        I2C2.write(SR1, 0); // old error flags
        I2C2.write(CR2, I2C2_FREQ_MHZ | EVENTS | ERRORS);
        I2C2.write(CR1, PE | ACK | START);
        true
    })
}

pub fn release() {
    free(|cs| {
        if STATE.borrow(cs).get().phase == Phase::Held {
            I2C2.write(CR1, PE | STOP);
            set_phase(Phase::Idle);
        }
    });
}

/// Gives up the transfer. The bus stays closed until `repair`.
pub fn recover() {
    free(|_| {
        I2C2.write(CR2, I2C2_FREQ_MHZ);
        DMA1.write(DMA_CCR, 0);
        DMA1.write(DMA_IFCR, DMA_FLAGS);
        set_phase(Phase::Broken);
    });
}

/// The end of a reading: its bytes, or `Some(None)` if it failed.
pub fn finished() -> Option<Option<[u8; 7]>> {
    free(|cs| {
        let flags = DMA1.read(DMA_ISR);
        match STATE.borrow(cs).get().phase {
            Phase::Read if flags & DMA_ERROR != 0 => {}
            Phase::Failed => {}
            Phase::Read if flags & DMA_DONE != 0 => {
                DMA1.write(DMA_CCR, 0);
                DMA1.write(DMA_IFCR, DMA_FLAGS);
                I2C2.write(CR2, I2C2_FREQ_MHZ);
                set_phase(Phase::Held);
                // SAFETY: the DMA is off, and only a caller of this function starts it again.
                let b = unsafe { core::ptr::addr_of!(BYTES).read_volatile() };
                return Some(Some([b[0], b[1], b[2], b[3], b[4], b[5], b[6]]));
            }
            _ => return None,
        }
        recover();
        Some(None)
    })
}

/// Stops the events and wakes the chain, which runs at a lower priority.
fn end(phase: Phase) {
    I2C2.write(CR2, I2C2_FREQ_MHZ);
    set_phase(phase);
    cortex_m::peripheral::NVIC::pend(Irq::Dma1Ch5);
}

#[no_mangle]
pub(super) unsafe extern "C" fn I2C2_EV_IRQ() {
    free(|cs| {
        let cell = STATE.borrow(cs);
        let mut s = cell.get();
        let sr1 = I2C2.read(SR1);
        s.spins += 1;
        let next = match s.phase {
            Phase::Start if sr1 & SB != 0 => {
                I2C2.write(DR, u32::from(IMU_ADDR) << 1);
                Phase::Address
            }
            Phase::Address if sr1 & ADDR != 0 => {
                let _ = I2C2.read(SR2);
                I2C2.write(DR, u32::from(s.register));
                Phase::Register
            }
            Phase::Register if sr1 & BTF != 0 => {
                if let Some(value) = s.value {
                    I2C2.write(DR, u32::from(value));
                    Phase::Value
                } else {
                    I2C2.write(CR1, PE | ACK | START);
                    Phase::Restart
                }
            }
            Phase::Value if sr1 & BTF != 0 => {
                I2C2.write(CR1, PE | STOP);
                return end(Phase::Written);
            }
            Phase::Restart if sr1 & SB != 0 => {
                I2C2.write(DR, u32::from(IMU_ADDR) << 1 | 1);
                Phase::ReadAddress
            }
            Phase::ReadAddress if sr1 & ADDR != 0 => {
                // Before ADDR is cleared. LAST refuses the byte after the last one.
                I2C2.write(CR2, I2C2_FREQ_MHZ | ERRORS | DMA | LAST);
                let _ = I2C2.read(SR2);
                Phase::Read
            }
            _ if s.spins < SPINS => return cell.set(s),
            _ => return end(Phase::Failed),
        };
        cell.set(Transfer {
            phase: next,
            spins: 0,
            ..s
        });
    });
}

/// No answer, lost arbitration or a wrong START or STOP. `repair` resets the peripheral.
#[no_mangle]
pub(super) unsafe extern "C" fn I2C2_ER_IRQ() {
    I2C2.write(SR1, 0);
    free(|_| end(Phase::Failed));
}

/// 2 µs, longer if an interrupt comes.
fn pause() {
    let start = cycles();
    while cycles().wrapping_sub(start) < 144 {}
}

/// Main thread only, about 50 µs. Frees SDA with up to 9 clocks, moves both lines once to unlock
/// the analog filters, then resets the peripheral: ES096 §2.8.7.
pub fn repair() {
    let line = |pin, high| {
        gpio_write(pin, high);
        pause();
    };
    I2C2.write(CR1, 0);
    gpio_write(I2C_SCL, true);
    gpio_write(I2C_SDA, true);
    gpio_mode(I2C_SCL, GPIO_OUT_OD_2MHZ);
    gpio_mode(I2C_SDA, GPIO_OUT_OD_2MHZ);
    pause();
    for _ in 0..9 {
        if gpio_read(I2C_SDA) {
            break;
        }
        line(I2C_SCL, false);
        line(I2C_SCL, true);
    }
    line(I2C_SDA, false);
    line(I2C_SCL, false);
    line(I2C_SCL, true);
    line(I2C_SDA, true);
    gpio_mode(I2C_SCL, GPIO_AF_OD_50MHZ);
    gpio_mode(I2C_SDA, GPIO_AF_OD_50MHZ);
    I2C2.write(CR1, SWRST);
    I2C2.write(CR1, 0);
    I2C2.write(CR2, I2C2_FREQ_MHZ);
    I2C2.write(0x1c, I2C2_CCR_400KHZ);
    I2C2.write(0x20, I2C2_TRISE_400KHZ);
    I2C2.write(CR1, PE);
    set_phase(Phase::Idle);
}

pub fn broken() -> bool {
    free(|cs| STATE.borrow(cs).get().phase == Phase::Broken)
}

/// For the start-up only, before the interrupt of the DMA is on.
pub struct Blocking;

impl Blocking {
    fn wait<T>(mut done: impl FnMut() -> Option<T>) -> Result<T, BusError> {
        let start = micros();
        while micros() - start < 1000 {
            if let Some(x) = done() {
                return Ok(x);
            }
        }
        recover();
        repair();
        Err(BusError::Timeout)
    }
}

impl I2cBus for Blocking {
    fn read(&mut self, _: u8, register: u8, out: &mut [u8]) -> Result<(), BusError> {
        Self::wait(|| start(register, None, out.len()).then_some(()))?;
        let Some(bytes) = Self::wait(finished)? else {
            repair();
            return Err(BusError::Nack);
        };
        release();
        out.iter_mut().zip(bytes).for_each(|(to, b)| *to = b);
        Ok(())
    }

    fn write(&mut self, _: u8, register: u8, value: u8) -> Result<(), BusError> {
        Self::wait(|| start(register, Some(value), 0).then_some(()))?;
        let ok = Self::wait(|| match free(|cs| STATE.borrow(cs).get().phase) {
            Phase::Written => Some(true),
            Phase::Failed => Some(false),
            _ => None,
        })?;
        if !ok {
            repair();
            return Err(BusError::Nack);
        }
        set_phase(Phase::Idle);
        Ok(())
    }

    fn recover(&mut self) -> Result<(), BusError> {
        repair();
        Ok(())
    }
}
