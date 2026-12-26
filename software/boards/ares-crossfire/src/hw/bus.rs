//! I2C2 master (PB10, PB11) at 400 kHz. A reading costs five short interrupts and one from the
//! DMA. `repair` and `Blocking` wait, only in the main thread. No interrupt waits: when the STOP of the
//! last reading still runs, TIM2 looks again every 5 µs and then sends the START.
//!
//! RM0008 does not say if SCL goes on after the last refused byte, until the STOP. ES096 §2.8.1 speaks of
//! "an extra byte" after a late STOP. So both are expected: `go` empties the data register, and the STOP
//! can come a whole byte later (§26.6.1: "after the current byte transfer").
//!
//! Sources: RM0008 rev 21 §26.3.3, §26.3.7 (the interrupt of the DMA sends the STOP) and table 78
//! (I2C2_RX is DMA1 channel 5). ES096 rev 15 §2.8: the DMA reads the bytes, so no event of a
//! reception has a deadline (§2.8.1, §2.8.2). The others hold SCL low. A start that never comes is
//! given up by `Board::timer` (§2.8.4).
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
const RXNE: u32 = 1 << 6;
/// OVR, AF, ARLO and BERR.
const FAULTS: u32 = 0xf << 8;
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

/// 60 µs without progress while useless interrupts come: the bus is dead. A few always come, because
/// BTF stays set until the repeated START is on the wire (RM0008 §26.6.6). Without this limit they
/// would block the lower priorities: `Board::timer`, and a radio byte, lost after 120 µs.
const STUCK: u32 = 4320;
/// 33 µs for a STOP. At 400 kHz: a whole byte more 22.5 µs, end of the refused one 2.5 µs, rise 0.3 µs, setup
/// of the STOP 0.6 µs, bus free 1.3 µs, so 27.2 µs. These I2C times and a sensor that never holds SCL are
/// *not verified*. An interrupt does not stop the bus, and `go` reads the time before the flags, so
/// an interrupt can only make a good STOP look finished, never late.
const STOP_LIMIT: u32 = 2376;

#[derive(Clone, Copy, PartialEq)]
enum Phase {
    Idle,
    /// The STOP of the last transfer still runs. `go` sends the START after it.
    Closing,
    Start,
    Address,
    Register,
    Value,
    Restart,
    ReadAddress,
    Read,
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
    /// `cycles` of the last progress.
    since: u32,
}

static STATE: Mutex<Cell<Transfer>> = Mutex::new(Cell::new(Transfer {
    phase: Phase::Broken,
    register: 0,
    value: None,
    since: 0,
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

/// No transfer on the bus. Its interrupts can still come once, after `finished` or `recover`.
fn over(phase: Phase) -> bool {
    matches!(
        phase,
        Phase::Idle | Phase::Closing | Phase::Written | Phase::Failed | Phase::Broken
    )
}

fn phase() -> Phase {
    free(|cs| STATE.borrow(cs).get().phase)
}

/// Reads `len` bytes, 2 to 8, or writes `value`. False: another transfer runs, or the bus is closed. A bus
/// that does not get free gives a failed reading.
pub fn start(register: u8, value: Option<u8>, len: usize) -> bool {
    free(|cs| {
        if STATE.borrow(cs).get().phase != Phase::Idle {
            return false;
        }
        DMA1.write(DMA_CCR, 0);
        DMA1.write(DMA_IFCR, DMA_FLAGS);
        if value.is_none() {
            DMA1.write(DMA_CMAR, core::ptr::addr_of!(BYTES) as u32);
            DMA1.write(DMA_CNDTR, len.clamp(2, 8) as u32);
            DMA1.write(DMA_CCR, DMA_READ);
        }
        let transfer = Transfer {
            phase: Phase::Closing,
            register,
            value,
            since: cycles(),
        };
        go(cs, transfer);
        true
    })
}

/// Called by TIM2: the START that waits for the end of the last STOP.
pub(super) fn go_on() {
    free(|cs| {
        let s = STATE.borrow(cs).get();
        if s.phase == Phase::Closing {
            go(cs, s);
        }
    })
}

/// Sends the START now, or lets TIM2 look again.
#[inline]
fn go(cs: &cortex_m::interrupt::CriticalSection, s: Transfer) {
    let cell = STATE.borrow(cs);
    let now = cycles();
    // CR1 must not change before the hardware clears STOP (RM0008 §26.6.1).
    if I2C2.read(CR1) & (START | STOP) != 0 || I2C2.read(SR2) & BUSY != 0 {
        cell.set(s);
        return if now.wrapping_sub(s.since) > STOP_LIMIT {
            end(Phase::Failed)
        } else {
            wake_soon(cs)
        };
    }
    if I2C2.read(SR1) & (RXNE | BTF) != 0 {
        // One or two bytes more than the DMA took. SR1 then DR clears BTF (§26.6.7).
        for _ in 0..2 {
            let _ = I2C2.read(SR1);
            let _ = I2C2.read(DR);
        }
    }
    I2C2.write(SR1, 0); // old error flags
    cell.set(Transfer {
        phase: Phase::Start,
        since: now,
        ..s
    });
    I2C2.write(CR2, I2C2_FREQ_MHZ | EVENTS | ERRORS);
    I2C2.write(CR1, PE | ACK | START);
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

/// The end of a reading: its bytes, or `Some(None)` if it failed. Sends the STOP.
pub fn finished() -> Option<Option<[u8; 7]>> {
    free(|cs| {
        let flags = DMA1.read(DMA_ISR);
        match STATE.borrow(cs).get().phase {
            // An error whose interrupt still waits also counts.
            Phase::Read if flags & DMA_ERROR != 0 || I2C2.read(SR1) & FAULTS != 0 => {}
            Phase::Failed => {}
            Phase::Read if flags & DMA_DONE != 0 => {
                DMA1.write(DMA_CCR, 0);
                DMA1.write(DMA_IFCR, DMA_FLAGS);
                I2C2.write(CR2, I2C2_FREQ_MHZ);
                I2C2.write(CR1, PE | STOP);
                set_phase(Phase::Idle);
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
        let s = cell.get();
        let sr1 = I2C2.read(SR1);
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
            _ if over(s.phase) || cycles().wrapping_sub(s.since) < STUCK => return,
            _ => return end(Phase::Failed),
        };
        cell.set(Transfer {
            phase: next,
            since: cycles(),
            ..s
        });
    });
}

/// No answer, lost arbitration or a wrong START or STOP. `repair` resets the peripheral.
#[no_mangle]
pub(super) unsafe extern "C" fn I2C2_ER_IRQ() {
    free(|_| {
        let error = I2C2.read(SR1) & FAULTS != 0;
        I2C2.write(SR1, 0);
        if error && !over(phase()) {
            end(Phase::Failed);
        }
    });
}

/// 2 µs, longer if an interrupt comes.
fn pause() {
    let start = cycles();
    while cycles().wrapping_sub(start) < 144 {}
}

/// Main thread only, about 50 µs. Frees SDA with up to 9 clocks, moves both lines once to unlock
/// the analog filters and checks that they follow, then resets the peripheral: ES096 §2.8.7.
/// False: a line does not follow, and the bus stays closed.
pub fn repair() -> bool {
    let line = |pin, high| {
        gpio_write(pin, high);
        pause();
        gpio_read(pin) == high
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
    let moves = [
        (I2C_SCL, true),
        (I2C_SDA, true),
        (I2C_SDA, false),
        (I2C_SCL, false),
        (I2C_SCL, true),
        (I2C_SDA, true),
    ];
    let mut good = true;
    for (pin, high) in moves {
        good &= line(pin, high);
    }
    gpio_mode(I2C_SCL, GPIO_AF_OD_50MHZ);
    gpio_mode(I2C_SDA, GPIO_AF_OD_50MHZ);
    I2C2.write(CR1, SWRST);
    I2C2.write(CR1, 0);
    I2C2.write(CR2, I2C2_FREQ_MHZ);
    I2C2.write(0x1c, I2C2_CCR_400KHZ);
    I2C2.write(0x20, I2C2_TRISE_400KHZ);
    I2C2.write(CR1, PE);
    set_phase(if good { Phase::Idle } else { Phase::Broken });
    good
}

pub fn broken(cs: &cortex_m::interrupt::CriticalSection) -> bool {
    STATE.borrow(cs).get().phase == Phase::Broken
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
        out.iter_mut().zip(bytes).for_each(|(to, b)| *to = b);
        Ok(())
    }

    fn write(&mut self, _: u8, register: u8, value: u8) -> Result<(), BusError> {
        Self::wait(|| start(register, Some(value), 0).then_some(()))?;
        let ok = Self::wait(|| match phase() {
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
