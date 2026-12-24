//! SPI2, DMA1 channel 0, streams 3 (RX) and 4 (TX). Routes not verified.
use super::*;
use firmware::flash::{Bus, Fault};

const SPI: Block = Block(chip::SPI2::ptr().cast());
const DMA: Block = Block(chip::DMA1::ptr().cast());
const RX: usize = 0x10 + 3 * 0x18;
const TX: usize = 0x10 + 4 * 0x18;
const LIMIT: usize = 32;

// SRAM buffers stay at fixed addresses across ticks. Only the main loop owns SPI2.
static mut SEND: [u8; LIMIT] = [0; LIMIT];
static mut RECEIVE: [u8; LIMIT] = [0; LIMIT];

pub struct Spi2 {
    cs: Pin,
    pending: usize,
}

impl Spi2 {
    pub fn new() -> Option<Self> {
        let [clock, input, output, cs] = FLASH_PINS.filter(|pins| flash_pins_ok(*pins))?;
        RCC.field(0x30, 0, 1 << 21);
        RCC.field(0x40, 0, 1 << 14);
        RCC.read(0x40);
        if (DMA.read(RX) | DMA.read(TX)) & 1 != 0 {
            return None;
        }
        level(cs, true);
        mode(cs, 1);
        for pin in [clock, input, output] {
            alternate(pin, 5);
        }
        SPI.write(0, 1 << 9 | 1 << 8 | 1 << 6 | 1 << 3 | 1 << 2); // mode 0, APB1 / 4
        Some(Self { cs, pending: 0 })
    }

    fn start(&mut self, bytes: &[u8]) {
        let tx = core::ptr::addr_of_mut!(SEND).cast::<u8>();
        let rx = core::ptr::addr_of_mut!(RECEIVE).cast::<u8>();
        // SAFETY: no active streams, checked length and separate buffers.
        unsafe { core::ptr::copy_nonoverlapping(bytes.as_ptr(), tx, bytes.len()) }
        DMA.write(8, 0x3d << 22);
        DMA.write(12, 0x3d);
        for (stream, buffer) in [(RX, rx), (TX, tx)] {
            DMA.write(stream + 4, bytes.len() as u32);
            DMA.write(stream + 8, SPI.0 as u32 + 12);
            DMA.write(stream + 12, buffer as u32);
        }
        cortex_m::asm::dmb();
        level(self.cs, false);
        DMA.write(RX, 1 << 10 | 1);
        DMA.write(TX, 1 << 10 | 1 << 6 | 1);
        SPI.write(4, 3);
        self.pending = bytes.len();
    }
}

impl Bus for Spi2 {
    fn transfer(&mut self, bytes: &mut [u8], last: bool) -> Result<bool, Fault> {
        if bytes.is_empty() || bytes.len() > LIMIT || SPI.read(8) & 0x170 != 0 {
            return Err(Fault::Bus);
        }
        if self.pending == 0 {
            if (DMA.read(RX) | DMA.read(TX)) & 1 != 0 {
                return Err(Fault::Bus);
            }
            self.start(bytes);
            return Ok(false);
        }
        let rx_enabled = DMA.read(RX) & 1 != 0;
        let tx_enabled = DMA.read(TX) & 1 != 0;
        if !flash_dma_done(DMA.read(0) >> 22, DMA.read(4), rx_enabled, tx_enabled)
            .ok_or(Fault::Bus)?
            || SPI.read(8) & 0x82 != 2
        {
            return Ok(false);
        }
        if DMA.read(RX + 4) != 0 || DMA.read(TX + 4) != 0 || self.pending != bytes.len() {
            return Err(Fault::Bus);
        }
        SPI.write(4, 0);
        if last {
            level(self.cs, true);
        }
        cortex_m::asm::dmb();
        // SAFETY: DMA stopped, matching length and separate destination.
        unsafe {
            core::ptr::copy_nonoverlapping(
                core::ptr::addr_of!(RECEIVE).cast::<u8>(),
                bytes.as_mut_ptr(),
                bytes.len(),
            )
        }
        self.pending = 0;
        Ok(true)
    }

    fn abort(&mut self) {
        level(self.cs, true);
        SPI.write(4, 0);
        DMA.field(TX, 1, 0);
        DMA.field(RX, 1, 0);
        self.pending = 0;
    }
}
