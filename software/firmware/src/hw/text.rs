//! USB OTG FS serial port (CDC-ACM) on PA11/PA12.
//! Register bases, offsets and bits match RM0090 and `stm32f4` 0.16.0. Not verified on a board.
//!
//! Motor pins stay free of USB:
//! - PA8 (M1, OTG_FS_SOF): never set to AF10; OTG_FS_GCCFG (0x5000_0038) bit 20 SOFOUTEN = 0.
//! - PA9 (M2, OTG_FS_VBUS): never touched; OTG_FS_GCCFG bit 21 NOVBUSSENS = 1,
//!   bit 18 VBUSASEN = 0, bit 19 VBUSBSEN = 0 (cleared after `synopsys-usb-otg` init).
//! - PA10 (M3, OTG_FS_ID): never set to AF10; OTG_FS_GUSBCFG (0x5000_000c) bit 30 FDMOD = 1,
//!   bit 29 FHMOD = 0, bit 9 HNPCAP = 0, bit 8 SRPCAP = 0.
//!
//! Only PA11 (DM) and PA12 (DP) are set to AF10.
use super::*;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicBool, Ordering};
use firmware::serial::{device_mode_forced, motor_pins_free, LinkState, Port, PACKET};
use synopsys_usb_otg::{UsbBus, UsbPeripheral};
use usb_device::{
    bus::UsbBusAllocator,
    class::UsbClass,
    device::{StringDescriptors, UsbDevice, UsbDeviceBuilder, UsbDeviceState, UsbRev, UsbVidPid},
};
use usbd_serial::{SerialPort, USB_CLASS_CDC};

const OTG_GLOBAL: Block = Block(chip::OTG_FS_GLOBAL::ptr().cast());
const OTG_DEVICE: Block = Block(chip::OTG_FS_DEVICE::ptr().cast());
/// OTG_FS_GUSBCFG (offset 0x0c): bit 8 SRPCAP, bit 9 HNPCAP, bit 29 FHMOD, bit 30 FDMOD.
const GUSBCFG: usize = 0x0c;
/// OTG_FS_GCCFG (offset 0x38): bit 16 PWRDWN, bit 18 VBUSASEN, bit 19 VBUSBSEN,
/// bit 20 SOFOUTEN, bit 21 NOVBUSSENS.
const GCCFG: usize = 0x38;
/// OTG_FS_DCTL (offset 0x04): bit 1 SDIS (soft disconnect).
const DCTL: usize = 0x04;
/// OTG_FS_DIEPCTLx (offset 0x100 + 0x20 * ep): bit 31 EPENA.
const DIEPCTL: usize = 0x100;
const EP_COUNT: usize = 4;

// RX endpoint scratch memory for `synopsys-usb-otg` (EP0 8 B + bulk OUT 64 B = 18 words).
static mut EP_MEMORY: [u32; 64] = [0; 64];
static mut BUS: MaybeUninit<UsbBusAllocator<UsbBus<Otg>>> = MaybeUninit::uninit();
static TAKEN: AtomicBool = AtomicBool::new(false);

struct Otg;

// SAFETY: STM32F405 OTG_FS matches the Synopsys DWC2 FS register layout (RM0090 ch. 34).
// Single-core; `TAKEN` ensures one instance.
unsafe impl UsbPeripheral for Otg {
    const REGISTERS: *const () = chip::OTG_FS_GLOBAL::ptr().cast();
    const HIGH_SPEED: bool = false;
    const FIFO_DEPTH_WORDS: usize = 320;
    const ENDPOINT_COUNT: usize = EP_COUNT;

    fn enable() {
        // RCC_AHB2ENR (0x34) bit 7 OTGFSEN; RCC_AHB2RSTR (0x14) bit 7 OTGFSRST.
        RCC.field(0x34, 0, 1 << 7);
        RCC.read(0x34);
        RCC.field(0x14, 0, 1 << 7);
        RCC.read(0x14);
        RCC.field(0x14, 1 << 7, 0);
        RCC.read(0x14);
    }

    fn ahb_frequency_hz(&self) -> u32 {
        CPU
    }
}

pub struct Usb {
    device: UsbDevice<'static, UsbBus<Otg>>,
    serial: SerialPort<'static, UsbBus<Otg>>,
    link: LinkState,
}

impl Usb {
    pub fn new() -> Option<Self> {
        if TAKEN.swap(true, Ordering::AcqRel) {
            return None;
        }
        for pin in USB_PINS {
            alternate(pin, USB_AF);
        }
        // SAFETY: `TAKEN` guarantees single initialization; `BUS` and `EP_MEMORY` live forever.
        let bus: &'static UsbBusAllocator<UsbBus<Otg>> = unsafe {
            let mem = &mut *core::ptr::addr_of_mut!(EP_MEMORY);
            let slot = &mut *core::ptr::addr_of_mut!(BUS);
            slot.write(UsbBus::new(Otg, mem))
        };
        let serial = SerialPort::new(bus);
        // Development test VID/PID from pid.codes (not registered).
        let device = UsbDeviceBuilder::new(bus, UsbVidPid(0x1209, 0x0001))
            .device_class(USB_CLASS_CDC)
            .usb_rev(UsbRev::Usb200)
            .strings(&[StringDescriptors::default().product(profile::DRONE)])
            .ok()?
            .build();
        // Stay soft-disconnected (DCTL.SDIS = 1) until the disarmed main loop connects.
        OTG_DEVICE.field(DCTL, 0, 1 << 1);
        // Clear VBUSASEN (18), VBUSBSEN (19) and SOFOUTEN (20); keep NOVBUSSENS (21) set.
        OTG_GLOBAL.field(GCCFG, 0xf << 18, 1 << 21);
        // Force device mode (FDMOD 30 = 1) and clear FHMOD (29), HNPCAP (9), SRPCAP (8).
        OTG_GLOBAL.field(GUSBCFG, 1 << 29 | 1 << 9 | 1 << 8, 1 << 30);
        if !motor_pins_free(OTG_GLOBAL.read(GCCFG))
            || !device_mode_forced(OTG_GLOBAL.read(GUSBCFG))
        {
            return None;
        }
        Some(Self {
            device,
            serial,
            link: LinkState::new(),
        })
    }
}

impl Port for Usb {
    fn poll(&mut self) {
        let (skip, reconnect) = self.link.tick_hold();
        if reconnect {
            OTG_DEVICE.field(DCTL, 1 << 1, 0);
        }
        if skip {
            return;
        }
        let _ = self.device.poll(&mut [&mut self.serial]);
        let configured = self.device.state() == UsbDeviceState::Configured;
        if self.link.after_poll(configured, self.serial.dtr()) {
            self.serial.reset();
        }
    }

    fn read(&mut self, bytes: &mut [u8]) -> usize {
        let limit = bytes.len().min(PACKET);
        self.serial.read(&mut bytes[..limit]).unwrap_or_default()
    }

    fn write(&mut self, bytes: &[u8]) -> usize {
        self.serial.write(bytes).unwrap_or_default()
    }

    fn connect(&mut self, on: bool) {
        // OTG_FS_DCTL (0x5000_0804) bit 1 SDIS: 1 = soft disconnect, 0 = connected.
        if on {
            if self.link.connect_now() {
                OTG_DEVICE.field(DCTL, 1 << 1, 0);
            }
        } else {
            OTG_DEVICE.field(DCTL, 1 << 1, 1 << 1);
            self.serial.reset();
            self.link
                .disconnect(self.device.state() == UsbDeviceState::Configured);
        }
    }

    fn ready(&mut self) -> bool {
        self.link.ready(
            self.device.state() == UsbDeviceState::Configured,
            self.serial.dtr(),
        )
    }

    fn idle(&mut self) -> bool {
        self.serial.flush().is_ok()
            && (1..EP_COUNT).all(|ep| OTG_DEVICE.read(DIEPCTL + 0x20 * ep) & (1 << 31) == 0)
    }
}
