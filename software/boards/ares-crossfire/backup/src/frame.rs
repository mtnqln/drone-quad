//! Every message that this tool can send. A `Frame` cannot be built from free bytes outside this file.
//! ROM bootloader: ST AN3155 Rev 22, sections 3.1 to 3.4. Settings: MSP version 1.

/// Smallest and largest read. The length is sent as `N, !N`, which looks like a command:
/// 68 bytes would be `43 BC`, the erase command. So only the lengths 256, 16, 12 and 2 exist.
pub const BLOCK: usize = 256;
pub const FLASH: u32 = 0x0800_0000;
/// 512 Kbytes, the largest STM32F103 accepted here.
pub const MAX_BLOCKS: u16 = 2048;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Frame(Vec<u8>);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Place {
    /// Block number, 256 bytes each.
    Flash(u16),
    /// RM0008 Rev 21, section 30.1.1: size in Kbytes.
    FlashSize,
    /// RM0008 section 30.2.
    UniqueId,
    /// PM0075 Rev 2, table 8: read protection is in the first two bytes.
    Options,
}

impl Place {
    pub fn len(self) -> usize {
        match self {
            Self::Flash(_) => BLOCK,
            Self::FlashSize => 2,
            Self::UniqueId => 12,
            Self::Options => 16,
        }
    }

    pub fn is_empty(self) -> bool {
        false
    }

    fn address(self) -> u32 {
        match self {
            Self::Flash(block) => {
                assert!(block < MAX_BLOCKS, "outside the flash");
                FLASH + u32::from(block) * BLOCK as u32
            }
            Self::FlashSize => 0x1FFF_F7E0,
            Self::UniqueId => 0x1FFF_F7E8,
            Self::Options => 0x1FFF_F800,
        }
    }
}

/// An MSP request that only reads. The list below is closed.
#[derive(Debug, PartialEq, Eq)]
pub struct Read {
    number: u8,
    name: &'static str,
}

impl Read {
    pub fn number(&self) -> u8 {
        self.number
    }
    pub fn name(&self) -> &'static str {
        self.name
    }
}

const fn read(number: u8, name: &'static str) -> Read {
    Read { number, name }
}

pub const FIRMWARE: Read = read(2, "firmware");
pub const VERSION: Read = read(3, "version");

/// Numbers checked in Cleanflight 1.14.1 (src/main/msp/msp_protocol.h, facts only).
/// 82 (transponder) is left out on purpose: it is the letter `R`, and Cleanflight restarts into the
/// bootloader when it sees `R` alone, for example after a lost byte (src/main/fc/fc_serial.c).
pub const READS: [Read; 38] = [
    read(1, "api"),
    FIRMWARE,
    VERSION,
    read(4, "board"),
    read(5, "build"),
    read(100, "ident"),
    read(101, "status"),
    read(32, "battery"),
    read(34, "mode_ranges"),
    read(36, "features"),
    read(38, "board_alignment"),
    read(40, "current_meter"),
    read(42, "mixer"),
    read(44, "receiver"),
    read(46, "led_colors"),
    read(48, "led_strip"),
    read(50, "rssi"),
    read(52, "adjustment_ranges"),
    read(54, "serial_ports"),
    read(56, "voltage_meter"),
    read(59, "pid_controller"),
    read(61, "arming"),
    read(64, "channel_map"),
    read(75, "failsafe"),
    read(77, "failsafe_channels"),
    read(80, "blackbox"),
    read(111, "rates"),
    read(112, "pid"),
    read(114, "misc"),
    read(116, "mode_names"),
    read(117, "pid_names"),
    read(119, "mode_ids"),
    read(120, "servos"),
    read(124, "reversible_motors"),
    read(125, "stick_deadband"),
    read(126, "sensor_alignment"),
    read(240, "level_trim"),
    read(241, "servo_mixer"),
];

impl Frame {
    /// AN3155 section 1: the bootloader measures the speed on this byte.
    pub fn wake() -> Self {
        Self(vec![0x7F])
    }
    pub fn get() -> Self {
        Self(vec![0x00, 0xFF])
    }
    pub fn version() -> Self {
        Self(vec![0x01, 0xFE])
    }
    pub fn id() -> Self {
        Self(vec![0x02, 0xFD])
    }
    pub fn read_memory() -> Self {
        Self(vec![0x11, 0xEE])
    }
    pub fn address(place: Place) -> Self {
        let mut bytes = place.address().to_be_bytes().to_vec();
        bytes.push(bytes.iter().fold(0, |x, b| x ^ b));
        Self(bytes)
    }
    pub fn length(place: Place) -> Self {
        let n = (place.len() - 1) as u8;
        Self(vec![n, !n])
    }
    pub fn msp(read: &Read) -> Self {
        Self(vec![b'$', b'M', b'<', 0, read.number, read.number])
    }
    pub fn bytes(&self) -> &[u8] {
        &self.0
    }
}
