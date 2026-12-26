//! Reads an STM32F103 through its ROM bootloader (ST AN3155 Rev 22, AN2606 Rev 71 section 21).
//! Any fault stops the work. The tool never guesses where the bootloader is after a lost byte.
use crate::{
    frame::{Frame, Place, BLOCK},
    quiet, stop, Error, Link,
};
use std::time::Duration;

const ACK: u8 = 0x79;
const NACK: u8 = 0x1F;
const WAIT: Duration = Duration::from_secs(1);

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Chip {
    pub id: u16,
    /// 0x22 means 2.2.
    pub bootloader: u8,
    pub kbytes: u16,
    pub options: [u8; 16],
}

impl Chip {
    /// RM0008 Rev 21, section 31.6.1.
    pub fn name(&self) -> &'static str {
        match self.id {
            0x412 => "STM32F10x low-density",
            0x410 => "STM32F10x medium-density",
            _ => "STM32F10x high-density",
        }
    }
    pub fn bytes(&self) -> usize {
        usize::from(self.kbytes) * 1024
    }
}

pub fn start(link: &mut dyn Link) -> Result<(), Error> {
    quiet(link)?;
    // Already awake after an earlier run: the first byte waits for its pair, the second gives a NACK.
    for _ in 0..2 {
        link.send(&Frame::wake())?;
        match link.byte(WAIT) {
            Ok(ACK | NACK) => return Ok(()),
            Ok(other) => return Err(Error::Unexpected("wake up", other)),
            Err(Error::Silent) => {}
            Err(e) => return Err(e),
        }
    }
    stop("No answer from the ROM bootloader. The board is probably in normal mode: unplug it and do the BOOT step again.")
}

pub fn ack(link: &mut dyn Link, step: &'static str) -> Result<(), Error> {
    match link.byte(WAIT)? {
        ACK => Ok(()),
        NACK => Err(Error::Refused(step)),
        other => Err(Error::Unexpected(step, other)),
    }
}

fn take(link: &mut dyn Link, n: usize) -> Result<Vec<u8>, Error> {
    (0..n).map(|_| link.byte(WAIT)).collect()
}

pub fn read(link: &mut dyn Link, place: Place) -> Result<Vec<u8>, Error> {
    link.send(&Frame::read_memory())?;
    ack(link, "read")?;
    link.send(&Frame::address(place))?;
    ack(link, "address")?;
    link.send(&Frame::length(place))?;
    ack(link, "length")?;
    take(link, place.len())
}

pub fn identify(link: &mut dyn Link) -> Result<Chip, Error> {
    identify_with_commands(link).map(|(chip, _)| chip)
}

pub fn identify_with_commands(link: &mut dyn Link) -> Result<(Chip, Vec<u8>), Error> {
    link.send(&Frame::get())?;
    ack(link, "command list")?;
    let n = link.byte(WAIT)?;
    if n > 31 {
        return Err(Error::Unexpected("command list", n));
    }
    let list = take(link, usize::from(n) + 1)?;
    ack(link, "command list")?;
    if ![0x00, 0x01, 0x02, 0x11]
        .iter()
        .all(|c| list[1..].contains(c))
    {
        return stop(
            "This bootloader does not offer the four read commands. Unknown board, stopping.",
        );
    }

    link.send(&Frame::version())?;
    ack(link, "version")?;
    let version = take(link, 3)?;
    ack(link, "version")?;
    if version[0] != list[0] {
        return stop("The bootloader gave two different versions. Bad connection, start again.");
    }

    link.send(&Frame::id())?;
    ack(link, "chip")?;
    let n = link.byte(WAIT)?;
    if n != 1 {
        return Err(Error::Unexpected("chip", n));
    }
    let id = take(link, 2)?;
    ack(link, "chip")?;
    let id = u16::from_be_bytes([id[0], id[1]]);
    let sizes = match id {
        0x412 => 16..=32,
        0x410 => 64..=128,
        0x414 => 256..=512,
        _ => {
            return stop(format!(
                "Chip 0x{id:03X} is not an STM32F103 that this tool knows. Stopping."
            ))
        }
    };

    // AN3155 section 3.4: with the protection on, the read command itself is refused.
    let options = match read(link, Place::Options) {
        Err(Error::Refused("read")) => return Err(Error::Protected),
        other => other?,
    };
    // PM0075 Rev 2, table 6.
    if options[..2] != [0xA5, 0x5A] {
        return Err(Error::Protected);
    }
    let size = read(link, Place::FlashSize)?;
    let kbytes = u16::from_le_bytes([size[0], size[1]]);
    if !sizes.contains(&kbytes) {
        return stop(format!(
            "The chip gives a flash size of {kbytes} KB, impossible for this model. Stopping."
        ));
    }
    let options = options.try_into().expect("16 bytes");
    Ok((
        Chip {
            id,
            bootloader: list[0],
            kbytes,
            options,
        },
        list[1..].to_vec(),
    ))
}

/// Reads the whole flash twice, and the identity before and after. All must agree.
pub fn copy(
    link: &mut dyn Link,
    progress: &mut dyn FnMut(usize),
) -> Result<(Chip, Vec<u8>), Error> {
    let chip = identify(link)?;
    let blocks = chip.bytes() / BLOCK;
    let mut passes = [Vec::new(), Vec::new()];
    for (pass, data) in passes.iter_mut().enumerate() {
        for block in 0..blocks {
            data.extend(read(link, Place::Flash(block as u16))?);
            progress((pass * blocks + block + 1) * 100 / (2 * blocks));
        }
    }
    if identify(link)? != chip {
        return stop("The chip gave two different identities. Bad connection, start again.");
    }
    let [first, second] = passes;
    if first != second {
        return stop("The two copies are different. Bad connection, nothing is kept. Try another cable or USB port.");
    }
    Ok((chip, first))
}

/// A real firmware starts with its stack in RAM and its first instruction in flash (RM0008 section 3.4).
pub fn looks_like_firmware(data: &[u8]) -> bool {
    let word = |at: usize| {
        data.get(at..at + 4)
            .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    };
    let (Some(stack), Some(entry)) = (word(0), word(4)) else {
        return false;
    };
    (0x2000_0001..=0x2001_0000).contains(&stack)
        && entry & 1 == 1
        && entry > crate::frame::FLASH
        && ((entry - crate::frame::FLASH) as usize) < data.len()
}
