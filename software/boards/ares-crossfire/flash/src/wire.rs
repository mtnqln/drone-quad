use backup::{
    frame::{Frame, Place, BLOCK},
    rom,
    serial::{Mode, SerialPort},
    stop, Error, Link,
};
use std::{
    fs::{File, OpenOptions},
    io::Write,
    os::unix::fs::FileTypeExt,
    time::Duration,
};

pub const PAGE: usize = 1024;
pub const SIZE: usize = 128 * PAGE;

pub trait Cable: Link {
    fn transmit(&mut self, data: &[u8]) -> Result<(), Error>;
}

pub struct Port {
    reader: SerialPort,
    sender: File,
}

impl Port {
    pub fn open(path: &str) -> Result<Self, Error> {
        let problem = |e| {
            Error::Stop(format!(
                "Cannot use {path} ({e}). Check the USB port and permissions."
            ))
        };
        let sender = OpenOptions::new()
            .read(true)
            .write(true)
            .open(path)
            .map_err(problem)?;
        if !sender
            .metadata()
            .map_err(problem)?
            .file_type()
            .is_char_device()
        {
            return stop("This is not a serial port. Check the USB device name.");
        }
        sender.try_lock().map_err(|_| {
            Error::Stop("Cannot lock the port. Close other programs and try again.".into())
        })?;
        let reader = SerialPort::from_file(sender.try_clone().map_err(problem)?, path, Mode::Rom)?;
        Ok(Self { reader, sender })
    }
}
impl Link for Port {
    fn send(&mut self, frame: &Frame) -> Result<(), Error> {
        self.reader.send(frame)
    }
    fn byte(&mut self, wait: Duration) -> Result<u8, Error> {
        self.reader.byte(wait)
    }
}
impl Cable for Port {
    fn transmit(&mut self, data: &[u8]) -> Result<(), Error> {
        self.sender.write_all(data).map_err(|_| Error::Unplugged)
    }
}

#[derive(PartialEq)]
pub struct Identity {
    chip: rom::Chip,
    pub uid: Vec<u8>,
}
impl Identity {
    pub fn record(&self, original: &[u8]) -> Vec<u8> {
        [
            b"Crossfire recovery v1\n".as_slice(),
            &self.uid,
            &self.chip.options,
            original,
        ]
        .concat()
    }
}

pub fn identify(cable: &mut dyn Cable) -> Result<Identity, Error> {
    let (chip, list) = rom::identify_with_commands(cable)?;
    if chip.id != 0x410 || chip.bytes() != SIZE || !matches!(chip.bootloader, 0x21 | 0x22) {
        return stop(
            "Expected a 128 KiB chip with ID 0x410 and bootloader 2.1 or 2.2. Check the board.",
        );
    }
    if !list.contains(&0x31) || !list.contains(&0x43) {
        return stop("This bootloader lacks write or single page erase. Stop and check the board.");
    }
    // PM0075 sections 2.4.2 and 2.5. Erased pairs may still be FF FF.
    if chip.options[8..]
        .as_chunks::<2>()
        .0
        .iter()
        .any(|p| !matches!(p, [255, 0] | [255, 255]))
    {
        return stop("Flash may be write protected. Stop. Never remove protection.");
    }
    let uid = rom::read(cable, Place::UniqueId)?;
    if uid == [0; 12] || uid == [255; 12] {
        return stop("The chip gave no usable serial number. Stop and check the board.");
    }
    Ok(Identity { chip, uid })
}

pub fn read_all(cable: &mut dyn Cable) -> Result<Vec<u8>, Error> {
    let mut bytes = Vec::with_capacity(SIZE);
    for block in 0..SIZE / BLOCK {
        bytes.extend(rom::read(cable, Place::Flash(block as u16))?);
    }
    Ok(bytes)
}

fn send(cable: &mut dyn Cable, data: &[u8], step: &'static str) -> Result<(), Error> {
    cable.transmit(data)?;
    rom::ack(cable, step)
}

// AN3155 sections 3.6 and 3.7. FF 00 after the erase command erases the whole flash, and FF is what a
// spike on the wire looks like. So the count is never 0: it is 2, for three pages, and names the same page
// three times. Two times would let a doubled count erase page 1.
fn erase(cable: &mut dyn Cable, page: usize) -> Result<(), Error> {
    let page = page as u8;
    send(cable, &[0x43, 0xbc], "ask to erase a page")?;
    let done = send(cable, &[2, page, page, page, 2 ^ page], "erase one page");
    if done == Err(Error::Silent) {
        // A lost byte: the board waits for more pages, and the 7F of the next start could complete the list.
        // One number over 127 in it, and the sum is wrong whatever the number of 7F.
        cable.transmit(&[!page])?;
    }
    done
}

pub fn program(cable: &mut dyn Cable, target: &[u8], pages: &[usize]) -> Result<(), Error> {
    for &page in pages {
        assert!(page < SIZE / PAGE);
        erase(cable, page)?;
        let first = page * (PAGE / BLOCK);
        for block in first..first + PAGE / BLOCK {
            if rom::read(cable, Place::Flash(block as u16))? != [255; BLOCK] {
                return stop(format!(
                    "Page {page} did not erase. Stop and check write protection."
                ));
            }
        }
    }
    // If the vectors change, erase them first and write them last.
    for &page in pages.iter().rev() {
        let first = page * (PAGE / BLOCK);
        for block in (first..first + PAGE / BLOCK).rev() {
            let place = Place::Flash(block as u16);
            let bytes = &target[block * BLOCK..(block + 1) * BLOCK];
            if bytes != [255; BLOCK] {
                send(cable, &[0x31, 0xce], "ask to write")?;
                cable.send(&Frame::address(place))?;
                rom::ack(cable, "write address")?;
                let mut packet = [255; BLOCK + 2];
                packet[1..=BLOCK].copy_from_slice(bytes);
                packet[BLOCK + 1] = bytes.iter().fold(255, |x, b| x ^ b);
                send(cable, &packet, "write 256 bytes")?;
            }
            if rom::read(cable, place)? != bytes {
                return stop(format!(
                    "Page {page} did not read back correctly. Leave the board in BOOT mode."
                ));
            }
        }
    }
    Ok(())
}
