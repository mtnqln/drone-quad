//! The bytes that may be written on the board, from the ELF file. Refuses everything but the image
//! without motors. `./software/drone crossfire` uses it.
use crate::{FLASH, RAM, RAM_SIZE};
use m3::elf;

/// The budget of the build, see `memory.x`.
const LIMIT: usize = 64 << 10;
/// What the flash tool looks for, see `report.rs` of the board.
const MARK: &[u8] = b"DRONEQUAD:";
const QUIET: &[u8] = b"DRONEQUAD:ares-crossfire:no-motors\0";
/// Part of the name of the function that sends the pulses.
const SEND: &[u8] = b"6motors4send";

fn count(data: &[u8], what: &[u8]) -> usize {
    data.windows(what.len()).filter(|w| *w == what).count()
}

/// Exactly what `Board::new` puts in its flash, up to the last byte of the program.
pub fn raw(file: &[u8]) -> Result<Vec<u8>, String> {
    let parsed = elf::parse(file)?;
    let mut raw = vec![];
    for (at, data) in elf::flash(file).ok_or("damaged ELF file")? {
        let start = at
            .checked_sub(FLASH)
            .ok_or("load address outside the flash")? as usize;
        let end = start + data.len();
        if end > LIMIT {
            return Err(format!("{end} bytes, more than {LIMIT}"));
        }
        raw.resize(raw.len().max(end), 0xff);
        raw[start..end].copy_from_slice(&data);
    }
    if raw.len() < 8 {
        return Err("no vector table".into());
    }
    let word = |i: usize| u32::from_le_bytes([0, 1, 2, 3].map(|j| raw[i + j]));
    let (stack, reset) = (word(0), word(4));
    let inside = |f: &elf::Function| (f.start..f.start + f.size.max(1)).contains(&(reset & !1));
    if stack != RAM + RAM_SIZE as u32 || reset & 1 == 0 || !parsed.functions.iter().any(inside) {
        return Err(format!("wrong vector table: {stack:#x} {reset:#x}"));
    }
    if let Some(f) = parsed.functions.iter().find(|f| f.start >= RAM) {
        // Arm erratum 602117 of the Cortex-M3 (LDRD) needs code in the RAM.
        return Err(format!("{} runs from the RAM", f.name));
    }
    if count(file, SEND) != 0 {
        return Err("this image has the code of the motors".into());
    }
    if count(&raw, MARK) != 1 || count(&raw, QUIET) != 1 {
        return Err("not the image without motors: wrong marker".into());
    }
    Ok(raw)
}
