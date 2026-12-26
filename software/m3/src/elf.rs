//! The part of a 32-bit little-endian ELF that the interpreter needs.
#[derive(Clone)]
pub struct Segment {
    pub base: u32,
    pub data: Vec<u8>,
    pub writable: bool,
}
#[derive(Clone)]
pub struct Function {
    pub name: String,
    pub start: u32,
    pub size: u32,
}
pub struct Elf {
    pub segments: Vec<Segment>,
    /// Sorted by address.
    pub functions: Vec<Function>,
}

fn u16_at(b: &[u8], at: usize) -> Option<usize> {
    Some(u16::from_le_bytes(b.get(at..at.checked_add(2)?)?.try_into().ok()?) as usize)
}
fn u32_at(b: &[u8], at: usize) -> Option<usize> {
    Some(u32::from_le_bytes(b.get(at..at.checked_add(4)?)?.try_into().ok()?) as usize)
}
fn slice(b: &[u8], at: usize, size: usize) -> Option<&[u8]> {
    b.get(at..at.checked_add(size)?)
}

pub fn parse(b: &[u8]) -> Result<Elf, String> {
    // Class 32 bits, little endian, executable, machine 40 = Arm.
    if b.get(..6) != Some(b"\x7fELF\x01\x01")
        || u16_at(b, 16) != Some(2)
        || u16_at(b, 18) != Some(40)
    {
        return Err("not a linked 32-bit Arm ELF program".into());
    }
    read(b).ok_or_else(|| "damaged ELF file".into())
}

/// What a tool writes in the flash: each load address with its bytes. The data of the program are
/// here at their place in the flash, not in the RAM.
pub fn flash(b: &[u8]) -> Option<Vec<(u32, Vec<u8>)>> {
    let (table, size, count) = (u32_at(b, 28)?, u16_at(b, 42)?, u16_at(b, 44)?);
    let parts = (0..count).map(|i| table + i * size).map(|p| {
        let data = slice(b, u32_at(b, p + 4)?, u32_at(b, p + 16)?)?;
        Some((u32_at(b, p)?, u32_at(b, p + 12)? as u32, data.to_vec()))
    });
    let parts: Option<Vec<_>> = parts.collect();
    let load = parts?
        .into_iter()
        .filter(|(kind, _, data)| *kind == 1 && !data.is_empty());
    Some(load.map(|(_, at, data)| (at, data)).collect())
}

fn read(b: &[u8]) -> Option<Elf> {
    let mut segments = vec![];
    let (table, size, count) = (u32_at(b, 28)?, u16_at(b, 42)?, u16_at(b, 44)?);
    for p in (0..count).map(|i| table + i * size) {
        let memory = u32_at(b, p + 20)?;
        if u32_at(b, p)? != 1 || memory == 0 {
            continue;
        }
        let mut data = slice(b, u32_at(b, p + 4)?, u32_at(b, p + 16)?)?.to_vec();
        if memory < data.len() || memory > 1 << 24 {
            return None;
        }
        data.resize(memory, 0);
        segments.push(Segment {
            base: u32_at(b, p + 8)? as u32,
            data,
            writable: u32_at(b, p + 24)? & 2 != 0,
        });
    }
    let mut functions = vec![];
    let (table, size, count) = (u32_at(b, 32)?, u16_at(b, 46)?, u16_at(b, 48)?);
    for s in (0..count).map(|i| table + i * size) {
        if u32_at(b, s + 4)? != 2 {
            continue;
        }
        let symbols = slice(b, u32_at(b, s + 16)?, u32_at(b, s + 20)?)?;
        let names = table + u32_at(b, s + 24)? * size;
        let names = slice(b, u32_at(b, names + 16)?, u32_at(b, names + 20)?)?;
        for symbol in symbols.as_chunks::<16>().0 {
            if symbol[12] & 15 != 2 || u16_at(symbol, 14)? == 0 {
                continue;
            }
            let name = names.get(u32_at(symbol, 0)?..)?;
            let end = name.iter().position(|&c| c == 0)?;
            functions.push(Function {
                name: String::from_utf8_lossy(&name[..end]).into(),
                start: u32_at(symbol, 4)? as u32 & !1,
                size: u32_at(symbol, 8)? as u32,
            });
        }
    }
    functions.sort_by_key(|f| f.start);
    Some(Elf {
        segments,
        functions,
    })
}
