use crate::{
    crc, Record, BLOCK_BYTES, HEADER_BYTES, MAGIC, RECORDS_PER_BLOCK, RECORD_BYTES, VERSION,
};

/// A block with a good CRC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Block<'a> {
    pub flight: u16,
    pub number: u32,
    records: &'a [u8],
    fast: Option<&'a [u8]>,
}

impl<'a> Block<'a> {
    /// Reads the block at the start of `data`.
    pub fn parse(data: &'a [u8]) -> Option<Self> {
        let block = data.get(..BLOCK_BYTES)?;
        let (header, body) = block.split_at(HEADER_BYTES);
        let count = usize::from(header[5]);
        let fast = header[4] == 2 && header[5] == crate::fast::COUNT;
        if header[..4] != MAGIC
            || !fast && (header[4] != VERSION || !(1..=RECORDS_PER_BLOCK).contains(&count))
            || header[12..]
                != (!crc::update(crc::update(crc::START, body), &header[..12])).to_le_bytes()
        {
            return None;
        }
        Some(Self {
            flight: u16::from_le_bytes([header[6], header[7]]),
            number: u32::from_le_bytes([header[8], header[9], header[10], header[11]]),
            records: if fast {
                &[]
            } else {
                &body[..count * RECORD_BYTES]
            },
            fast: fast.then_some(body),
        })
    }

    pub fn fast(&self) -> Option<crate::Fast> {
        self.fast.map(crate::Fast::decode)
    }

    pub fn records(&self) -> impl Iterator<Item = Record> + 'a {
        self.records.as_chunks().0.iter().map(Record::decode)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event<'a> {
    Block(Block<'a>),
    /// Comes just before block `found` when its number is not the next one.
    Gap {
        flight: u16,
        expected: u32,
        found: u32,
    },
    /// Bytes without any good block: damaged, cut or never written.
    Skipped {
        offset: usize,
        bytes: usize,
    },
}

pub struct Reader<'a> {
    data: &'a [u8],
    at: usize,
    last: Option<(u16, u32)>,
    held: Option<Block<'a>>,
}

impl<'a> Reader<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            at: 0,
            last: None,
            held: None,
        }
    }
}

impl<'a> Iterator for Reader<'a> {
    type Item = Event<'a>;

    fn next(&mut self) -> Option<Event<'a>> {
        if let Some(block) = self.held.take() {
            return Some(Event::Block(block));
        }
        let offset = self.at;
        // Byte by byte, because a cut can shift the blocks that follow.
        while self.at < self.data.len() {
            let Some(block) = Block::parse(&self.data[self.at..]) else {
                self.at += 1;
                continue;
            };
            if self.at > offset {
                break;
            }
            self.at += BLOCK_BYTES;
            let expected = match self.last {
                Some((flight, number)) if flight == block.flight => number.wrapping_add(1),
                _ => 0,
            };
            self.last = Some((block.flight, block.number));
            if block.number == expected {
                return Some(Event::Block(block));
            }
            self.held = Some(block);
            return Some(Event::Gap {
                flight: block.flight,
                expected,
                found: block.number,
            });
        }
        (self.at > offset).then_some(Event::Skipped {
            offset,
            bytes: self.at - offset,
        })
    }
}
