use crate::{
    crc, Record, BLOCK_BYTES, HEADER_BYTES, MAGIC, RECORDS_PER_BLOCK, RECORD_BYTES, VERSION,
};

/// Fills `N` blocks in turn. `push` never waits: with every block full it drops the record.
pub struct Writer<const N: usize> {
    blocks: [[u8; BLOCK_BYTES]; N],
    filling: usize,
    full: usize,
    records: usize,
    crc: u32,
    flight: u16,
    number: u32,
    dropped: u16,
    reserved: usize,
    fast_queued: usize,
}

impl<const N: usize> Writer<N> {
    pub fn new(flight: u16) -> Self {
        const { assert!(N > 0) }
        Self {
            blocks: [[0; BLOCK_BYTES]; N],
            filling: 0,
            full: 0,
            records: 0,
            crc: crc::START,
            flight,
            number: 0,
            dropped: 0,
            reserved: 0,
            fast_queued: 0,
        }
    }

    /// Records lost since the start, 65535 at most.
    pub fn dropped(&self) -> u16 {
        self.dropped
    }

    /// Stores one record, or counts it as dropped and returns false.
    pub fn push(&mut self, record: &Record) -> bool {
        if self.full == N || self.full - self.fast_queued == N - self.reserved {
            self.dropped = self.dropped.saturating_add(1);
            return false;
        }
        let mut bytes = record.encode();
        bytes[38..].copy_from_slice(&self.dropped.to_le_bytes());
        let start = HEADER_BYTES + self.records * RECORD_BYTES;
        self.blocks[self.filling][start..start + RECORD_BYTES].copy_from_slice(&bytes);
        // One record at a time, so that no tick pays for a whole block.
        self.crc = crc::update(self.crc, &bytes);
        self.records += 1;
        if self.records == RECORDS_PER_BLOCK {
            self.seal();
        }
        true
    }

    /// Closes a partly filled block, at the end of a flight.
    pub fn flush(&mut self) {
        if self.records > 0 {
            let rest = &mut self.blocks[self.filling][HEADER_BYTES + self.records * RECORD_BYTES..];
            rest.fill(0);
            self.crc = crc::update(self.crc, rest);
            self.seal();
        }
    }

    /// Oldest full block. It stays valid until `release`.
    pub fn ready(&self) -> Option<&[u8; BLOCK_BYTES]> {
        (self.full > 0).then(|| &self.blocks[(self.filling + N - self.full) % N])
    }

    /// Gives the oldest full block back, once it is stored.
    pub fn release(&mut self) {
        if self.ready().is_some_and(|b| b[4] == 2) {
            self.fast_queued -= 1;
        }
        self.full = self.full.saturating_sub(1);
    }

    fn seal(&mut self) {
        self.finish(VERSION, self.records as u8, self.crc);
        self.crc = crc::START;
        self.records = 0;
    }

    /// Keep slots for vibration pages and the rest for flight records.
    pub fn with_reserved_pages(flight: u16, reserved: usize) -> Self {
        assert!(reserved < N);
        Self {
            reserved,
            ..Self::new(flight)
        }
    }

    pub fn push_fast(&mut self, page: &crate::FastPage) -> bool {
        if page.count != crate::fast::COUNT {
            return false;
        }
        if self.full + usize::from(self.records > 0) >= N
            || (self.reserved > 0 && self.fast_queued == self.reserved)
        {
            self.dropped = self.dropped.saturating_add(1);
            return false;
        }
        // Move the open flight page forward without sealing it or changing its CRC.
        if self.records > 0 {
            let next = (self.filling + 1) % N;
            self.blocks[next] = self.blocks[self.filling];
        }
        self.blocks[self.filling][HEADER_BYTES..].copy_from_slice(&page.body);
        self.finish(2, crate::fast::COUNT, page.crc);
        self.fast_queued += 1;
        true
    }

    fn finish(&mut self, version: u8, count: u8, body_crc: u32) {
        let block = &mut self.blocks[self.filling];
        block[..4].copy_from_slice(&MAGIC);
        block[4] = version;
        block[5] = count;
        block[6..8].copy_from_slice(&self.flight.to_le_bytes());
        block[8..12].copy_from_slice(&self.number.to_le_bytes());
        let crc = !crc::update(body_crc, &block[..12]);
        block[12..16].copy_from_slice(&crc.to_le_bytes());

        self.number = self.number.wrapping_add(1);
        self.full += 1;
        self.filling += 1;
        if self.filling == N {
            self.filling = 0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Block, Event, Reader};

    #[test]
    fn block_number_wraps_without_a_gap() {
        let mut writer = Writer::<3>::new(u16::MAX);
        writer.number = u32::MAX;
        let record = Record::decode(&[0; RECORD_BYTES]);
        let mut data = [0; 2 * BLOCK_BYTES];
        for out in data.chunks_mut(BLOCK_BYTES) {
            writer.push(&record);
            writer.flush();
            out.copy_from_slice(writer.ready().unwrap());
            writer.release();
        }
        let number = |event| match event {
            Some(Event::Block(Block { number, .. })) => Some(number),
            _ => None,
        };
        let mut events = Reader::new(&data);
        assert!(matches!(
            events.next(),
            Some(Event::Gap { expected: 0, .. })
        ));
        assert_eq!(number(events.next()), Some(u32::MAX));
        assert_eq!(number(events.next()), Some(0));
        assert_eq!(events.next(), None);
    }
}
