//! Flight log: fixed-size records in 256-byte blocks. The README describes every byte.
#![no_std]
#![forbid(unsafe_code)]
mod crc;
mod fast;
pub use fast::{Fast, FastPage};
mod reader;
mod record;
mod writer;

pub use reader::{Block, Event, Reader};
pub use record::Record;
pub use writer::Writer;

pub const BLOCK_BYTES: usize = 256;
pub const HEADER_BYTES: usize = 16;
pub const RECORD_BYTES: usize = 40;
pub const RECORDS_PER_BLOCK: usize = (BLOCK_BYTES - HEADER_BYTES) / RECORD_BYTES;
pub const MAGIC: [u8; 4] = *b"FLOG";
pub const VERSION: u8 = 1;
