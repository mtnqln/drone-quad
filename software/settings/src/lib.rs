#![no_std]
#![forbid(unsafe_code)]
//! The few settings that a user can change, their storage and their text commands.
//! No allocation. The board code gives the memory and the lines of text.
//!
//! PID gains, filters, dead band and switch level are fixed in the code on purpose: a wrong
//! value can make the drone unstable, and a beginner cannot judge it.
mod console;
mod store;
mod table;
mod values;

pub use console::{Reply, Settings, Start};
pub use store::{Flash, RECORD, VERSION};
pub use table::{Board, Kind, Setting, Shown, COUNT, TABLE};
pub use values::{Error, Values};
