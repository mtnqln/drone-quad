//! Read-only backup of a flight board. `frame` lists every byte that can be sent, and nothing there can write.
#![forbid(unsafe_code)]

pub mod files;
pub mod frame;
pub mod msp;
pub mod rom;
pub mod serial;
pub mod sha256;

use frame::Frame;
use std::{fmt, time::Duration};

/// A cable to the board. It only accepts a `Frame`, never free bytes.
pub trait Link {
    fn send(&mut self, frame: &Frame) -> Result<(), Error>;
    /// One byte, or `Error::Silent` after `wait`.
    fn byte(&mut self, wait: Duration) -> Result<u8, Error>;
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    Silent,
    Unplugged,
    Refused(&'static str),
    Unexpected(&'static str, u8),
    Protected,
    Stop(String),
}

pub fn stop<T>(text: impl Into<String>) -> Result<T, Error> {
    Err(Error::Stop(text.into()))
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Silent => write!(f, "The board stopped answering. Unplug it, wait 5 seconds, start again."),
            Self::Unplugged => write!(f, "The connection was lost. Check the USB cable, then start again."),
            Self::Refused(step) => write!(f, "The board refused the step '{step}'. Unplug it, wait 5 seconds, start again."),
            Self::Unexpected(step, byte) => write!(
                f,
                "Strange answer 0x{byte:02X} at the step '{step}'. Unplug the board, wait 5 seconds, then do the BOOT step again."
            ),
            Self::Protected => write!(
                f,
                "The flash is protected against reading, so no copy is possible. STOP HERE. \
                 Removing the protection ERASES the whole flash: the original firmware would be lost."
            ),
            Self::Stop(text) => write!(f, "{text}"),
        }
    }
}

/// Drops old bytes until the line is quiet.
pub fn quiet(link: &mut dyn Link) -> Result<(), Error> {
    for _ in 0..4096 {
        match link.byte(Duration::from_millis(50)) {
            Ok(_) => {}
            Err(Error::Silent) => return Ok(()),
            Err(e) => return Err(e),
        }
    }
    stop("The board never stops talking. Is another program using it? Is it the right port?")
}
