//! Text commands: bytes in, one answer per line. Driven over USB by `serial`.
use crate::setup::{self, Refusal, Setup};
use core::fmt::{self, Write};
use drivers::arming::State;
use settings::{Flash, Settings};

/// Longest line. Choice: enough to swap several channels.
pub const LINE: usize = 128;
/// Longest answer: a test checks that `list` fits.
pub const ANSWER: usize = 1024;
/// Sent after the answer to a save.
pub const RESTART: &str =
    "The board restarts with the settings found in the memory. Type list to check them.\n";

struct Answer {
    bytes: [u8; ANSWER],
    len: usize,
}

impl Answer {
    fn text(&self) -> &str {
        core::str::from_utf8(&self.bytes[..self.len]).unwrap_or("Error: bad answer.\n")
    }
}

/// Whole pieces only, so the text stays valid.
impl Write for Answer {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let end = self.len + s.len();
        self.bytes
            .get_mut(self.len..end)
            .ok_or(fmt::Error)?
            .copy_from_slice(s.as_bytes());
        self.len = end;
        Ok(())
    }
}

pub struct Console {
    settings: Settings,
    line: [u8; LINE],
    len: usize,
    too_long: bool,
    /// Text received while armed is dropped, up to the end of its line.
    skip: bool,
    armed: bool,
    answer: Answer,
}

impl Console {
    pub fn load(flash: &mut impl Flash) -> Self {
        Self {
            settings: Settings::load(flash),
            line: [0; LINE],
            len: 0,
            too_long: false,
            skip: false,
            armed: false,
            answer: Answer {
                bytes: [0; ANSWER],
                len: 0,
            },
        }
    }

    pub fn setup(&self) -> Option<Setup> {
        Setup::new(&self.settings)
    }

    pub fn arming(&self) -> Result<(), Refusal> {
        setup::arming(&self.settings)
    }

    /// Drops an unfinished line, e.g. when the USB port closes.
    pub fn clear_line(&mut self) {
        self.len = 0;
        self.too_long = false;
        self.skip = false;
    }

    /// Runs one complete line. `save` erases a sector: see `sectors`.
    pub fn line(&mut self, line: &[u8], armed: bool, flash: &mut impl Flash) -> &str {
        let state = if armed { State::Armed } else { State::Disarmed };
        let directions = |s: &Settings| s.values().motors_reversed();
        // Work on a copy: a change that this firmware cannot apply is refused.
        let mut next = self.settings.clone();
        self.answer.len = 0;
        let mut result = next.run(line, state, flash, &mut self.answer);
        if self
            .answer
            .text()
            .starts_with("Error: The memory did not save")
        {
            self.answer.len = 0;
            result = writeln!(
                self.answer,
                "Error: The memory did not save the settings. Unsaved changes are lost. After restart, check list, redo changes, confirm and save. If it fails again, do not fly."
            );
        } else if directions(&next).contains(&true)
            && directions(&next) != directions(&self.settings)
        {
            self.answer.len = 0;
            result = writeln!(
                self.answer,
                "Error: {} Nothing changed.",
                Refusal::Directions
            );
        } else {
            self.settings = next;
            if self.arming() == Err(Refusal::Directions) {
                result = result
                    .and_then(|()| writeln!(self.answer, "No arming: {}", Refusal::Directions));
            }
        }
        if result.is_err() {
            return "Error: the answer is too long.\n";
        }
        self.answer.text()
    }

    /// Call once per loop, after the motors. Reads at most 64 bytes and runs at most one line.
    /// While armed it reads nothing: a command must not cost time in flight, or wait and run later.
    pub fn poll(
        &mut self,
        armed: bool,
        mut next: impl FnMut() -> Option<u8>,
        flash: &mut impl Flash,
    ) -> Option<&str> {
        if armed {
            self.armed = true;
            return None;
        }
        for _ in 0..64 {
            let Some(byte) = next() else {
                // Everything typed while armed was read.
                if core::mem::take(&mut self.armed) {
                    self.skip |= self.len > 0 || self.too_long;
                    self.len = 0;
                    self.too_long = false;
                }
                return None;
            };
            if !matches!(byte, b'\r' | b'\n') {
                match self.line.get_mut(self.len) {
                    Some(place) => {
                        *place = byte;
                        self.len += 1;
                    }
                    None => self.too_long = true,
                }
                continue;
            }
            let len = core::mem::take(&mut self.len);
            let too_long = core::mem::take(&mut self.too_long);
            if core::mem::take(&mut self.skip) || self.armed || len == 0 {
                continue;
            }
            if too_long {
                return Some("Error: this line is too long. Nothing changed.\n");
            }
            let line = self.line;
            return Some(self.line(&line[..len], false, flash));
        }
        None
    }
}
