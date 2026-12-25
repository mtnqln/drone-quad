//! Text commands: bytes in, one answer per line. Driven over USB by `serial`.
use crate::{
    board, profile,
    setup::{self, Refusal, Setup},
};
use controle::battery::{BatteryFault, BatteryLevel, BatteryStatus};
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
    vbat_raw: u16,
    battery: BatteryStatus,
    live: crate::live::Live,
    answer: Answer,
}

impl Console {
    pub fn load(flash: &mut impl Flash) -> Self {
        let defaults = settings::Values::defaults_for(board::SETTINGS).unwrap_or_default();
        Self {
            settings: Settings::load_with(flash, defaults),
            line: [0; LINE],
            len: 0,
            too_long: false,
            skip: false,
            armed: false,
            vbat_raw: u16::MAX,
            battery: BatteryStatus::default(),
            live: Default::default(),
            answer: Answer {
                bytes: [0; ANSWER],
                len: 0,
            },
        }
    }

    pub fn set_live(&mut self, live: crate::live::Live) {
        self.live = live;
    }

    pub fn set_battery(&mut self, raw: u16, status: BatteryStatus) {
        self.vbat_raw = raw;
        self.battery = status;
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
        if line.trim_ascii() == b"live" {
            if armed {
                return "";
            }
            let mv = self
                .battery
                .voltage_v
                .or_else(|| board::vbat_volts(self.vbat_raw))
                .map(|v| (v * 1000. + 0.5) as u16);
            let reason = setup::code(self.arming());
            self.answer.len =
                self.live
                    .render(&mut self.answer.bytes, mv, reason, self.battery.arm_refused);
            return self.answer.text();
        }
        if core::str::from_utf8(line).is_ok_and(|s| s.trim() == "battery") {
            self.answer.len = 0;
            return if self.write_battery().is_ok() {
                self.answer.text()
            } else {
                "Error: the answer is too long.\n"
            };
        }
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

    fn write_battery(&mut self) -> fmt::Result {
        let st = self.battery;
        let volts = st.voltage_v.or_else(|| board::vbat_volts(self.vbat_raw));
        write!(self.answer, "Battery: ")?;
        if let Some(v) = volts {
            let mv = (v * 100.0 + 0.5) as u32;
            write!(self.answer, "{}.{:02} V", mv / 100, mv % 100)?;
        } else {
            write!(self.answer, "missing")?;
        }
        let level = match st.level {
            BatteryLevel::Unknown => "unknown",
            BatteryLevel::Normal => "normal",
            BatteryLevel::Warning => "warning",
            BatteryLevel::Limited => "limited",
        };
        write!(
            self.answer,
            " (raw {}, scale not verified), state: {level}",
            self.vbat_raw
        )?;
        match st.fault {
            BatteryFault::None => {}
            BatteryFault::Missing => write!(self.answer, ", fault: missing")?,
            BatteryFault::Frozen => write!(self.answer, ", fault: frozen")?,
            BatteryFault::Absurd => write!(self.answer, ", fault: absurd")?,
        }
        if st.arm_refused {
            let min = (profile::BATTERY.arm_min_v * 100.0 + 0.5) as u32;
            write!(
                self.answer,
                ", arming refused (below {}.{:02} V)",
                min / 100,
                min % 100
            )?;
        }
        if st.level == BatteryLevel::Limited {
            let pct = (st.throttle_cap * 100.0 + 0.5) as u32;
            write!(self.answer, ", throttle cap {pct}%")?;
        }
        writeln!(self.answer, ".")
    }

    /// Call once per loop, after the motors. Reads at most 64 bytes and runs at most one line.
    /// While armed it reads nothing: a command must not cost time in flight, or wait and run later.
    pub fn poll(
        &mut self,
        armed: bool,
        next: impl FnMut() -> Option<u8>,
        flash: &mut impl Flash,
    ) -> Option<&str> {
        self.poll_with_live(armed, next, flash, || None)
    }

    pub(crate) fn poll_with_live(
        &mut self,
        armed: bool,
        mut next: impl FnMut() -> Option<u8>,
        flash: &mut impl Flash,
        live: impl FnOnce() -> Option<crate::live::Live>,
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
            if line[..len].trim_ascii() == b"live" {
                if let Some(snapshot) = live() {
                    self.set_live(snapshot);
                }
            }
            return Some(self.line(&line[..len], false, flash));
        }
        None
    }
}
