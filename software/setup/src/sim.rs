use crate::board::{is_allowed_command, Board, Description, LinkError, LINE};
use crate::live::Movement;
use drivers::arming::{Reason, ReasonSet, State};
use settings::{Error, Flash, Settings, Values, RECORD};

const RESTART: &str =
    "The board restarts with the settings found in the memory. Type list to check them.\n";
const DIRECTIONS_REFUSAL: &str =
    "This firmware cannot reverse a motor. Swap two of its three wires, and keep motor_directions normal.";

struct SimFlash {
    slots: [[u8; RECORD]; 2],
    used: bool,
    fail_saves: usize,
}

impl SimFlash {
    fn blank() -> Self {
        Self {
            slots: [[0xff; RECORD]; 2],
            used: false,
            fail_saves: 0,
        }
    }
}

impl Flash for SimFlash {
    fn read(&mut self, slot: usize, out: &mut [u8]) -> Option<()> {
        let data = self.slots.get(slot)?;
        out.copy_from_slice(data.get(..out.len())?);
        Some(())
    }

    fn erase(&mut self, slot: usize) -> Option<()> {
        let data = self.slots.get_mut(slot)?;
        self.used = true;
        if self.fail_saves > 0 {
            if self.fail_saves != usize::MAX {
                self.fail_saves -= 1;
            }
            return None;
        }
        data.fill(0xff);
        Some(())
    }

    fn program(&mut self, slot: usize, bytes: &[u8]) -> Option<()> {
        let data = self.slots.get_mut(slot)?;
        let target = data.get_mut(..bytes.len())?;
        if target.iter().any(|&b| b != 0xff) {
            return None;
        }
        target.copy_from_slice(bytes);
        Some(())
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum SimFault {
    ReversedPitch,
    SwappedSticks,
    Frozen,
    Legacy,
}

/// Simulated board running `settings::Settings` with a two-slot in-memory flash.
pub struct SimBoard {
    pub fault: Option<SimFault>,
    pub extra_reasons: ReasonSet,
    desc: Description,
    defaults: Values,
    flash: SimFlash,
    settings: Settings,
    plugged: bool,
    opened: bool,
    armed: bool,
    restarts: usize,
    sent: Vec<String>,
    disconnect_after: Option<usize>,
    last_movement: Option<Movement>,
}

impl Default for SimBoard {
    fn default() -> Self {
        Self::new()
    }
}

impl SimBoard {
    pub fn new() -> Self {
        Self::for_board(Description::GENERIC)
    }

    pub fn for_board(desc: Description) -> Self {
        let defaults = Values::defaults_for(desc.settings).unwrap_or_default();
        let mut flash = SimFlash::blank();
        let settings = Settings::load_with(&mut flash, defaults);
        Self {
            desc,
            defaults,
            flash,
            settings,
            plugged: true,
            opened: false,
            armed: false,
            restarts: 0,
            sent: Vec::new(),
            disconnect_after: None,
            fault: None,
            extra_reasons: ReasonSet::EMPTY,
            last_movement: None,
        }
    }

    pub fn with_saved_defaults() -> Self {
        Self::with_saved_defaults_for(Description::GENERIC)
    }

    pub fn with_saved_defaults_for(desc: Description) -> Self {
        let defaults = Values::defaults_for(desc.settings).unwrap_or_default();
        let mut flash = SimFlash::blank();
        let mut s = Settings::load_with(&mut flash, defaults);
        let mut sink = String::new();
        let _ = s.run(b"confirm", State::Disarmed, &mut flash, &mut sink);
        let _ = s.run(b"save", State::Disarmed, &mut flash, &mut sink);
        flash.used = false;
        let settings = Settings::load_with(&mut flash, defaults);
        Self {
            desc,
            defaults,
            flash,
            settings,
            plugged: true,
            opened: false,
            armed: false,
            restarts: 0,
            sent: Vec::new(),
            disconnect_after: None,
            fault: None,
            extra_reasons: ReasonSet::EMPTY,
            last_movement: None,
        }
    }

    pub fn with_fail_saves(count: usize) -> Self {
        Self::with_fail_saves_for(Description::GENERIC, count)
    }

    pub fn with_fail_saves_for(desc: Description, count: usize) -> Self {
        let mut board = Self::for_board(desc);
        board.flash.fail_saves = count;
        board
    }

    pub fn with_reversed_motor_in_flash() -> Self {
        let desc = Description::GENERIC;
        let defaults = Values::defaults_for(desc.settings).unwrap_or_default();
        let mut flash = SimFlash::blank();
        let mut s = Settings::load_with(&mut flash, defaults);
        let mut sink = String::new();
        let _ = s.run(
            b"write motor_directions reversed normal normal normal",
            State::Disarmed,
            &mut flash,
            &mut sink,
        );
        let _ = s.run(b"confirm", State::Disarmed, &mut flash, &mut sink);
        let _ = s.run(b"save", State::Disarmed, &mut flash, &mut sink);
        flash.used = false;
        let settings = Settings::load_with(&mut flash, defaults);
        Self {
            desc,
            defaults,
            flash,
            settings,
            plugged: true,
            opened: false,
            armed: false,
            restarts: 0,
            sent: Vec::new(),
            disconnect_after: None,
            fault: None,
            extra_reasons: ReasonSet::EMPTY,
            last_movement: None,
        }
    }

    pub fn unplug(&mut self) {
        self.plugged = false;
        self.opened = false;
    }

    pub fn plug(&mut self) {
        self.plugged = true;
    }

    pub fn set_armed(&mut self, armed: bool) {
        self.armed = armed;
    }

    pub fn set_fail_saves(&mut self, count: usize) {
        self.flash.fail_saves = count;
    }

    pub fn disconnect_after(&mut self, commands: usize) {
        self.disconnect_after = Some(commands);
    }

    pub fn sent_commands(&self) -> &[String] {
        &self.sent
    }

    pub fn restarts(&self) -> usize {
        self.restarts
    }

    pub fn arming_allowed(&self) -> bool {
        self.settings.arming_allowed().is_ok() && !self.directions_blocked(&self.settings)
    }

    fn directions_blocked(&self, s: &Settings) -> bool {
        !self.desc.can_reverse_motors && s.values().motors_reversed().contains(&true)
    }

    fn render_live(&self) -> String {
        use Movement::*;
        let mut tilt = [0, 1];
        let mut sticks = [0, 1, -1, 0];
        let mut link = "good";
        let mut failsafe = 0;
        if self.fault != Some(SimFault::Frozen) {
            match self.last_movement {
                Some(NoseDown) => tilt[1] = 24,
                Some(RollRight) => tilt[0] = 23,
                Some(Roll) => sticks[0] = 68,
                Some(Pitch) => sticks[1] = 73,
                Some(Yaw) => sticks[2] = 57,
                Some(Throttle) => sticks[3] = 51,
                Some(Lost) => {
                    link = "failsafe";
                    failsafe = 1;
                }
                None => {}
            }
        }
        match self.fault {
            Some(SimFault::ReversedPitch) => tilt[1] *= -1,
            Some(SimFault::SwappedSticks) => sticks.swap(0, 1),
            _ => {}
        }
        let mut reasons = self.extra_reasons;
        match self.settings.arming_allowed() {
            Ok(()) if self.directions_blocked(&self.settings) => {
                reasons.add(Reason::MotorDirections);
            }
            Err(Error::NotConfirmed) => reasons.add(Reason::SettingsNotConfirmed),
            Err(_) => reasons.add(Reason::SettingsNotSaved),
            Ok(()) => {}
        }
        let block = if self.armed {
            "armed".to_string()
        } else if reasons.is_empty() {
            "switch-off".to_string()
        } else {
            reasons
                .iter()
                .map(Reason::code)
                .collect::<Vec<_>>()
                .join(",")
        };
        let (sticks_str, sw) = if link == "good" {
            (
                format!("{},{},{},{}", sticks[0], sticks[1], sticks[2], sticks[3]),
                "0",
            )
        } else {
            ("na".to_string(), "na")
        };
        format!(
            "live generic tilt_deg={},{} gyro_dps=0,1,0 sticks_pct={sticks_str} arm={sw} assist={sw} link={link} failsafe={failsafe} battery_mv=0 block={block}\n",
            tilt[0], tilt[1]
        )
    }

    fn restart(&mut self) {
        self.flash.used = false;
        self.settings = Settings::load_with(&mut self.flash, self.defaults);
        self.opened = false;
        self.restarts += 1;
    }
}

impl Board for SimBoard {
    fn live(&mut self, movement: Option<Movement>) -> Result<String, LinkError> {
        self.last_movement = movement;
        let reply = self.send("live");
        self.last_movement = None;
        reply
    }

    fn label(&self) -> String {
        format!("Simulated {} (settings console)", self.desc.name)
    }

    fn connect(&mut self) -> Result<(), LinkError> {
        if !self.plugged {
            return Err(LinkError::NotFound(
                "simulated USB cable is unplugged".to_string(),
            ));
        }
        if self.armed {
            return Err(LinkError::Disconnected(
                "USB disconnects while the drone is armed. Turn the arm switch off first."
                    .to_string(),
            ));
        }
        self.opened = true;
        Ok(())
    }

    fn send(&mut self, line: &str) -> Result<String, LinkError> {
        if !is_allowed_command(line) || line.len() > LINE {
            return Err(LinkError::Protocol(format!(
                "refused disallowed or too-long command ({} bytes)",
                line.len()
            )));
        }
        if let Some(left) = self.disconnect_after {
            if left == 0 {
                self.unplug();
            } else {
                self.disconnect_after = Some(left - 1);
            }
        }
        if !self.plugged || !self.opened {
            return Err(LinkError::Disconnected(
                "USB cable was removed or board is disconnected".to_string(),
            ));
        }
        if self.armed {
            self.opened = false;
            return Err(LinkError::Disconnected(
                "The drone is armed. USB disconnected. Turn the arm switch off first.".to_string(),
            ));
        }

        self.sent.push(line.to_string());
        if line == "live" {
            return Ok(if self.fault == Some(SimFault::Legacy) {
                "Error: Unknown command.\n".into()
            } else {
                self.render_live()
            });
        }

        let mut next = self.settings.clone();
        let mut reply = String::new();
        let _ = next.run(
            line.as_bytes(),
            State::Disarmed,
            &mut self.flash,
            &mut reply,
        );
        if reply.starts_with("Error: The memory did not save") {
            reply = "Error: The memory did not save the settings. Unsaved changes are lost. After restart, check list, redo changes, confirm and save. If it fails again, do not fly.\n".to_string();
        } else if !self.desc.can_reverse_motors
            && next.values().motors_reversed().contains(&true)
            && next.values().motors_reversed() != self.settings.values().motors_reversed()
        {
            reply = format!("Error: {DIRECTIONS_REFUSAL} Nothing changed.\n");
        } else {
            self.settings = next;
            if self.directions_blocked(&self.settings) {
                reply.push_str(&format!("No arming: {DIRECTIONS_REFUSAL}\n"));
            }
        }
        if self.flash.used {
            reply.push_str(RESTART);
            self.restart();
        }
        Ok(reply)
    }

    fn reconnect_after_restart(&mut self) -> Result<(), LinkError> {
        self.connect()
    }
}
