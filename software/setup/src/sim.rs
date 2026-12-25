use crate::board::{is_allowed_command, Board, LinkError};
use crate::live::Movement;
use drivers::{
    arming::{ReasonSet, State},
    radio::Link,
};
use firmware::live::Live;
use firmware::{
    console::{Console, RESTART},
    serial::{Port, Text, PACKET},
};
use settings::{Flash, Settings, RECORD};
use std::collections::VecDeque;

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
        // Mirrors boards/geprc-f405/src/sectors.rs: an erase attempt marks the flash used, so the board restarts.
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

struct SimPort {
    host_to_board: VecDeque<u8>,
    board_to_host: Vec<u8>,
    plugged: bool,
    connected: bool,
}

impl SimPort {
    fn new() -> Self {
        Self {
            host_to_board: VecDeque::new(),
            board_to_host: Vec::new(),
            plugged: true,
            connected: false,
        }
    }

    fn reset_buffers(&mut self) {
        self.host_to_board.clear();
        self.board_to_host.clear();
    }
}

impl Port for SimPort {
    fn poll(&mut self) {}

    fn read(&mut self, bytes: &mut [u8]) -> usize {
        let n = bytes.len().min(PACKET).min(self.host_to_board.len());
        for b in &mut bytes[..n] {
            *b = self.host_to_board.pop_front().unwrap();
        }
        n
    }

    fn write(&mut self, bytes: &[u8]) -> usize {
        let n = bytes.len().min(PACKET);
        self.board_to_host.extend_from_slice(&bytes[..n]);
        n
    }

    fn connect(&mut self, on: bool) {
        self.connected = on;
    }

    fn ready(&mut self) -> bool {
        self.plugged && self.connected
    }

    fn idle(&mut self) -> bool {
        true
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum SimFault {
    ReversedPitch,
    SwappedSticks,
    Frozen,
    Legacy,
}

/// Simulated board running the real `firmware::console::Console` and `firmware::serial::Text`.
pub struct SimBoard {
    pub fault: Option<SimFault>,
    pub extra_reasons: ReasonSet,
    flash: SimFlash,
    console: Console,
    text: Text,
    port: SimPort,
    opened: bool,
    armed: bool,
    restarts: usize,
    sent: Vec<String>,
    disconnect_after: Option<usize>,
}

impl Default for SimBoard {
    fn default() -> Self {
        Self::new()
    }
}

impl SimBoard {
    pub fn new() -> Self {
        let mut flash = SimFlash::blank();
        let console = Console::load(&mut flash);
        Self {
            flash,
            console,
            text: Text::new(),
            port: SimPort::new(),
            opened: false,
            armed: false,
            restarts: 0,
            sent: Vec::new(),
            disconnect_after: None,
            fault: None,
            extra_reasons: ReasonSet::EMPTY,
        }
    }

    pub fn with_saved_defaults() -> Self {
        let mut flash = SimFlash::blank();
        let mut s = Settings::load(&mut flash);
        let mut sink = String::new();
        let _ = s.run(b"confirm", State::Disarmed, &mut flash, &mut sink);
        let _ = s.run(b"save", State::Disarmed, &mut flash, &mut sink);
        flash.used = false;
        let console = Console::load(&mut flash);
        Self {
            flash,
            console,
            text: Text::new(),
            port: SimPort::new(),
            opened: false,
            armed: false,
            restarts: 0,
            sent: Vec::new(),
            disconnect_after: None,
            fault: None,
            extra_reasons: ReasonSet::EMPTY,
        }
    }

    pub fn with_fail_saves(count: usize) -> Self {
        let mut board = Self::new();
        board.flash.fail_saves = count;
        board
    }

    pub fn with_reversed_motor_in_flash() -> Self {
        let mut flash = SimFlash::blank();
        let mut s = Settings::load(&mut flash);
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
        let console = Console::load(&mut flash);
        Self {
            flash,
            console,
            text: Text::new(),
            port: SimPort::new(),
            opened: false,
            armed: false,
            restarts: 0,
            sent: Vec::new(),
            disconnect_after: None,
            fault: None,
            extra_reasons: ReasonSet::EMPTY,
        }
    }

    pub fn unplug(&mut self) {
        self.port.plugged = false;
        self.opened = false;
        self.port.reset_buffers();
    }

    pub fn plug(&mut self) {
        self.port.plugged = true;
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
        self.console.arming().is_ok()
    }

    fn simulate(&mut self, movement: Option<Movement>) {
        use Movement::*;
        let mut tilt = [0, 1];
        let mut sticks = [0, 1, -1, 0];
        let mut link = Link::Good;
        if self.fault != Some(SimFault::Frozen) {
            match movement {
                Some(NoseDown) => tilt[1] = 24,
                Some(RollRight) => tilt[0] = 23,
                Some(Roll) => sticks[0] = 68,
                Some(Pitch) => sticks[1] = 73,
                Some(Yaw) => sticks[2] = 57,
                Some(Throttle) => sticks[3] = 51,
                Some(Lost) => link = Link::Failsafe,
                None => {}
            }
        }
        match self.fault {
            Some(SimFault::ReversedPitch) => tilt[1] *= -1,
            Some(SimFault::SwappedSticks) => sticks.swap(0, 1),
            _ => {}
        }
        self.console.set_live(Live {
            tilt: Some(tilt),
            gyro: Some([0, 1, 0]),
            sticks: (link == Link::Good).then_some(sticks),
            link: Some(link),
            state: Some(State::Disarmed),
            reasons: self.extra_reasons,
            ..Live::default()
        });
        self.console.set_battery(0, Default::default());
    }

    fn restart(&mut self) {
        self.flash.used = false;
        self.console = Console::load(&mut self.flash);
        self.text = Text::new();
        self.port.connected = false;
        self.port.reset_buffers();
        self.opened = false;
        self.restarts += 1;
    }
}

impl Board for SimBoard {
    fn live(&mut self, movement: Option<Movement>) -> Result<String, LinkError> {
        self.simulate(movement);
        self.send("live")
    }

    fn label(&self) -> String {
        "Simulated board (real firmware console)".to_string()
    }

    fn connect(&mut self) -> Result<(), LinkError> {
        if !self.port.plugged {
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
        self.simulate(None);
        // Let Text bring the USB port up, as in boards/geprc-f405/src/main.rs.
        self.text.step(
            false,
            true,
            &mut self.port,
            &mut self.console,
            &mut self.flash,
        );
        Ok(())
    }

    fn send(&mut self, line: &str) -> Result<String, LinkError> {
        if !is_allowed_command(line) {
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
        if !self.port.plugged || !self.opened {
            return Err(LinkError::Disconnected(
                "USB cable was removed or board is disconnected".to_string(),
            ));
        }
        if self.armed {
            // Mirrors boards/geprc-f405/src/serial.rs: arming disconnects USB and drops input.
            self.text.step(
                true,
                true,
                &mut self.port,
                &mut self.console,
                &mut self.flash,
            );
            self.opened = false;
            return Err(LinkError::Disconnected(
                "The drone is armed. USB disconnected. Turn the arm switch off first.".to_string(),
            ));
        }

        self.sent.push(line.to_string());
        if line == "live" && self.fault == Some(SimFault::Legacy) {
            return Ok("Error: Unknown command.\n".into());
        }
        self.port.board_to_host.clear();
        self.port.host_to_board.extend(line.as_bytes());
        self.port.host_to_board.push_back(b'\n');

        let mut ran = false;
        for _ in 0..256 {
            if self.text.step(
                false,
                true,
                &mut self.port,
                &mut self.console,
                &mut self.flash,
            ) {
                ran = true;
                if self.flash.used {
                    self.text.queue(RESTART);
                }
            }
            if ran && self.port.host_to_board.is_empty() {
                let mut ticks = 0u32;
                let _ = self.text.finish(&mut self.port, || {
                    ticks += 100;
                    ticks
                });
                break;
            }
        }

        let reply = String::from_utf8(std::mem::take(&mut self.port.board_to_host))
            .map_err(|_| LinkError::Protocol("board sent non-UTF-8 bytes".to_string()))?;

        if self.flash.used {
            self.restart();
        }
        if reply.is_empty() {
            return Err(LinkError::Timeout);
        }
        Ok(reply)
    }

    fn reconnect_after_restart(&mut self) -> Result<(), LinkError> {
        self.connect()
    }
}
