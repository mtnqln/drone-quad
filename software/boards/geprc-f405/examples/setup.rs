//! GEPRC F405 setup CLI using the real `firmware::console::Console` and `firmware::serial::Text`.
use drivers::{arming::State, radio::Link};
use firmware::{
    board,
    console::{Console, RESTART},
    live::Live,
    serial::{Port, Text, PACKET},
};
use settings::{Flash, RECORD};
use setup::{
    board::{is_allowed_command, Board, Description, LinkError},
    cli,
    live::Movement,
};
use std::{collections::VecDeque, process::ExitCode};

pub const DESCRIPTION: Description = Description {
    name: board::NAME,
    settings: board::SETTINGS,
    rx_pad: board::RX_PAD,
    sbus_needs_inverter: board::SBUS_NEEDS_INVERTER,
    can_reverse_motors: board::CAN_REVERSE_MOTORS,
    motor_test_image: board::MOTOR_TEST_IMAGE,
    readme: board::README,
    bench_doc: board::BENCH_DOC,
};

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

struct SimPort {
    host_to_board: VecDeque<u8>,
    board_to_host: Vec<u8>,
    connected: bool,
}

impl SimPort {
    fn new() -> Self {
        Self {
            host_to_board: VecDeque::new(),
            board_to_host: Vec::new(),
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
        self.connected
    }

    fn idle(&mut self) -> bool {
        true
    }
}

pub struct F405Sim {
    flash: SimFlash,
    console: Console,
    text: Text,
    port: SimPort,
    opened: bool,
    pub restarts: usize,
}

impl F405Sim {
    pub fn with_fail_saves(fail_saves: usize) -> Self {
        let mut flash = SimFlash::blank();
        flash.fail_saves = fail_saves;
        let console = Console::load(&mut flash);
        Self {
            flash,
            console,
            text: Text::new(),
            port: SimPort::new(),
            opened: false,
            restarts: 0,
        }
    }

    pub fn arming_allowed(&self) -> bool {
        self.console.arming().is_ok()
    }

    fn simulate(&mut self, movement: Option<Movement>) {
        use Movement::*;
        let mut tilt = [0, 1];
        let mut sticks = [0, 1, -1, 0];
        let mut link = Link::Good;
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
        self.console.set_live(Live {
            tilt: Some(tilt),
            gyro: Some([0, 1, 0]),
            sticks: (link == Link::Good).then_some(sticks),
            link: Some(link),
            state: Some(State::Disarmed),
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

impl Board for F405Sim {
    fn live(&mut self, movement: Option<Movement>) -> Result<String, LinkError> {
        self.simulate(movement);
        self.send("live")
    }

    fn label(&self) -> String {
        format!("Simulated {} (real firmware console)", board::NAME)
    }

    fn connect(&mut self) -> Result<(), LinkError> {
        self.opened = true;
        self.simulate(None);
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
        if !self.opened {
            return Err(LinkError::Disconnected("board is disconnected".into()));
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
            .map_err(|_| LinkError::Protocol("board sent non-UTF-8 bytes".into()))?;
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

#[allow(dead_code)]
fn main() -> ExitCode {
    cli::run_main(DESCRIPTION, F405Sim::with_fail_saves)
}
