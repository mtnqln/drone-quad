//! The USB text port without the hardware: bounded buffers, a small step per loop slot.
//! USB is served only while disarmed. Arming unplugs the port, so nothing typed in flight
//! can wait in the computer and run after landing.
use crate::console::{Console, ANSWER, RESTART};
use settings::Flash;

/// Bulk packet of USB full speed.
pub const PACKET: usize = 64;
/// The longest answer, then the restart text.
pub const OUT: usize = ANSWER + RESTART.len();
/// Wait for the last answer before a restart. 18 packets need about 18 ms when the computer
/// reads one packet per 1 ms frame. Choice, not measured.
pub const FINISH_US: u32 = 100_000;
/// Same wait if the clock stops.
pub const TRIES: u32 = 200_000;

/// The USB serial driver. Every call returns at once.
pub trait Port {
    /// Handles USB events.
    fn poll(&mut self);
    /// Received bytes, at most one packet. 0 when nothing came.
    fn read(&mut self, bytes: &mut [u8]) -> usize;
    /// Takes what fits. 0 when busy.
    fn write(&mut self, bytes: &[u8]) -> usize;
    /// The computer sees a plug or an unplug.
    fn connect(&mut self, on: bool);
    /// A computer has opened the port.
    fn ready(&mut self) -> bool;
    /// Every byte taken by `write` has left.
    fn idle(&mut self) -> bool;
}

/// GCCFG of the USB core (RM0090, bit numbers checked with the `stm32f4` crate): VBUS sensing off
/// (NOVBUSSENS 21), VBUSASEN 18, VBUSBSEN 19 and SOF output 20 clear. PA9 and PA10 stay motor pads.
pub fn motor_pins_free(gccfg: u32) -> bool {
    gccfg & (0xf << 18) == 1 << 21
}

pub struct Text {
    input: [u8; PACKET],
    start: usize,
    end: usize,
    output: [u8; OUT],
    sent: usize,
    total: usize,
    connected: bool,
}

impl Default for Text {
    fn default() -> Self {
        Self::new()
    }
}

impl Text {
    pub const fn new() -> Self {
        Self {
            input: [0; PACKET],
            start: 0,
            end: 0,
            output: [0; OUT],
            sent: 0,
            total: 0,
            connected: false,
        }
    }

    fn clear(&mut self) {
        (self.start, self.end, self.sent, self.total) = (0, 0, 0, 0);
    }

    /// Call once per loop slot. `time_left`: the slot can afford one USB step.
    /// Reads at most one packet, runs at most one line, sends at most one write.
    /// Returns true when a line was run: check arming again.
    pub fn step(
        &mut self,
        armed: bool,
        time_left: bool,
        port: &mut impl Port,
        console: &mut Console,
        flash: &mut impl Flash,
    ) -> bool {
        if armed {
            if core::mem::take(&mut self.connected) {
                port.connect(false);
                self.clear();
            }
            console.poll(true, || None, flash);
            return false;
        }
        if !time_left {
            return false;
        }
        if !core::mem::replace(&mut self.connected, true) {
            port.connect(true);
        }
        port.poll();
        if !port.ready() {
            // As when armed: what came before is dropped.
            self.clear();
            console.poll(true, || None, flash);
            return false;
        }
        if self.sent < self.total {
            self.send(port);
            return false;
        }
        if self.start >= self.end {
            self.start = 0;
            self.end = port.read(&mut self.input).min(PACKET);
        }
        let (input, start, end) = (&self.input, &mut self.start, self.end);
        let next = || {
            let byte = input.get(*start).filter(|_| *start < end).copied();
            *start += usize::from(byte.is_some());
            byte
        };
        let Some(answer) = console.poll(false, next, flash) else {
            return false;
        };
        self.sent = 0;
        self.total = 0;
        self.queue(answer);
        self.send(port);
        true
    }

    /// Adds text after what is waiting. The answers of `Console` and the restart text always fit.
    pub fn queue(&mut self, text: &str) {
        let n = text.len().min(OUT - self.total);
        self.output[self.total..self.total + n].copy_from_slice(&text.as_bytes()[..n]);
        self.total += n;
    }

    fn send(&mut self, port: &mut impl Port) {
        let rest = &self.output[self.sent..self.total];
        self.sent += port.write(rest).min(rest.len());
    }

    /// Before a restart: sends what waits, for `FINISH_US` at most. True when all has left.
    pub fn finish(&mut self, port: &mut impl Port, mut micros: impl FnMut() -> u32) -> bool {
        let start = micros();
        for _ in 0..TRIES {
            port.poll();
            if self.sent < self.total {
                self.send(port);
            } else if port.idle() {
                return true;
            }
            if micros().wrapping_sub(start) >= FINISH_US {
                return false;
            }
        }
        false
    }
}
