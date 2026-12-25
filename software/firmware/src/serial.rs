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

/// OTG_FS_GCCFG (offset 0x38, RM0090, bits checked with `stm32f4` 0.16.0):
/// - bit 16 PWRDWN = 1 (FS transceiver on)
/// - bit 18 VBUSASEN = 0, bit 19 VBUSBSEN = 0, bit 21 NOVBUSSENS = 1 (PA9 / M2 stays a motor pad)
/// - bit 20 SOFOUTEN = 0 (PA8 / M1 stays a motor pad)
///
/// Only PA11 (DM) and PA12 (DP) use AF10.
pub fn motor_pins_free(gccfg: u32) -> bool {
    gccfg & (0xf << 18) == 1 << 21
}

/// OTG_FS_GUSBCFG (offset 0x0c, RM0090, bits checked with `stm32f4` 0.16.0):
/// - bit 8 SRPCAP = 0, bit 9 HNPCAP = 0, bit 29 FHMOD = 0, bit 30 FDMOD = 1 (forced device mode)
///
/// Keeps PA10 (M3, OTG_FS_ID) unused by the USB core.
pub fn device_mode_forced(gusbcfg: u32) -> bool {
    gusbcfg & (1 << 30 | 1 << 29 | 1 << 9 | 1 << 8) == 1 << 30
}

/// Same 40 us remaining-slot budget as the flight log.
pub fn can_serve(age_us: u32) -> bool {
    age_us <= crate::PERIOD as u32 - 40
}

/// Skip USB on missed or overrun slots so consecutive slow USB steps cannot starve the watchdog.
pub fn can_serve_slot(timely: bool, missed: bool, age_us: u32) -> bool {
    timely && !missed && can_serve(age_us)
}

/// Disarmed polls to keep DCTL.SDIS set after arming (~20 ms at 8 kHz) so the host sees unplug.
pub const DISCONNECT_POLLS: u16 = 160;

/// Hardware USB link guard: holds soft-disconnect long enough for host detection, keeps `ready`
/// false until USB resets or suspends, and triggers `SerialPort::reset` when the host closes DTR.
#[derive(Default)]
pub struct LinkState {
    hold: u16,
    need_reset: bool,
    was_ready: bool,
}

impl LinkState {
    pub const fn new() -> Self {
        Self {
            hold: 0,
            need_reset: false,
            was_ready: false,
        }
    }

    pub fn disconnect(&mut self, configured: bool) {
        self.hold = DISCONNECT_POLLS;
        self.need_reset |= configured;
        self.was_ready = false;
    }

    pub fn connect_now(&self) -> bool {
        self.hold == 0
    }

    /// Returns `(skip_usb_poll, clear_sdis_now)`.
    pub fn tick_hold(&mut self) -> (bool, bool) {
        if self.hold == 0 {
            return (false, false);
        }
        self.hold -= 1;
        (true, self.hold == 0)
    }

    /// Call after `UsbDevice::poll`. Returns true on the falling edge of `ready` to reset buffers.
    pub fn after_poll(&mut self, configured: bool, dtr: bool) -> bool {
        if !configured {
            self.need_reset = false;
        }
        let now = self.ready(configured, dtr);
        let closed = self.was_ready && !now;
        self.was_ready = now;
        closed
    }

    pub fn ready(&self, configured: bool, dtr: bool) -> bool {
        self.hold == 0 && !self.need_reset && configured && dtr
    }
}

pub struct Text {
    input: [u8; PACKET],
    start: usize,
    end: usize,
    output: [u8; OUT],
    sent: usize,
    total: usize,
    connected: bool,
    draining: bool,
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
            draining: false,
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
        self.step_with_live(armed, time_left, port, console, flash, || None)
    }

    pub fn step_with_live(
        &mut self,
        armed: bool,
        time_left: bool,
        port: &mut impl Port,
        console: &mut Console,
        flash: &mut impl Flash,
        live: impl FnOnce() -> Option<crate::live::Live>,
    ) -> bool {
        if armed {
            if core::mem::take(&mut self.connected) {
                port.connect(false);
                self.clear();
            }
            self.draining = true;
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
            // Port closed or unplugged: drop any old answer, unfinished line, and buffered input.
            self.clear();
            let empty = port.read(&mut self.input) == 0;
            console.clear_line();
            if empty && core::mem::take(&mut self.draining) {
                console.poll(false, || None, flash);
                console.clear_line();
            }
            return false;
        }
        if self.draining {
            let n = port.read(&mut self.input).min(PACKET);
            if n == 0 {
                self.draining = false;
                console.poll(false, || None, flash);
            } else {
                let (input, mut i) = (&self.input, 0);
                let next = || {
                    let byte = input.get(i).filter(|_| i < n).copied();
                    i += usize::from(byte.is_some());
                    byte
                };
                let _ = console.poll(false, next, flash);
                console.poll(true, || None, flash);
            }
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
        let Some(answer) = console.poll_with_live(false, next, flash, live) else {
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
