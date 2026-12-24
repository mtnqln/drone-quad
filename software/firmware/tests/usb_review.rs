//! Independent safety review of the USB text port (issue 91).
//! Each defect test failed before its fix.
mod common;
use common::*;
use firmware::{
    console::{Console, RESTART},
    sectors::Sectors,
    serial::{LinkState, Port, Text, DISCONNECT_POLLS, PACKET},
};
use std::collections::VecDeque;

/// Packet-level USB port: each `read` returns at most one USB bulk packet, matching `usbd-serial`
/// and `synopsys-usb-otg`. Does not auto-clear queued packets on disconnect or close.
struct PacketUsb {
    packets: VecDeque<Vec<u8>>,
    tx: Vec<u8>,
    seen: Vec<u8>,
    reading: bool,
    dtr: bool,
    configured: bool,
    connected: bool,
}

impl PacketUsb {
    fn new() -> Self {
        Self {
            packets: VecDeque::new(),
            tx: Vec::new(),
            seen: Vec::new(),
            reading: true,
            dtr: true,
            configured: true,
            connected: false,
        }
    }
    fn push_packet(&mut self, bytes: &[u8]) {
        for chunk in bytes.chunks(PACKET) {
            self.packets.push_back(chunk.to_vec());
        }
    }
}

impl Port for PacketUsb {
    fn poll(&mut self) {
        if self.reading && self.configured && self.connected {
            let n = self.tx.len().min(PACKET);
            self.seen.extend(self.tx.drain(..n));
        }
    }
    fn read(&mut self, bytes: &mut [u8]) -> usize {
        let Some(pkt) = self.packets.pop_front() else {
            return 0;
        };
        let n = bytes.len().min(PACKET).min(pkt.len());
        bytes[..n].copy_from_slice(&pkt[..n]);
        if n < pkt.len() {
            self.packets.push_front(pkt[n..].to_vec());
        }
        n
    }
    fn write(&mut self, bytes: &[u8]) -> usize {
        let n = bytes.len().min(128usize.saturating_sub(self.tx.len()));
        self.tx.extend_from_slice(&bytes[..n]);
        n
    }
    fn connect(&mut self, on: bool) {
        self.connected = on;
    }
    fn ready(&mut self) -> bool {
        self.configured && self.connected && self.dtr
    }
    fn idle(&mut self) -> bool {
        self.tx.is_empty()
    }
}

#[allow(dead_code)]
struct ReviewBench {
    usb: PacketUsb,
    text: Text,
    console: Console,
    flash: Sectors<Fake>,
    memory: Memory,
}

impl ReviewBench {
    fn new() -> Self {
        let memory = blank();
        let mut flash = Sectors::new(Fake::new(&memory));
        Self {
            usb: PacketUsb::new(),
            text: Text::new(),
            console: Console::load(&mut flash),
            flash,
            memory,
        }
    }
    fn step(&mut self, armed: bool) -> bool {
        self.text
            .step(armed, true, &mut self.usb, &mut self.console, &mut self.flash)
    }
    fn steps(&mut self, armed: bool, n: usize) -> usize {
        (0..n).filter(|_| self.step(armed)).count()
    }
    fn say(&mut self, text: &str) -> String {
        self.usb.push_packet(text.as_bytes());
        self.steps(false, 200);
        String::from_utf8(std::mem::take(&mut self.usb.seen)).unwrap()
    }
    fn max_tilt(&mut self) -> String {
        self.say("read max_tilt\n")
            .lines()
            .next()
            .unwrap_or("")
            .to_owned()
    }
}

/// Defect 1 (Q1): two short USB packets buffered before arming must both be dropped after landing.
#[test]
fn multi_packet_stale_text_never_runs_after_landing() {
    let mut b = ReviewBench::new();
    assert!(b.say("read arm\n").starts_with("arm = 5\n"));
    b.usb.push_packet(b"read arm\n");
    b.usb.push_packet(b"write max_tilt 20\n");
    b.steps(true, 2);
    assert_eq!(b.steps(false, 100), 0, "stale packet ran: {:?}", b.usb.seen);
    assert!(b.usb.seen.is_empty(), "{:?}", b.usb.seen);
    assert_eq!(b.max_tilt(), "max_tilt = 50");
}

/// Defect 1 (Q1): a pre-arming half-line terminated by one packet and followed by a second packet
/// must drop both after landing.
#[test]
fn stale_half_line_then_command_packet_never_runs_after_landing() {
    let mut b = ReviewBench::new();
    b.say("write max_tilt 20");
    b.usb.push_packet(b"\n");
    b.usb.push_packet(b"write max_tilt 30\n");
    b.steps(true, 2);
    assert_eq!(b.steps(false, 100), 0, "stale packet ran: {:?}", b.usb.seen);
    assert_eq!(b.max_tilt(), "max_tilt = 50");
}

/// Defect 2 (Q7): bytes sent by a tool that never sets DTR must be drained while `!ready`,
/// not left in the USB driver to run when another tool later raises DTR.
#[test]
fn bytes_sent_without_dtr_never_run_when_dtr_rises() {
    let mut b = ReviewBench::new();
    b.usb.dtr = false;
    b.usb.push_packet(b"write max_tilt 20\n");
    assert_eq!(b.steps(false, 10), 0);
    assert!(b.usb.seen.is_empty());
    b.usb.dtr = true;
    assert_eq!(b.steps(false, 20), 0, "queued no-DTR command ran: {:?}", b.usb.seen);
    assert!(b.usb.seen.is_empty());
    assert_eq!(b.max_tilt(), "max_tilt = 50");
}

/// Defect 2 (Q7): closing a port mid-line while a reply is still draining must discard bytes
/// buffered in the USB driver so reopening cannot complete the abandoned command.
#[test]
fn closing_port_mid_line_while_reply_drains_drops_buffered_bytes() {
    let mut b = ReviewBench::new();
    b.usb.reading = false;
    b.usb.push_packet(b"list\n");
    assert_eq!(b.steps(false, 5), 1);
    b.usb.push_packet(b"write max_tilt 4");
    b.steps(false, 5);
    b.usb.dtr = false;
    b.steps(false, 10);
    b.usb.tx.clear();
    b.usb.reading = true;
    b.usb.dtr = true;
    let answer = b.say("0\n");
    assert!(answer.starts_with("Error: Unknown command"), "{answer:?}");
    assert_eq!(b.max_tilt(), "max_tilt = 50");
}

/// Defect 2 (Q1/Q7): after landing while the port is closed, draining to empty must clear the
/// armed-drop state so the first command sent right as the port reopens is not silently dropped.
#[test]
fn first_command_after_reopening_port_post_landing_runs() {
    let mut b = ReviewBench::new();
    assert!(b.say("read arm\n").starts_with("arm = 5\n"));
    b.steps(true, 2);
    b.usb.dtr = false;
    b.steps(false, 10);
    b.usb.dtr = true;
    b.usb.push_packet(b"read max_tilt\n");
    b.steps(false, 50);
    let seen = String::from_utf8(std::mem::take(&mut b.usb.seen)).unwrap();
    assert!(seen.starts_with("max_tilt = 50\n"), "dropped: {seen:?}");
}

/// Defect 3 (Q1/Q7 hardware): `hw/text.rs` must hold soft-disconnect long enough for the host to
/// detect unplug, keep `ready()` false until USB leaves Configured, and reset `SerialPort` on
/// disconnect and close so `write_buf`/`read_buf`/`dtr` do not leak into the next session.
#[test]
fn hw_usb_holds_disconnect_waits_for_reset_and_resets_serial() {
    let hw_text = include_str!("../src/hw/text.rs");
    assert!(
        hw_text.contains("LinkState") && hw_text.contains(".reset()"),
        "hw/text.rs does not guard disconnect/reset or reset SerialPort on close"
    );
    let mut link = LinkState::new();
    // First boot connects right away.
    assert!(link.connect_now());
    assert!(!link.ready(false, false));
    assert!(!link.after_poll(true, true));
    assert!(link.ready(true, true));
    // Closing DTR triggers a single SerialPort::reset, not on every closed poll.
    assert!(link.after_poll(true, false));
    assert!(!link.after_poll(true, false));
    assert!(!link.ready(true, false));
    // Reopening DTR works again.
    assert!(!link.after_poll(true, true));
    assert!(link.ready(true, true));
    // Arming holds SDIS for DISCONNECT_POLLS even on a 1-slot arm/disarm, and stays not-ready
    // until USB leaves Configured (reset or suspend).
    link.disconnect(true);
    assert!(!link.connect_now());
    assert!(!link.ready(true, true));
    for i in 1..DISCONNECT_POLLS {
        assert_eq!(link.tick_hold(), (true, false), "poll {i}");
        assert!(!link.ready(true, true));
    }
    assert_eq!(link.tick_hold(), (true, true));
    // Even after SDIS clears, ready stays false while still Configured (before host USB reset).
    assert_eq!(link.tick_hold(), (false, false));
    assert!(!link.after_poll(true, true));
    assert!(!link.ready(true, true));
    // Once host resets (not Configured), subsequent re-enumeration + DTR makes ready true again.
    assert!(!link.after_poll(false, false));
    assert!(!link.ready(false, false));
    assert!(!link.after_poll(true, true));
    assert!(link.ready(true, true));
}

/// Q6a: `save` finishes and checks flash before `finish` and restart, even if the host closes the port.
#[test]
fn save_finishes_and_checks_flash_even_when_host_closes_port() {
    let mut b = ReviewBench::new();
    b.say("write max_tilt 40\nconfirm\n");
    b.usb.push_packet(b"save\n");
    assert!(b.step(false));
    assert!(b.flash.used());
    // Host closes port immediately after `save` executes.
    b.usb.dtr = false;
    b.usb.reading = false;
    b.text.queue(RESTART);
    let mut t = 0u32;
    assert!(!b.text.finish(&mut b.usb, || {
        t = t.wrapping_add(1000);
        t
    }));
    // Flash was already written, locked and verified before restart.
    let setup = loaded(&b.memory);
    assert!((setup.mapping.max_tilt - 0.40).abs() < 1e-6);
    assert!(setup.arming.is_ok());
}

/// Defect 4 (Q6b): on a damaged sector, `save` sets `used` and `main.rs` restarts the board,
/// wiping unsaved edits and confirmation. Telling the user "Type save to try again." is false.
#[test]
fn damaged_sector_save_refusal_answer_matches_restart() {
    for protected in [false, true] {
        let memory = blank();
        session(&memory, &["write max_tilt 20", "confirm", "save"]);
        let mut chip = Fake::new(&memory);
        if protected {
            chip.protected = true;
        } else {
            memory.borrow_mut()[1].fill(0x5a);
            chip.worn = Some(1);
        }
        let mut flash = Sectors::new(chip);
        let mut console = Console::load(&mut flash);
        let mut text = Text::new();
        let mut usb = PacketUsb::new();
        usb.push_packet(b"write max_tilt 40\n");
        for _ in 0..50 {
            text.step(false, true, &mut usb, &mut console, &mut flash);
        }
        usb.push_packet(b"confirm\n");
        for _ in 0..50 {
            text.step(false, true, &mut usb, &mut console, &mut flash);
        }
        usb.seen.clear();
        usb.push_packet(b"save\n");
        assert!(text.step(false, true, &mut usb, &mut console, &mut flash));
        assert!(flash.used(), "main.rs will restart the board");
        text.queue(RESTART);
        assert!(text.finish(&mut usb, || 0));
        let answer = String::from_utf8(usb.seen).unwrap();
        // After restart, unsaved edit (40) is lost; typing `save` never saves it
        // (fails with NotConfirmed on a worn sector, or says "Already saved." for old 20 on protected).
        let after = session(&memory, &["save", "read max_tilt"]);
        assert_ne!(after[0], "Saved.\n");
        assert!(after[1].starts_with("max_tilt = 20\n"), "{after:?}");
        if !protected {
            assert!(after[0].contains("must be checked"), "{after:?}");
        }
        assert!(answer.starts_with("Error: The memory did not save"), "{answer}");
        assert!(
            !answer.contains("Type save to try again."),
            "contradicts restart: {answer}"
        );
        assert!(answer.contains("lost") && answer.ends_with(RESTART), "{answer}");
    }
}




