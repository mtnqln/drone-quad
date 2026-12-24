//! The USB text port, with a fake USB driver and a fake flash.
mod common;
use common::*;
use firmware::{
    board::{FLASH_PINS, PINS, USB_AF, USB_PINS},
    console::{Console, RESTART},
    sectors::Sectors,
    serial::{
        can_serve, device_mode_forced, motor_pins_free, Port, Text, FINISH_US, OUT, PACKET, TRIES,
    },
    setup::Refusal,
    *,
};
use settings::Error;
use std::collections::VecDeque;

/// Worst case on purpose: bytes typed before a disconnect stay in the chip and come later.
struct Usb {
    host: VecDeque<u8>,
    /// Accepted by the driver, not yet on the wire. 128 bytes, like the serial class.
    chip: Vec<u8>,
    seen: Vec<u8>,
    reading: bool,
    plugged: bool,
    connected: bool,
    /// Returns counts larger than the buffer, like a broken driver.
    liar: bool,
    calls: Vec<&'static str>,
}

impl Usb {
    fn new() -> Self {
        Self {
            host: VecDeque::new(),
            chip: Vec::new(),
            seen: Vec::new(),
            reading: true,
            plugged: true,
            connected: false,
            liar: false,
            calls: Vec::new(),
        }
    }
    fn count(&self, call: &str) -> usize {
        self.calls.iter().filter(|c| **c == call).count()
    }
}

impl Port for Usb {
    fn poll(&mut self) {
        self.calls.push("poll");
        if self.reading && self.plugged && self.connected {
            let n = self.chip.len().min(PACKET);
            self.seen.extend(self.chip.drain(..n));
        }
    }
    fn read(&mut self, bytes: &mut [u8]) -> usize {
        self.calls.push("read");
        let n = bytes.len().min(PACKET).min(self.host.len());
        for b in &mut bytes[..n] {
            *b = self.host.pop_front().unwrap();
        }
        if self.liar {
            usize::MAX
        } else {
            n
        }
    }
    fn write(&mut self, bytes: &[u8]) -> usize {
        self.calls.push("write");
        let n = bytes.len().min(128 - self.chip.len());
        self.chip.extend(&bytes[..n]);
        if self.liar {
            usize::MAX
        } else {
            n
        }
    }
    fn connect(&mut self, on: bool) {
        self.calls.push("connect");
        self.connected = on;
    }
    fn ready(&mut self) -> bool {
        self.calls.push("ready");
        self.plugged && self.connected
    }
    fn idle(&mut self) -> bool {
        self.calls.push("idle");
        self.chip.is_empty()
    }
}

struct Bench {
    usb: Usb,
    text: Text,
    console: Console,
    flash: Sectors<Fake>,
    memory: Memory,
}

impl Bench {
    fn new() -> Self {
        let memory = blank();
        let mut flash = Sectors::new(Fake::new(&memory));
        Self {
            usb: Usb::new(),
            text: Text::new(),
            console: Console::load(&mut flash),
            flash,
            memory,
        }
    }
    /// One loop slot. Checks that a slot does little.
    fn step(&mut self, armed: bool) -> bool {
        self.usb.calls.clear();
        let ran = self.text.step(
            armed,
            true,
            &mut self.usb,
            &mut self.console,
            &mut self.flash,
        );
        for call in ["poll", "read", "write", "connect", "ready"] {
            assert!(self.usb.count(call) <= 1, "{call} {:?}", self.usb.calls);
        }
        ran
    }
    fn steps(&mut self, armed: bool, n: usize) -> usize {
        (0..n).filter(|_| self.step(armed)).count()
    }
    fn type_text(&mut self, text: &[u8]) {
        self.usb.host.extend(text);
    }
    /// Everything that came back after typing this.
    fn say(&mut self, text: &str) -> String {
        self.type_text(text.as_bytes());
        self.steps(false, 400);
        String::from_utf8(std::mem::take(&mut self.usb.seen)).unwrap()
    }
    fn max_tilt(&mut self) -> String {
        let answer = self.say("read max_tilt\n");
        answer.lines().next().unwrap().to_owned()
    }
}

#[test]
fn a_line_gets_its_answer() {
    let mut b = Bench::new();
    let answer = b.say("read max_tilt\r\n");
    assert!(answer.starts_with("max_tilt = 50\n"), "{answer}");
    assert!(b.usb.connected);
}

#[test]
fn a_long_answer_leaves_in_packets_and_the_next_line_waits() {
    let mut b = Bench::new();
    b.type_text(b"list\nread arm\n");
    let mut steps = 0;
    while b.usb.seen.len() < 300 {
        b.step(false);
        steps += 1;
        assert!(steps < 50);
    }
    assert!(steps >= 300 / PACKET, "one packet per slot");
    b.steps(false, 100);
    let all = String::from_utf8(b.usb.seen.clone()).unwrap();
    let (list, rest) = all.split_at(all.rfind("arm = 5\n").unwrap());
    assert!(
        list.starts_with("roll = ") && list.contains("Type list"),
        "{list}"
    );
    assert!(rest.starts_with("arm = 5\n") && !rest.contains("roll ="));
}

#[test]
fn nothing_touches_usb_while_armed() {
    let mut b = Bench::new();
    b.say("read arm\n");
    b.type_text(b"write max_tilt 20\nconfirm\nsave\n");
    b.usb.calls.clear();
    b.text
        .step(true, false, &mut b.usb, &mut b.console, &mut b.flash);
    assert_eq!(
        b.usb.calls,
        ["connect"],
        "disconnect even without time left"
    );
    assert!(!b.usb.connected);
    for _ in 0..10_000 {
        assert!(!b.step(true));
        assert!(b.usb.calls.is_empty(), "{:?}", b.usb.calls);
    }
    assert!(!b.flash.used());
    assert_eq!(*b.memory.borrow(), [[0xff; KEPT]; 2]);
}

#[test]
fn text_from_before_arming_never_runs_later() {
    let mut b = Bench::new();
    b.say("write max_tilt 20");
    b.type_text(b"\nwrite max_tilt 30\nwrite max_ti");
    b.steps(true, 3);
    b.type_text(b"lt 40\n");
    assert_eq!(b.steps(false, 100), 0, "{:?}", b.usb.seen);
    assert_eq!(b.max_tilt(), "max_tilt = 50");
}

#[test]
fn a_long_stale_text_is_dropped_too() {
    let mut b = Bench::new();
    b.say("read arm\n");
    b.type_text("write max_tilt 20\n".repeat(50).as_bytes());
    b.steps(true, 1);
    assert_eq!(b.steps(false, 100), 0);
    assert_eq!(b.max_tilt(), "max_tilt = 50");
}

#[test]
fn no_usb_call_without_time_left() {
    let mut b = Bench::new();
    b.type_text(b"read arm\n");
    for _ in 0..1000 {
        b.usb.calls.clear();
        let ran = b
            .text
            .step(false, false, &mut b.usb, &mut b.console, &mut b.flash);
        assert!(!ran && b.usb.calls.is_empty());
    }
    assert!(b.say("").starts_with("arm = 5\n"));
}

#[test]
fn unplugging_drops_the_half_line_and_the_answer() {
    let mut b = Bench::new();
    b.usb.reading = false;
    b.say("list\nwrite max_tilt 4");
    assert!(b.usb.seen.is_empty());
    b.usb.plugged = false;
    b.steps(false, 5);
    b.usb.chip.clear();
    b.usb.host.clear();
    b.usb.plugged = true;
    b.usb.reading = true;
    // The computer opens the port before a human can type.
    b.steps(false, 3);
    let answer = b.say("0\nread max_tilt\n");
    assert!(answer.starts_with("Error: Unknown command"), "{answer}");
    assert!(answer.contains("max_tilt = 50\n"), "{answer}");
    assert!(!answer.contains("roll ="), "old answer sent: {answer}");
}

#[test]
fn a_computer_that_never_reads_only_blocks_the_text() {
    let mut b = Bench::new();
    b.usb.reading = false;
    b.type_text(b"list\nwrite max_tilt 20\n");
    assert!(b.step(false));
    for _ in 0..10_000 {
        assert!(!b.step(false));
        assert_eq!(b.usb.count("read"), 0, "nothing more is read");
    }
    b.usb.reading = true;
    b.steps(false, 100);
    let seen = String::from_utf8(std::mem::take(&mut b.usb.seen)).unwrap();
    assert!(
        seen.starts_with("roll = ") && seen.contains("Changed."),
        "{seen}"
    );
    assert_eq!(b.max_tilt(), "max_tilt = 20");
}

/// Broken messages and a flood of them: answers are errors, nothing changes.
#[test]
fn a_flood_or_a_broken_message_changes_nothing() {
    let mut b = Bench::new();
    for line in [
        &b"\xff\xfe\n"[..],
        b"write max_tilt 5\x00\n",
        b"write max_tilt 66\n",
        b"write max_tilt 9\n",
        b"write max_tilt\n",
        b"confirm now\n",
        b"save\n",
        b"\x00\n",
    ] {
        b.type_text(line);
        b.steps(false, 50);
        let answer = String::from_utf8(std::mem::take(&mut b.usb.seen)).unwrap();
        assert!(answer.starts_with("Error: "), "{line:?} {answer}");
    }
    let alphabet = b"\n\r\0 \x7f\x80\xff~0123456789-,";
    let mut seed = 12345u32;
    let flood: Vec<u8> = (0..200_000)
        .map(|_| {
            seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
            alphabet[(seed >> 16) as usize % alphabet.len()]
        })
        .collect();
    b.type_text(&flood);
    let mut steps = 0;
    while !b.usb.host.is_empty() {
        b.step(false);
        b.usb.seen.clear();
        steps += 1;
        assert!(steps < 1_000_000);
    }
    assert!(steps > flood.len() / PACKET, "at most one packet per slot");
    b.steps(false, 100);
    b.usb.seen.clear();
    assert_eq!(b.max_tilt(), "max_tilt = 50");
    assert_eq!(
        b.console.arming(),
        Err(Refusal::Settings(Error::NotConfirmed))
    );
    assert!(!b.flash.used());
    assert_eq!(*b.memory.borrow(), [[0xff; KEPT]; 2]);
}

#[test]
fn a_broken_driver_count_cannot_panic() {
    let mut b = Bench::new();
    b.usb.liar = true;
    b.type_text(b"list\nread arm\n");
    b.steps(false, 200);
    b.text.queue(RESTART);
    b.text.finish(&mut b.usb, || 0);
}

#[test]
fn a_cable_alone_never_allows_arming() {
    let mut b = Bench::new();
    let refused = |b: &Bench, e| assert_eq!(b.console.arming(), Err(Refusal::Settings(e)));
    refused(&b, Error::NotConfirmed);
    b.say("write max_tilt 40\n");
    refused(&b, Error::NotConfirmed);
    b.say("confirm\n");
    refused(&b, Error::NotSaved);
    b.usb.plugged = false;
    b.steps(false, 10);
    b.usb.plugged = true;
    b.steps(false, 3);
    refused(&b, Error::NotSaved);
    b.say("write max_tilt 41\n");
    refused(&b, Error::NotConfirmed);
}

/// The answer and the restart text both leave before the restart, or the time limit ends the wait.
#[test]
fn after_a_save_the_answer_leaves_within_a_time_limit() {
    for reading in [true, false] {
        let mut b = Bench::new();
        b.say("write max_tilt 40\nconfirm\n");
        b.usb.reading = reading;
        b.type_text(b"save\n");
        let mut ran = false;
        for _ in 0..10 {
            ran |= b.step(false);
            if ran {
                break;
            }
        }
        assert!(ran && b.flash.used());
        b.text.queue(RESTART);
        let mut clock = 0u32;
        let calls = std::cell::Cell::new(0u32);
        let sent = b.text.finish(&mut b.usb, || {
            calls.set(calls.get() + 1);
            clock = clock.wrapping_add(7);
            clock
        });
        assert_eq!(sent, reading);
        let seen = String::from_utf8(b.usb.seen.clone()).unwrap();
        if reading {
            assert_eq!(seen, format!("Saved.\n{RESTART}"));
            assert!(calls.get() < 100);
        } else {
            assert!(seen.is_empty());
            let waited = 7 * calls.get();
            assert!((FINISH_US..FINISH_US + 100).contains(&waited), "{waited}");
        }
        assert!((loaded(&b.memory).mapping.max_tilt - 0.40).abs() < 1e-6);
    }
}

#[test]
fn a_stopped_clock_cannot_hold_the_restart() {
    let mut b = Bench::new();
    b.usb.reading = false;
    b.text.queue("Saved.\n");
    b.usb.calls.clear();
    assert!(!b.text.finish(&mut b.usb, || 5));
    assert!(b.usb.count("poll") <= TRIES as usize);
}

#[test]
fn the_longest_answer_and_the_restart_text_fit() {
    let mut b = Bench::new();
    b.usb.reading = false;
    b.say("list\n");
    b.text.queue(RESTART);
    b.usb.reading = true;
    assert!(b.text.finish(&mut b.usb, || 0));
    let seen = String::from_utf8(b.usb.seen.clone()).unwrap();
    assert!(
        seen.starts_with("roll = ") && seen.ends_with(RESTART),
        "{seen}"
    );
    assert!(seen.len() <= OUT);
}

// Board facts for USB.

#[test]
fn the_usb_clock_is_48_mhz() {
    let vco = board::HSE / PLL_M * PLL_N;
    assert_eq!(vco / PLL_Q, 48_000_000);
    assert_eq!(USB_CLOCK, 48_000_000);
    assert_eq!(CPU, 168_000_000);
    // RM0090: VCO output 100 to 432 MHz, PLLQ 2 to 15. From memory, not verified.
    assert!((100_000_000..=432_000_000).contains(&vco));
    assert!((2..=15).contains(&PLL_Q));
    let hw = include_str!("../src/hw/mod.rs");
    assert!(hw.contains("PLL_Q << 24"), "the clock setup uses PLL_Q");
}

#[test]
fn usb_has_its_own_pins_and_leaves_the_motor_pins_alone() {
    assert_eq!(USB_PINS, [(0, 11), (0, 12)]);
    assert_eq!(USB_AF, 10);
    for pin in USB_PINS {
        assert!(!PINS.contains(&pin));
        assert!(!FLASH_PINS.unwrap().contains(&pin));
    }
    // PA8 is SOF, PA9 is VBUS sensing and PA10 is ID of the USB core; all three are motor pads.
    assert!(
        PINS[..4].contains(&(0, 8)) && PINS[..4].contains(&(0, 9)) && PINS[..4].contains(&(0, 10))
    );
    let novbussens = 1 << 21;
    let pwrdwn = 1 << 16;
    assert!(motor_pins_free(novbussens | pwrdwn));
    assert!(!motor_pins_free(pwrdwn));
    for bit in [18, 19, 20] {
        assert!(!motor_pins_free(novbussens | pwrdwn | 1 << bit), "{bit}");
    }
    let fdmod = 1 << 30;
    assert!(device_mode_forced(fdmod));
    assert!(!device_mode_forced(0));
    for bit in [8, 9, 29] {
        assert!(!device_mode_forced(fdmod | 1 << bit), "{bit}");
    }
    assert!(can_serve(0) && can_serve(85) && !can_serve(86));
    let hw_text = include_str!("../src/hw/text.rs");
    assert!(hw_text.contains("motor_pins_free") && hw_text.contains("device_mode_forced"));
    assert!(hw_text.contains("USB_PINS") && !hw_text.contains("PINS["));
}

#[test]
fn arming_drops_a_half_sent_answer() {
    let mut b = Bench::new();
    b.usb.reading = false;
    b.say("list\n");
    assert!(b.usb.seen.is_empty());
    b.steps(true, 1);
    b.usb.chip.clear();
    b.usb.reading = true;
    b.steps(false, 100);
    assert!(b.usb.seen.is_empty(), "{:?}", b.usb.seen);
    assert_eq!(b.max_tilt(), "max_tilt = 50");
}

#[test]
fn finish_handles_microsecond_rollover() {
    let mut b = Bench::new();
    b.usb.reading = false;
    b.text.queue("Saved.\n");
    let mut clock = u32::MAX - 20;
    let calls = std::cell::Cell::new(0u32);
    assert!(!b.text.finish(&mut b.usb, || {
        calls.set(calls.get() + 1);
        clock = clock.wrapping_add(13);
        clock
    }));
    let waited = 13 * (calls.get() - 1);
    assert!((FINISH_US..FINISH_US + 100).contains(&waited), "{waited}");
}

#[test]
fn a_panic_drives_the_motor_pads_low() {
    let hw = include_str!("../src/hw/mod.rs");
    assert!(hw.contains("fn panic(_: &core::panic::PanicInfo) -> ! {\n    halt()\n}"));
    assert!(
        hw.contains("pub fn halt() -> ! {\n    cortex_m::interrupt::disable();\n    inactive();")
    );
    assert!(hw.contains("for &p in &PINS[..4] {\n        level(p, false);\n        mode(p, 1)"));
}
