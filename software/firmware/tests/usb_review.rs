//! Independent safety review of the USB text port (issue 91).
//! Each defect test failed before its fix.
mod common;
use common::*;
use drivers::icm42688::Sample;
use firmware::{
    console::{Console, RESTART},
    sectors::Sectors,
    serial::{can_serve, can_serve_slot, LinkState, Port, Text, DISCONNECT_POLLS, PACKET},
    *,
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
        self.text.step(
            armed,
            true,
            &mut self.usb,
            &mut self.console,
            &mut self.flash,
        )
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
    assert_eq!(
        b.steps(false, 20),
        0,
        "queued no-DTR command ran: {:?}",
        b.usb.seen
    );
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
        assert!(
            answer.starts_with("Error: The memory did not save"),
            "{answer}"
        );
        assert!(
            !answer.contains("Type save to try again."),
            "contradicts restart: {answer}"
        );
        assert!(
            answer.contains("lost") && answer.ends_with(RESTART),
            "{answer}"
        );
    }
}

/// Defect 5 (Q2): `main.rs` must skip USB on missed or overrun slots so consecutive slow USB steps
/// cannot starve the 2.89 ms minimum IWDG watchdog into resetting the board.
#[test]
fn slow_usb_cannot_starve_watchdog_across_consecutive_slots() {
    let main_rs = include_str!("../src/main.rs");
    assert!(
        main_rs.contains("can_serve_slot(timely, missed"),
        "main.rs serves USB even on missed/overrun slots where watchdog was not fed"
    );
    // Minimum IWDG timeout: (WATCHDOG_RELOAD + 1) * 4 / 47 kHz = 136 / 47 kHz ≈ 2893 us.
    let min_wd_us = (u64::from(WATCHDOG_RELOAD) + 1) * 4 * 1_000 / 47;
    let simulate = |use_slot_gate: bool| -> u64 {
        let mut fc = Supervisor::new(ready());
        let mut t = 125u64;
        let mut last = 0u64;
        let mut last_feed = 0u64;
        let mut max_gap = 0u64;
        for _ in 0..40 {
            let now = slot(t);
            if now == last {
                t += PERIOD;
                continue;
            }
            let missed = now != last + PERIOD;
            last = now;
            let sample = Sample {
                date_us: now - PERIOD,
                gyro: [(now / PERIOD % 2) as f32 * 1e-3; 3],
                accel: [0., 0., 9.81],
            };
            let out = fc.tick(now, Some(sample), false);
            let work_us = 50u64;
            let end = t + work_us;
            let timely = healthy(now, end, (work_us * (CPU as u64 / 1_000_000)) as u32);
            if !timely {
                fc.overrun();
            }
            if out.watchdog(timely, missed, end - now) {
                max_gap = max_gap.max(end - last_feed);
                last_feed = end;
            } else {
                max_gap = max_gap.max(end - last_feed);
            }
            let age = (end - now) as u32;
            let serve = if use_slot_gate {
                can_serve_slot(timely, missed, age)
            } else {
                can_serve(age)
            };
            t = if serve { end + 200 } else { now + PERIOD };
        }
        max_gap
    };
    assert!(
        simulate(false) > min_wd_us,
        "without gating, slow USB should starve watchdog past {min_wd_us} us"
    );
    assert!(
        simulate(true) <= 3 * PERIOD + 60,
        "with gating, watchdog must be fed every recovery slot"
    );
}

fn ibus(arm_on: bool) -> [u8; 32] {
    let mut bytes = [0; 32];
    bytes[..2].copy_from_slice(&[0x20, 0x40]);
    for (i, pair) in bytes[2..30].as_chunks_mut::<2>().0.iter_mut().enumerate() {
        let v: u16 = match i {
            2 => 1000,
            4 if arm_on => 2000,
            _ => 1500,
        };
        pair.copy_from_slice(&v.to_le_bytes());
    }
    let sum = bytes[..30].iter().fold(u16::MAX, |a, b| a - u16::from(*b));
    bytes[30..].copy_from_slice(&sum.to_le_bytes());
    bytes
}

/// Q2: a single USB overrun on the ground resets rest/radio (does NOT lock kernel in Stop);
/// repeating overruns every < 1.1 s make arming impossible while traffic persists.
#[test]
fn ground_overrun_recovers_after_single_miss_but_periodic_overruns_block_arming() {
    let mut fc = Supervisor::new(ready());
    let mut now = 0u64;
    let mut tick = |fc: &mut Supervisor, gap: u64, on: bool| -> Option<[f32; 4]> {
        now += gap;
        let mut bytes = ibus(on).into_iter();
        fc.read_radio(now, || bytes.next());
        let s = Sample {
            date_us: now - PERIOD,
            gyro: [(now / PERIOD % 2) as f32 * 1e-3; 3],
            accel: [0., 0., 9.81],
        };
        fc.tick(now, Some(s), false).motors
    };
    // Periodic missed slot every 0.9 s keeps resetting the 1.1 s rest+radio window.
    for _ in 0..3 {
        for _ in 0..7200 {
            assert!(tick(&mut fc, PERIOD, false).is_none());
        }
        assert!(tick(&mut fc, 2 * PERIOD, false).is_none());
    }
    assert!(
        tick(&mut fc, PERIOD, true).is_none(),
        "must not arm after periodic overruns"
    );
    // Once overruns stop, 1.1 s (8800+ ticks) of clean disarmed slots lets it arm normally.
    for _ in 0..9000 {
        assert!(tick(&mut fc, PERIOD, false).is_none());
    }
    assert!(
        tick(&mut fc, PERIOD, true).is_some(),
        "single overrun must not lock drone"
    );
}

/// Q7 & Q8: CR, LF, and CR LF all run one command cleanly, and README example commands work.
#[test]
fn line_endings_and_readme_commands_work() {
    let mut b = ReviewBench::new();
    assert!(b.say("read arm\r").starts_with("arm = 5\n"));
    assert!(b.say("read arm\n").starts_with("arm = 5\n"));
    assert!(b.say("read arm\r\n").starts_with("arm = 5\n"));
    assert_eq!(b.say("\r\n"), "");
    assert!(b.say("write max_tilt 40\n").starts_with("Changed."));
    assert!(b
        .say("write roll 2 normal, pitch 1 normal\n")
        .starts_with("Changed."));
    assert!(b.say("reset\n").starts_with("Back to the defaults."));
}

#[test]
fn live_fits_one_command_slot_and_drains_in_packets() {
    let mut b = ReviewBench::new();
    b.usb.push_packet(b"live\n");
    assert!(!b.text.step_with_live(
        false,
        false,
        &mut b.usb,
        &mut b.console,
        &mut b.flash,
        || panic!("no snapshot outside the USB slot")
    ));
    b.console.set_battery(1365, Default::default());
    let sample = || live::Live {
        tilt: Some([i16::MIN; 2]),
        gyro: Some([i16::MIN; 3]),
        sticks: Some([-100, -100, -100, 100]),
        link: Some(drivers::radio::Link::Good),
        assist: true,
        ..Default::default()
    };
    assert!(b.text.step_with_live(
        false,
        true,
        &mut b.usb,
        &mut b.console,
        &mut b.flash,
        || Some(sample())
    ));
    assert_eq!(b.steps(false, 10), 0);
    let s = std::str::from_utf8(&b.usb.seen).unwrap();
    assert!(s.contains("tilt_deg=-32768,-32768 gyro_dps=-32768,-32768,-32768 sticks_pct=-100,-100,-100,100 arm=0 assist=1 link=good failsafe=0"));
    assert!(s.contains("battery_mv=12100 "));
    assert!(s.ends_with("block=unconfirmed,calibrating\n") && s.len() <= console::ANSWER);
    b.usb.seen.clear();
    b.usb.push_packet(b"live\n");
    assert!(!b.text.step_with_live(
        true,
        true,
        &mut b.usb,
        &mut b.console,
        &mut b.flash,
        || panic!()
    ));
    assert_eq!(b.steps(false, 10), 0);
    assert!(b.usb.seen.is_empty());
}

#[test]
fn live_with_every_reason_at_once_fits_the_answer() {
    let mut reasons = drivers::arming::ReasonSet::EMPTY;
    for r in drivers::arming::REASONS {
        reasons.add(r.reason);
    }
    let mut b = ReviewBench::new();
    b.console.set_battery(4095, Default::default());
    b.usb.push_packet(b"live\n");
    let full = live::Live {
        tilt: Some([i16::MIN; 2]),
        gyro: Some([i16::MIN; 3]),
        sticks: Some([i16::MIN; 4]),
        link: Some(drivers::radio::Link::Good),
        reasons,
        ..Default::default()
    };
    b.text.step_with_live(
        false,
        true,
        &mut b.usb,
        &mut b.console,
        &mut b.flash,
        || Some(full),
    );
    b.steps(false, 20);
    let s = std::str::from_utf8(&b.usb.seen).unwrap();
    let block = s.trim_end().split("block=").nth(1).unwrap();
    assert_eq!(
        block.split(',').count(),
        drivers::arming::REASONS.len(),
        "{s}"
    );
    assert!(
        s.ends_with('\n') && s.len() < console::ANSWER / 2,
        "{}",
        s.len()
    );
}
