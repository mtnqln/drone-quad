//! Independent adversarial tests for the Crossfire board (issue 229). Each finding failed before its
//! fix. `REVIEW.md` gives the decision for each one.
mod common;
use board_f103::{
    chain::{Board, Io, Read},
    select_hse, RxByte, PERIOD_US,
};
use drivers::arming::{Reason, State};
use fixed::{Mode, Slow};

/// 1.05 s with the switch off: the radio must be steady for 1 s before arming.
const OFF: u32 = 2100;

#[derive(Default)]
struct RigBus {
    now: u64,
    reading: Option<Read>,
    closed: bool,
    pulse_busy_until: u64,
    pulse_us: u64,
    motors: [u16; 4],
    motor_calls: u32,
    fed: bool,
    recovered: bool,
    started_accel: bool,
}

impl Io for RigBus {
    fn now_us(&self) -> u64 {
        self.now
    }
    fn start(&mut self, read: Read) -> bool {
        if self.closed {
            return false;
        }
        assert_eq!(self.reading.replace(read), None, "bus collision");
        if read == Read::Accel {
            self.started_accel = true;
        }
        true
    }
    fn recover(&mut self) {
        self.closed = true;
        self.reading = None;
        self.recovered = true;
    }
    fn motors(&mut self, values: [u16; 4]) -> bool {
        if self.now < self.pulse_busy_until {
            return false;
        }
        if self.pulse_us > 0 {
            self.pulse_busy_until = self.now + self.pulse_us;
        }
        self.motors = values;
        self.motor_calls += 1;
        true
    }
    fn feed(&mut self) {
        self.fed = true;
    }
}

struct Rig {
    board: Board,
    slow: Slow,
    bus: RigBus,
    t: u64,
    ticks: u64,
    channels: [u16; 6],
    flags: u8,
    send_radio: bool,
    fail_accel: bool,
    skip_slow: bool,
}

impl Rig {
    fn new() -> Self {
        let (board, slow) = Board::new(1_000_000).unwrap();
        Self {
            board,
            slow,
            bus: RigBus {
                now: 1_000_000,
                ..RigBus::default()
            },
            t: 1_000_000,
            ticks: 0,
            channels: [1500, 1500, 1000, 1500, 1000, 1000],
            flags: 0,
            send_radio: true,
            fail_accel: false,
            skip_slow: false,
        }
    }

    fn gyro_bytes(&self) -> [u8; 7] {
        [0, 5, 0, 5, 0, (5 ^ (self.ticks % 2)) as u8, 0]
    }

    fn accel_bytes(&self) -> [u8; 7] {
        [1, 0, 1, 0, 1, 8, (self.ticks % 2) as u8]
    }

    fn finish_read(&mut self) {
        let Some(read) = self.bus.reading.take() else {
            return;
        };
        let bytes = match read {
            Read::Gyro => Some(self.gyro_bytes()),
            Read::Accel if self.fail_accel => None,
            Read::Accel => Some(self.accel_bytes()),
        };
        self.board.complete(bytes, &mut self.bus);
    }

    fn drain_slow(&mut self) {
        if self.skip_slow {
            return;
        }
        while let Some(job) = self.board.pop() {
            if let Some(d) = self.slow.slow(job) {
                self.board.publish(d, &mut self.bus);
            }
        }
    }

    fn tick(&mut self) {
        self.t += PERIOD_US;
        self.ticks += 1;
        self.bus.now = self.t;
        self.bus.fed = false;
        self.bus.recovered = false;
        self.bus.started_accel = false;
        self.bus.motor_calls = 0;
        let mut rx = Vec::new();
        if self.send_radio && self.ticks.is_multiple_of(20) {
            rx.extend(common::frame(self.channels, self.flags));
        }
        let rx = rx.into_iter().map(|byte| RxByte {
            byte,
            damaged: false,
        });
        self.bus.now = self.t + 2;
        self.board.timer(rx, &mut self.bus);
        self.bus.now = self.t + 253;
        self.finish_read();
        self.bus.now = self.t + 485;
        self.finish_read();
        if self.bus.closed {
            self.bus.closed = false;
            self.bus.now = self.t + 490;
            self.board.repaired(&mut self.bus);
        }
        self.drain_slow();
    }

    fn ticks(&mut self, n: u32) {
        for _ in 0..n {
            self.tick();
        }
    }

    fn flying() -> Self {
        let mut r = Self::new();
        r.ticks(OFF);
        r.channels[4] = 2000;
        r.ticks(120);
        assert_eq!(r.board.mode, Mode::Pilot);
        r.channels[2] = 1500;
        r.ticks(120);
        assert_ne!(r.bus.motors, [0; 4]);
        r
    }
}

#[test]
fn finding_1_late_tick_sticks_waiting_and_latches_fast_failed_in_flight() {
    let mut r = Rig::flying();
    // Ensure we start with no accel pending, and accel will be due on the next tick.
    if r.ticks.is_multiple_of(2) {
        r.tick();
    }
    assert_eq!(r.bus.reading, None);

    // TIM3_IRQ delayed by 360 us (< 1 tick; README claims 1..3 lost ticks fly on).
    r.t += PERIOD_US;
    r.ticks += 1;
    let delayed = r.t + 360;
    r.bus.now = delayed;
    r.bus.motor_calls = 0;
    r.board.timer(core::iter::empty(), &mut r.bus);
    // Too late for a reading: this tick flies at once with the last gyro. The proof asserted here,
    // and below, the readings that made the defect.
    assert_eq!((r.bus.reading, r.bus.motor_calls), (None, 1));

    // Next tick arrives 140 us later.
    r.t += PERIOD_US;
    r.ticks += 1;
    r.bus.now = r.t;
    r.board.timer(core::iter::empty(), &mut r.bus);

    r.bus.now = r.t + 213;
    r.finish_read();
    assert_eq!(r.bus.reading, Some(Read::Accel));
    r.bus.now = r.t + 350;
    r.board.timer(core::iter::empty(), &mut r.bus);
    r.bus.now = r.t + 478;
    r.finish_read();
    // One fast part per tick, and no second gyro.
    assert_eq!((r.bus.reading, r.bus.motor_calls), (None, 2));
    r.drain_slow();
    r.ticks(4);

    assert_eq!(
        r.board.mode,
        Mode::Pilot,
        "a 360 us TIM3 delay latched Fast failed and cut motors in flight"
    );
    assert_ne!(r.bus.motors, [0; 4]);
    assert!(r.bus.fed);
}

#[test]
fn finding_2_arming_with_throttle_up_starts_motors_when_stick_is_lowered() {
    let mut r = Rig::new();
    // Arm switch seen OFF once on the ground.
    r.channels = [1500, 1500, 1000, 1500, 1000, 1000];
    r.ticks(OFF);
    assert_eq!(r.board.mode, Mode::Idle);

    // Pilot raises throttle to 50 % and flips arm switch ON -> must refuse AND latch blocked.
    r.channels = [1500, 1500, 1500, 1500, 2000, 1000];
    r.ticks(100);
    assert_eq!(r.board.mode, Mode::Idle);

    // Pilot lowers throttle to 0 % while arm switch is STILL ON.
    // Must stay disarmed until arm switch is turned OFF first.
    r.channels = [1500, 1500, 1000, 1500, 2000, 1000];
    r.ticks(100);
    assert_eq!(
        r.board.mode,
        Mode::Idle,
        "lowering throttle with arm switch left ON armed immediately"
    );
    assert_eq!(r.board.state(), State::Blocked(Reason::Throttle));
    r.channels[4] = 1000;
    r.ticks(100);
    r.channels[4] = 2000;
    r.ticks(100);
    assert_eq!(r.board.mode, Mode::Pilot);
}

#[test]
fn finding_2b_arming_with_ch6_assist_switch_on_is_not_refused() {
    let mut r = Rig::new();
    r.channels = [1500, 1500, 1000, 1500, 1000, 2000];
    r.ticks(OFF);
    r.channels[4] = 2000;
    r.ticks(100);
    assert_eq!(r.board.mode, Mode::Idle, "armed with CH6 assist switch ON");
    assert_eq!(r.board.state(), State::Blocked(Reason::Assist));
}

#[test]
fn finding_3_accel_age_out_latches_slow_failed_even_after_recovery() {
    let mut r = Rig::flying();

    // Lose accel for 3.5 ms (> MAX_AGE = 2500 us) so Fast clears s.accel_valid while keeping accel_us.
    r.fail_accel = true;
    r.ticks(8);
    assert_eq!(r.board.mode, Mode::Stop);

    // The motors never restart alone.
    r.fail_accel = false;
    for _ in 0..2000 {
        r.tick();
        assert_eq!(r.bus.motors, [0; 4]);
    }
    assert_eq!(r.board.state(), State::Blocked(Reason::KernelStop));

    // Sensor recovers completely and pilot disarms on the ground.
    r.channels[2] = 1000;
    r.channels[4] = 1000;
    r.ticks(100);

    assert_eq!(
        r.board.mode,
        Mode::Idle,
        "transient >2.5 ms accel loss permanently latched Slow/Fast failed"
    );
    assert!(
        r.bus.fed,
        "watchdog remains unfed forever even after sensor recovered and pilot disarmed"
    );
    r.channels[4] = 2000;
    r.ticks(100);
    assert_eq!(r.board.mode, Mode::Pilot);
}

#[test]
fn finding_4_merged_ticks_misdate_stale_accel_past_max_age() {
    let mut r = Rig::flying();
    // Ensure a fresh accel read just started at t0 (r.t).
    while r.bus.reading.is_none() {
        r.t += PERIOD_US;
        r.ticks += 1;
        r.bus.now = r.t;
        r.board.timer(core::iter::empty(), &mut r.bus);
        r.finish_read();
        r.drain_slow();
    }
    assert_eq!(r.bus.reading, Some(Read::Accel));

    // TIM3_IRQ delayed by 4 periods (2000 us, within the 2500 us Slow budget) while accel is pending.
    r.t += 4 * PERIOD_US;
    r.ticks += 4;
    r.bus.now = r.t;
    r.board.timer(core::iter::empty(), &mut r.bus);

    // The accel captured at t0 is already 2000 us old.
    r.finish_read(); // Accel -> starts Gyro
    r.finish_read(); // Gyro -> fly() at t0 + 2000
    r.drain_slow();

    // Now fail accel for 4 more ticks (+2000 us): at t0 + 4000 the real accel is 4000 us old
    // (1500 us past MAX_AGE = 2500 us), Fast must refuse it.
    r.fail_accel = true;
    r.ticks(4);

    assert_eq!(
        r.bus.motors, [0; 4],
        "4000 us-old accel was dated 1500 us into the future and bypassed MAX_AGE"
    );
}

#[test]
fn finding_5_tim3_irq_order_misses_late_accel_timeout_when_delayed_75_us() {
    let mut r = Rig::flying();
    // Advance until Read::Accel is pending at the end of a tick.
    while r.bus.reading != Some(Read::Accel) {
        r.t += PERIOD_US;
        r.ticks += 1;
        r.bus.now = r.t;
        r.board.timer(core::iter::empty(), &mut r.bus);
        r.finish_read();
        r.drain_slow();
    }

    // Read::Accel hangs; TIM3_IRQ arrives 75 us late with both tick and late_accel flags set.
    r.t += PERIOD_US;
    r.ticks += 1;
    r.bus.now = r.t + 75;
    r.bus.recovered = false;
    r.bus.motor_calls = 0;
    r.board.timer(core::iter::empty(), &mut r.bus);

    assert!(
        r.bus.recovered && r.bus.motor_calls == 1,
        "hung Read::Accel missed its 70 us timeout and produced no motor update for this tick"
    );
}

#[test]
fn finding_9_select_hse_accepts_crystals_wrong_by_more_than_uart_and_clock_limits() {
    // 8.5 MHz crystal vs 8 MHz HSI (+6.25%): PLL x9 = 76.5 MHz (> 72 MHz), UART error > 4.76%.
    assert_eq!(select_hse(25_600, 27_200), None);
    // 12.7 MHz crystal vs 8 MHz HSI (+5.83%): PLL x6 = 76.2 MHz (> 72 MHz), UART error > 4.76%.
    assert_eq!(select_hse(25_600, 40_640), None);
}

#[test]
fn finding_10a_sbus_cannot_disarm_after_failsafe_with_bad_ch6() {
    let mut r = Rig::flying();
    r.flags = 0x08; // FAILSAFE
    r.ticks(60);
    assert_eq!(r.board.mode, Mode::Descent);

    // Link returns with arm OFF (1000) and unused CH6 out of range (2100).
    r.flags = 0;
    r.channels = [1500, 1500, 1000, 1500, 1000, 2100];
    r.ticks(100);
    assert_eq!(
        r.board.mode,
        Mode::Idle,
        "SbusInput ignores switch_off after failsafe when CH6 is out of range"
    );
}

#[test]
fn finding_10b_fast_path_disarm_is_unreachable_for_sbus() {
    // Without the slow part: the arming rules of the board stop the motors in the same fast part.
    let mut r = Rig::flying();
    r.channels[4] = 1000;
    // Send first switch-off frame (S-BUS steady check needs 2 agreeing frames).
    r.ticks(25);
    // Stall Slow right before the second switch-off frame finishes QUIET_US (1000 us).
    r.skip_slow = true;
    // Run 3 ticks (1.5 ms, within Slow MAX_AGE) while the second switch-off frame is decoded.
    let mut ticks_until_frame = 0;
    while ticks_until_frame < 25 {
        r.t += PERIOD_US;
        r.ticks += 1;
        ticks_until_frame += 1;
        r.bus.now = r.t;
        let mut rx = Vec::new();
        if r.ticks.is_multiple_of(20) {
            rx.extend(common::frame(r.channels, 0));
        }
        let rx = rx.into_iter().map(|byte| RxByte {
            byte,
            damaged: false,
        });
        r.bus.now = r.t;
        r.board.timer(rx, &mut r.bus);
        r.finish_read();
        r.finish_read();
        if r.ticks % 20 == 2 {
            // Two ticks (1000 us) after the 2nd switch-off frame: SbusInput now has enabled=false.
            assert_eq!(
                r.bus.motors, [0; 4],
                "Fast::fast() did not disarm immediately on S-BUS switch-off because age_us >= 1000"
            );
            break;
        }
        // Keep Slow caught up until just before the 2nd frame completes.
        if r.ticks % 20 != 1 {
            r.skip_slow = false;
            r.drain_slow();
            r.skip_slow = true;
        }
    }
}

/// The rule: a stop by the program lets the running pulse end. Only a fault cuts it (see the README).
/// After the stop no pulse that turns a motor starts, and the next tick sends the stop pulse.
#[test]
fn finding_11_after_a_stop_only_the_running_pulse_ends_and_the_next_tick_sends_stop() {
    let mut r = Rig::flying();
    // Realistic 250 us OneShot125 timer busy window (ARR = 9000 at 36 MHz).
    r.bus.pulse_us = 250;
    r.tick();

    // Drop one job (like tests/ground.rs) so Slow decides Mode::Stop on the next tick.
    r.skip_slow = true;
    r.tick();
    assert!(r.board.pop().is_some());
    r.skip_slow = false;

    // Next tick: Gyro finishes at +253 us and triggers a 250 us pulse (busy until +503 us).
    r.t += PERIOD_US;
    r.ticks += 1;
    r.bus.now = r.t;
    r.board.timer(core::iter::empty(), &mut r.bus);
    r.bus.now = r.t + 253;
    r.finish_read();
    assert_ne!(r.bus.motors, [0; 4]);

    // Slow finishes at +380 us and publishes Mode::Stop while the 250 us pulse is still running.
    r.bus.now = r.t + 380;
    let calls = r.bus.motor_calls;
    r.drain_slow();
    assert_eq!(r.board.mode, Mode::Stop);
    assert_eq!(r.bus.motor_calls, calls);
    r.finish_read();

    r.t += PERIOD_US;
    r.bus.now = r.t;
    r.board.timer(core::iter::empty(), &mut r.bus);
    r.bus.now = r.t + 253;
    r.finish_read();
    assert_eq!((r.bus.motors, r.bus.motor_calls), ([0; 4], calls + 1));
}

#[test]
fn finding_12_lost_accel_on_ground_skips_next_tick_retry() {
    let mut r = Rig::new();
    r.ticks(20);
    assert_eq!(r.board.mode, Mode::Idle);

    // Lose one accel reading on the ground.
    r.fail_accel = true;
    while !r.bus.started_accel {
        r.tick();
    }
    r.fail_accel = false;

    // On the very next tick, chain.rs claims "A lost reading is tried again at the next tick".
    r.tick();
    assert!(
        r.bus.started_accel,
        "lose(Accel) overwrote accel_us = time_us, skipping the next-tick retry on the ground"
    );
}

// --- Solid behavior confirmed during adversarial review ---

#[test]
fn solid_sbus_failsafe_flag_repeating_old_frames_enters_descent_and_cuts() {
    let mut r = Rig::flying();
    // Receiver keeps repeating old stick values (50 % throttle, arm ON) with FAILSAFE flag (0x08).
    r.flags = 0x08;
    r.ticks(60);
    assert_eq!(r.board.mode, Mode::Descent);
    // After hard 10 s descent limit without ground impact, motors cut.
    r.ticks(20_500);
    assert_eq!(r.board.mode, Mode::Cut);
    assert_eq!(r.bus.motors, [0; 4]);
    // Watchdog stays fed in Cut (no reset loop).
    assert!(r.bus.fed);
}

#[test]
fn solid_lost_inverter_never_arms_and_cuts_in_flight() {
    // Lost inverter holds PA3 LOW -> continuous Framing Error (0x00, damaged = true) every 120 us.
    let mut r = Rig::new();
    r.send_radio = false;
    for _ in 0..400 {
        r.t += PERIOD_US;
        r.ticks += 1;
        r.bus.now = r.t;
        let junk = (0..4).map(|_| RxByte {
            byte: 0x00,
            damaged: true,
        });
        r.bus.now = r.t;
        r.board.timer(junk, &mut r.bus);
        r.finish_read();
        r.finish_read();
        r.drain_slow();
        assert_eq!(r.board.mode, Mode::Idle);
    }

    // In flight, losing the inverter ages out the last frame in 500 ms -> Descent.
    let mut rf = Rig::flying();
    rf.send_radio = false;
    for _ in 0..1200 {
        rf.t += PERIOD_US;
        rf.ticks += 1;
        rf.bus.now = rf.t;
        let junk = (0..4).map(|_| RxByte {
            byte: 0x00,
            damaged: true,
        });
        rf.bus.now = rf.t;
        rf.board.timer(junk, &mut rf.bus);
        rf.finish_read();
        rf.finish_read();
        rf.drain_slow();
    }
    assert_eq!(rf.board.mode, Mode::Descent);
}

#[test]
fn solid_frozen_timer_stops_feeding_watchdog() {
    let mut r = Rig::flying();
    let frozen = r.t;
    for _ in 0..20 {
        r.bus.fed = false;
        r.bus.now = frozen;
        r.board.timer(core::iter::empty(), &mut r.bus);
        r.finish_read();
        assert!(!r.bus.fed);
    }
}
