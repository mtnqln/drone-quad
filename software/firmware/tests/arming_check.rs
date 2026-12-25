//! Independent check of every path from power-on to a turning motor,
//! across default, motors and motor-test images for both drones.
mod common;
use common::*;
use drivers::icm42688::{
    Bus, Config, Fault, Icm42688, Rotation, Sample, INIT_LIMIT_US, MAX_AGE_US,
};
use firmware::{
    console::Console,
    profile::{CURRENT, DRONE, GRAND_DRONE, PETIT_DRONE},
    setup::Setup,
    *,
};
use settings::{Flash, RECORD};

/// Writes a valid settings record directly into fake flash with an optional 4-byte drone tag.
struct RawSlot {
    memory: Memory,
    tag: [u8; 4],
}

impl Flash for RawSlot {
    fn read(&mut self, slot: usize, out: &mut [u8]) -> Option<()> {
        out.copy_from_slice(&self.memory.borrow()[slot][..out.len()]);
        Some(())
    }
    fn erase(&mut self, slot: usize) -> Option<()> {
        self.memory.borrow_mut()[slot].fill(0xff);
        Some(())
    }
    fn program(&mut self, slot: usize, bytes: &[u8]) -> Option<()> {
        let mut mem = self.memory.borrow_mut();
        mem[slot][..bytes.len()].copy_from_slice(bytes);
        mem[slot][RECORD..RECORD + 4].copy_from_slice(&self.tag);
        Some(())
    }
}

fn other_drone_tag() -> [u8; 4] {
    if cfg!(feature = "grand-drone") {
        *b"PETT"
    } else {
        *b"GRND"
    }
}

fn save_raw(memory: &Memory, tag: [u8; 4], lines: &[&str]) {
    let mut raw = RawSlot {
        memory: memory.clone(),
        tag,
    };
    let mut console = Console::load(&mut raw);
    for line in lines {
        let ans = console.line(line.as_bytes(), false, &mut raw);
        assert!(!ans.starts_with("Error"), "{line}: {ans}");
    }
}

fn ibus(channels: [u16; 6]) -> [u8; 32] {
    let mut bytes = [0; 32];
    bytes[..2].copy_from_slice(&[0x20, 0x40]);
    for (i, pair) in bytes[2..30].as_chunks_mut::<2>().0.iter_mut().enumerate() {
        pair.copy_from_slice(&channels.get(i).unwrap_or(&1500).to_le_bytes());
    }
    let sum = bytes[..30].iter().fold(u16::MAX, |a, b| a - u16::from(*b));
    bytes[30..].copy_from_slice(&sum.to_le_bytes());
    bytes
}

const OFF: [u16; 6] = [1500, 1500, 1000, 1500, 1000, 1000];
const ON: [u16; 6] = [1500, 1500, 1000, 1500, 2000, 1000];

struct Rig {
    fc: Supervisor,
    now: u64,
}

impl Rig {
    fn new(setup: Setup) -> Self {
        Self {
            fc: Supervisor::new(setup),
            now: 0,
        }
    }
    fn sample(&self, gyro: [f32; 3], accel: [f32; 3]) -> Sample {
        Sample {
            date_us: self.now - PERIOD,
            gyro,
            accel,
        }
    }
    fn live_sample(&self) -> Sample {
        self.sample([(self.now / PERIOD % 2) as f32 * 1e-3; 3], [0., 0., 9.81])
    }
    fn tick(&mut self, radio: Option<[u16; 6]>, sample: Option<Sample>, failed: bool) -> Output {
        self.now += PERIOD;
        let mut bytes = radio.map(ibus).into_iter().flatten();
        self.fc.read_radio(self.now, || bytes.next());
        let s = sample.map(|mut s| {
            if s.date_us == 0 {
                s.date_us = self.now - PERIOD;
            }
            s
        });
        self.fc.tick(self.now, s, failed)
    }
    fn live(&mut self, radio: Option<[u16; 6]>) -> Output {
        self.now += PERIOD;
        let mut bytes = radio.map(ibus).into_iter().flatten();
        self.fc.read_radio(self.now, || bytes.next());
        let s = self.live_sample();
        self.fc.tick(self.now, Some(s), false)
    }
    fn settle_and_disarm(&mut self, ch: [u16; 6]) {
        for _ in 0..9000 {
            assert!(self.live(Some(ch)).motors.is_none());
        }
    }
}

/// Proves Defect 1: confirmed settings saved by the other drone (or untagged legacy flash)
/// must refuse arming on this drone and must not load the other drone's sensor/motor map.
#[test]
fn other_drone_settings_in_flash_refuse_arming() {
    for (label, tag, saves) in [
        ("other drone 1 save", other_drone_tag(), 1),
        ("other drone 2 saves", other_drone_tag(), 2),
        ("untagged legacy flash", [0xff; 4], 1),
    ] {
        let memory = blank();
        for s in 0..saves {
            save_raw(
                &memory,
                tag,
                &[
                    &format!("write max_tilt {}", 30 + s),
                    "write motor_outputs 4 3 2 1",
                    "write sensor +y -x +z",
                    "confirm",
                    "save",
                ],
            );
        }
        let setup = loaded(&memory);
        assert!(
            setup.arming.is_err(),
            "{label} ({DRONE}): armed with wrong drone's flash settings"
        );
        // Defaults are loaded instead of the other drone's altered values.
        assert!((setup.mapping.max_tilt - 0.50).abs() < 1e-6, "{label}");
        // Cannot arm motors even with valid radio and switch edge.
        let mut rig = Rig::new(setup);
        rig.settle_and_disarm(OFF);
        assert!(rig.live(Some(ON)).motors.is_none(), "{label}");
        assert!(!rig.fc.armed());

        // Saving for this drone recovers cleanly in one save, even when both slots held the other drone.
        let ans = session(&memory, &["write max_tilt 40", "confirm", "save"]);
        assert_eq!(ans.last().unwrap(), "Saved.\n", "{label}: {ans:?}");
        let after = loaded(&memory);
        assert_eq!(after.arming, Ok(()), "{label}");
        assert!((after.mapping.max_tilt - 0.40).abs() < 1e-6);
    }
}

/// Proves Defect 2: assist switch (CH6) ON must block arming in flight images (BENCH.md step 5).
#[test]
fn assist_switch_on_blocks_arming() {
    let mut rig = Rig::new(ready());
    let off_assist = [1500, 1500, 1000, 1500, 1000, 2000];
    let on_assist = [1500, 1500, 1000, 1500, 2000, 2000];
    rig.settle_and_disarm(off_assist);
    // Attempt to arm with CH6 ON: must be refused.
    assert!(
        rig.live(Some(on_assist)).motors.is_none(),
        "armed with assist switch CH6 ON"
    );
    assert!(!rig.fc.armed());
    // Turning CH6 OFF while CH5 stays ON must remain blocked.
    for _ in 0..400 {
        assert!(rig.live(Some(ON)).motors.is_none());
    }
    // Cycling CH5 OFF then ON with CH6 OFF arms cleanly.
    assert!(rig.live(Some(OFF)).motors.is_none());
    assert!(rig.live(Some(ON)).motors.is_some());
    assert!(rig.fc.armed());
    // Once armed, turning CH6 ON does not cut motors.
    assert!(rig.live(Some(on_assist)).motors.is_some());
}

/// Proves Defect 4 in firmware Supervisor: switch OFF with a broken stick during post-failsafe
/// descent must cut motors immediately instead of running the 3 s descent.
#[test]
fn switch_off_with_broken_stick_after_failsafe_stops_descent() {
    let mut rig = Rig::new(ready());
    rig.settle_and_disarm(OFF);
    assert!(rig.live(Some(ON)).motors.is_some());
    // Raise throttle to enter flight.
    let flying = [1500, 1500, 1400, 1500, 2000, 1000];
    assert!(rig.live(Some(flying)).motors.is_some());
    // Failsafe frame starts 3 s descent.
    let failsafe = [1500, 1500, 900, 1500, 2000, 1000];
    let out = rig.live(Some(failsafe));
    let m = out.motors.expect("should be descending");
    assert!(m.into_iter().fold(0f32, f32::max) > 0.15);
    // Link returns with broken yaw (900) and valid arm switch OFF (1000).
    let broken_off = [1500, 1500, 1000, 900, 1000, 1000];
    let out = rig.live(Some(broken_off));
    assert!(
        out.motors.is_none(),
        "motors kept spinning after switch OFF with broken stick: {:?}",
        out.motors
    );
    assert!(!rig.fc.armed());
}

/// Proves Defect 3 end-to-end with Icm42688 + Supervisor: SPI MISO stuck high (0xFF) stops
/// motors within MAX_AGE_US (2.5 ms) in flight, not 50 ms.
#[test]
fn imu_miso_stuck_high_stops_supervisor_within_2500us() {
    struct FakeSpi {
        regs: [u8; 128],
        raw: [i16; 6],
        stuck_high: bool,
    }
    impl Default for FakeSpi {
        fn default() -> Self {
            let mut regs = [0; 128];
            regs[0x2d] = 0x10;
            regs[0x4c] = 0x30;
            regs[0x4d] = 0x91;
            regs[0x4f] = 6;
            regs[0x50] = 6;
            regs[0x75] = 0x47;
            Self {
                regs,
                raw: [0, 0, 2048, 0, 0, 0],
                stuck_high: false,
            }
        }
    }
    impl FakeSpi {
        fn sample(&mut self, tick: u64) {
            if self.regs[0x4e] == 0x0f {
                self.raw[3] = (tick % 2) as i16;
                for (i, v) in self.raw.iter().enumerate() {
                    self.regs[0x1f + 2 * i..0x21 + 2 * i].copy_from_slice(&v.to_be_bytes());
                }
                self.regs[0x2d] |= 8;
            }
        }
    }
    impl Bus for FakeSpi {
        fn read(&mut self, r: u8, out: &mut [u8]) -> Option<()> {
            if self.stuck_high {
                out.fill(0xff);
                return Some(());
            }
            let i = usize::from(r);
            out.copy_from_slice(&self.regs[i..i + out.len()]);
            if (i..i + out.len()).contains(&0x2d) {
                self.regs[0x2d] = 0;
            }
            Some(())
        }
        fn write(&mut self, r: u8, v: u8) -> Option<()> {
            if self.stuck_high {
                return Some(());
            }
            if r == 0x11 && v & 1 == 1 {
                self.regs[0x2d] = 0x10;
                self.regs[0x4e] = 0;
            } else {
                self.regs[usize::from(r)] = v;
            }
            Some(())
        }
    }

    let setup = ready();
    let mut imu = Icm42688::new(Config::new(HZ, Rotation::IDENTITY).unwrap());
    let mut bus = FakeSpi::default();
    let mut now = 0u64;
    loop {
        now += PERIOD;
        bus.sample(now / PERIOD);
        match imu.poll(&mut bus, now) {
            Ok(_) => break,
            Err(Fault::Starting) => assert!(now < 2 * INIT_LIMIT_US),
            Err(e) => panic!("{e:?}"),
        }
    }
    let mut fc = Supervisor::new(setup);
    for _ in 0..9000 {
        now += PERIOD;
        bus.sample(now / PERIOD);
        let mut bytes = ibus(OFF).into_iter();
        fc.read_radio(now, || bytes.next());
        let s = imu.poll(&mut bus, now).ok();
        assert!(fc.tick(now, s, false).motors.is_none());
    }
    // Arm and enter flight.
    for ch in [ON, [1500, 1500, 1400, 1500, 2000, 1000]] {
        now += PERIOD;
        bus.sample(now / PERIOD);
        let mut bytes = ibus(ch).into_iter();
        fc.read_radio(now, || bytes.next());
        let s = imu.poll(&mut bus, now).ok();
        assert!(fc.tick(now, s, false).motors.is_some());
    }
    // MISO floats high (0xFF): must stop within MAX_AGE_US (2500 us = 20 ticks).
    bus.stuck_high = true;
    let mut stopped_at = None;
    for i in 1..=25u64 {
        now += PERIOD;
        let mut bytes = ibus([1500, 1500, 1400, 1500, 2000, 1000]).into_iter();
        fc.read_radio(now, || bytes.next());
        let s = imu.poll(&mut bus, now).ok();
        if fc.tick(now, s, false).motors.is_none() {
            stopped_at = Some(i * PERIOD);
            break;
        }
    }
    assert!(
        stopped_at.is_some_and(|t| t <= MAX_AGE_US + PERIOD),
        "MISO 0xFF stopped at {stopped_at:?}"
    );
}

#[test]
fn pad_states_at_reset_boot_halt_save_and_default_image() {
    let hw = include_str!("../src/hw/mod.rs");
    let main_rs = include_str!("../src/main.rs");
    let sectors_hw = include_str!("../src/hw/sectors.rs");
    let output_hw = include_str!("../src/hw/output.rs");

    // hw::init drives motor pads low before enabling clocks, USB or IMU.
    let init_pos = hw.find("pub fn init()").unwrap();
    let inactive_call = hw[init_pos..].find("inactive();").unwrap();
    let wd_start = hw[init_pos..].find("WD.write(0, 0xcccc)").unwrap();
    assert!(inactive_call < wd_start);
    // level(p, false) before mode(p, 1) prevents a high glitch when switching from Hi-Z input.
    assert!(hw.contains("level(p, false);\n        mode(p, 1)"));
    // Every fault handler calls halt(), which disables IRQs and drives pads low.
    for handler in [
        "fn panic(",
        "fn HardFault(",
        "fn DefaultHandler(",
        "fn NonMaskableInt(",
    ] {
        let pos = hw.find(handler).unwrap();
        let end = (pos + 120).min(hw.len());
        assert!(hw[pos..end].contains("halt()"), "{handler}");
    }
    // Flash erase waits for ESC reply, drives pads low, then lengthens watchdog.
    let prep = sectors_hw.find("fn prepare(").unwrap();
    let delay_pos = sectors_hw[prep..].find("delay(").unwrap();
    let inact_pos = sectors_hw[prep..].find("inactive();").unwrap();
    let wd_pos = sectors_hw[prep..].find("lengthen_watchdog()").unwrap();
    assert!(delay_pos < inact_pos && inact_pos < wd_pos);
    // Default image does not compile or link hw::output at all.
    assert!(main_rs.contains("#[cfg(feature = \"motors\")]\n        hw::output::init();"));
    assert!(hw.contains("#[cfg(feature = \"motors\")]\npub mod output;"));
    // Output init sets pull-up and active-low CCER before BDTR.MOE, and restore verifies MODER.
    let moe = output_hw.find("t.write(0x44, 1 << 15);").unwrap();
    let ccer = output_hw.find("t.write(0x20, outputs(b));").unwrap();
    assert!(ccer < moe);
    assert!(output_hw.contains("if !restored(GPIO[pin.0 as usize].read(0), pin)"));
}

#[test]
fn restart_in_flight_never_rearms_motors() {
    // 1. Falling / tumbling after mid-air reset with arm switch STILL ON and throttle high.
    let mut rig = Rig::new(ready());
    let mid_air = [1500, 1500, 1600, 1500, 2000, 1000];
    for i in 1..=16_000u64 {
        let s = Sample {
            date_us: i * PERIOD,
            gyro: [2.0, -1.5, 0.8],
            accel: [0., 0., 0.],
        };
        let out = rig.tick(Some(mid_air), Some(s), false);
        assert!(out.motors.is_none());
        assert!(!rig.fc.armed());
    }
    // 2. Even if upright and still (e.g. landed / caught), switch STILL ON blocks arming forever.
    let mut rig = Rig::new(ready());
    for _ in 0..16_000 {
        assert!(rig.live(Some(ON)).motors.is_none());
        assert!(!rig.fc.armed());
    }
    // Only after switch OFF then ON with low throttle does it arm.
    assert!(rig.live(Some(OFF)).motors.is_none());
    assert!(rig.live(Some(ON)).motors.is_some());
}

#[test]
fn throttle_high_arm_on_and_tilted_at_power_on_cannot_arm() {
    // Arm switch ON at power on -> blocked forever.
    let mut rig = Rig::new(ready());
    for _ in 0..16_000 {
        assert!(rig.live(Some(ON)).motors.is_none());
    }
    // Throttle > 0.05 at power on -> blocked even after lowering throttle while switch stays ON.
    let mut rig = Rig::new(ready());
    let off_high = [1500, 1500, 1200, 1500, 1000, 1000];
    let on_high = [1500, 1500, 1060, 1500, 2000, 1000];
    rig.settle_and_disarm(off_high);
    assert!(rig.live(Some(on_high)).motors.is_none());
    for _ in 0..400 {
        assert!(rig.live(Some(ON)).motors.is_none());
    }
    assert!(rig.live(Some(OFF)).motors.is_none());
    assert!(rig.live(Some(ON)).motors.is_some());

    // Tilted > 0.4 rad after rest calibration -> arming refused, requires switch OFF then ON.
    let mut rig = Rig::new(ready());
    rig.settle_and_disarm(OFF);
    // Tilt 0.8 rad around roll while disarmed.
    for i in 1..=8000u64 {
        let a = 0.8 * i as f32 / 8000.;
        let (s, c) = a.sin_cos();
        let sample = Sample {
            date_us: rig.now,
            gyro: [0.8 + (i % 2) as f32 * 1e-4, 0., 0.],
            accel: [0., 9.81 * s, 9.81 * c],
        };
        assert!(rig.tick(Some(OFF), Some(sample), false).motors.is_none());
    }
    let (s, c) = 0.8f32.sin_cos();
    let tilted = Sample {
        date_us: rig.now,
        gyro: [1e-4, 0., 0.],
        accel: [0., 9.81 * s, 9.81 * c],
    };
    assert!(rig.tick(Some(ON), Some(tilted), false).motors.is_none());
    assert!(!rig.fc.armed());
}

#[test]
fn radio_lost_then_back_and_uart_short_low() {
    // 1. Ground radio loss cuts at once; returning radio with switch ON never rearms.
    let mut rig = Rig::new(ready());
    rig.settle_and_disarm(OFF);
    assert!(rig.live(Some(ON)).motors.is_some());
    for _ in 0..4001 {
        rig.live(None);
    }
    assert!(!rig.fc.armed());
    for _ in 0..10_000 {
        assert!(rig.live(Some(ON)).motors.is_none());
    }

    // 2. Flight radio loss recovers within 3 s, but stays cut after 3.5 s.
    let mut rig = Rig::new(ready());
    rig.settle_and_disarm(OFF);
    assert!(rig.live(Some(ON)).motors.is_some());
    let fly = [1500, 1500, 1400, 1500, 2000, 1000];
    assert!(rig.live(Some(fly)).motors.is_some());
    // Silent for 1.5 s -> descends, then recovers when radio returns.
    for _ in 0..12_000 {
        assert!(rig.live(None).motors.is_some());
    }
    assert!(rig.live(Some(fly)).motors.is_some());
    assert!(rig.fc.armed());
    // Silent for 3.6 s -> cuts after 3.5 s, and stays off when radio returns with switch ON.
    let mut cut = false;
    for _ in 0..29_000 {
        if rig.live(None).motors.is_none() {
            cut = true;
            break;
        }
    }
    assert!(cut);
    for _ in 0..10_000 {
        assert!(rig.live(Some(ON)).motors.is_none());
    }

    // 3. UART RX line shorted low (0x00 + framing error) never arms and stops armed drone.
    let mut ring = Ring::new();
    let mut fc = Supervisor::new(ready());
    for i in 1..=10_000u64 {
        let now = i * PERIOD;
        ring.receive(32 | 2, 0x00);
        fc.read_radio(now, || ring.pop());
        let s = Sample {
            date_us: now - PERIOD,
            gyro: [(i % 2) as f32 * 1e-3; 3],
            accel: [0., 0., 9.81],
        };
        assert!(fc.tick(now, Some(s), false).motors.is_none());
    }
    assert_eq!(ring.lost, 10_000);
}

#[test]
fn frozen_imu_in_flight_stops_after_50ms() {
    let mut rig = Rig::new(ready());
    rig.settle_and_disarm(OFF);
    assert!(rig.live(Some(ON)).motors.is_some());
    let fly = [1500, 1500, 1400, 1500, 2000, 1000];
    assert!(rig.live(Some(fly)).motors.is_some());
    // Freeze gyro at a constant value while timestamps keep advancing.
    let mut stopped = None;
    for i in 1..=500u64 {
        rig.now += PERIOD;
        let mut bytes = ibus(fly).into_iter();
        rig.fc.read_radio(rig.now, || bytes.next());
        let s = Sample {
            date_us: rig.now - PERIOD,
            gyro: [0.02, 0.0, 0.0],
            accel: [0., 0., 9.81],
        };
        if rig.fc.tick(rig.now, Some(s), false).motors.is_none() {
            stopped = Some(i * PERIOD);
            break;
        }
    }
    assert_eq!(stopped, Some(50_000));
    assert!(!rig.fc.armed());
}

#[test]
fn corrupt_settings_wrong_order_and_watchdog_limits() {
    // Corrupt duplicate motor_outputs or duplicate channels in flash -> Damaged, refuses arming.
    let memory = blank();
    session(&memory, &["confirm", "save"]);
    // Corrupt one byte in the stored record -> CRC mismatch.
    memory.borrow_mut()[0][10] ^= 0x01;
    assert!(loaded(&memory).arming.is_err());

    // DWT frozen (elapsed == 0) cannot pass healthy() -> cannot feed watchdog.
    assert!(!healthy(125, 130, 0));
    // Profile matches the selected drone.
    assert_eq!(
        CURRENT,
        if cfg!(feature = "grand-drone") {
            GRAND_DRONE
        } else {
            PETIT_DRONE
        }
    );
}

#[cfg(feature = "motors")]
#[test]
fn dshot_frames_at_start_stop_and_burst_idle() {
    use firmware::link::command;
    let mut rig = Rig::new(ready());
    rig.settle_and_disarm(OFF);
    // Disarmed -> DShot 0 (0x000f).
    let disarmed = rig.live(Some(OFF)).motors;
    assert_eq!(disarmed, None);
    let stop_word = command(None);
    assert_eq!(stop_word, 0x000f);
    assert_eq!(&burst([stop_word; 3])[16..], &[[0; 3]; 2]);

    // Armed at zero throttle -> DShot >= 48 (0x0609 at 0.0).
    let armed = rig.live(Some(ON)).motors.unwrap();
    for m in armed {
        let w = command(Some(m));
        assert_ne!(w, stop_word);
        assert!(controle::frames::dshot(w, true).unwrap().0 >= 48);
    }
    // Disarm -> None -> DShot 0 (0x000f).
    assert_eq!(rig.live(Some(OFF)).motors, None);
}

#[cfg(feature = "motor-test")]
mod motor_test_checks {
    use super::*;
    use firmware::{link::command, motor_test::*};

    fn run(test: &mut MotorTest, now: &mut u64, ch: [u16; 6], ticks: u64) -> Option<[f32; 4]> {
        let mut last = None;
        for _ in 0..ticks {
            *now += PERIOD;
            let mut bytes = ibus(ch).into_iter();
            test.read_radio(*now, || bytes.next());
            let s = Sample {
                date_us: *now - PERIOD,
                gyro: [0.; 3],
                accel: [0., 0., 9.81],
            };
            last = test.tick(*now, Some(s), false).motors;
        }
        last
    }

    /// Proves Defect 2 in motor-test image: CH6 (assist) ON must block arming.
    #[test]
    fn motor_test_assist_switch_on_blocks_arming() {
        let mut test = MotorTest::new(ready()).unwrap();
        let mut now = 0;
        let off_assist = [1500, 1500, 1000, 1500, 1000, 2000];
        let on_assist = [1500, 1500, 1000, 1500, 2000, 2000];
        run(&mut test, &mut now, off_assist, 8100);
        run(&mut test, &mut now, on_assist, 1);
        assert!(
            !test.running(),
            "motor-test armed with assist switch CH6 ON"
        );
        run(&mut test, &mut now, ON, 100);
        assert!(!test.running());
        run(&mut test, &mut now, OFF, 1);
        run(&mut test, &mut now, ON, 1);
        assert!(test.running());
    }

    #[test]
    fn motor_test_restart_and_dshot_frames() {
        let mut test = MotorTest::new(ready()).unwrap();
        let mut now = 0;
        // Switch already ON at restart/boot -> never starts.
        run(&mut test, &mut now, ON, 20_000);
        assert!(!test.running());
        // Switch OFF (1 s), then ON -> 2 s pause (all DShot 0), then 1 s M1 at 6 % only.
        run(&mut test, &mut now, OFF, 8100);
        assert_eq!(run(&mut test, &mut now, ON, PAUSE_US / PERIOD), None);
        let active = run(&mut test, &mut now, ON, 1).unwrap();
        let words = active.map(|m| command(Some(m)));
        assert_eq!(controle::frames::dshot(words[0], true), Some((168, false)));
        assert_eq!(&words[1..], &[0x000f; 3]);
        // Switch OFF stops at once.
        assert_eq!(run(&mut test, &mut now, OFF, 1), None);
        assert!(!test.running());
    }

    #[test]
    fn motor_test_miso_stuck_high_stops_within_2500us() {
        struct HighSpi {
            regs: [u8; 128],
            high: bool,
        }
        impl Bus for HighSpi {
            fn read(&mut self, r: u8, out: &mut [u8]) -> Option<()> {
                if self.high {
                    out.fill(0xff);
                    return Some(());
                }
                let i = usize::from(r);
                out.copy_from_slice(&self.regs[i..i + out.len()]);
                if (i..i + out.len()).contains(&0x2d) {
                    self.regs[0x2d] = 0;
                }
                Some(())
            }
            fn write(&mut self, r: u8, v: u8) -> Option<()> {
                if !self.high {
                    if r == 0x11 && v & 1 == 1 {
                        self.regs[0x2d] = 0x10;
                        self.regs[0x4e] = 0;
                    } else {
                        self.regs[usize::from(r)] = v;
                    }
                }
                Some(())
            }
        }
        let mut bus = HighSpi {
            regs: [0; 128],
            high: false,
        };
        bus.regs[0x2d] = 0x10;
        bus.regs[0x4c] = 0x30;
        bus.regs[0x4d] = 0x91;
        bus.regs[0x4f] = 6;
        bus.regs[0x50] = 6;
        bus.regs[0x75] = 0x47;
        let sample_tick = |b: &mut HighSpi| {
            if b.regs[0x4e] == 0x0f {
                b.regs[0x23..0x25].copy_from_slice(&2048i16.to_be_bytes());
                b.regs[0x2d] |= 8;
            }
        };
        let mut imu = Icm42688::new(Config::new(HZ, Rotation::IDENTITY).unwrap());
        let mut now = 0u64;
        loop {
            now += PERIOD;
            sample_tick(&mut bus);
            match imu.poll(&mut bus, now) {
                Ok(_) => break,
                Err(Fault::Starting) => assert!(now < 2 * INIT_LIMIT_US),
                Err(e) => panic!("{e:?}"),
            }
        }
        let mut test = MotorTest::new(ready()).unwrap();
        for _ in 0..8100 {
            now += PERIOD;
            sample_tick(&mut bus);
            let mut bytes = ibus(OFF).into_iter();
            test.read_radio(now, || bytes.next());
            let s = imu.poll(&mut bus, now).ok();
            test.tick(now, s, false);
        }
        for _ in 0..(PAUSE_US + RUN_US / 2) / PERIOD {
            now += PERIOD;
            sample_tick(&mut bus);
            let mut bytes = ibus(ON).into_iter();
            test.read_radio(now, || bytes.next());
            let s = imu.poll(&mut bus, now).ok();
            test.tick(now, s, false);
        }
        assert!(test.running());
        bus.high = true;
        let mut stopped = false;
        for _ in 0..=(MAX_AGE_US / PERIOD) + 2 {
            now += PERIOD;
            let mut bytes = ibus(ON).into_iter();
            test.read_radio(now, || bytes.next());
            let s = imu.poll(&mut bus, now).ok();
            if test.tick(now, s, false).motors.is_none() && !test.running() {
                stopped = true;
                break;
            }
        }
        assert!(stopped, "motor-test kept running with MISO stuck high");
    }
}

/// A gyro frozen before arming used to start the four motors for 50 ms.
#[test]
fn gyro_frozen_before_arming_never_starts_the_motors() {
    let mut rig = Rig::new(ready());
    // 1.125 s of identical frozen gyro on the ground while disarmed.
    for _ in 0..9000 {
        rig.now += PERIOD;
        let mut bytes = ibus(OFF).into_iter();
        rig.fc.read_radio(rig.now, || bytes.next());
        let frozen = Sample {
            date_us: rig.now - PERIOD,
            gyro: [0.04, 0.0, 0.0],
            accel: [0., 0., 9.81],
        };
        assert!(rig.fc.tick(rig.now, Some(frozen), false).motors.is_none());
    }
    // Arm switch on, gyro still frozen: the motors must stay off.
    let mut active_ticks = 0u32;
    for _ in 0..450 {
        rig.now += PERIOD;
        let mut bytes = ibus(ON).into_iter();
        rig.fc.read_radio(rig.now, || bytes.next());
        let frozen = Sample {
            date_us: rig.now - PERIOD,
            gyro: [0.04, 0.0, 0.0],
            accel: [0., 0., 9.81],
        };
        if rig.fc.tick(rig.now, Some(frozen), false).motors.is_some() {
            active_ticks += 1;
        }
    }
    assert_eq!(
        active_ticks,
        0,
        "frozen IMU before arming spun motors for {active_ticks} ticks ({} us)",
        active_ticks as u64 * PERIOD
    );
}

#[test]
fn live_is_read_only_and_silent_while_armed() {
    let memory = blank();
    let mut flash = sectors::Sectors::new(Fake::new(&memory));
    let mut console = Console::load(&mut flash);
    let list = console.line(b"list", false, &mut flash).to_owned();
    assert_eq!(console.line(b"live", true, &mut flash), "");
    let reply = console.line(b"live", false, &mut flash);
    assert!(reply.starts_with(&format!(
        "live {DRONE} tilt_deg=na gyro_dps=na sticks_pct=na"
    )));
    assert!(reply.ends_with("battery_mv=na block=unconfirmed,calibrating\n"));
    assert_eq!(console.line(b"list", false, &mut flash), list);
    assert!(!flash.used());
}

#[test]
fn live_tracks_mapped_inputs_and_loss() {
    let mut rig = Rig::new(ready());
    rig.settle_and_disarm([2000, 1000, 1250, 1000, 1000, 2000]);
    let sample = Some(rig.sample([1., -1., 0.], [0., 0., 9.81]));
    let live = rig.fc.live(rig.now, sample);
    assert_eq!(live.tilt, Some([0, 0]));
    assert_eq!(live.gyro, Some([57, -57, 0]));
    assert_eq!(live.sticks, Some([100, -100, 100, 25]));
    assert!(!live.arm && live.assist);
    assert!(rig.fc.live(rig.now + 100_001, None).sticks.is_none());
    rig.live(Some([1500, 1500, 900, 1500, 1000, 1000]));
    let lost = rig.fc.live(rig.now, None);
    assert_eq!(lost.link, Some(drivers::radio::Link::Failsafe));
    assert!(lost.sticks.is_none());
    assert!(!rig.fc.armed());
}

#[test]
fn live_tilt_follows_hand_motion_with_unconfirmed_settings() {
    for axis in 0..2 {
        let mut rig = Rig::new(loaded(&blank()));
        rig.settle_and_disarm(OFF);
        for i in 0..4000 {
            let angle = i as f32 * 0.0001;
            let mut accel = [0., 0., 9.81 * angle.cos()];
            accel[1 - axis] = if axis == 0 { 9.81 } else { -9.81 } * angle.sin();
            let mut sample = rig.live_sample();
            sample.date_us = rig.now;
            sample.gyro[axis] += 0.8;
            sample.accel = accel;
            assert!(rig.tick(Some(OFF), Some(sample), false).motors.is_none());
        }
        let tilt = rig.fc.live(rig.now, None).tilt.unwrap();
        assert!((18..=26).contains(&tilt[axis]), "{tilt:?}");
        assert!(tilt[1 - axis].abs() < 5);
    }
}

#[test]
fn tilt_is_checked_on_every_arming_not_only_first() {
    use drivers::arming::{Reason, State};

    let mut rig = Rig::new(ready());
    rig.settle_and_disarm(OFF);
    // First arming on level ground succeeds.
    assert!(rig.live(Some(ON)).motors.is_some());
    assert!(rig.fc.armed());

    // Tilt in flight does not cut motors.
    let (s, c) = 0.7f32.sin_cos();
    let fly = [1500, 1500, 1400, 1500, 2000, 1000];
    for i in 1..=200u64 {
        let sample = Sample {
            date_us: rig.now,
            gyro: [(i % 2) as f32 * 1e-3, 0., 0.],
            accel: [0., 9.81 * s, 9.81 * c],
        };
        assert!(rig.tick(Some(fly), Some(sample), false).motors.is_some());
    }

    // Disarm while resting on a 0.7 rad slope.
    let slope = Sample {
        date_us: rig.now,
        gyro: [1e-3, 0., 0.],
        accel: [0., 9.81 * s, 9.81 * c],
    };
    assert!(rig.tick(Some(OFF), Some(slope), false).motors.is_none());
    assert!(!rig.fc.armed());

    // Second arming attempt on the slope is refused with Reason::Tilt.
    let slope2 = Sample {
        date_us: rig.now,
        gyro: [0., 1e-3, 0.],
        accel: [0., 9.81 * s, 9.81 * c],
    };
    assert!(rig.tick(Some(ON), Some(slope2), false).motors.is_none());
    assert!(!rig.fc.armed());
    let live = rig.fc.live(rig.now, Some(slope2));
    assert_eq!(live.state, Some(State::Blocked(Reason::Tilt)));
    assert!(live.reasons.contains(Reason::Tilt));

    // Return to level, cycle switch OFF then ON: third arming succeeds.
    for _ in 0..40 {
        assert!(rig.live(Some(OFF)).motors.is_none());
    }
    assert!(rig.live(Some(ON)).motors.is_some());
    assert!(rig.fc.armed());
}

#[test]
fn live_reports_all_active_reasons_most_important_first() {
    use drivers::arming::{Reason, ReasonSet, REASONS};

    let memory = blank();
    let mut flash = sectors::Sectors::new(Fake::new(&memory));
    let mut console = Console::load(&mut flash);
    let mut rig = Rig::new(loaded(&memory));
    let bad_sticks = [1500, 1500, 1300, 1500, 1000, 2000];
    rig.settle_and_disarm(bad_sticks);
    let (s, c) = 0.7f32.sin_cos();
    let tilted = Sample {
        date_us: rig.now,
        gyro: [1e-3, 0., 0.],
        accel: [0., 9.81 * s, 9.81 * c],
    };
    console.set_live(rig.fc.live(rig.now, Some(tilted)));
    let reply = console.line(b"live", false, &mut flash);
    let block = reply
        .trim()
        .split_ascii_whitespace()
        .find_map(|w| w.strip_prefix("block="))
        .unwrap();
    let codes: Vec<&str> = block.split(',').collect();
    assert!(
        codes.contains(&Reason::SettingsNotConfirmed.code()),
        "{block}"
    );
    assert!(codes.contains(&Reason::Tilt.code()), "{block}");
    assert!(codes.contains(&Reason::Throttle.code()), "{block}");
    assert!(codes.contains(&Reason::Assist.code()), "{block}");
    // Verify priority order matches REASONS.
    let positions: Vec<usize> = codes
        .iter()
        .map(|c| REASONS.iter().position(|r| r.code == *c).unwrap())
        .collect();
    assert!(positions.windows(2).all(|w| w[0] < w[1]), "{block}");

    // Every single reason in REASONS can be rendered in `live` without overflowing.
    let mut all = ReasonSet::EMPTY;
    for r in REASONS {
        all.add(r.reason);
    }
    console.set_live(firmware::live::Live {
        state: Some(drivers::arming::State::Disarmed),
        reasons: all,
        ..Default::default()
    });
    let full = console.line(b"live", false, &mut flash);
    let full_block = full
        .trim()
        .split_ascii_whitespace()
        .find_map(|w| w.strip_prefix("block="))
        .unwrap();
    let expected: Vec<&str> = REASONS.iter().map(|r| r.code).collect();
    assert_eq!(full_block, expected.join(","));
}

#[test]
fn clipped_knock_and_stuck_accelerometer_in_flight() {
    let mut rig = Rig::new(ready());
    rig.settle_and_disarm(OFF);
    assert!(rig.live(Some(ON)).motors.is_some());
    let fly = [1500, 1500, 1400, 1500, 2000, 1000];
    assert!(rig.live(Some(fly)).motors.is_some());
    // ICM-42688-P signed 16-bit endpoints at ±16 g.
    for raw in [i16::MIN, i16::MAX] {
        for i in 1..=50_000 / PERIOD {
            let mut s = rig.live_sample();
            s.date_us = rig.now;
            if raw == i16::MAX || i * PERIOD <= 25_000 {
                s.accel[2] = f32::from(raw) * (16. * 9.80665 / 32768.);
            }
            let out = rig.tick(Some(fly), Some(s), false);
            assert_eq!(
                out.motors.is_none(),
                raw == i16::MAX && i * PERIOD == 50_000
            );
        }
    }
    assert!(!rig.fc.armed());
}
