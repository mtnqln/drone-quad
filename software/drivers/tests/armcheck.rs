//! Independent checks of radio, IMU, arming gate and DShot paths.
mod common;
use common::{ibus_frame, FakeImu};
use controle::{
    frames::dshot as decode_dshot,
    guard::{Mode, Request},
    Profil,
};
use drivers::{
    arming::{Gate, Reason, State, RADIO_US},
    dshot::{encode, frame},
    flight::Flight,
    icm42688::{Bus, Config, Fault, Icm42688, Rotation, INIT_LIMIT_US, MAX_AGE_US},
    radio::{Link, Mapping, Radio},
};

struct StuckHighBus {
    inner: FakeImu,
    stuck_high: bool,
}

impl Bus for StuckHighBus {
    fn read(&mut self, register: u8, out: &mut [u8]) -> Option<()> {
        if self.stuck_high {
            out.fill(0xff);
            return Some(());
        }
        self.inner.read(register, out)
    }
    fn write(&mut self, register: u8, value: u8) -> Option<()> {
        if self.stuck_high {
            return Some(());
        }
        self.inner.write(register, value)
    }
}

fn start_imu(d: &mut Icm42688, bus: &mut StuckHighBus, t: &mut u64) {
    let limit = *t + 2 * INIT_LIMIT_US;
    loop {
        *t += 125;
        bus.inner.sample();
        match d.poll(bus, *t) {
            Ok(_) => return,
            Err(Fault::Starting) => assert!(*t < limit),
            Err(e) => panic!("unexpected init fault: {e:?}"),
        }
    }
}

/// Proves Defect 3: MISO stuck high (0xFF) while running must be rejected as NoAnswer,
/// not decoded as valid raw -1 samples forever.
#[test]
fn miso_stuck_high_during_flight_is_rejected() {
    let mut d = Icm42688::new(Config::new(8000, Rotation::IDENTITY).unwrap());
    let mut bus = StuckHighBus {
        inner: FakeImu::default(),
        stuck_high: false,
    };
    let mut t = 0;
    start_imu(&mut d, &mut bus, &mut t);

    // MISO floats / shorts high.
    bus.stuck_high = true;
    let mut last = Ok(());
    for _ in 0..=(MAX_AGE_US / 125) {
        t += 125;
        last = d.poll(&mut bus, t).map(|_| ());
    }
    assert_eq!(last, Err(Fault::NoAnswer));
}

/// Proves unexpected RESET_DONE in INT_STATUS during running is rejected even if DRDY bit is set.
#[test]
fn unexpected_imu_reset_with_drdy_is_rejected() {
    struct GlitchReset(FakeImu);
    impl Bus for GlitchReset {
        fn read(&mut self, register: u8, out: &mut [u8]) -> Option<()> {
            self.0.read(register, out)?;
            if register == 0x2d {
                out[0] = 0x18; // RESET_DONE | DATA_READY
            }
            Some(())
        }
        fn write(&mut self, register: u8, value: u8) -> Option<()> {
            self.0.write(register, value)
        }
    }

    let mut d = Icm42688::new(Config::new(8000, Rotation::IDENTITY).unwrap());
    let mut bus = StuckHighBus {
        inner: FakeImu::default(),
        stuck_high: false,
    };
    let mut t = 0;
    start_imu(&mut d, &mut bus, &mut t);

    let mut glitch = GlitchReset(bus.inner);
    let mut last = Ok(());
    for _ in 0..=(MAX_AGE_US / 125) {
        t += 125;
        glitch.0.sample();
        last = d.poll(&mut glitch, t).map(|_| ());
    }
    assert_eq!(last, Err(Fault::Reset));
}

fn send_channels(radio: &mut Radio, first: [u16; 6], now: u64) {
    let mut ch = [1500; 14];
    ch[..6].copy_from_slice(&first);
    for b in ibus_frame(ch) {
        radio.push(b, now);
    }
}

fn flight_8k(gaz_descente: f32) -> (Flight<8000>, FakeImu, u64) {
    let profile = Profil {
        gaz_descente,
        angles: [0.; 3],
        drag: 0.1344,
        frequence: 68.,
        bande: None,
    };
    let radio = Radio::new(Mapping::ASSUMED).unwrap();
    let mut fl = Flight::<8000>::new(radio, Rotation::IDENTITY, profile, true).unwrap();
    let mut imu = FakeImu::default();
    let mut t = 0u64;
    for i in 1..=9000u64 {
        t = i * 125;
        imu.raw = [0, 0, 2048, (i % 2) as i16, 0, 0];
        imu.sample();
        if i % 40 == 0 {
            send_channels(&mut fl.radio, [1500, 1500, 1000, 1500, 1000, 1000], t);
        }
        let out = fl.tick(&mut imu, t, None, None);
        assert_eq!(out.frames, [encode(None, true); 4]);
    }
    assert_eq!(
        fl.tick(&mut imu, t + 125, None, None).state,
        State::Disarmed
    );
    (fl, imu, t + 125)
}

/// Proves Defect 4: during post-failsafe descent, a valid switch-off in an OutOfRange frame
/// must still cut the motors immediately, without unlocking Blocked or allowing arming.
#[test]
fn switch_off_with_broken_stick_after_failsafe_disarms_flight() {
    for descent in [0.2601675, 0.195672] {
        let (mut fl, mut imu, mut t) = flight_8k(descent);
        // Arm and raise throttle so radio loss triggers descent.
        for throttle in [1000, 1400] {
            t += 125;
            imu.raw[3] ^= 1;
            imu.sample();
            send_channels(&mut fl.radio, [1500, 1500, throttle, 1500, 2000, 1000], t);
            let out = fl.tick(&mut imu, t, None, None);
            assert_eq!(out.state, State::Armed);
            assert!(out.frames.iter().all(|w| *w != encode(None, true)));
        }
        // Failsafe clears radio.last and starts 3 s descent.
        t += 125;
        imu.raw[3] ^= 1;
        imu.sample();
        send_channels(&mut fl.radio, [1500, 1500, 900, 1500, 2000, 1000], t);
        let out = fl.tick(&mut imu, t, None, None);
        assert_eq!(fl.radio.link(), Link::Failsafe);
        assert_eq!(out.kernel.mode, Mode::Descent);
        assert!(out.frames.iter().all(|w| *w != encode(None, true)));

        // Link returns with yaw broken (900) and valid arm switch OFF (1000), not failsafe.
        t += 125;
        imu.raw[3] ^= 1;
        imu.sample();
        send_channels(&mut fl.radio, [1500, 1500, 1000, 900, 1000, 1000], t);
        assert_eq!(fl.radio.link(), Link::OutOfRange);
        let out = fl.tick(&mut imu, t, None, None);
        assert_eq!(
            out.frames,
            [encode(None, true); 4],
            "switch off with broken stick after failsafe must stop motors at once"
        );
        assert_ne!(out.state, State::Armed);
    }

    // OutOfRange + switch-off must NEVER unlock Blocked or count as good radio.
    let (mut fl, mut imu, mut t) = flight_8k(0.2601675);
    // Force Blocked(Throttle).
    t += 125;
    imu.raw[3] ^= 1;
    imu.sample();
    send_channels(&mut fl.radio, [1500, 1500, 1500, 1500, 2000, 1000], t);
    assert_eq!(
        fl.tick(&mut imu, t, None, None).state,
        State::Blocked(Reason::Throttle)
    );
    // Failsafe then OutOfRange with switch OFF must keep Blocked.
    t += 125;
    imu.raw[3] ^= 1;
    imu.sample();
    send_channels(&mut fl.radio, [1500, 1500, 900, 1500, 2000, 1000], t);
    assert_eq!(
        fl.tick(&mut imu, t, None, None).state,
        State::Blocked(Reason::Throttle)
    );
    t += 125;
    imu.raw[3] ^= 1;
    imu.sample();
    send_channels(&mut fl.radio, [1500, 1500, 1000, 900, 1000, 1000], t);
    assert_eq!(
        fl.tick(&mut imu, t, None, None).state,
        State::Blocked(Reason::Throttle)
    );
}

#[test]
fn dshot_frames_at_start_and_stop_never_emit_commands() {
    // Disarmed / stop word (inverted bidirectional DShot300): value 0, checksum 0xf.
    assert_eq!(encode(None, true), 0x000f);
    assert_eq!(decode_dshot(encode(None, true), true), Some((0, false)));
    // Armed zero throttle: value 48 (lowest spin, not stop).
    assert_eq!(encode(Some(0.0), true), 0x0609);
    assert_eq!(
        decode_dshot(encode(Some(0.0), true), true),
        Some((48, false))
    );
    // Motor-test 6 %: value 168.
    assert_eq!(
        decode_dshot(encode(Some(0.06), true), true),
        Some((168, false))
    );
    // Out-of-range and non-finite inputs always encode to stop (0), never ESC commands 1..=47.
    for v in [-1.0, -0.0001, 1.0001, f32::NAN, f32::INFINITY] {
        assert_eq!(encode(Some(v), true), 0x000f);
    }
    for cmd in 1..=47 {
        assert_eq!(frame(cmd, false, true), None);
        assert_eq!(frame(cmd, true, true), None);
    }
}

#[test]
fn throttle_not_zero_and_arm_on_at_power_on() {
    // Arm switch already ON at power on: stays blocked even with 0 throttle for 2 s.
    let mut gate = Gate::default();
    for i in 1..=2000u64 {
        let req = Some(Request {
            age_us: 0,
            enabled: true,
            axes: [0.; 3],
            throttle: 0.0,
        });
        let seen = gate.update(i * 1000, req, true, true, false);
        assert!(!seen.unwrap().enabled);
        assert_eq!(gate.motors(Mode::Idle, [0.; 4]), None);
        assert_eq!(gate.state(), State::Blocked(Reason::SwitchNotOff));
    }

    // Throttle > 0.05 at arming: blocked even after lowering throttle while switch stays ON.
    let mut gate = Gate::default();
    for i in 1..=1100u64 {
        let req = Some(Request {
            age_us: 0,
            enabled: false,
            axes: [0.; 3],
            throttle: 0.5,
        });
        gate.update(i * 1000, req, true, true, false);
        gate.motors(Mode::Idle, [0.; 4]);
    }
    assert_eq!(gate.state(), State::Disarmed);
    let high = Some(Request {
        age_us: 0,
        enabled: true,
        axes: [0.; 3],
        throttle: 0.06,
    });
    gate.update(1_101_000, high, true, true, false);
    assert_eq!(gate.state(), State::Blocked(Reason::Throttle));
    let low = Some(Request {
        age_us: 0,
        enabled: true,
        axes: [0.; 3],
        throttle: 0.0,
    });
    for i in 1..=1000u64 {
        let seen = gate.update(1_101_000 + i * 1000, low, true, true, false);
        assert!(!seen.unwrap().enabled);
        assert_eq!(gate.state(), State::Blocked(Reason::Throttle));
    }
    const { assert!(RADIO_US == 1_000_000) };
}
