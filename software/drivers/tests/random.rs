use drivers::dshot::{decode, encode, Telemetry};
use drivers::ibus::{Decoder, SILENCE_US};
use drivers::icm42688::{Bus, Config, Icm42688, Rotation, MAX_AGE_US};
use drivers::radio::{Link, Mapping, Radio};
mod common;
use common::{ibus_frame, line, with_checksum, Rng};

/// Independent header, checksum and channel reader for the test.
fn check_ibus(bytes: &[u8; 32]) -> [u16; 14] {
    assert_eq!((bytes[0], bytes[1]), (0x20, 0x40));
    let sum: u32 = bytes[..30].iter().map(|&b| u32::from(b)).sum();
    let check = u16::from_le_bytes([bytes[30], bytes[31]]);
    assert_eq!(sum + u32::from(check), 0xffff);
    std::array::from_fn(|i| u16::from_le_bytes([bytes[2 + 2 * i], bytes[3 + 2 * i]]) & 0x0fff)
}

/// Keeps the last 32 bytes sent, in order.
struct Window {
    bytes: [u8; 32],
    at: usize,
    len: usize,
}

impl Window {
    fn new() -> Self {
        Self {
            bytes: [0; 32],
            at: 0,
            len: 0,
        }
    }
    fn write(&mut self, byte: u8) {
        self.bytes[self.at] = byte;
        self.at = (self.at + 1) % 32;
        self.len = (self.len + 1).min(32);
    }
    fn last(&self) -> [u8; 32] {
        assert_eq!(self.len, 32);
        std::array::from_fn(|i| self.bytes[(self.at + i) % 32])
    }
}

#[test]
fn random_bytes_never_make_a_bad_frame() {
    let mut rng = Rng(0x9e37_79b9);
    let mut decoder = Decoder::default();
    let mut radio = Radio::new(Mapping::ASSUMED).unwrap();
    let mut feed = Window::new();
    let mut now = 0u64;
    let mut accepted = 0u32;
    let mut radio_seen = 0u32;

    for i in 0..1_000_000u32 {
        if i % 4096 == 0 {
            // A valid frame after silence, and safe channels so Radio keeps it.
            now += SILENCE_US;
            let channels: [u16; 14] = std::array::from_fn(|_| 1000 + rng.below(1001) as u16);
            for byte in ibus_frame(channels) {
                now += 87;
                feed.write(byte);
                if let Some(got) = decoder.push(byte, now) {
                    assert_eq!(got, channels);
                    assert_eq!(got, check_ibus(&feed.last()));
                    accepted += 1;
                }
                let before = radio.link();
                radio.push(byte, now);
                let request = radio.request(now);
                let good_now = request.is_some_and(|q| q.age_us == 0);
                if radio.link() != before || good_now {
                    assert_eq!(check_ibus(&feed.last()), channels);
                    radio_seen += 1;
                }
            }
            continue;
        }
        let byte = rng.next() as u8;
        let gap = if rng.below(64) == 0 {
            SILENCE_US + u64::from(rng.below(500))
        } else {
            1 + u64::from(rng.below(199))
        };
        now += gap;
        feed.write(byte);
        if let Some(got) = decoder.push(byte, now) {
            assert_eq!(got, check_ibus(&feed.last()));
            accepted += 1;
        }
        let before = radio.link();
        radio.push(byte, now);
        let request = radio.request(now);
        let good_now = request.is_some_and(|q| q.age_us == 0);
        if radio.link() != before || good_now {
            check_ibus(&feed.last());
            radio_seen += 1;
        }
    }
    assert!(accepted >= 244, "{accepted}");
    assert!(radio_seen >= 244, "{radio_seen}");
}

#[test]
fn two_clean_frames_resync_after_damage() {
    let mut rng = Rng(0x51f1_5e0d);
    let mut decoder = Decoder::default();
    let mut now = 0u64;
    for case in 0..500u32 {
        let first: [u16; 14] = std::array::from_fn(|_| rng.below(4096) as u16);
        let second: [u16; 14] = std::array::from_fn(|_| rng.below(4096) as u16);
        let base = ibus_frame(first);
        let mut bad = base.to_vec();
        match rng.below(4) {
            0 => {
                let cut = 1 + rng.below(31) as usize;
                bad.truncate(cut);
            }
            1 => {
                let at = rng.below(32) as usize;
                let n = 1 + rng.below(8) as usize;
                let extra: Vec<u8> = (0..n).map(|k| base[(at + k) % 32]).collect();
                bad.splice(at..at, extra);
            }
            2 => {
                let a = rng.below(32) as usize;
                let b = (a + 1 + rng.below(31) as usize) % 32;
                bad.swap(a, b);
            }
            _ => {
                let at = rng.below(32) as usize;
                let mut v = rng.next() as u8;
                if v == bad[at] {
                    v ^= 0x55;
                }
                bad[at] = v;
            }
        }
        for byte in bad {
            now += 87;
            decoder.push(byte, now);
        }
        // Two clean frames in a row, with no silence before them.
        let mut got_second = false;
        for (which, channels) in [(0, first), (1, second)] {
            let frame = ibus_frame(channels);
            for (i, byte) in frame.into_iter().enumerate() {
                now += 87;
                if let Some(got) = decoder.push(byte, now) {
                    if which == 0 {
                        assert_eq!(got, first, "case {case}");
                    }
                    if i == 31 && which == 1 {
                        assert_eq!(got, second, "case {case}");
                        got_second = true;
                    }
                }
            }
        }
        assert!(got_second, "case {case}");
    }
}

#[test]
fn radio_requests_stay_bounded_with_random_frames_and_dates() {
    let mappings = [
        Mapping::ASSUMED,
        Mapping {
            feel: drivers::radio::Feel::Normal,
            ..Mapping::ASSUMED
        },
        Mapping {
            feel: drivers::radio::Feel::Lively,
            ..Mapping::ASSUMED
        },
        Mapping {
            max_tilt: 0.65,
            max_yaw_rate: 4.5,
            feel: drivers::radio::Feel::Lively,
            deadband: 0,
            switch_on: 1501,
            ..Mapping::ASSUMED
        },
    ];
    let mut rng = Rng(0x2bad_4e1d);
    let mut now = 0u64;
    let mut checked = 0u32;
    for mapping in mappings {
        let mut radio = Radio::new(mapping).unwrap();
        for _ in 0..2500u32 {
            now = match rng.below(8) {
                0 => 0,
                1 => u64::MAX,
                2 => u64::from(rng.next()),
                3 => now.saturating_add(u64::from(rng.below(1000))),
                4 => now.saturating_sub(u64::from(rng.below(1000))),
                _ => u64::from(rng.next()) & 0xffff_ffff,
            };
            let channels: [u16; 14] = std::array::from_fn(|_| rng.below(4096) as u16);
            for byte in ibus_frame(channels) {
                radio.push(byte, now);
            }
            let probes = [
                now,
                now.saturating_add(u64::from(rng.below(1_000_000))),
                u64::from(rng.next()),
                now.saturating_sub(u64::from(rng.below(1000))),
            ];
            for t in probes {
                if let Some(q) = radio.request(t) {
                    checked += 1;
                    assert!(q.age_us >= 0);
                    assert!(q.axes.iter().all(|v| v.is_finite()));
                    assert!(q.axes[0].abs() <= mapping.max_tilt);
                    assert!(q.axes[1].abs() <= mapping.max_tilt);
                    assert!(q.axes[2].abs() <= mapping.max_yaw_rate);
                    assert!(q.throttle.is_finite() && (0.0..=1.0).contains(&q.throttle));
                }
            }
            assert!(matches!(
                radio.link(),
                Link::Waiting | Link::Good | Link::OutOfRange | Link::Failsafe
            ));
        }
    }
    assert!(checked > 0);
}

#[test]
fn dshot_encode_never_gives_a_command_and_checksum_is_right() {
    let mut rng = Rng(0x0d5_407);
    let mut values = vec![
        0.0f32,
        -0.0,
        1.0,
        -1.0,
        f32::NAN,
        f32::INFINITY,
        -f32::INFINITY,
        0.5,
        1e-30,
        -1e-30,
        1.000001,
    ];
    for _ in 0..200_000 {
        values.push(f32::from_bits(rng.next()));
    }
    for &t in &values {
        for inverted in [false, true] {
            for option in [Some(t), None] {
                let word = encode(option, inverted);
                let value = word >> 5;
                assert!(
                    value == 0 || (48..=2047).contains(&value),
                    "{t} {word:#06x}"
                );
                assert_eq!(word & 0x10, 0, "no telemetry request");
                if option.is_some() && t.is_finite() && (0.0..=1.0).contains(&t) {
                    assert!(value >= 48, "{t}");
                } else {
                    assert_eq!(value, 0, "{t}");
                }
                let data = word >> 4;
                let mut sum = 0u16;
                for shift in [0, 4, 8] {
                    sum ^= (data >> shift) & 0xf;
                }
                let want = if inverted { sum ^ 0xf } else { sum };
                assert_eq!(word & 0xf, want, "{t} {word:#06x}");
            }
        }
    }
}

#[test]
fn dshot_decode_random_words_gives_only_finite_values() {
    let mut rng = Rng(0x7e1e_9e7a);
    let mut ok = 0u32;
    for i in 0..100_000u32 {
        let word = if i % 2 == 0 {
            rng.next()
        } else {
            line(with_checksum(rng.below(4096) as u16))
        };
        if let Ok(telemetry) = decode(word) {
            ok += 1;
            match telemetry {
                Telemetry::Period(us) => assert!(us > 0),
                Telemetry::Stopped | Telemetry::Extended { .. } => {}
            }
            for poles in (1..=24u8).filter(|p| p % 2 == 1) {
                assert_eq!(telemetry.rpm(poles), None);
            }
            assert_eq!(telemetry.rpm(0), None);
            for poles in [2u8, 4, 14, 24] {
                match telemetry {
                    Telemetry::Extended { .. } => assert_eq!(telemetry.rpm(poles), None),
                    _ => {
                        let rpm = telemetry.rpm(poles).unwrap();
                        assert!(rpm.is_finite() && rpm >= 0.0);
                    }
                }
            }
        }
    }
    assert!(ok > 1000, "{ok}");
}

struct RandomBus {
    rng: Rng,
    regs: [u8; 128],
}

impl RandomBus {
    fn new(seed: u32) -> Self {
        let mut s = Self {
            rng: Rng(seed),
            regs: [0; 128],
        };
        s.power_on();
        s
    }
    fn power_on(&mut self) {
        self.regs = [0; 128];
        for (r, v) in [
            (0x2d, 0x10),
            (0x4c, 0x30),
            (0x4d, 0x91),
            (0x4f, 6),
            (0x50, 6),
            (0x75, 0x47),
        ] {
            self.regs[r] = v;
        }
    }
}

impl Bus for RandomBus {
    fn read(&mut self, register: u8, out: &mut [u8]) -> Option<()> {
        if self.rng.below(24) == 0 {
            return None;
        }
        let r = usize::from(register);
        if (0x1f..0x2b).contains(&r) {
            for b in out.iter_mut() {
                *b = self.rng.next() as u8;
            }
            return Some(());
        }
        if out.is_empty() {
            return Some(());
        }
        if self.rng.below(48) == 0 {
            for b in out.iter_mut() {
                *b = self.rng.next() as u8;
            }
            return Some(());
        }
        if register == 0x2d {
            let ready = self.rng.below(4) != 0;
            out[0] = 0x10 | if ready { 0x08 } else { 0 };
            return Some(());
        }
        if r + out.len() > self.regs.len() {
            return None;
        }
        out.copy_from_slice(&self.regs[r..r + out.len()]);
        Some(())
    }

    fn write(&mut self, register: u8, value: u8) -> Option<()> {
        if self.rng.below(24) == 0 {
            return None;
        }
        if register == 0x11 && value & 1 == 1 {
            self.power_on();
            return Some(());
        }
        if self.rng.below(64) != 0 {
            self.regs[usize::from(register)] = value;
        }
        Some(())
    }
}

#[test]
fn icm42688_random_bus_samples_stay_finite_and_fresh() {
    let mut rng = Rng(0x1c3_4268);
    let mut bus = RandomBus::new(0x0bad_c0de);
    let mut driver = Icm42688::new(Config::new(8000, Rotation::IDENTITY).unwrap());
    let mut now = 0u64;
    let mut accepted = 0u32;
    let mut errors = 0u32;
    let mut streak = 0u32;
    for step in 0..200_000u32 {
        if rng.below(64) == 0 {
            now = now.saturating_sub(u64::from(rng.below(500)));
        } else {
            now = now.saturating_add(1 + u64::from(rng.below(300)));
        }
        match driver.poll(&mut bus, now) {
            Ok(sample) => {
                accepted += 1;
                streak = 0;
                for v in sample.gyro.iter().chain(sample.accel.iter()) {
                    assert!(v.is_finite(), "step {step}");
                }
                assert!(sample.date_us <= now, "step {step}");
                assert!(
                    now.saturating_sub(sample.date_us) <= MAX_AGE_US,
                    "step {step}: age {}",
                    now.saturating_sub(sample.date_us)
                );
            }
            Err(_) => {
                errors += 1;
                streak += 1;
                if streak > 2000 {
                    driver.restart();
                    streak = 0;
                }
            }
        }
    }
    assert!(accepted > 1000, "{accepted}");
    assert!(errors > 100, "{errors}");
}
