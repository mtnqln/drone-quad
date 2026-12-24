//! Time of the hot functions on this PC. It says nothing about the real board.
//! `cargo run --release -p drivers --example time`
use controle::Profil;
use drivers::{
    dshot::{decode, encode, Rate, Telemetry, Timing},
    flight::Flight,
    icm42688::{Bus, Rotation},
    radio::{Mapping, Radio},
};
use std::{hint::black_box, time::Instant};

/// Registers that always answer, with a sample that changes.
struct Chip([u8; 128], u8);
impl Bus for Chip {
    fn read(&mut self, r: u8, out: &mut [u8]) -> Option<()> {
        out.copy_from_slice(&self.0[usize::from(r)..][..out.len()]);
        self.1 = self.1.wrapping_add(1);
        self.0[0x26] = self.1;
        self.0[0x2d] = 0x18;
        Some(())
    }
    fn write(&mut self, r: u8, v: u8) -> Option<()> {
        self.0[usize::from(r)] = v;
        Some(())
    }
}

fn measure(name: &str, n: u64, mut f: impl FnMut(u64)) {
    let best = (0..20)
        .map(|_| {
            let start = Instant::now();
            (0..n).for_each(&mut f);
            start.elapsed().as_nanos() as f64 / n as f64
        })
        .fold(f64::MAX, f64::min);
    println!("{name:<32} {best:8.1} ns");
}

fn main() {
    let mut frame = [0x20, 0x40]
        .into_iter()
        .chain([0xdc, 0x05].repeat(14))
        .collect::<Vec<u8>>();
    frame.extend([0x51, 0xf3]);
    let mut radio = Radio::new(Mapping::ASSUMED).unwrap();
    measure("i-BUS, one good frame", 10_000, |i| {
        frame.iter().for_each(|b| radio.push(black_box(*b), i));
    });
    let bad = [0x20, 0x40].repeat(16);
    measure("i-BUS, 32 bytes of headers", 10_000, |i| {
        bad.iter().for_each(|b| radio.push(black_box(*b), i));
    });
    let timing = Timing::new(168_000_000, Rate::Dshot600).unwrap();
    measure("DShot, word and 17 counts", 100_000, |i| {
        black_box(timing.buffer(encode(black_box(Some(i as f32 * 1e-5)), true)));
    });
    let answer = (0..1 << 20)
        .find(|l| decode(*l) == Ok(Telemetry::Period(1000)))
        .unwrap();
    measure("DShot, one telemetry answer", 100_000, |_| {
        let _ = black_box(decode(black_box(answer)));
    });
    let profile = Profil {
        gaz_descente: 0.26,
        angles: [0.; 3],
        drag: 0.1344,
        frequence: 68.,
        bande: Some([43.28, 117.32]),
    };
    let radio = Radio::new(Mapping::ASSUMED).unwrap();
    let mut flight = Flight::<8000>::new(radio, Rotation::IDENTITY, profile, true).unwrap();
    let mut chip = Chip([0; 128], 0);
    chip.0[0x75] = 0x47;
    let mut now = 0;
    measure("whole loop at 8 kHz, disarmed", 10_000, |_| {
        now += 125;
        black_box(flight.tick(&mut chip, now, Some(4800.), None));
    });
    // The switch goes on at low throttle, then the throttle goes up.
    let arm = |throttle: u16| {
        let mut f = frame.clone();
        f[6..8].copy_from_slice(&throttle.to_le_bytes());
        f[10..12].copy_from_slice(&2000u16.to_le_bytes());
        let sum = 0xffff - f[..30].iter().map(|b| u16::from(*b)).sum::<u16>();
        f[30..].copy_from_slice(&sum.to_le_bytes());
        f
    };
    let off = {
        let mut f = arm(1000);
        f[10..12].copy_from_slice(&1000u16.to_le_bytes());
        let sum = 0xffff - f[..30].iter().map(|b| u16::from(*b)).sum::<u16>();
        f[30..].copy_from_slice(&sum.to_le_bytes());
        f
    };
    let mut fly = |bytes: &[u8], loops: u64| {
        for i in 0..loops {
            now += 125;
            if i % 80 == 0 {
                bytes.iter().for_each(|b| flight.radio.push(*b, now));
            }
            let out = flight.tick(&mut chip, now, Some(4800.), None);
            if i + 1 == loops {
                println!("state: {:?}", out.state);
            }
        }
    };
    fly(&off, 9000);
    fly(&arm(1000), 800);
    let up = arm(1400);
    measure("whole loop at 8 kHz, armed", 10_000, |i| {
        now += 125;
        if i % 80 == 0 {
            up.iter().for_each(|b| flight.radio.push(*b, now));
        }
        black_box(flight.tick(&mut chip, now, Some(4800.), None));
    });
    println!(
        "state: {:?}",
        flight.tick(&mut chip, now + 125, None, None).state
    );
}
