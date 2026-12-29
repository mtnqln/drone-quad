//! Deterministic bit-identity regression tests for the integer kernel.
//! Every bit of every output field, stop tick, and cut reason must remain
//! unchanged across internal optimizations.
//! Issue 365 changed the rate and loaded-flight values on purpose: they are those of the
//! kernel before PR 317.

use fixed::{Command, CutReason, Fault, Kernel, Level, Mode, Output, Sample, Settings};

struct Hasher(u64);

impl Hasher {
    const fn new() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }
    fn u8(&mut self, v: u8) {
        self.0 ^= u64::from(v);
        self.0 = self.0.wrapping_mul(0x0000_0100_0000_01b3);
    }
    fn u16(&mut self, v: u16) {
        for b in v.to_le_bytes() {
            self.u8(b);
        }
    }
    fn u32(&mut self, v: u32) {
        for b in v.to_le_bytes() {
            self.u8(b);
        }
    }
    fn i32(&mut self, v: i32) {
        self.u32(v as u32);
    }
    fn bool(&mut self, v: bool) {
        self.u8(u8::from(v));
    }
    fn output(&mut self, out: &Output) {
        for m in out.motors {
            self.u16(m);
        }
        self.bool(out.armed);
        self.u8(out.mode as u8);
        self.u8(out.reason.map_or(0, |r| r as u8 + 1));
        self.u8(out.level as u8);
        self.u8(out.fault as u8);
        match out.angles_urad {
            None => self.bool(false),
            Some(a) => {
                self.bool(true);
                for x in a {
                    self.i32(x);
                }
            }
        }
    }
    fn finish(self) -> u64 {
        self.0
    }
}

struct Rng(u32);

impl Rng {
    fn next(&mut self) -> u32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        x
    }
    fn range(&mut self, lo: i32, hi: i32) -> i32 {
        lo + (self.next() % (hi - lo + 1) as u32) as i32
    }
}

fn level_sample(t: u64, gyro: [i16; 3], accel: [i16; 3], battery_mv: Option<u16>) -> Sample {
    Sample {
        time_us: t,
        imu_us: t,
        gyro,
        accel,
        gyro_valid: true,
        accel_valid: true,
        battery_mv,
    }
}

fn run_rate_flight(hz: u32, soft_descent: bool) -> (u64, Mode, Option<CutReason>, [u16; 4]) {
    let cfg = Settings {
        hz,
        descent: 440,
        drag_milli: 200,
        soft_descent,
    };
    let mut k = Kernel::new(&cfg);
    let mut rng = Rng(0x3450_0001 ^ hz ^ (u32::from(soft_descent) << 8));
    let mut h = Hasher::new();
    let p = u64::from(1_000_000 / hz);
    let mut t = 0u64;
    let total_us = 18_000_000u64;
    let mut last_out = Output {
        motors: [0; 4],
        armed: false,
        mode: Mode::Idle,
        reason: None,
        level: Level::Unknown,
        fault: Fault::None,
        angles_urad: None,
    };
    let mut i = 0u64;
    let mut prev_imu = 0u64;
    let mut saw_limited = false;
    let mut saw_frozen = false;
    let mut saw_descent = false;
    while t < total_us {
        // Introduce occasional jittered dt up to p + 2500 and a single idle gap restart.
        let jitter = if i > 0 && i.is_multiple_of(u64::from(hz) / 2 + 37) && t < 11_000_000 {
            u64::from(rng.range(0, 2500) as u32)
        } else {
            0
        };
        t += if i == 0 { 0 } else { p + jitter };
        let phase = t / 1_000_000;
        let dither = (i % 5) as i16 - 2;
        let (gyro, accel, battery_mv, radio) = match phase {
            // 0..1s: calm pilot arming & climb
            0 => (
                [dither, rng.range(-12, 12) as i16, 10],
                [rng.range(-40, 40) as i16, rng.range(-40, 40) as i16, 1962],
                Some(12_000u16),
                Some(Command {
                    age_us: 0,
                    enabled: true,
                    axes: [0, 0, 0],
                    throttle: if i == 0 { 0 } else { 900 },
                }),
            ),
            // 1..3s: maneuvers with yaw wrap and a steady load
            1..=2 => (
                [
                    rng.range(-250, 250) as i16,
                    rng.range(-250, 250) as i16,
                    rng.range(120, 300) as i16,
                ],
                [
                    rng.range(-180, 180) as i16,
                    rng.range(-180, 180) as i16,
                    1920 + rng.range(-80, 80) as i16,
                ],
                Some(11_400u16 + (i % 3) as u16),
                Some(Command {
                    age_us: i64::from(rng.range(0, 2000)),
                    enabled: true,
                    axes: [rng.range(-300, 300) as i16, rng.range(-300, 300) as i16, 0],
                    throttle: 1100,
                }),
            ),
            // 3..6s: weak battery Warning -> Limited
            3..=5 => (
                [
                    rng.range(-120, 120) as i16,
                    rng.range(-120, 120) as i16,
                    150 + dither,
                ],
                [
                    rng.range(-90, 90) as i16,
                    rng.range(-90, 90) as i16,
                    1962 + rng.range(-50, 50) as i16,
                ],
                Some(9_100 + (i % 2) as u16),
                Some(Command {
                    age_us: 0,
                    enabled: true,
                    axes: [180, -160, 0],
                    throttle: 1850,
                }),
            ),
            // 6..9s: frozen battery reading with >200k throttle swing
            6..=8 => (
                [rng.range(-80, 80) as i16, rng.range(-80, 80) as i16, dither],
                [
                    rng.range(-40, 40) as i16,
                    rng.range(-40, 40) as i16,
                    1962 + rng.range(-30, 30) as i16,
                ],
                Some(9_200),
                Some(Command {
                    age_us: 0,
                    enabled: true,
                    axes: [-100, 100, 250],
                    throttle: if t % 1_000_000 < 500_000 { 1000 } else { 1800 },
                }),
            ),
            // 9..11s: missing & absurd battery
            9..=10 => (
                [dither, -dither, 4],
                [0, 0, 1962],
                if phase == 9 { None } else { Some(14_500) },
                Some(Command {
                    age_us: 0,
                    enabled: true,
                    axes: [0, 0, 0],
                    throttle: 1000,
                }),
            ),
            // 11..15s: radio loss -> descent (rebound + landing if soft)
            11..=14 => {
                let z = if phase == 11 {
                    1500 + (i % 5) as i16 * 10
                } else if phase == 12 {
                    if t < 12_150_000 {
                        4300
                    } else {
                        1962 + dither
                    }
                } else {
                    1962 + (i % 3) as i16
                };
                (
                    [dither, -dither, 2],
                    [rng.range(-10, 10) as i16, rng.range(-10, 10) as i16, z],
                    Some(12_000),
                    None,
                )
            }
            // 15..18s: keep stepping after cut/descent
            _ => (
                [dither, 0, 0],
                [0, 0, 1962],
                None,
                Some(Command {
                    age_us: 0,
                    enabled: false,
                    axes: [0, 0, 0],
                    throttle: 0,
                }),
            ),
        };
        let lag = if i.is_multiple_of(9) && p > 1 {
            u64::from(rng.range(0, (p - 1) as i32) as u32)
        } else {
            0
        };
        let imu_us = t.saturating_sub(lag).max(prev_imu);
        prev_imu = imu_us;
        let s = Sample {
            time_us: t,
            imu_us,
            gyro,
            accel,
            gyro_valid: true,
            accel_valid: true,
            battery_mv,
        };
        let out = k.step(&s, radio);
        saw_limited |= out.level == Level::Limited;
        saw_frozen |= out.fault == Fault::Frozen;
        saw_descent |= out.mode == Mode::Descent;
        h.output(&out);
        last_out = out;
        i += 1;
    }
    assert!(
        saw_limited,
        "rate={hz} soft={soft_descent} never hit Limited"
    );
    assert!(saw_frozen, "rate={hz} soft={soft_descent} never hit Frozen");
    assert!(
        saw_descent,
        "rate={hz} soft={soft_descent} never hit Descent"
    );
    (h.finish(), last_out.mode, last_out.reason, last_out.motors)
}

fn run_adversarial_math(seed: u32, hz: u32) -> u64 {
    let cfg = Settings {
        hz,
        descent: 520,
        drag_milli: 350,
        soft_descent: true,
    };
    let mut k = Kernel::new(&cfg);
    let mut rng = Rng(seed);
    let mut h = Hasher::new();
    let p = u64::from(1_000_000 / hz);
    let mut t = 0u64;
    for i in 0..4000u64 {
        let jitter = if i > 0 && i % 17 == 0 {
            u64::from(rng.range(0, 2500) as u32)
        } else {
            0
        };
        t += if i == 0 { 0 } else { p + jitter };
        let raw = Sample {
            time_us: t,
            imu_us: t,
            gyro: [
                rng.range(-30_000, 30_000) as i16,
                rng.range(-30_000, 30_000) as i16,
                rng.range(-30_000, 30_000) as i16,
            ],
            accel: [
                rng.range(-31_000, 31_000) as i16,
                rng.range(-31_000, 31_000) as i16,
                rng.range(-31_000, 31_000) as i16,
            ],
            gyro_valid: true,
            accel_valid: true,
            battery_mv: Some(rng.range(9000, 13000) as u16),
        };
        let s = if i % 3 == 0 { raw.scale_raw() } else { raw };
        let radio = if i == 0 {
            Some(Command {
                age_us: 0,
                enabled: true,
                axes: [0; 3],
                throttle: 0,
            })
        } else if i % 11 == 0 {
            None
        } else {
            Some(Command {
                age_us: 0,
                enabled: true,
                axes: [
                    rng.range(-1000, 1000) as i16,
                    rng.range(-1000, 1000) as i16,
                    rng.range(-5000, 5000) as i16,
                ],
                throttle: rng.range(0, 2000) as u16,
            })
        };
        let out = k.step(&s, radio);
        h.output(&out);
    }
    h.finish()
}

fn run_restart_and_gravity_recovery() -> u64 {
    let cfg = Settings {
        hz: 1000,
        ..Settings::default()
    };
    let mut k = Kernel::new(&cfg);
    let mut h = Hasher::new();
    let mut t = 0u64;
    // Tilt disarmed with zero accel until beyond vertical.
    for i in 0..1700u64 {
        t = i * 1000;
        let out = k.step(
            &level_sample(t, [0, 1024, 0], [0, 0, 0], Some(12_000)),
            Some(Command {
                age_us: 0,
                enabled: false,
                axes: [0; 3],
                throttle: 0,
            }),
        );
        h.output(&out);
    }
    // Rest still at 1 g to recover attitude from gravity.
    for _ in 0..60 {
        t += 1000;
        let out = k.step(
            &level_sample(t, [0, 0, 0], [0, 0, 1962], Some(12_000)),
            Some(Command {
                age_us: 0,
                enabled: false,
                axes: [0; 3],
                throttle: 0,
            }),
        );
        h.output(&out);
    }
    // Large idle gap triggering Restart::Off -> Restart::On -> re-arm.
    t += 10_000;
    for step_idx in 0..10u64 {
        if step_idx > 0 {
            t += 1000;
        }
        let enabled = step_idx >= 3;
        let out = k.step(
            &level_sample(t, [(step_idx % 3) as i16, 0, 0], [0, 0, 1962], Some(12_000)),
            Some(Command {
                age_us: 0,
                enabled,
                axes: [0; 3],
                throttle: if step_idx == 2 { 200 } else { 0 },
            }),
        );
        h.output(&out);
    }
    h.finish()
}

fn run_loaded_flight(hz: u32) -> u64 {
    let cfg = Settings {
        hz,
        ..Settings::default()
    };
    let mut k = Kernel::new(&cfg);
    let mut h = Hasher::new();
    let p = u64::from(1_000_000 / hz);
    let ticks = 4 * hz;
    for i in 0..u64::from(ticks) {
        let t = i * p;
        let d = (i % 5) as i16 - 2;
        let (gyro, axes, throttle) = if i < u64::from(hz) * 2 {
            ([d, -d, -160], [-270, 270, 0], if i == 0 { 0 } else { 900 })
        } else if i < u64::from(hz) * 2 + u64::from(hz) / 5 {
            // Sudden knock.
            ([4000, -4000, d], [-270, 270, 0], 900)
        } else {
            // Low throttle unwind.
            ([d, d, d], [0, 0, 0], 100)
        };
        let out = k.step(
            &level_sample(t, gyro, [0, 0, 1962], Some(12_000)),
            Some(Command {
                age_us: 0,
                enabled: true,
                axes,
                throttle,
            }),
        );
        h.output(&out);
    }
    h.finish()
}

fn run_fault_case(kind: &str) -> (u64, u64, Mode, Option<CutReason>) {
    let cfg = Settings {
        hz: 1000,
        ..Settings::default()
    };
    let mut k = Kernel::new(&cfg);
    let mut h = Hasher::new();
    let mut stop_tick = u64::MAX;
    let mut last_mode = Mode::Idle;
    let mut last_reason = None;
    let arm = |k: &mut Kernel, h: &mut Hasher, z: i16| {
        let out = k.step(
            &level_sample(0, [0; 3], [0, 0, z], Some(12_000)),
            Some(Command {
                age_us: 0,
                enabled: true,
                axes: [0; 3],
                throttle: 40,
            }),
        );
        h.output(&out);
    };
    let mut step = |k: &mut Kernel,
                    h: &mut Hasher,
                    tick: u64,
                    gyro: [i16; 3],
                    accel: [i16; 3],
                    radio: Option<Command>| {
        let out = k.step(&level_sample(tick * 1000, gyro, accel, Some(12_000)), radio);
        h.output(&out);
        if stop_tick == u64::MAX && matches!(out.mode, Mode::Stop | Mode::Cut) {
            stop_tick = tick;
        }
        last_mode = out.mode;
        last_reason = out.reason;
    };
    let cmd = |t: u16, axes: [i16; 3]| {
        Some(Command {
            age_us: 0,
            enabled: true,
            axes,
            throttle: t,
        })
    };
    match kind {
        "upside_down" => {
            arm(&mut k, &mut h, 1962);
            for i in 1..=250 {
                step(
                    &mut k,
                    &mut h,
                    i,
                    [(i % 3) as i16, 0, 0],
                    [0, 0, -1962],
                    cmd(900, [0; 3]),
                );
            }
        }
        "wild_yaw_spin" => {
            arm(&mut k, &mut h, 1962);
            for i in 1..=250 {
                step(
                    &mut k,
                    &mut h,
                    i,
                    [(i % 2) as i16, 0, 8192],
                    [0, 0, 1962],
                    cmd(1900, [0; 3]),
                );
            }
        }
        "wild_roll_runaway" => {
            arm(&mut k, &mut h, 1962);
            for i in 1..=300 {
                let r = (1000 + i * 18).min(8000) as i16;
                step(
                    &mut k,
                    &mut h,
                    i,
                    [r, (i % 2) as i16, 0],
                    [0, 0, 1962],
                    cmd(1000, [0; 3]),
                );
            }
        }
        "wild_spiral" => {
            arm(&mut k, &mut h, 1962);
            for i in 1..=400 {
                let r = (800 + i * 12).min(6000) as i16;
                step(
                    &mut k,
                    &mut h,
                    i,
                    [r, r, (i % 2) as i16],
                    [0, 0, 1962],
                    cmd(1200, [0; 3]),
                );
            }
        }
        "wild_opposing_yaw" => {
            arm(&mut k, &mut h, 1962);
            for i in 1..=150 {
                step(
                    &mut k,
                    &mut h,
                    i,
                    [(i % 2) as i16, 0, 2048],
                    [0, 0, 1962],
                    cmd(100, [0; 3]),
                );
            }
            for i in 151..=350 {
                step(
                    &mut k,
                    &mut h,
                    i,
                    [(i % 2) as i16, 0, 3200],
                    [0, 0, 1962],
                    cmd(1000, [0; 3]),
                );
            }
        }
        "blocked_diagonal" => {
            arm(&mut k, &mut h, 1962);
            for i in 1..=400 {
                step(
                    &mut k,
                    &mut h,
                    i,
                    [1024 + (i % 2) as i16, 1024, 0],
                    [0, 0, 1962],
                    cmd(1000, [0; 3]),
                );
            }
        }
        "blocked_corner" => {
            arm(&mut k, &mut h, 1962);
            for i in 1..=50 {
                step(
                    &mut k,
                    &mut h,
                    i,
                    [1024 + (i % 2) as i16, 1024, 0],
                    [0, 0, 1962],
                    cmd(100, [0; 3]),
                );
            }
            for i in 51..=200 {
                step(
                    &mut k,
                    &mut h,
                    i,
                    [1024 + (i % 2) as i16, 1024, 0],
                    [0, 0, 1962],
                    cmd(1000, [0; 3]),
                );
            }
        }
        "blocked_wedged" => {
            arm(&mut k, &mut h, 1962);
            for i in 1..=700 {
                step(
                    &mut k,
                    &mut h,
                    i,
                    [(i % 2) as i16, 0, 0],
                    [0, 0, 1962],
                    cmd(800, [400, 0, 0]),
                );
            }
        }
        "crash_spin_impact" => {
            arm(&mut k, &mut h, 1962);
            for i in 1..=2000 {
                step(
                    &mut k,
                    &mut h,
                    i,
                    [(i % 2) as i16, 0, 0],
                    [0, 0, 1962],
                    cmd(800, [0; 3]),
                );
            }
            for i in 2001..=2300 {
                let a = if (2150..2160).contains(&i) {
                    [0, 0, 32000]
                } else {
                    [0, 0, 1962]
                };
                step(
                    &mut k,
                    &mut h,
                    i,
                    [5120 + (i % 2) as i16, 0, 8192],
                    a,
                    cmd(1900, [0; 3]),
                );
            }
        }
        "crash_tumble" => {
            arm(&mut k, &mut h, 1962);
            for i in 1..=2000 {
                step(
                    &mut k,
                    &mut h,
                    i,
                    [(i % 2) as i16, 0, 0],
                    [0, 0, 1962],
                    cmd(800, [0; 3]),
                );
            }
            for i in 2001..=2500 {
                let r = (3500 + (i - 2000) * 15).min(8000) as i16;
                step(
                    &mut k,
                    &mut h,
                    i,
                    [r, (i % 2) as i16, 0],
                    [0, 0, 1962],
                    cmd(1000, [0; 3]),
                );
            }
        }
        "frozen_gyro" => {
            arm(&mut k, &mut h, 1962);
            step(
                &mut k,
                &mut h,
                1,
                [5, -5, 0],
                [0, 0, 1962],
                cmd(900, [0; 3]),
            );
            for i in 2..=80 {
                step(
                    &mut k,
                    &mut h,
                    i,
                    [5, -5, 0],
                    [0, 0, 1962],
                    cmd(900, [0; 3]),
                );
            }
        }
        "accel_rail" => {
            arm(&mut k, &mut h, 1962);
            for i in 1..=80 {
                step(
                    &mut k,
                    &mut h,
                    i,
                    [(i % 3) as i16, 0, 0],
                    [31380, 0, 1962],
                    cmd(900, [0; 3]),
                );
            }
        }
        "ground_loss" => {
            arm(&mut k, &mut h, 1962);
            for i in 1..=10 {
                step(
                    &mut k,
                    &mut h,
                    i,
                    [(i % 2) as i16, 0, 0],
                    [0, 0, 1962],
                    None,
                );
            }
        }
        "descent_timeout" => {
            let mut k = Kernel::new(&Settings {
                hz: 1000,
                soft_descent: true,
                ..Settings::default()
            });
            let mut t = 0u64;
            let out = k.step(
                &level_sample(t, [0; 3], [0, 0, 1962], Some(12_000)),
                cmd(40, [0; 3]),
            );
            h.output(&out);
            t += 1000;
            let out = k.step(
                &level_sample(t, [1, 0, 0], [0, 0, 1962], Some(12_000)),
                cmd(900, [0; 3]),
            );
            h.output(&out);
            for i in 2..=10_050 {
                t = i * 1000;
                let out = k.step(
                    &level_sample(t, [(i % 3) as i16, 0, 0], [0, 0, 0], Some(12_000)),
                    None,
                );
                h.output(&out);
                if stop_tick == u64::MAX && matches!(out.mode, Mode::Stop | Mode::Cut) {
                    stop_tick = i;
                }
                last_mode = out.mode;
                last_reason = out.reason;
            }
        }
        _ => panic!("unknown fault kind: {kind}"),
    }
    (h.finish(), stop_tick, last_mode, last_reason)
}

fn run_split_scenario(batch: usize) -> u64 {
    let cfg = Settings {
        hz: 2000,
        ..Settings::default()
    };
    let (mut fast, mut slow) = Kernel::split(&cfg);
    let mut h = Hasher::new();
    let mut rng = Rng(0x5170_0000 ^ batch as u32);
    let mut queue = std::vec::Vec::new();
    let mut accel_us = 0u64;
    let mut accel = [0i16, 0, 1962];
    for i in 0..3000u64 {
        let t = i * 500;
        if i % 2 == 0 {
            accel_us = t;
            accel = [
                rng.range(-80, 80) as i16,
                rng.range(-80, 80) as i16,
                1962 + rng.range(-40, 40) as i16,
            ];
        }
        let gyro_valid = i != 1800;
        let accel_valid = i != 1900;
        let s = Sample {
            time_us: t,
            imu_us: t,
            gyro: [
                rng.range(-200, 200) as i16,
                rng.range(-200, 200) as i16,
                rng.range(-200, 200) as i16,
            ],
            accel,
            gyro_valid,
            accel_valid,
            battery_mv: Some(11_800),
        };
        let radio = if i == 2500 {
            Some(Command {
                age_us: 0,
                enabled: false,
                axes: [0; 3],
                throttle: 0,
            })
        } else if (2000..2200).contains(&i) {
            None
        } else {
            Some(Command {
                age_us: 0,
                enabled: true,
                axes: [100, -100, 50],
                throttle: if i == 0 { 0 } else { 900 },
            })
        };
        if i % 3 == 0 {
            fast.set_rate_correction([150_000, -150_000, 80_000]);
        }
        let (motors, job) = fast.fast(&s, accel_us, radio);
        for m in motors {
            h.u16(m);
        }
        h.bool(fast.healthy());
        h.bool(fast.flying());
        queue.push(job);
        if queue.len() >= batch {
            for j in queue.drain(..) {
                h.bool(slow.accumulating());
                if let Some(d) = slow.slow_ref(&j) {
                    h.output(d.output());
                    h.bool(fast.publish(d));
                }
            }
        }
    }
    h.finish()
}

#[test]
fn rate_flights_are_bit_identical() {
    type Expectation = (u32, bool, u64, Mode, Option<CutReason>, [u16; 4]);
    let expected: [Expectation; 12] = [
        (400, true, 0x374a57babdbefb96, Mode::Idle, None, [0; 4]),
        (400, false, 0xfb2689ec58ec8160, Mode::Idle, None, [0; 4]),
        (500, true, 0xd0c610d0c6033ee3, Mode::Idle, None, [0; 4]),
        (500, false, 0xce95f3a5dff19dc0, Mode::Idle, None, [0; 4]),
        (1000, true, 0xcb07be28b7ce881e, Mode::Idle, None, [0; 4]),
        (1000, false, 0xe590a05c945113dc, Mode::Idle, None, [0; 4]),
        (2000, true, 0x4624a20ed0d43931, Mode::Idle, None, [0; 4]),
        (2000, false, 0x16c85a366c4e5c2e, Mode::Idle, None, [0; 4]),
        (4000, true, 0x78727d033dc07ef8, Mode::Idle, None, [0; 4]),
        (4000, false, 0x260e54ff319b2dc1, Mode::Idle, None, [0; 4]),
        (8000, true, 0xa5424a068c4844cd, Mode::Idle, None, [0; 4]),
        (8000, false, 0xf404a3ebd2a08502, Mode::Idle, None, [0; 4]),
    ];
    for (hz, soft, hash, mode, reason, motors) in expected {
        let got = run_rate_flight(hz, soft);
        assert_eq!(
            got,
            (hash, mode, reason, motors),
            "rate={hz} soft={soft} got=({:#018x}, {:?}, {:?}, {:?})",
            got.0,
            got.1,
            got.2,
            got.3
        );
    }
}

#[test]
fn adversarial_and_recovery_are_bit_identical() {
    let adv_expected = [
        (0x1111_2222u32, 400u32, 0xee8352eb7589caf8u64),
        (0x3333_4444, 1000, 0x26afb3c23c8544d9),
        (0x5555_6666, 2000, 0xa17f39f44f36a06f),
        (0x7777_8888, 4000, 0xabd59dfda8c1ee8e),
    ];
    for (seed, hz, hash) in adv_expected {
        let got = run_adversarial_math(seed, hz);
        assert_eq!(got, hash, "adv seed={seed:#x} hz={hz} got={got:#018x}");
    }
    let rec = run_restart_and_gravity_recovery();
    assert_eq!(rec, 0x0d2e33fb662d0e0e, "restart_gravity got={rec:#018x}");
    for (hz, hash) in [
        (500u32, 0x01bbf533d72ff114u64),
        (1000, 0xdf90184ed22b6046),
        (2000, 0xdcebf77c9a4a16d5),
    ] {
        let got = run_loaded_flight(hz);
        assert_eq!(got, hash, "loaded hz={hz} got={got:#018x}");
    }
}

#[test]
fn fault_stops_are_bit_identical() {
    let cases: [(&str, u64, u64, Mode, Option<CutReason>); 14] = [
        (
            "upside_down",
            0x093fb3cb831541c3,
            111,
            Mode::Stop,
            Some(CutReason::UpsideDown),
        ),
        (
            "wild_yaw_spin",
            0x75cdd95d1b375f21,
            205,
            Mode::Stop,
            Some(CutReason::WildTakeoff),
        ),
        (
            "wild_roll_runaway",
            0xdd381daf802214c3,
            105,
            Mode::Stop,
            Some(CutReason::WildTakeoff),
        ),
        (
            "wild_spiral",
            0x9cfd00388e94e77a,
            71,
            Mode::Stop,
            Some(CutReason::Blocked),
        ),
        (
            "wild_opposing_yaw",
            0xcab295e217a6b1e3,
            u64::MAX,
            Mode::Pilot,
            None,
        ),
        (
            "blocked_diagonal",
            0xff27e5093a3115c7,
            75,
            Mode::Stop,
            Some(CutReason::Blocked),
        ),
        (
            "blocked_corner",
            0x8aa565b72f82e981,
            119,
            Mode::Stop,
            Some(CutReason::Blocked),
        ),
        (
            "blocked_wedged",
            0xf4f80b14e90ca033,
            579,
            Mode::Stop,
            Some(CutReason::Blocked),
        ),
        (
            "crash_spin_impact",
            0xc76bf8537a8895b3,
            2151,
            Mode::Stop,
            Some(CutReason::Crash),
        ),
        (
            "crash_tumble",
            0xcc5ddc08fea59ead,
            2305,
            Mode::Stop,
            Some(CutReason::Crash),
        ),
        ("frozen_gyro", 0xc2290e73c82efb6f, 50, Mode::Stop, None),
        ("accel_rail", 0x4ce2b22bea801a19, 50, Mode::Stop, None),
        ("ground_loss", 0xacc74f8927f3916f, 1, Mode::Cut, None),
        (
            "descent_timeout",
            0xc259cbe26d2abc08,
            10002,
            Mode::Cut,
            None,
        ),
    ];
    for (name, hash, stop_tick, mode, reason) in cases {
        let got = run_fault_case(name);
        assert_eq!(
            got,
            (hash, stop_tick, mode, reason),
            "fault={name} got=({:#018x}, {}, {:?}, {:?})",
            got.0,
            got.1,
            got.2,
            got.3
        );
    }
}

#[test]
fn split_batches_are_bit_identical() {
    for (batch, hash) in [
        (1usize, 0x5c59f1fff629175cu64),
        (3, 0x4d7509c3aab4c964),
        (5, 0x43768344403354f4),
    ] {
        let got = run_split_scenario(batch);
        assert_eq!(got, hash, "split batch={batch} got={got:#018x}");
    }
}
