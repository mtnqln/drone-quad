#![no_std]
#![no_main]
use core::hint::black_box;

#[inline(never)]
fn mark() {
    black_box(());
}

#[cfg(not(split))]
#[no_mangle]
pub fn start() -> ! {
    #[cfg(reference)]
    let mut kernel = {
        use controle::*;
        let mut k = Vol::<1000>::initialiser(Profil {
            angles: [0.; 3],
            drag: 0.2,
            gaz_descente: 0.22,
            frequence: 120.,
            bande: None,
        })
        .unwrap()
        .with_soft_descent();
        k.set_battery(battery::BatteryLimits::PETIT_DRONE).unwrap();
        k
    };
    #[cfg(integer)]
    let hz = if cfg!(slow) {
        500
    } else if cfg!(fast) {
        2000
    } else {
        1000
    };
    #[cfg(integer)]
    let mut kernel = fixed::Kernel::new(&black_box(fixed::Settings {
        hz,
        ..Default::default()
    }));
    let mut time = 0;
    for i in 0..8 {
        #[cfg(reference)]
        let period = 1000;
        #[cfg(integer)]
        let period = u64::from(1_000_000 / hz);
        time += period + if i == 7 { 2500 } else { 0 };
        let gyro = black_box([i * 3, -17i16, 5]);
        let throttle = black_box(if i == 0 { 0u16 } else { 850 });
        let axes = black_box([50i16, -100, 200]);
        #[cfg(reference)]
        {
            use controle::*;
            let m = black_box(Mesures {
                temps_us: time,
                imu_us: time,
                gyro: gyro.map(|x| x as f32 / 1024.),
                accel: [0.02, -0.01, 9.81],
                rpm: None,
                aide_demandee: false,
            });
            let c = black_box(Some(guard::Request {
                age_us: 0,
                enabled: true,
                axes: axes.map(|x| x as f32 / 1000.),
                throttle: throttle as f32 / 2000.,
            }));
            mark();
            black_box(kernel.pas_battery(m, c, None, Some(12.)));
            mark();
        }
        #[cfg(integer)]
        {
            use fixed::*;
            let m = black_box(Sample {
                time_us: time,
                imu_us: time,
                gyro,
                accel: [4, -2, 1962],
                gyro_valid: true,
                accel_valid: true,
                battery_mv: Some(12000),
            });
            let c = black_box(Some(Command {
                age_us: 0,
                enabled: true,
                axes,
                throttle,
            }));
            mark();
            black_box(kernel.step(&m, c));
            mark();
        }
    }
    #[cfg(reference)]
    {
        mark();
        let (a, b, c) = black_box((512345, 230540, -178798));
        black_box(a + ((b as i64 * c as i64) >> 20) as i32);
        mark();
        mark();
        let (a, b, c) = black_box((0.5f32, 0.22, -0.17));
        black_box(a + b * c);
        mark();
    }
    #[cfg(integer)]
    {
        use fixed::*;
        // 300 ms of radio loss by 600 ms. Close a 50 ms descent window with
        // a fresh observer update after drag learning starts. Repeat with max delay.
        let mut kernel = Kernel::new(&black_box(Settings {
            hz,
            ..Default::default()
        }));
        let p = 1_000_000 / hz;
        for i in 1..=650000 / p {
            let time = u64::from(i * p + if i == 650000 / p { 2500 } else { 0 });
            let m = black_box(Sample {
                time_us: time,
                imu_us: time,
                gyro: [(i % 7) as i16, -27, 35],
                accel: [4, -2, 1600 + (i % 3) as i16],
                gyro_valid: true,
                accel_valid: true,
                battery_mv: Some(11700),
            });
            let c = black_box((i * p <= 300000).then_some(Command {
                age_us: 0,
                enabled: true,
                axes: [50, -100, 200],
                throttle: if i == 1 { 0 } else { 850 },
            }));
            let trace = i * p == 600000 || i * p == 650000;
            if trace {
                mark();
            }
            let out = black_box(kernel.step(&m, c));
            if trace {
                mark();
            }
            if !out.armed {
                loop {
                    core::hint::spin_loop()
                }
            }
        }
    }
    loop {
        mark()
    }
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {
        core::hint::spin_loop()
    }
}

#[cfg(split)]
#[no_mangle]
pub fn start() -> ! {
    use fixed::*;
    let hz = if cfg!(four) { 4000 } else { 2000 };
    let (mut fast, mut slow) = Kernel::split(&black_box(Settings {
        hz,
        ..Default::default()
    }));
    let p = 1_000_000 / hz;
    let mut accel_us = 0;
    for i in 1..=650000 / p {
        let t = i * p;
        let time = u64::from(t + u32::from(t >= 10000) + if t == 650000 { 2500 } else { 0 });
        if i == 1 || t % 2000 == 0 {
            accel_us = time;
        }
        let m = black_box(Sample {
            time_us: time,
            imu_us: time,
            gyro: if t == 10000 {
                [28000, -28000, 1]
            } else {
                [(i % 7) as i16, -27, 35]
            },
            accel: [
                4,
                -2,
                if accel_us <= 300000 {
                    2048
                } else {
                    1670 + (accel_us % 3) as i16
                },
            ],
            gyro_valid: true,
            accel_valid: true,
            battery_mv: Some(11700),
        });
        let c = black_box((t <= 300000).then_some(Command {
            age_us: 0,
            enabled: true,
            axes: [50, -100, 200],
            throttle: if i == 1 { 0 } else { 850 },
        }));
        let trace = matches!(t, 10000 | 299000 | 300000 | 599000 | 600000 | 650000);
        if trace {
            mark();
        }
        fast.set_rate_correction(black_box([0; 3]));
        let (motors, job) = fast.fast(&m.scale_raw(), black_box(accel_us), c);
        black_box(motors);
        if trace {
            mark();
            mark();
        }
        let Some(d) = slow.slow(black_box(job)) else {
            loop {
                core::hint::spin_loop()
            }
        };
        let stop = fast.publish(black_box(d));
        if trace {
            mark();
        }
        if stop && t < 650000 {
            loop {
                core::hint::spin_loop()
            }
        }
    }
    loop {
        mark()
    }
}
