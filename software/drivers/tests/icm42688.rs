use drivers::icm42688::{Config, Fault, Icm42688, Rotation, Sample, INIT_LIMIT_US, MAX_AGE_US};
mod common;
use common::{FakeImu, Rng};

fn driver(hz: u32) -> Icm42688 {
    Icm42688::new(Config::new(hz, Rotation::IDENTITY).unwrap())
}
/// Runs until the first sample or a fault that is not `Starting`.
fn start(d: &mut Icm42688, f: &mut FakeImu, hz: u32, t: &mut u64) -> Result<Sample, Fault> {
    let limit = *t + 2 * INIT_LIMIT_US;
    loop {
        *t += u64::from(1_000_000 / hz);
        f.sample();
        f.transfers = 0;
        let r = d.poll(f, *t);
        assert!(f.transfers <= 3, "bounded work per call");
        if r != Err(Fault::Starting) {
            return r;
        }
        assert!(*t < limit, "never ends");
    }
}

#[test]
fn starts_at_every_kernel_rate() {
    for (hz, code) in [(400, 6), (1000, 6), (2000, 5), (4000, 4), (8000, 3)] {
        let (mut d, mut f, mut t) = (driver(hz), FakeImu::default(), 0);
        let s = start(&mut d, &mut f, hz, &mut t).unwrap();
        // ±2000 deg/s and ±16 g (code 0), same rate on both, low noise mode, bank 0.
        assert_eq!(
            (f.regs[0x4f], f.regs[0x50], f.regs[0x4e], f.regs[0x76]),
            (code, code, 15, 0)
        );
        // Big endian data, I2C off, clock bits kept, AFSR off.
        assert_eq!((f.regs[0x4c], f.regs[0x4d]), (0x33, 0x51));
        assert_eq!(f.resets, 1);
        assert!((60_000..100_000).contains(&t), "gyro start time: {t}");
        assert!((s.accel[2] - 9.80665).abs() < 1e-5);
        assert!((s.gyro[2] - 3. * 2000f32.to_radians() / 32768.).abs() < 1e-9);
        let odr = if hz == 400 {
            1000
        } else {
            u64::from(1_000_000 / hz)
        };
        assert_eq!(s.date_us, t - odr);
    }
    for hz in [0, 500, 16_000] {
        assert!(Config::new(hz, Rotation::IDENTITY).is_none());
    }
}

#[test]
fn a_chip_that_does_not_start_well_is_a_fault_for_ever() {
    type Case = (&'static str, fn(&mut FakeImu), Fault);
    let cases: [Case; 9] = [
        ("dead bus", |f| f.dead = true, Fault::Bus),
        ("line low", |f| f.regs[0x75] = 0, Fault::NoAnswer),
        ("line high", |f| f.regs[0x75] = 0xff, Fault::NoAnswer),
        ("other chip", |f| f.regs[0x75] = 0x42, Fault::Identity(0x42)),
        (
            "range not written",
            |f| f.stuck = Some(0x4f),
            Fault::Config(0x4f),
        ),
        (
            "accel not written",
            |f| f.stuck = Some(0x50),
            Fault::Config(0x50),
        ),
        (
            "interface not written",
            |f| f.stuck = Some(0x4c),
            Fault::Config(0x4c),
        ),
        (
            "sensors stay off",
            |f| f.stuck = Some(0x4e),
            Fault::Config(0x4e),
        ),
        ("no sample", |f| f.alive = false, Fault::NoData),
    ];
    for (name, breaks, fault) in cases {
        // At 8 kHz every register differs from its reset value.
        let (mut d, mut f, mut t) = (driver(8000), FakeImu::default(), 0);
        breaks(&mut f);
        assert_eq!(start(&mut d, &mut f, 8000, &mut t), Err(fault), "{name}");
        assert!(t <= INIT_LIMIT_US + 10_000, "{name}: {t}");
        // Repairing the chip is not enough, a restart must be asked.
        f = FakeImu::default();
        for _ in 0..8000 {
            t += 125;
            f.sample();
            assert_eq!(d.poll(&mut f, t), Err(fault), "{name}");
        }
        d.restart();
        assert!(start(&mut d, &mut f, 8000, &mut t).is_ok(), "{name}");
    }
}

#[test]
fn a_reset_that_never_ends_is_a_fault() {
    struct NoReset(FakeImu);
    impl drivers::icm42688::Bus for NoReset {
        fn read(&mut self, r: u8, out: &mut [u8]) -> Option<()> {
            self.0.read(r, out)?;
            if r == 0x2d {
                out[0] &= !0x10;
            }
            Some(())
        }
        fn write(&mut self, r: u8, v: u8) -> Option<()> {
            self.0.write(r, v)
        }
    }
    let (mut d, mut f) = (driver(1000), NoReset(FakeImu::default()));
    let last = (1..1000).map(|i| d.poll(&mut f, i * 1000)).last();
    assert_eq!(last, Some(Err(Fault::Reset)));
}

#[test]
fn a_bus_that_fails_for_a_moment_does_not_stop_the_start() {
    let (mut d, mut f) = (driver(1000), FakeImu::default());
    let mut r = Rng(7);
    let mut ok = false;
    for i in 1..400 {
        f.sample();
        f.dead = r.below(4) == 0;
        ok |= d.poll(&mut f, i * 1000).is_ok();
    }
    assert!(ok);
}

fn running(hz: u32) -> (Icm42688, FakeImu, u64) {
    let (mut d, mut f, mut t) = (driver(hz), FakeImu::default(), 0);
    start(&mut d, &mut f, hz, &mut t).unwrap();
    (d, f, t)
}

#[test]
fn a_held_sample_keeps_its_date_then_expires() {
    for fault in [Fault::NoData, Fault::Bus, Fault::Invalid, Fault::Saturated] {
        let (mut d, mut f, mut t) = running(8000);
        f.raw[3] = 99;
        t += 125;
        f.sample();
        let good = d.poll(&mut f, t).unwrap();
        match fault {
            Fault::NoData => f.alive = false,
            Fault::Bus => f.dead = true,
            Fault::Invalid => f.raw[4] = -32768,
            _ => f.raw[1] = 32767,
        }
        let mut held = 0;
        loop {
            t += 125;
            f.sample();
            match d.poll(&mut f, t) {
                Ok(s) => assert_eq!(s, good),
                Err(e) => break assert_eq!(e, fault),
            }
            assert!(t - good.date_us <= MAX_AGE_US);
            held += 1;
        }
        assert_eq!(held, MAX_AGE_US / 125 - 1);
        // The driver recovers by itself: the arming gate keeps the fault.
        f = FakeImu {
            regs: f.regs,
            ..FakeImu::default()
        };
        t += 125;
        f.sample();
        assert_eq!(d.poll(&mut f, t).unwrap().date_us, t - 125);
    }
}

#[test]
fn a_chip_that_restarts_alone_is_a_fault() {
    let (mut d, mut f, mut t) = running(8000);
    f.power_on();
    let mut last = Ok(());
    for _ in 0..8000 {
        t += 125;
        f.sample();
        last = d.poll(&mut f, t).map(|_| ());
    }
    assert_eq!(last, Err(Fault::NoData));
}

#[test]
fn time_going_back_is_a_fault() {
    let (mut d, mut f, t) = running(1000);
    f.sample();
    assert_eq!(d.poll(&mut f, t - 1), Err(Fault::Clock));
}

#[test]
fn every_raw_value() {
    let (mut d, mut f, mut t) = running(8000);
    for raw in i16::MIN..=i16::MAX {
        for axis in [0, 5] {
            f.raw = [1, 2, 3, 4, 5, 6];
            f.raw[axis] = raw;
            // A long pause: a refused sample cannot hide behind the previous one.
            t += 10_000;
            f.sample();
            let got = d.poll(&mut f, t);
            match raw {
                i16::MIN => assert_eq!(got, Err(Fault::Invalid)),
                // The chip replaces -32768 and -32767 by -32766.
                32767 | -32767 | -32766 => assert_eq!(got, Err(Fault::Saturated)),
                _ => {
                    let s = got.unwrap();
                    let v = f64::from(raw) / 32768.;
                    let error = if axis == 0 {
                        f64::from(s.accel[0]) - v * 16. * 9.80665
                    } else {
                        f64::from(s.gyro[2]) - v * 2000f64.to_radians()
                    };
                    assert!(error.abs() < 2e-5, "{raw}: {error}");
                }
            }
        }
    }
}

#[test]
fn board_rotations() {
    // All matrices of -1, 0 and 1: only the 24 real rotations are accepted.
    let rows: Vec<[i8; 3]> = (0..27)
        .map(|i| [i % 3 - 1, i / 3 % 3 - 1, i / 9 - 1])
        .collect();
    let mut count = 0;
    for a in &rows {
        for b in &rows {
            for c in &rows {
                let Some(r) = Rotation::new([*a, *b, *c]) else {
                    continue;
                };
                count += 1;
                // Lengths and handedness are kept.
                let [x, y, z] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(|v| r.apply(v));
                let cross = [
                    x[1] * y[2] - x[2] * y[1],
                    x[2] * y[0] - x[0] * y[2],
                    x[0] * y[1] - x[1] * y[0],
                ];
                assert_eq!(cross, z);
            }
        }
    }
    assert_eq!(count, 24);
    // Rows give the body axes. Chip x points left, chip y points back.
    let r = Rotation::new([[0, -1, 0], [1, 0, 0], [0, 0, 1]]).unwrap();
    assert_eq!(r.apply([1., 2., 3.]), [-2., 1., 3.]);
    let mut d = Icm42688::new(Config::new(1000, r).unwrap());
    let (mut f, mut t) = (FakeImu::default(), 0);
    f.raw = [100, 200, 300, 10, 20, 30];
    let s = start(&mut d, &mut f, 1000, &mut t).unwrap();
    let (a, g) = (16. * 9.80665 / 32768., 2000f32.to_radians() / 32768.);
    for (got, want) in s.accel.iter().zip([-200. * a, 100. * a, 300. * a]) {
        assert!((got - want).abs() < 1e-5);
    }
    for (got, want) in s.gyro.iter().zip([-20. * g, 10. * g, 30. * g]) {
        assert!((got - want).abs() < 1e-7);
    }
}

#[test]
fn a_fault_reaches_the_kernel_as_an_invalid_measurement() {
    let (mut d, mut f, t) = running(8000);
    let mut last = 0;
    f.alive = false;
    for i in 1..100 {
        let now = t + 125 * i;
        if i == 50 {
            f.alive = true;
        }
        f.sample();
        let r = d.poll(&mut f, now);
        let m = d.measurements(&r, now, true);
        assert_eq!(
            (m.temps_us, m.aide_demandee, m.rpm.is_none()),
            (now, true, true)
        );
        assert_eq!(m.gyro.iter().all(|v| v.is_nan()), r.is_err());
        assert_eq!(m.accel.iter().all(|v| v.is_nan()), r.is_err());
        // The kernel refuses for ever a date that goes back.
        assert!(m.imu_us >= last && m.imu_us < now);
        last = m.imu_us;
    }
}
