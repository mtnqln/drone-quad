use drivers::icm42688::Rotation;
use drivers::mpu6xxx::{
    BusError, Chip, Config, Fault, I2cBus, Mpu6xxx, Sample, ACCEL_HZ, ADDR_HIGH, ADDR_LOW,
    DLPF_CFG, FROZEN_LIMIT, GYRO_ODR_US, I2C_ACCEL_STATUS_BYTES, I2C_GYRO_BYTES, INIT_LIMIT_US,
    MAX_AGE_US,
};

struct FakeMpu {
    addr: u8,
    who_am_i: u8,
    regs: [u8; 128],
    accel: [i16; 3],
    temp: i16,
    gyro: [i16; 3],
    error: Option<BusError>,
    stuck_unrecoverable: bool,
    recoveries: u32,
    alive: bool,
    stuck_reg: Option<u8>,
    reset_stuck: bool,
    raw_override: Option<[u8; 14]>,
    transfers: u32,
    reads: Vec<(u8, usize)>,
    resets: u32,
    tick: u16,
}

impl FakeMpu {
    fn new(chip: Chip, addr: u8) -> Self {
        let who_am_i = match chip {
            Chip::Mpu6050 => 0x68,
            Chip::Mpu6500 => 0x70,
        };
        let mut s = Self {
            addr,
            who_am_i,
            regs: [0; 128],
            accel: [10, -20, 2048],
            temp: 1000,
            gyro: [1, -2, 3],
            error: None,
            stuck_unrecoverable: false,
            recoveries: 0,
            alive: true,
            stuck_reg: None,
            reset_stuck: false,
            raw_override: None,
            transfers: 0,
            reads: Vec::new(),
            resets: 0,
            tick: 0,
        };
        s.power_on();
        s
    }

    fn power_on(&mut self) {
        self.regs = [0; 128];
        self.regs[0x6b] = if self.who_am_i == 0x68 { 0x40 } else { 0x01 };
        self.regs[0x75] = self.who_am_i;
    }

    fn sample(&mut self, vary: bool) {
        let awake = self.regs[0x6b] & 0x40 == 0;
        let irq_on = self.regs[0x38] & 1 != 0;
        if !self.alive || !awake || !irq_on {
            return;
        }
        if let Some(bytes) = self.raw_override {
            self.regs[0x3b..0x49].copy_from_slice(&bytes);
        } else {
            let jitter = if vary { (self.tick & 1) as i16 } else { 0 };
            self.tick = self.tick.wrapping_add(1);
            let vals = [
                self.accel[0],
                self.accel[1],
                self.accel[2],
                self.temp,
                self.gyro[0],
                self.gyro[1],
                self.gyro[2].wrapping_add(jitter),
            ];
            for (i, v) in vals.iter().enumerate() {
                self.regs[0x3b + 2 * i..0x3d + 2 * i].copy_from_slice(&v.to_be_bytes());
            }
        }
        self.regs[0x3a] |= 1;
    }
}

impl I2cBus for FakeMpu {
    fn read(&mut self, addr: u8, register: u8, out: &mut [u8]) -> Result<(), BusError> {
        self.transfers += 1;
        self.reads.push((register, out.len()));
        if let Some(err) = self.error {
            return Err(err);
        }
        if addr != self.addr {
            return Err(BusError::Nack);
        }
        let r = usize::from(register);
        out.copy_from_slice(&self.regs[r..r + out.len()]);
        if (r..r + out.len()).contains(&0x3a) {
            self.regs[0x3a] = 0;
        }
        Ok(())
    }

    fn write(&mut self, addr: u8, register: u8, value: u8) -> Result<(), BusError> {
        self.transfers += 1;
        if let Some(err) = self.error {
            return Err(err);
        }
        if addr != self.addr {
            return Err(BusError::Nack);
        }
        if register == 0x6b && value & 0x80 != 0 {
            let id = self.regs[0x75];
            self.power_on();
            self.regs[0x75] = id;
            if self.reset_stuck {
                self.regs[0x6b] |= 0x80;
            }
            self.resets += 1;
        } else if self.stuck_reg != Some(register) {
            self.regs[usize::from(register)] = value;
        }
        Ok(())
    }

    fn recover(&mut self) -> Result<(), BusError> {
        self.recoveries += 1;
        if self.stuck_unrecoverable {
            Err(BusError::Stuck)
        } else {
            self.error = None;
            Ok(())
        }
    }
}

fn start(d: &mut Mpu6xxx, f: &mut FakeMpu, hz: u32, t: &mut u64) -> Result<Sample, Fault> {
    let step = u64::from(1_000_000 / hz);
    let limit = *t + 2 * INIT_LIMIT_US;
    loop {
        *t += step;
        f.sample(true);
        f.transfers = 0;
        let r = d.poll(f, *t);
        assert!(f.transfers <= 3, "bounded transfers per poll");
        if r != Err(Fault::Starting) {
            return r;
        }
        assert!(*t < limit, "init never finished");
    }
}

fn running(chip: Chip, hz: u32) -> (Mpu6xxx, FakeMpu, u64) {
    let cfg = Config::new(hz, ADDR_LOW, Rotation::IDENTITY).unwrap();
    let (mut d, mut f, mut t) = (Mpu6xxx::new(cfg), FakeMpu::new(chip, ADDR_LOW), 0);
    let s = start(&mut d, &mut f, hz, &mut t).unwrap();
    assert_eq!(s.chip, chip);
    (d, f, t)
}

#[test]
fn starts_both_mpu6050_and_mpu6500_with_dlpf0_at_1_2_4_khz_and_lower() {
    assert_eq!(DLPF_CFG, 0x00);
    assert_eq!(GYRO_ODR_US, 125);
    assert_eq!(ACCEL_HZ, 500);
    assert_eq!(I2C_GYRO_BYTES, 6);
    assert_eq!(I2C_ACCEL_STATUS_BYTES, 7);

    for chip in [Chip::Mpu6050, Chip::Mpu6500] {
        for (hz, expected_accel_div) in [
            (200, 1),
            (250, 1),
            (500, 1),
            (1000, 2),
            (2000, 4),
            (4000, 8),
        ] {
            let cfg = Config::new(hz, ADDR_HIGH, Rotation::IDENTITY).unwrap();
            assert_eq!(cfg.accel_div(), expected_accel_div);
            let (mut d, mut f, mut t) = (Mpu6xxx::new(cfg), FakeMpu::new(chip, ADDR_HIGH), 0);
            let s = start(&mut d, &mut f, hz, &mut t).unwrap();
            assert_eq!(s.chip, chip);
            assert_eq!(f.resets, 1);
            // DLPF_CFG = 0 (8 kHz gyro ODR) and SMPLRT_DIV = 0 on both chips for minimal delay.
            assert_eq!(
                (
                    f.regs[0x6b],
                    f.regs[0x19],
                    f.regs[0x1a],
                    f.regs[0x1b],
                    f.regs[0x1c],
                    f.regs[0x38],
                ),
                (0x01, 0x00, 0x00, 0x18, 0x18, 0x01)
            );
            // ACCEL_CONFIG2 (0x1D) is only written for MPU-6500 (184 Hz anti-aliasing for 500 Hz accel).
            assert_eq!(
                f.regs[0x1d],
                if chip == Chip::Mpu6500 { 0x01 } else { 0x00 }
            );
            assert_eq!(s.accel, [10, -20, 2048]);
            assert_eq!(s.date_us, t - GYRO_ODR_US);
            assert!(s.accel_fresh);
        }
    }
    for bad_hz in [0, 100, 400, 3000, 8000] {
        assert!(Config::new(bad_hz, ADDR_LOW, Rotation::IDENTITY).is_none());
    }
    for bad_addr in [0x00, 0x67, 0x6a, 0x7f, 0xff] {
        assert!(Config::new(1000, bad_addr, Rotation::IDENTITY).is_none());
    }
}

#[test]
fn reads_gyro_alone_6_bytes_each_loop_and_accel_at_500_hz() {
    for (hz, div) in [(1000u32, 2usize), (2000, 4), (4000, 8)] {
        let step_us = 1_000_000 / u64::from(hz);
        let (mut d, mut f, mut t) = running(Chip::Mpu6050, hz);

        // Run 2 full accel cycles using split poll_gyro + conditional poll_accel.
        let mut accel_reads = 0usize;
        let mut gyro_only_ticks = 0usize;
        for _ in 0..(2 * div) {
            t += step_us;
            f.sample(true);
            f.reads.clear();

            // Fast phase: ONLY 6-byte gyro read (0x43..0x48).
            let s = d.poll_gyro(&mut f, t).unwrap();
            assert_eq!(f.reads, vec![(0x43, I2C_GYRO_BYTES)]);
            assert_eq!(s.date_us, t - GYRO_ODR_US);
            assert!(!s.accel_fresh);

            if d.accel_due() {
                f.reads.clear();
                f.accel = [100, -50, 2050];
                f.sample(true);
                let s2 = d.poll_accel(&mut f, t).unwrap();
                assert_eq!(f.reads, vec![(0x3a, I2C_ACCEL_STATUS_BYTES)]);
                assert!(s2.accel_fresh);
                assert_eq!(s2.accel, [100, -50, 2050]);
                accel_reads += 1;
            } else {
                gyro_only_ticks += 1;
            }
        }
        assert_eq!(accel_reads, 2, "hz={hz}");
        assert_eq!(gyro_only_ticks, 2 * (div - 1), "hz={hz}");
    }
}

#[test]
fn init_faults_stick_until_restart() {
    type Case = (&'static str, fn(&mut FakeMpu), Fault);
    let cases: [Case; 10] = [
        ("nack bus", |f| f.error = Some(BusError::Nack), Fault::Bus),
        (
            "stuck bus",
            |f| {
                f.error = Some(BusError::Stuck);
                f.stuck_unrecoverable = true;
            },
            Fault::StuckBus,
        ),
        ("reset stuck", |f| f.reset_stuck = true, Fault::Reset),
        ("open low", |f| f.regs[0x75] = 0x00, Fault::NoAnswer),
        ("open high", |f| f.regs[0x75] = 0xff, Fault::NoAnswer),
        ("wrong chip", |f| f.regs[0x75] = 0x47, Fault::Identity(0x47)),
        (
            "gyro config stuck",
            |f| f.stuck_reg = Some(0x1b),
            Fault::Config(0x1b),
        ),
        (
            "accel config stuck",
            |f| f.stuck_reg = Some(0x1c),
            Fault::Config(0x1c),
        ),
        (
            "pwr mgmt stuck",
            |f| f.stuck_reg = Some(0x6b),
            Fault::Config(0x6b),
        ),
        ("no data", |f| f.alive = false, Fault::NoData),
    ];
    for (name, breaks, expected) in cases {
        let cfg = Config::new(1000, ADDR_LOW, Rotation::IDENTITY).unwrap();
        let (mut d, mut f, mut t) = (Mpu6xxx::new(cfg), FakeMpu::new(Chip::Mpu6050, ADDR_LOW), 0);
        breaks(&mut f);
        assert_eq!(start(&mut d, &mut f, 1000, &mut t), Err(expected), "{name}");
        // Fixing the chip does not clear a permanent init failure without restart().
        f = FakeMpu::new(Chip::Mpu6050, ADDR_LOW);
        for _ in 0..10 {
            t += 1000;
            f.sample(true);
            assert_eq!(d.poll(&mut f, t), Err(expected), "{name}");
        }
        d.restart();
        assert!(start(&mut d, &mut f, 1000, &mut t).is_ok(), "{name}");
    }
}

#[test]
fn frozen_samples_are_detected_immediately_at_limit() {
    for chip in [Chip::Mpu6050, Chip::Mpu6500] {
        for hz in [1000u32, 2000] {
            let step_us = 1_000_000 / u64::from(hz);
            let limit = (hz / 20).max(u32::from(FROZEN_LIMIT)) as u16;
            let (mut d, mut f, mut t) = running(chip, hz);
            let mut ok_count = 0u16;
            let mut fault = None;
            for _ in 0..(limit + 5) {
                t += step_us;
                f.sample(false); // identical raw values every tick
                match d.poll(&mut f, t) {
                    Ok(_) => ok_count += 1,
                    Err(e) => {
                        fault = Some(e);
                        break;
                    }
                }
            }
            assert_eq!(fault, Some(Fault::Frozen), "{chip:?} hz={hz}");
            assert!(ok_count < limit, "must not hide behind MAX_AGE_US");
            // Fresh varying sample recovers cleanly.
            f.gyro[0] = 77;
            t += step_us;
            f.sample(true);
            assert!(d.poll(&mut f, t).is_ok());
        }
    }
}

#[test]
fn missing_samples_hold_up_to_max_age_then_fault() {
    let (mut d, mut f, mut t) = running(Chip::Mpu6050, 1000);
    // Align onto an accel tick so data_rdy_us is refreshed at t.
    loop {
        t += 1000;
        f.sample(true);
        let s = d.poll(&mut f, t).unwrap();
        if s.accel_fresh {
            break;
        }
    }
    f.alive = false;

    // Next tick is gyro-only (age 1000 <= MAX_AGE_US); tick 2 checks INT_STATUS -> NoData (age 2000 <= MAX_AGE_US);
    // tick 3 exceeds MAX_AGE_US (3000 > 2500) -> returns Err(Fault::NoData).
    let mut saw_fault = None;
    for _ in 0..4 {
        t += 1000;
        if let Err(e) = d.poll(&mut f, t) {
            saw_fault = Some(e);
            break;
        }
    }
    assert_eq!(saw_fault, Some(Fault::NoData));
}

#[test]
fn transient_bus_error_on_accel_tick_retries_next_tick_and_recovers() {
    let (mut d, mut f, mut t) = running(Chip::Mpu6500, 1000);
    // Step until the next tick will be an accel tick.
    t += 1000;
    f.sample(true);
    let _ = d.poll(&mut f, t).unwrap();
    // Next tick triggers accel: inject a single bus timeout.
    t += 1000;
    f.sample(true);
    let _ = d.poll_gyro(&mut f, t).unwrap();
    assert!(d.accel_due());
    f.error = Some(BusError::Timeout);
    assert!(d.poll_accel(&mut f, t).is_ok()); // held within MAX_AGE_US
    assert_eq!(d.last_fault(), Some(Fault::Bus));
    // Must stay due on the very next tick so a single error doesn't starve accel for 2 ms.
    assert!(d.accel_due());

    f.error = None;
    t += 1000;
    f.sample(true);
    let _ = d.poll_gyro(&mut f, t).unwrap();
    let ok = d.poll_accel(&mut f, t).unwrap();
    assert!(ok.accel_fresh);
    assert_eq!(d.last_fault(), None);
}

#[test]
fn damaged_and_saturated_samples_are_rejected() {
    let (mut d, mut f, mut t) = running(Chip::Mpu6500, 1000);

    // Helper: step past MAX_AGE_US so any fresh fault is not masked by hold.
    let poll_both = |d: &mut Mpu6xxx, f: &mut FakeMpu, t: &mut u64| {
        *t += MAX_AGE_US + 1000;
        f.sample(true);
        let g = d.poll_gyro(f, *t);
        if g.is_err() {
            return g;
        }
        d.poll_accel(f, *t)
    };

    // All-zero accel burst (SDA stuck low).
    f.raw_override = Some([0x00; 14]);
    assert_eq!(poll_both(&mut d, &mut f, &mut t), Err(Fault::Damaged));

    // All-0xFF accel burst (open SDA pull-up).
    f.raw_override = Some([0xff; 14]);
    assert_eq!(poll_both(&mut d, &mut f, &mut t), Err(Fault::Damaged));

    // Saturated axis: i16::MIN or i16::MAX on accel or gyro.
    f.raw_override = None;
    for bad in [i16::MIN, i16::MAX] {
        f.accel = [bad, 0, 2048];
        f.gyro = [1, -2, 3];
        assert_eq!(poll_both(&mut d, &mut f, &mut t), Err(Fault::Saturated));

        f.accel = [10, -20, 2048];
        f.gyro = [0, bad, 0];
        assert_eq!(poll_both(&mut d, &mut f, &mut t), Err(Fault::Saturated));
    }

    // Open-high INT_STATUS (0xFF) is NoAnswer.
    f.gyro = [1, 2, 3];
    t += MAX_AGE_US + 1000;
    f.regs[0x3a] = 0xff;
    assert_eq!(d.poll_accel(&mut f, t), Err(Fault::NoAnswer));

    // Stationary zero gyro [0, 0, 0] on a single sample is valid (not falsely Damaged).
    f.accel = [10, -20, 2048];
    f.gyro = [0, 0, 0];
    t += 1000;
    f.sample(false);
    let ok = d.poll_gyro(&mut f, t).unwrap();
    assert_eq!(ok.gyro, [0, 0, 0]);
}

#[test]
fn stuck_bus_triggers_recovery_and_faults_if_persistent() {
    let (mut d, mut f, mut t) = running(Chip::Mpu6050, 1000);

    // Recoverable stuck bus: recover() clears it, next poll succeeds.
    f.error = Some(BusError::Stuck);
    t += MAX_AGE_US + 1000;
    assert_eq!(d.poll(&mut f, t), Err(Fault::StuckBus));
    assert_eq!(f.recoveries, 1);

    t += 1000;
    f.sample(true);
    assert!(d.poll(&mut f, t).is_ok());

    // Unrecoverable stuck bus stays Fault::StuckBus and tries recovery each poll.
    f.error = Some(BusError::Stuck);
    f.stuck_unrecoverable = true;
    t += MAX_AGE_US + 1000;
    assert_eq!(d.poll(&mut f, t), Err(Fault::StuckBus));
    assert_eq!(f.recoveries, 2);
}

#[test]
fn silent_brownout_reset_and_clock_rollback_are_caught() {
    let (mut d, mut f, mut t) = running(Chip::Mpu6050, 1000);
    // Clock going backwards is an immediate fault.
    assert_eq!(d.poll(&mut f, t - 1), Err(Fault::Clock));

    // Chip resets on its own (brownout): INT_ENABLE clears and SLEEP returns -> NoData on accel/status check.
    f.power_on();
    t += MAX_AGE_US + 1000;
    f.sample(true);
    assert_eq!(d.poll_accel(&mut f, t), Err(Fault::NoData));
}

#[test]
fn rotation_turns_integer_readings_into_body_axes() {
    let r = Rotation::new([[0, -1, 0], [1, 0, 0], [0, 0, 1]]).unwrap();
    let cfg = Config::new(1000, ADDR_LOW, r).unwrap();
    let (mut d, mut f, mut t) = (Mpu6xxx::new(cfg), FakeMpu::new(Chip::Mpu6500, ADDR_LOW), 0);
    f.accel = [100, 200, 2048];
    f.gyro = [10, 20, 30];
    let s = start(&mut d, &mut f, 1000, &mut t).unwrap();
    assert_eq!(s.accel, [-200, 100, 2048]);
    assert_eq!(s.gyro[0], -20);
    assert_eq!(s.gyro[1], 10);
    assert!((30..=31).contains(&s.gyro[2]));
}

#[test]
fn transient_stuck_bus_during_startup_recovers() {
    let cfg = Config::new(1000, ADDR_LOW, Rotation::IDENTITY).unwrap();
    let (mut d, mut f, mut t) = (Mpu6xxx::new(cfg), FakeMpu::new(Chip::Mpu6050, ADDR_LOW), 0);
    f.error = Some(BusError::Stuck);
    let s = start(&mut d, &mut f, 1000, &mut t).unwrap();
    assert_eq!(s.chip, Chip::Mpu6050);
    assert!(f.recoveries >= 1);
}

#[test]
fn mpu6500_accel_config2_verify_is_checked() {
    let cfg = Config::new(1000, ADDR_LOW, Rotation::IDENTITY).unwrap();
    let (mut d, mut f, mut t) = (Mpu6xxx::new(cfg), FakeMpu::new(Chip::Mpu6500, ADDR_LOW), 0);
    f.stuck_reg = Some(0x1d);
    assert_eq!(
        start(&mut d, &mut f, 1000, &mut t),
        Err(Fault::Config(0x1d))
    );
}

#[test]
fn last_fault_exposes_transient_errors_even_while_sample_is_held() {
    let (mut d, mut f, mut t) = running(Chip::Mpu6050, 1000);
    assert_eq!(d.last_fault(), None);

    // One timeout on gyro: sample is held within MAX_AGE_US, but last_fault reports Fault::Bus.
    f.error = Some(BusError::Timeout);
    t += 1000;
    assert!(d.poll_gyro(&mut f, t).is_ok());
    assert_eq!(d.last_fault(), Some(Fault::Bus));

    // Fresh gyro clears last_fault.
    f.error = None;
    t += 1000;
    f.sample(true);
    assert!(d.poll_gyro(&mut f, t).is_ok());
    assert_eq!(d.last_fault(), None);

    // Transient stuck bus triggers recover() and reports Fault::StuckBus while holding sample.
    f.error = Some(BusError::Stuck);
    t += 1000;
    assert!(d.poll_gyro(&mut f, t).is_ok());
    assert_eq!(d.last_fault(), Some(Fault::StuckBus));
    assert_eq!(f.recoveries, 1);

    // Next good sample clears last_fault again.
    t += 1000;
    f.sample(true);
    assert!(d.poll_gyro(&mut f, t).is_ok());
    assert_eq!(d.last_fault(), None);
}
