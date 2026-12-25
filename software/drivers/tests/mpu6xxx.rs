use drivers::mpu6xxx::{
    accel, gyro, BusError, Chip, Fault, I2cBus, Mpu6xxx, ACCEL, ADDR_HIGH, ADDR_LOW, GYRO,
    INIT_LIMIT_US,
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
    transfers: u32,
    reads: Vec<(u8, usize)>,
    resets: u32,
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
            transfers: 0,
            reads: Vec::new(),
            resets: 0,
        };
        s.power_on();
        s
    }

    fn power_on(&mut self) {
        self.regs = [0; 128];
        self.regs[0x6b] = if self.who_am_i == 0x68 { 0x40 } else { 0x01 };
        self.regs[0x75] = self.who_am_i;
    }

    fn sample(&mut self) {
        let awake = self.regs[0x6b] & 0x40 == 0;
        let irq_on = self.regs[0x38] & 1 != 0;
        if !self.alive || !awake || !irq_on {
            return;
        }
        let vals = [
            self.accel[0],
            self.accel[1],
            self.accel[2],
            self.temp,
            self.gyro[0],
            self.gyro[1],
            self.gyro[2],
        ];
        for (i, v) in vals.iter().enumerate() {
            self.regs[0x3b + 2 * i..0x3d + 2 * i].copy_from_slice(&v.to_be_bytes());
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

fn start(d: &mut Mpu6xxx, f: &mut FakeMpu, t: &mut u64) -> Result<Chip, Fault> {
    let limit = *t + 2 * INIT_LIMIT_US;
    loop {
        *t += 1000;
        f.sample();
        f.transfers = 0;
        let r = d.poll(f, *t);
        assert!(f.transfers <= 2, "bounded transfers per poll");
        if let Some(r) = r.transpose() {
            return r;
        }
        assert!(*t < limit, "init never finished");
    }
}

fn running(chip: Chip) -> (Mpu6xxx, FakeMpu, u64) {
    let (mut d, mut f, mut t) = (
        Mpu6xxx::new(ADDR_LOW).unwrap(),
        FakeMpu::new(chip, ADDR_LOW),
        0,
    );
    assert_eq!(start(&mut d, &mut f, &mut t), Ok(chip));
    (d, f, t)
}

#[test]
fn starts_both_chips_at_8_khz_and_full_range() {
    for chip in [Chip::Mpu6050, Chip::Mpu6500] {
        let mut d = Mpu6xxx::new(ADDR_HIGH).unwrap();
        let (mut f, mut t) = (FakeMpu::new(chip, ADDR_HIGH), 0);
        assert_eq!(start(&mut d, &mut f, &mut t), Ok(chip));
        assert_eq!(f.resets, 1);
        // DLPF_CFG = 0 (8 kHz gyro ODR) and SMPLRT_DIV = 0 on both chips for minimal delay.
        assert_eq!(
            [0x6b, 0x19, 0x1a, 0x1b, 0x1c, 0x38].map(|r: usize| f.regs[r]),
            [0x01, 0x00, 0x00, 0x18, 0x18, 0x01]
        );
        // ACCEL_CONFIG2 (0x1D) is only written for MPU-6500.
        assert_eq!(f.regs[0x1d], u8::from(chip == Chip::Mpu6500));
        f.sample();
        f.reads.clear();
        assert_eq!(d.read(&mut f), Ok(([1, -2, 3], [10, -20, 2048])));
        assert_eq!(f.reads, [ACCEL, GYRO]);
    }
    for bad in [0x00, 0x67, 0x6a, 0x7f, 0xff] {
        assert!(Mpu6xxx::new(bad).is_none());
    }
}

#[test]
fn init_faults_stay() {
    type Case = (&'static str, fn(&mut FakeMpu), Fault);
    let cases: [Case; 11] = [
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
        (
            "6500 accel filter stuck",
            |f| {
                f.who_am_i = 0x70;
                f.regs[0x75] = 0x70;
                f.stuck_reg = Some(0x1d);
            },
            Fault::Config(0x1d),
        ),
        ("no data", |f| f.alive = false, Fault::NoData),
    ];
    for (name, breaks, expected) in cases {
        let mut d = Mpu6xxx::new(ADDR_LOW).unwrap();
        let (mut f, mut t) = (FakeMpu::new(Chip::Mpu6050, ADDR_LOW), 0);
        breaks(&mut f);
        assert_eq!(start(&mut d, &mut f, &mut t), Err(expected), "{name}");
        f = FakeMpu::new(Chip::Mpu6050, ADDR_LOW);
        for _ in 0..10 {
            t += 1000;
            f.sample();
            assert_eq!(d.poll(&mut f, t), Err(expected), "{name}");
        }
    }
}

#[test]
fn transient_stuck_bus_during_startup_recovers() {
    let mut d = Mpu6xxx::new(ADDR_LOW).unwrap();
    let (mut f, mut t) = (FakeMpu::new(Chip::Mpu6050, ADDR_LOW), 0);
    f.error = Some(BusError::Stuck);
    assert_eq!(start(&mut d, &mut f, &mut t), Ok(Chip::Mpu6050));
    assert_eq!(f.recoveries, 1);
}

#[test]
fn clock_rollback_and_silent_reset_are_caught() {
    let (mut d, mut f, t) = running(Chip::Mpu6050);
    // The chip resets alone: INT_ENABLE clears and SLEEP returns.
    f.power_on();
    f.sample();
    assert_eq!(d.read(&mut f), Err(Fault::NoData));
    assert_eq!(d.poll(&mut f, t - 1), Err(Fault::Clock));
}

#[test]
fn bursts_decode_every_value_and_refuse_dead_lines() {
    for v in i16::MIN..=i16::MAX {
        let w = v.wrapping_mul(31);
        let [a, b] = v.to_be_bytes();
        let [c, d] = w.to_be_bytes();
        assert_eq!(gyro([a, b, c, d, 1, 2]), [v, w, 258]);
        assert_eq!(accel([1, a, b, c, d, 1, 2]), Ok([v, w, 258]));
    }
    // Still gyro: valid. The kernel stops on a frozen one.
    assert_eq!(gyro([0; 6]), [0; 3]);
    assert_eq!(accel([1, 0, 0, 0, 0, 0, 0]), Err(Fault::Damaged));
    assert_eq!(
        accel([1, 255, 255, 255, 255, 255, 255]),
        Err(Fault::Damaged)
    );
    assert_eq!(accel([0xff; 7]), Err(Fault::NoAnswer));
    assert_eq!(accel([0, 0, 1, 0, 1, 8, 0]), Err(Fault::NoData));
}
