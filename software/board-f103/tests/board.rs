use board_f103::{
    combine_timer,
    kernel::{Command, FakeKernel, Kernel, Output, Sample, Settings},
    pins,
    sbus_in::{LinkState, SbusInput, MAX_AGE_US},
    Ring, RxByte, Supervisor, APB1_HZ, APB2_HZ, FLASH_ACR, I2C1_CCR_400KHZ, I2C1_FREQ_MHZ,
    I2C1_TRISE_400KHZ, LOOP_HZ, MAX_GAP_US, PERIOD_US, SYSCLK_HZ, TIM2_PSC, TIM3_CLOCK_HZ,
    TIM_APB1_HZ, USART2_SBUS_BRR, USART2_SBUS_CR1, USART2_SBUS_CR2,
};
use drivers::{
    mpu6xxx::{BusError, Chip, Fault as ImuFault, I2cBus, INIT_LIMIT_US},
    oneshot125::{Timing, MAX_COMMAND},
};

struct FakeI2cMpu {
    regs: [u8; 128],
    accel: [i16; 3],
    gyro: [i16; 3],
    error: Option<BusError>,
    alive: bool,
    tick: u16,
}

impl FakeI2cMpu {
    fn new(chip: Chip) -> Self {
        let mut s = Self {
            regs: [0; 128],
            accel: [0, 0, 2048],
            gyro: [1, -1, 2],
            error: None,
            alive: true,
            tick: 0,
        };
        s.regs[0x75] = match chip {
            Chip::Mpu6050 => 0x68,
            Chip::Mpu6500 => 0x70,
        };
        s.regs[0x6b] = 0x40;
        s
    }

    fn sample(&mut self) {
        if !self.alive || self.regs[0x6b] & 0x40 != 0 || self.regs[0x38] & 1 == 0 {
            return;
        }
        let jitter = (self.tick & 1) as i16;
        self.tick = self.tick.wrapping_add(1);
        let vals = [
            self.accel[0],
            self.accel[1],
            self.accel[2],
            1200,
            self.gyro[0],
            self.gyro[1],
            self.gyro[2] + jitter,
        ];
        for (i, v) in vals.iter().enumerate() {
            self.regs[0x3b + 2 * i..0x3d + 2 * i].copy_from_slice(&v.to_be_bytes());
        }
        self.regs[0x3a] |= 1;
    }
}

impl I2cBus for FakeI2cMpu {
    fn read(&mut self, addr: u8, register: u8, out: &mut [u8]) -> Result<(), BusError> {
        if let Some(e) = self.error {
            return Err(e);
        }
        if addr != pins::IMU_ADDR {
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
        if let Some(e) = self.error {
            return Err(e);
        }
        if addr != pins::IMU_ADDR {
            return Err(BusError::Nack);
        }
        if register == 0x6b && value & 0x80 != 0 {
            let id = self.regs[0x75];
            self.regs = [0; 128];
            self.regs[0x75] = id;
            self.regs[0x6b] = 0x40;
        } else {
            self.regs[usize::from(register)] = value;
        }
        Ok(())
    }

    fn recover(&mut self) -> Result<(), BusError> {
        Ok(())
    }
}

fn sbus_frame(channels: [u16; 14], flags: u8) -> [u8; 25] {
    let mut f = [0u8; 25];
    f[0] = 0x0f;
    f[23] = flags;
    for i in 0..16 {
        let us = f64::from(*channels.get(i).unwrap_or(&1500));
        let raw = ((us - 1000.) * 1.6 + 192.).round() as u16;
        for bit in 0..11 {
            let at = 11 * i + bit;
            f[1 + at / 8] |= ((raw >> bit & 1) as u8) << (at % 8);
        }
    }
    f
}

/// Test-only kernel that passes throttle through to verify supervisor fault gating.
struct EchoKernel {
    out: Output,
}
impl Kernel for EchoKernel {
    fn new(_: &Settings) -> Self {
        Self {
            out: Output::STOPPED,
        }
    }
    fn step(&mut self, sample: &Sample, cmd: Option<Command>) -> Output {
        if !sample.is_valid() {
            return Output::STOPPED;
        }
        if self.out.armed {
            return self.out;
        }
        match cmd {
            Some(c) if c.arm => Output {
                motors: [c.throttle * 2; 4],
                armed: true,
            },
            _ => Output::STOPPED,
        }
    }
}

#[test]
fn clock_and_peripheral_register_math() {
    assert_eq!(SYSCLK_HZ, 72_000_000);
    assert_eq!(APB1_HZ, 36_000_000);
    assert_eq!(APB2_HZ, 72_000_000);
    assert_eq!(TIM_APB1_HZ, 72_000_000);
    assert_eq!(FLASH_ACR, 0x12);
    assert_eq!(TIM2_PSC, 71);
    assert_eq!(TIM3_CLOCK_HZ, 36_000_000);
    assert_eq!(LOOP_HZ, 1000);
    assert_eq!(PERIOD_US, 1000);

    // USART2 S-BUS: 36 MHz / 100000 = 360 exact; 8E2 (M=1, PCE=1, PS=0, STOP=2).
    assert_eq!(USART2_SBUS_BRR, 360);
    assert_eq!(
        USART2_SBUS_CR1 & (1 << 12 | 1 << 10 | 1 << 9),
        1 << 12 | 1 << 10
    );
    assert_eq!(USART2_SBUS_CR2 >> 12 & 3, 2);

    // I2C1 Fast Mode 400 kHz: FREQ=36, F/S=1, CCR=30 (exact 400 kHz), TRISE=11.
    assert_eq!(I2C1_FREQ_MHZ, 36);
    assert_eq!(I2C1_CCR_400KHZ, 0x8000 | 30);
    assert_eq!(I2C1_TRISE_400KHZ, 11);

    assert!(pins::resources_ok());
}

#[test]
fn timer_wrap_combination_is_monotonic_across_race() {
    assert_eq!(combine_timer(0, 0xffff, false), 0x0000_ffff);
    // Wrap occurred while IRQ was masked: high is still 0, cnt wrapped to 5, uif is true.
    assert_eq!(combine_timer(0, 5, true), 0x0001_0005);
    // Interrupt fired right before cnt wrapped? cnt is still high (>= 0x8000), do not double-add.
    assert_eq!(combine_timer(1, 0xffff, true), 0x0001_ffff);
    assert_eq!(combine_timer(1, 0, false), 0x0001_0000);
}

#[test]
fn ring_marks_hardware_errors_and_overflow() {
    let mut r = Ring::new();
    // Error without RXNE only increments lost.
    r.receive(0x04, 0xaa);
    assert_eq!(r.lost, 1);
    assert_eq!(r.take(), None);

    // Good byte then framing-error byte.
    r.receive(0x20, 0x0f);
    r.receive(0x22, 0x55);
    assert_eq!(
        r.take(),
        Some(RxByte {
            byte: 0x0f,
            damaged: false
        })
    );
    assert_eq!(
        r.take(),
        Some(RxByte {
            byte: 0x55,
            damaged: true
        })
    );

    // Fill 64 bytes and overflow by 1: last stored byte becomes marked damaged.
    for i in 0..65u8 {
        r.receive(0x20, i);
    }
    let mut last = None;
    for _ in 0..64 {
        last = r.take();
    }
    assert_eq!(
        last,
        Some(RxByte {
            byte: 63,
            damaged: true
        })
    );
}

#[test]
fn sbus_input_decodes_integer_commands_and_handles_failsafe_and_timeout() {
    fn send(ch: [u16; 14], flags: u8, sbus: &mut SbusInput, now: &mut u64) {
        let frame = sbus_frame(ch, flags);
        for &b in &frame {
            *now += 120;
            sbus.push(b, false, *now);
        }
        *now += 2000;
        sbus.quiet(*now);
    }

    let mut sbus = SbusInput::new();
    let mut now = 10_000u64;

    let mut ch = [1500; 14];
    ch[2] = 1500; // 50% throttle
    ch[4] = 1800; // arm on
                  // First frame sets baseline (jump guard needs 2 agreeing frames).
    send(ch, 0, &mut sbus, &mut now);
    assert_eq!(sbus.command(now), None);

    // Second agreeing frame accepted.
    send(ch, 0, &mut sbus, &mut now);
    assert_eq!(sbus.link(), LinkState::Good);
    let c = sbus.command(now).unwrap();
    assert_eq!(
        (c.roll, c.pitch, c.yaw, c.throttle, c.arm),
        (0, 0, 0, 500, true)
    );

    // Timeout after MAX_AGE_US clears command.
    assert!(sbus.command(now + MAX_AGE_US + 1).is_none());

    // Failsafe flag immediately drops command.
    send(ch, 1 << 3, &mut sbus, &mut now);
    assert_eq!(sbus.link(), LinkState::Failsafe);
    assert_eq!(sbus.command(now), None);

    // Low-throttle failsafe signature (CH3 <= 940) also drops command.
    send(ch, 0, &mut sbus, &mut now);
    send(ch, 0, &mut sbus, &mut now);
    assert!(sbus.command(now).is_some());
    ch[2] = 900;
    send(ch, 0, &mut sbus, &mut now);
    assert_eq!(sbus.link(), LinkState::Failsafe);
    assert_eq!(sbus.command(now), None);
}

#[test]
fn fake_kernel_always_keeps_motors_at_zero() {
    let mut sup =
        Supervisor::<FakeKernel>::new(Supervisor::<FakeKernel>::default_settings()).unwrap();
    let mut bus = FakeI2cMpu::new(Chip::Mpu6050);
    let stop = Timing::new(TIM3_CLOCK_HZ).unwrap().stop();
    let mut t = 0u64;

    // Boot IMU and run 200 ticks with armed S-BUS command: FakeKernel must still keep motors stopped.
    for _ in 0..400 {
        t += PERIOD_US;
        bus.sample();
        let out = sup.step(&mut bus, t);
        assert_eq!(out.pulses, [stop; 4]);
        assert!(!out.armed);
        if out.imu_fault.is_none() {
            assert!(!out.fault);
            assert!(out.feed_watchdog);
        }
    }
    assert!(sup.kernel().steps() >= 400);
}

#[test]
fn fault_overrun_and_invalid_kernel_output_stop_motors_and_watchdog() {
    let mut sup =
        Supervisor::<EchoKernel>::new(Supervisor::<EchoKernel>::default_settings()).unwrap();
    let mut bus = FakeI2cMpu::new(Chip::Mpu6500);
    let stop = sup.timing().stop();
    let mut t = 0u64;

    // Start IMU.
    for _ in 0..(INIT_LIMIT_US / PERIOD_US + 10) {
        t += PERIOD_US;
        bus.sample();
        let out = sup.step(&mut bus, t);
        if out.imu_fault.is_none() {
            break;
        }
    }

    // Feed two armed S-BUS frames at 50% throttle.
    let mut ch = [1500; 14];
    ch[2] = 1500;
    ch[4] = 1800;
    let frame = sbus_frame(ch, 0);
    for _ in 0..2 {
        let mut idx = 0;
        sup.drain_sbus(t, || {
            let b = *frame.get(idx)?;
            idx += 1;
            Some(RxByte {
                byte: b,
                damaged: false,
            })
        });
        t += 2000;
        sup.drain_sbus(t, || None);
        bus.sample();
        let _ = sup.step(&mut bus, t);
    }

    // Healthy armed tick emits mid-range pulse (> stop).
    t += PERIOD_US;
    bus.sample();
    let ok = sup.step(&mut bus, t);
    assert!(ok.armed && !ok.fault && ok.feed_watchdog);
    assert!(ok.pulses.iter().all(|&p| p > stop && p <= sup.timing().max));

    // IMU bus fault -> immediately stops motors and stops feeding watchdog once sample expires.
    bus.error = Some(BusError::Stuck);
    let mut faulted = false;
    for _ in 0..5 {
        t += PERIOD_US;
        let r = sup.step(&mut bus, t);
        if r.imu_fault == Some(ImuFault::StuckBus) {
            assert_eq!(r.pulses, [stop; 4]);
            assert!(!r.armed && r.fault && !r.feed_watchdog);
            faulted = true;
            break;
        }
    }
    assert!(faulted);

    // Timing overrun (> MAX_GAP_US) latches fault, stops motors and stops feeding watchdog.
    bus.error = None;
    t += MAX_GAP_US + 1;
    bus.sample();
    let overrun = sup.step(&mut bus, t);
    assert_eq!(overrun.pulses, [stop; 4]);
    assert!(!overrun.armed && overrun.fault && !overrun.feed_watchdog);

    // Out-of-range motor output (> 2000) from a broken kernel also stops all motors & watchdog.
    struct BadKernel;
    impl Kernel for BadKernel {
        fn new(_: &Settings) -> Self {
            Self
        }
        fn step(&mut self, _: &Sample, _: Option<Command>) -> Output {
            Output {
                motors: [1000, MAX_COMMAND + 1, 1000, 1000],
                armed: true,
            }
        }
    }
    let mut bad_sup =
        Supervisor::<BadKernel>::new(Supervisor::<BadKernel>::default_settings()).unwrap();
    let mut bus2 = FakeI2cMpu::new(Chip::Mpu6050);
    let mut t2 = 0;
    for _ in 0..250 {
        t2 += PERIOD_US;
        bus2.sample();
        let r = bad_sup.step(&mut bus2, t2);
        assert_eq!(r.pulses, [stop; 4]);
        assert!(!r.armed && r.fault && !r.feed_watchdog);
    }
}
