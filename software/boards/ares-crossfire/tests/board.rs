use board_f103::{
    advance_slot, budget_for, combine_timer, decide_emit, healthy,
    kernel::{
        Command, FakeKernel, FakeSlowKernel, Kernel, Output, Sample, Settings, SlowKernel,
        SlowOutput, FLAG_ACCEL_OK, FLAG_FAULT, FLAG_FRESH, FLAG_GYRO_OK, FLAG_IMU_FAULT,
        FLAG_MISSED_SLOT,
    },
    pins::{self, Pin, Port},
    prio,
    sbus_in::{LinkState, SbusInput, MAX_AGE_US},
    select_hse, transfer_timeout_us, EmitAction, HseClock, Load, PhaseCycles, PulseTracker, Rest,
    Ring, RxByte, SlowMailbox, Supervisor, APB1_HZ, APB2_HZ, BUDGET, FLASH_ACR, FLIGHT_THROTTLE,
    I2C2_CCR_400KHZ, I2C2_FREQ_MHZ, I2C2_TRISE_400KHZ, I2C_ACCEL_STATUS_WIRE_US, I2C_GYRO_WIRE_US,
    I2C_SLOT_BUDGET_US, I2C_TRANSFER_BUDGET_US, IWDG_RUN_PR, IWDG_RUN_RLR, LOOP_HZ, MAX_GAP_US,
    MOTOR_TIM_CLOCK_HZ, MOTOR_TIM_PSC, PERIOD_US, REST_SAMPLES, SLOW_HZ, SYSCLK_HZ, TIM2_PSC,
    TIM_APB1_HZ, TIM_APB2_HZ, USART2_SBUS_BRR, USART2_SBUS_CR1, USART2_SBUS_CR2,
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
    stuck_unrecoverable: bool,
    recoveries: u32,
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
            stuck_unrecoverable: false,
            recoveries: 0,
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
        self.recoveries += 1;
        if self.stuck_unrecoverable {
            Err(BusError::Stuck)
        } else {
            self.error = None;
            Ok(())
        }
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

/// Armed test kernel that records every Sample and elapsed dt it sees so tests can prove
/// Supervisor never hides a fault or elapsed time.
struct ArmedKernel {
    armed: bool,
    seen: Vec<Sample>,
    last_time: Option<u64>,
    last_dt: Option<u64>,
}

impl Kernel for ArmedKernel {
    fn new(_: &Settings) -> Self {
        Self {
            armed: false,
            seen: Vec::new(),
            last_time: None,
            last_dt: None,
        }
    }

    fn step(&mut self, sample: &Sample, cmd: Option<Command>) -> Output {
        self.last_dt = self.last_time.and_then(|p| sample.time_us.checked_sub(p));
        self.last_time = Some(sample.time_us);
        self.seen.push(*sample);

        if !sample.is_valid() {
            self.armed = false;
            return Output::STOPPED;
        }
        match cmd {
            Some(c) if c.arm => {
                self.armed = true;
                let base = 200u16.saturating_add(c.throttle * 2).min(MAX_COMMAND);
                Output {
                    motors: [base; 4],
                    armed: true,
                }
            }
            Some(_) => {
                self.armed = false;
                Output::STOPPED
            }
            // Radio loss while already armed enters descent (stays armed at low throttle).
            None if self.armed => Output {
                motors: [400; 4],
                armed: true,
            },
            None => Output::STOPPED,
        }
    }
}

fn send_radio<K: Kernel>(
    sup: &mut Supervisor<K>,
    bus: &mut FakeI2cMpu,
    t: &mut u64,
    throttle_us: u16,
    arm: bool,
) {
    let mut ch = [1500; 14];
    ch[2] = throttle_us;
    ch[4] = if arm { 1800 } else { 1100 };
    let frame = sbus_frame(ch, 0);
    // Feed two agreeing frames across 1 ms ticks (each frame needs 1 ms silence to close).
    for _ in 0..2 {
        let mut idx = 0;
        *t += PERIOD_US;
        sup.drain_sbus(*t, || {
            let b = *frame.get(idx)?;
            idx += 1;
            Some(RxByte {
                byte: b,
                damaged: false,
            })
        });
        bus.sample();
        let _ = sup.step(bus, *t);

        // Two 1 ms ticks of silence close the S-BUS frame cleanly without missing a slot.
        for _ in 0..2 {
            *t += PERIOD_US;
            sup.drain_sbus(*t, || None);
            bus.sample();
            let _ = sup.step(bus, *t);
        }
    }
}

fn boot_and_arm(flying: bool) -> (Supervisor<ArmedKernel>, FakeI2cMpu, u64) {
    let mut sup =
        Supervisor::<ArmedKernel>::new(Supervisor::<ArmedKernel>::default_settings()).unwrap();
    let mut bus = FakeI2cMpu::new(Chip::Mpu6500);
    let mut t = 0u64;

    // 1. Wait for IMU startup + Rest calibration.
    for _ in 0..(INIT_LIMIT_US / PERIOD_US + REST_SAMPLES as u64 + 30) {
        t += PERIOD_US;
        bus.sample();
        let _ = sup.step(&mut bus, t);
        if sup.ready() {
            break;
        }
    }
    assert!(sup.ready(), "supervisor did not finish IMU boot + Rest");

    // 2. Disarmed low-throttle radio clears boot disarm lock.
    send_radio(&mut sup, &mut bus, &mut t, 1000, false);
    // 3. Arm on ground (low throttle <= 5%) or lift off (> 5% throttle).
    send_radio(&mut sup, &mut bus, &mut t, 1000, true);
    if flying {
        send_radio(&mut sup, &mut bus, &mut t, 1500, true);
    }

    t += PERIOD_US;
    bus.sample();
    let ok = sup.step(&mut bus, t);
    assert!(ok.armed && !ok.fault && ok.can_feed(true, false));
    assert_eq!(ok.flying, flying);
    (sup, bus, t)
}

#[test]
fn clock_and_peripheral_register_math() {
    assert_eq!(SYSCLK_HZ, 72_000_000);
    assert_eq!(APB1_HZ, 36_000_000);
    assert_eq!(APB2_HZ, 72_000_000);
    assert_eq!(TIM_APB1_HZ, 72_000_000);
    assert_eq!(TIM_APB2_HZ, 72_000_000);
    assert_eq!(FLASH_ACR, 0x12);
    assert_eq!(TIM2_PSC, 71);
    assert_eq!(MOTOR_TIM_PSC, 1);
    assert_eq!(MOTOR_TIM_CLOCK_HZ, 36_000_000);
    assert_eq!(LOOP_HZ, 1000);
    assert_eq!(PERIOD_US, 1000);
    assert_eq!(MAX_GAP_US, PERIOD_US + drivers::mpu6xxx::MAX_AGE_US);

    // USART2 S-BUS: 36 MHz / 100000 = 360 exact; 8E2 (M=1, PCE=1, PS=0, STOP=2).
    assert_eq!(USART2_SBUS_BRR, 360);
    assert_eq!(
        USART2_SBUS_CR1 & (1 << 12 | 1 << 10 | 1 << 9),
        1 << 12 | 1 << 10
    );
    assert_eq!(USART2_SBUS_CR2 >> 12 & 3, 2);

    // I2C2 Fast Mode 400 kHz: FREQ=36, F/S=1, CCR=30 (exact 400 kHz), TRISE=11.
    assert_eq!(I2C2_FREQ_MHZ, 36);
    assert_eq!(I2C2_CCR_400KHZ, 0x8000 | 30);
    assert_eq!(I2C2_TRISE_400KHZ, 11);

    // Bounded I2C slot budget leaves ample margin in a 1000 us slot for the kernel.
    assert!(transfer_timeout_us(1) >= 120 && transfer_timeout_us(1) <= 200);
    assert!(transfer_timeout_us(14) >= 450 && transfer_timeout_us(14) <= I2C_TRANSFER_BUDGET_US);
    const {
        assert!(I2C_SLOT_BUDGET_US < PERIOD_US - 250);
    }

    // IWDG run reload must survive MAX_GAP_US + PERIOD_US even at max 60 kHz LSI.
    let prescaler = 4u64 << IWDG_RUN_PR;
    let min_iwdg_us = (u64::from(IWDG_RUN_RLR) + 1) * prescaler * 1000 / 60;
    assert!(min_iwdg_us > MAX_GAP_US + PERIOD_US);
}

#[test]
fn hse_crystal_detection_selects_8_or_12_mhz_and_refuses_anything_else() {
    // 8 MHz HSE vs 8 MHz HSI (ratio ~1.00) -> PLL x9 = 72 MHz.
    assert_eq!(select_hse(25_600, 25_600), Some(HseClock::Mhz8));
    assert_eq!(select_hse(25_600, 24_320), Some(HseClock::Mhz8)); // -5%
    assert_eq!(select_hse(25_600, 26_880), Some(HseClock::Mhz8)); // +5%
    assert_eq!(HseClock::Mhz8.hz(), 8_000_000);
    assert_eq!(HseClock::Mhz8.pll_mul(), 9);
    assert_eq!(HseClock::Mhz8.hz() * HseClock::Mhz8.pll_mul(), SYSCLK_HZ);
    assert_eq!((HseClock::Mhz8.rcc_cfgr() >> 18) & 0xf, 7);

    // 12 MHz HSE vs 8 MHz HSI (ratio ~1.50) -> PLL x6 = 72 MHz.
    assert_eq!(select_hse(25_600, 38_400), Some(HseClock::Mhz12));
    assert_eq!(select_hse(25_600, 36_480), Some(HseClock::Mhz12)); // -5%
    assert_eq!(select_hse(25_600, 40_320), Some(HseClock::Mhz12)); // +5%
    assert_eq!(HseClock::Mhz12.hz(), 12_000_000);
    assert_eq!(HseClock::Mhz12.pll_mul(), 6);
    assert_eq!(HseClock::Mhz12.hz() * HseClock::Mhz12.pll_mul(), SYSCLK_HZ);
    assert_eq!((HseClock::Mhz12.rcc_cfgr() >> 18) & 0xf, 4);

    // Anything else MUST be refused (4, 6, 10, 14, 16, 24 MHz, dead/zero counters).
    for (hsi, hse) in [
        (0, 0),
        (25_600, 0),
        (100, 100),       // too short
        (25_600, 12_800), // 4 MHz
        (25_600, 19_200), // 6 MHz
        (25_600, 28_000), // ~8.75 MHz (in dead zone)
        (25_600, 32_000), // 10 MHz
        (25_600, 35_000), // ~10.9 MHz (in dead zone)
        (25_600, 44_800), // 14 MHz
        (25_600, 51_200), // 16 MHz
        (25_600, 76_800), // 24 MHz
    ] {
        assert_eq!(select_hse(hsi, hse), None, "hsi={hsi} hse={hse}");
    }
}

#[test]
fn naze32_pin_map_and_motor_pin_disjointness() {
    assert!(pins::resources_ok());
    assert!(pins::no_motor_pin_overlap());

    // Naze32 motor outputs: PA8, PA11, PB6, PB7 (and PB8, PB9 as PWM5/PWM6).
    assert_eq!(
        pins::MOTOR_PINS,
        [
            Pin::new(Port::A, 8),
            Pin::new(Port::A, 11),
            Pin::new(Port::B, 6),
            Pin::new(Port::B, 7),
        ]
    );
    assert_eq!(
        pins::POSSIBLE_MOTOR_PINS,
        [
            Pin::new(Port::A, 8),
            Pin::new(Port::A, 11),
            Pin::new(Port::B, 6),
            Pin::new(Port::B, 7),
            Pin::new(Port::B, 8),
            Pin::new(Port::B, 9),
        ]
    );
    // IMU on I2C2: PB10 (SCL), PB11 (SDA).
    assert_eq!(pins::I2C_SCL, Pin::new(Port::B, 10));
    assert_eq!(pins::I2C_SDA, Pin::new(Port::B, 11));

    // Every active motor pin is inside POSSIBLE_MOTOR_PINS.
    for m in pins::MOTOR_PINS {
        assert!(pins::POSSIBLE_MOTOR_PINS.contains(&m));
    }

    // No pin used by the sensor, radio, or serial port may be a possible motor pin.
    for p in pins::SENSOR_PINS
        .iter()
        .chain(pins::RADIO_PINS.iter())
        .chain(pins::SERIAL_PINS.iter())
        .chain(pins::DEBUG_PINS.iter())
        .chain(pins::LED_PINS.iter())
    {
        assert!(
            !pins::POSSIBLE_MOTOR_PINS.contains(p),
            "non-motor pin {p:?} collides with POSSIBLE_MOTOR_PINS"
        );
    }
}

#[test]
fn timer_wrap_combination_load_and_healthy_checks() {
    assert_eq!(combine_timer(0, 0xffff, false), 0x0000_ffff);
    assert_eq!(combine_timer(0, 5, true), 0x0001_0005);
    assert_eq!(combine_timer(1, 0xffff, true), 0x0001_ffff);
    assert_eq!(combine_timer(1, 0, false), 0x0001_0000);

    assert!(healthy(1000, 1999));
    assert!(!healthy(1000, 2000));
    assert!(!healthy(1000, 999));

    // TIM3 IRQ entry jitter (+/- 20 us) keeps exact nominal PERIOD_US steps; real missed ticks advance cleanly.
    assert_eq!(advance_slot(10_000, 11_018, 10_000), 10_000 + PERIOD_US);
    assert_eq!(advance_slot(10_000, 10_985, 10_000), 10_000 + PERIOD_US);
    assert_eq!(advance_slot(10_000, 12_005, 10_000), 10_000 + 2 * PERIOD_US);
    assert_eq!(advance_slot(10_000, 9_999, 10_000), 10_000);

    let mut load = Load::default();
    load.record(400);
    load.record(600);
    assert_eq!((load.max, load.mean), (600, 500));
}

#[test]
fn rest_calibration_rejects_motion_tilt_and_gaps() {
    let mut r = Rest::default();
    let still = |t: u64| drivers::mpu6xxx::Sample {
        date_us: t,
        gyro: [5, -5, 10],
        accel: [0, 0, 2048],
        accel_fresh: true,
        chip: Chip::Mpu6500,
    };
    for i in 0..(REST_SAMPLES - 1) {
        assert!(!r.add(still(u64::from(i) * PERIOD_US)));
        // Duplicate timestamp does not advance Rest.
        assert!(!r.add(still(u64::from(i) * PERIOD_US)));
    }
    // Motion resets the window.
    let mut moved = still(u64::from(REST_SAMPLES - 1) * PERIOD_US);
    moved.gyro[0] = 200;
    assert!(!r.add(moved));
    // Next good sample starts from 1, not REST_SAMPLES.
    assert!(!r.add(still(u64::from(REST_SAMPLES) * PERIOD_US)));

    // Complete REST_SAMPLES clean distinct samples.
    let mut t = u64::from(REST_SAMPLES + 1) * PERIOD_US;
    let mut done = false;
    for _ in 0..REST_SAMPLES {
        t += PERIOD_US;
        if r.add(still(t)) {
            done = true;
        }
    }
    assert!(done);
}

#[test]
fn ring_marks_hardware_errors_and_overflow() {
    let mut r = Ring::new();
    r.receive(0x04, 0xaa);
    assert_eq!(r.lost, 1);
    assert_eq!(r.take(), None);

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
    ch[2] = 1500;
    ch[4] = 1800;
    send(ch, 0, &mut sbus, &mut now);
    assert_eq!(sbus.command(now), None);

    send(ch, 0, &mut sbus, &mut now);
    assert_eq!(sbus.link(), LinkState::Good);
    let c = sbus.command(now).unwrap();
    assert_eq!(
        (c.roll, c.pitch, c.yaw, c.throttle, c.arm),
        (0, 0, 0, 500, true)
    );
    assert!(sbus.command(now + MAX_AGE_US + 1).is_none());

    send(ch, 1 << 3, &mut sbus, &mut now);
    assert_eq!(sbus.link(), LinkState::Failsafe);
    assert_eq!(sbus.command(now), None);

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
    let stop = Timing::new(MOTOR_TIM_CLOCK_HZ).unwrap().stop();
    let mut t = 0u64;

    for _ in 0..400 {
        t += PERIOD_US;
        bus.sample();
        let out = sup.step(&mut bus, t);
        assert_eq!(out.pulses, [stop; 4]);
        assert!(!out.armed);
        if out.imu_fault.is_none() {
            assert!(!out.fault);
            assert!(out.can_feed(true, false));
        }
    }
    assert!(sup.kernel().steps() > 0);
}

#[test]
fn one_timeout_stops_on_ground_but_survives_in_flight_and_notifies_kernel() {
    let stop = Timing::new(MOTOR_TIM_CLOCK_HZ).unwrap().stop();

    // Ground (armed at low throttle): one timeout stops immediately and notifies kernel.
    {
        let (mut sup, mut bus, mut t) = boot_and_arm(false);
        bus.error = Some(BusError::Timeout);
        t += PERIOD_US;
        let out = sup.step(&mut bus, t);
        assert_eq!(out.pulses, [stop; 4]);
        assert!(!out.armed && out.fault);
        assert!(!out.can_feed(true, false));
        assert!(!out.watchdog(true, false, 400));
        let last = *sup.kernel().seen.last().unwrap();
        assert_eq!(last.time_us, t);
        assert_eq!(sup.kernel().last_dt, Some(PERIOD_US));
        assert_ne!(last.flags & FLAG_FAULT, 0);
        assert_ne!(last.flags & FLAG_IMU_FAULT, 0);
    }

    // Flight (armed above FLIGHT_THROTTLE): one timeout holds sample, keeps flying,
    // shows elapsed time and IMU fault to kernel, does NOT feed watchdog on held tick,
    // then recovers cleanly on the next fresh sample.
    {
        let (mut sup, mut bus, mut t) = boot_and_arm(true);
        bus.error = Some(BusError::Timeout);
        t += PERIOD_US;
        let held = sup.step(&mut bus, t);
        assert!(held.armed && held.flying && !held.fault);
        assert!(held.pulses.iter().all(|&p| p > stop));
        assert!(!held.can_feed(true, false));
        assert!(!held.watchdog(true, false, 400));
        let last = *sup.kernel().seen.last().unwrap();
        assert_eq!(last.time_us, t);
        assert_eq!(sup.kernel().last_dt, Some(PERIOD_US));
        assert_eq!(last.flags & FLAG_FRESH, 0);
        assert_ne!(last.flags & FLAG_IMU_FAULT, 0);
        assert_eq!(last.flags & FLAG_FAULT, 0);
        assert!(last.is_valid());

        // Next tick succeeds: fresh sample, feeds watchdog again.
        bus.error = None;
        t += PERIOD_US;
        bus.sample();
        let ok = sup.step(&mut bus, t);
        assert!(ok.armed && ok.flying && !ok.fault);
        assert!(ok.can_feed(true, false));
        let fresh = *sup.kernel().seen.last().unwrap();
        assert_eq!(fresh.time_us, t);
        assert_eq!(fresh.flags, FLAG_GYRO_OK | FLAG_ACCEL_OK | FLAG_FRESH);
    }
}

#[test]
fn one_missed_slot_stops_on_ground_but_survives_in_flight_with_elapsed_time() {
    let stop = Timing::new(MOTOR_TIM_CLOCK_HZ).unwrap().stop();

    // Ground: one missed slot (2000 us gap) stops immediately and notifies kernel.
    {
        let (mut sup, mut bus, mut t) = boot_and_arm(false);
        t += 2 * PERIOD_US;
        bus.sample();
        let out = sup.step(&mut bus, t);
        assert_eq!(out.pulses, [stop; 4]);
        assert!(!out.armed && out.fault);
        assert!(!out.watchdog(false, true, 500));
        let last = *sup.kernel().seen.last().unwrap();
        assert_eq!(last.time_us, t);
        assert_eq!(sup.kernel().last_dt, Some(2 * PERIOD_US));
        assert_ne!(last.flags & FLAG_FAULT, 0);
        assert_ne!(last.flags & FLAG_MISSED_SLOT, 0);
    }

    // Flight: one missed slot (2000 us <= MAX_GAP_US) keeps flying, reports dt=2000 and
    // FLAG_MISSED_SLOT to kernel, and allows watchdog feed via flight_progress within MAX_GAP_US.
    {
        let (mut sup, mut bus, mut t) = boot_and_arm(true);
        t += 2 * PERIOD_US;
        bus.sample();
        let out = sup.step(&mut bus, t);
        assert!(out.armed && out.flying && !out.fault);
        assert!(out.pulses.iter().all(|&p| p > stop));
        assert!(!out.can_feed(true, true));
        assert!(out.watchdog(false, true, 500));
        assert!(!out.watchdog(false, true, MAX_GAP_US + 1));
        let last = *sup.kernel().seen.last().unwrap();
        assert_eq!(last.time_us, t);
        assert_eq!(sup.kernel().last_dt, Some(2 * PERIOD_US));
        assert_ne!(last.flags & FLAG_MISSED_SLOT, 0);
        assert_ne!(last.flags & FLAG_FRESH, 0);
        assert!(last.is_valid());
    }
}

#[test]
fn three_faults_in_a_row_stop_in_flight_and_on_ground() {
    let stop = Timing::new(MOTOR_TIM_CLOCK_HZ).unwrap().stop();

    // Case A: three consecutive I2C timeouts in flight exceed MAX_AGE_US (2500 us) and stop.
    {
        let (mut sup, mut bus, mut t) = boot_and_arm(true);
        bus.error = Some(BusError::Timeout);

        // 1st timeout (age 1125 <= 2500): held, still flying, no watchdog feed.
        t += PERIOD_US;
        let r1 = sup.step(&mut bus, t);
        assert!(r1.armed && !r1.fault && !r1.watchdog(true, false, 400));

        // 2nd timeout (age 2125 <= 2500): still within MAX_AGE_US (8 kHz ODR), no watchdog feed.
        t += PERIOD_US;
        let r2 = sup.step(&mut bus, t);
        assert!(r2.armed && !r2.fault && !r2.watchdog(true, false, 400));

        // 3rd timeout (age 3125 > 2500): expires -> stops and tells kernel.
        t += PERIOD_US;
        let r3 = sup.step(&mut bus, t);
        assert_eq!(r3.pulses, [stop; 4]);
        assert!(!r3.armed && r3.fault && !r3.watchdog(true, false, 400));
        let seen3 = *sup.kernel().seen.last().unwrap();
        assert_eq!(seen3.time_us, t);
        assert_ne!(seen3.flags & FLAG_FAULT, 0);
        assert_ne!(seen3.flags & FLAG_IMU_FAULT, 0);
    }

    // Case B: three missed slots in a row (4000 us > MAX_GAP_US = 3500 us) stop in flight.
    {
        let (mut sup, mut bus, mut t) = boot_and_arm(true);
        t += 4 * PERIOD_US;
        bus.sample();
        let out = sup.step(&mut bus, t);
        assert_eq!(out.pulses, [stop; 4]);
        assert!(!out.armed && out.fault && !out.watchdog(false, true, 500));
        let seen = *sup.kernel().seen.last().unwrap();
        assert_eq!(seen.time_us, t);
        assert_eq!(sup.kernel().last_dt, Some(4 * PERIOD_US));
        assert_ne!(seen.flags & FLAG_FAULT, 0);
        assert_ne!(seen.flags & FLAG_MISSED_SLOT, 0);
    }

    // Case C: ground stops on the very first of three timeouts.
    {
        let (mut sup, mut bus, mut t) = boot_and_arm(false);
        bus.error = Some(BusError::Timeout);
        for _ in 0..3 {
            t += PERIOD_US;
            let r = sup.step(&mut bus, t);
            assert_eq!(r.pulses, [stop; 4]);
            assert!(!r.armed && r.fault && !r.watchdog(true, false, 400));
        }
    }
}

#[test]
fn dead_sensor_stops_on_ground_and_after_age_limit_in_flight() {
    let stop = Timing::new(MOTOR_TIM_CLOCK_HZ).unwrap().stop();

    for flying in [false, true] {
        // Test both starting phases (dead sensor starting on a gyro-only tick AND on an accel tick).
        for extra_tick in [false, true] {
            let (mut sup, mut bus, mut t) = boot_and_arm(flying);
            if extra_tick {
                t += PERIOD_US;
                bus.sample();
                let _ = sup.step(&mut bus, t);
            }
            bus.alive = false;

            // Because INT_STATUS is a sticky latch cleared on read at 500 Hz:
            // if the chip dies right after a gyro-only tick, the next accel tick clears the
            // pre-death latch and the following 500 Hz read catches NoData (<= 3 ms ground,
            // <= 4 ms flight once MAX_AGE_US expires).
            let max_ticks = if flying { 4 } else { 3 };
            let mut stopped = false;
            for _ in 0..max_ticks {
                t += PERIOD_US;
                let r = sup.step(&mut bus, t);
                if !r.armed {
                    assert_eq!(r.pulses, [stop; 4]);
                    assert!(r.fault && !r.watchdog(true, false, 400));
                    let seen = *sup.kernel().seen.last().unwrap();
                    assert_ne!(seen.flags & FLAG_FAULT, 0);
                    assert_ne!(seen.flags & FLAG_IMU_FAULT, 0);
                    stopped = true;
                    break;
                }
            }
            assert!(
                stopped,
                "dead sensor did not stop within {max_ticks} ticks (flying={flying}, extra={extra_tick})"
            );
        }
    }
}

#[test]
fn stuck_bus_recovers_in_flight_stops_on_ground_and_stops_when_permanent() {
    let stop = Timing::new(MOTOR_TIM_CLOCK_HZ).unwrap().stop();

    // Ground: transient stuck bus still stops immediately.
    {
        let (mut sup, mut bus, mut t) = boot_and_arm(false);
        bus.error = Some(BusError::Stuck);
        t += PERIOD_US;
        let out = sup.step(&mut bus, t);
        assert_eq!(bus.recoveries, 1);
        assert_eq!(out.pulses, [stop; 4]);
        assert!(!out.armed && out.fault);
        let seen = *sup.kernel().seen.last().unwrap();
        assert_ne!(seen.flags & FLAG_FAULT, 0);
        assert_ne!(seen.flags & FLAG_IMU_FAULT, 0);
    }

    // Flight: recoverable stuck bus triggers 9-clock recover(), holds sample for 1 tick,
    // notifies kernel, and continues flight on the next tick.
    {
        let (mut sup, mut bus, mut t) = boot_and_arm(true);
        bus.error = Some(BusError::Stuck);
        t += PERIOD_US;
        let r1 = sup.step(&mut bus, t);
        assert_eq!(bus.recoveries, 1);
        assert!(r1.armed && r1.flying && !r1.fault);
        assert!(!r1.watchdog(true, false, 400));
        let seen1 = *sup.kernel().seen.last().unwrap();
        assert_ne!(seen1.flags & FLAG_IMU_FAULT, 0);
        assert_eq!(seen1.flags & FLAG_FRESH, 0);

        // Next tick after recovery succeeds.
        t += PERIOD_US;
        bus.sample();
        let r2 = sup.step(&mut bus, t);
        assert!(r2.armed && r2.flying && !r2.fault);
        assert!(r2.can_feed(true, false));
    }

    // Flight: permanently stuck bus stops once sample exceeds MAX_AGE_US.
    {
        let (mut sup, mut bus, mut t) = boot_and_arm(true);
        bus.error = Some(BusError::Stuck);
        bus.stuck_unrecoverable = true;

        let mut stopped = None;
        for _ in 0..4 {
            t += PERIOD_US;
            let r = sup.step(&mut bus, t);
            assert!(!r.watchdog(true, false, 400));
            if !r.armed {
                stopped = Some(r);
                break;
            }
        }
        let s = stopped.expect("permanently stuck bus must stop within MAX_AGE_US");
        assert_eq!(s.pulses, [stop; 4]);
        assert!(!s.armed && s.fault);
        assert_eq!(s.imu_fault, Some(ImuFault::StuckBus));
        let seen = *sup.kernel().seen.last().unwrap();
        assert_ne!(seen.flags & FLAG_FAULT, 0);
        assert_ne!(seen.flags & FLAG_IMU_FAULT, 0);
    }
}

#[test]
fn descent_keeps_flight_rules_and_stop_requires_rest_and_switch_cycle() {
    let stop = Timing::new(MOTOR_TIM_CLOCK_HZ).unwrap().stop();
    let (mut sup, mut bus, mut t) = boot_and_arm(true);

    // Drop throttle to zero (descent): flying stays true, so one timeout still does not kill it.
    send_radio(&mut sup, &mut bus, &mut t, 1000, true);
    assert!(sup.flying());
    const {
        assert!(FLIGHT_THROTTLE > 0);
    }
    bus.error = Some(BusError::Timeout);
    t += PERIOD_US;
    let r = sup.step(&mut bus, t);
    assert!(r.armed && r.flying && !r.fault);

    // Now force a fatal gap (> MAX_GAP_US): motors stop and cannot auto-restart while switch stays ON.
    bus.error = None;
    t += MAX_GAP_US + 1;
    bus.sample();
    let stopped = sup.step(&mut bus, t);
    assert_eq!(stopped.pulses, [stop; 4]);
    assert!(!stopped.armed && !stopped.flying && stopped.fault);

    // Even after REST_SAMPLES clean ticks with arm switch STILL ON, motors stay stopped.
    for _ in 0..(REST_SAMPLES + 20) {
        t += PERIOD_US;
        bus.sample();
        let r = sup.step(&mut bus, t);
        assert_eq!(r.pulses, [stop; 4]);
        assert!(!r.armed);
    }
    assert!(sup.ready());

    // Turn switch OFF then ON: arming succeeds again.
    send_radio(&mut sup, &mut bus, &mut t, 1000, false);
    send_radio(&mut sup, &mut bus, &mut t, 1000, true);
    t += PERIOD_US;
    bus.sample();
    let rearmed = sup.step(&mut bus, t);
    assert!(rearmed.armed && !rearmed.fault);
}

#[test]
fn ground_overrun_and_invalid_kernel_output_stop_motors_and_notify_kernel() {
    let stop = Timing::new(MOTOR_TIM_CLOCK_HZ).unwrap().stop();

    // Ground overrun stops motors; flight overrun does not stop motors.
    {
        let (mut sup, mut bus, mut t) = boot_and_arm(false);
        sup.overrun();
        let seen = *sup.kernel().seen.last().unwrap();
        assert_ne!(seen.flags & FLAG_FAULT, 0);
        t += PERIOD_US;
        bus.sample();
        let r = sup.step(&mut bus, t);
        assert_eq!(r.pulses, [stop; 4]);
        assert!(!r.armed);
    }
    {
        let (mut sup, mut bus, mut t) = boot_and_arm(true);
        sup.overrun();
        t += PERIOD_US;
        bus.sample();
        let r = sup.step(&mut bus, t);
        assert!(r.armed && r.flying && !r.fault);
    }

    // Out-of-range motor output (> 2000) from a broken kernel always stops all motors & watchdog.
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
    let mut saw_bad_output = false;
    for _ in 0..(INIT_LIMIT_US / PERIOD_US + REST_SAMPLES as u64 + 30) {
        let was_ready = bad_sup.ready();
        t2 += PERIOD_US;
        bus2.sample();
        let r = bad_sup.step(&mut bus2, t2);
        assert_eq!(r.pulses, [stop; 4]);
        assert!(!r.armed);
        if was_ready {
            saw_bad_output = true;
            assert!(r.fault && !r.watchdog(true, false, 400));
        }
    }
    assert!(saw_bad_output);
}

#[test]
fn loop_rate_budgets_at_1000_2000_and_4000_hz() {
    // Default rate stays 1000 Hz until the integer kernel is ready.
    assert_eq!(LOOP_HZ, 1000);
    assert_eq!(SLOW_HZ, 500);
    assert_eq!(BUDGET.loop_hz, LOOP_HZ);

    // Exact 400 kHz I2C wire times: 6 B gyro = 81 clocks = 202.5 us (203 ceil);
    // 7 B INT_STATUS+accel = 90 clocks = 225 us.
    assert_eq!(I2C_GYRO_WIRE_US, 203);
    assert_eq!(I2C_ACCEL_STATUS_WIRE_US, 225);

    // 1000 Hz: ample margin, gyro + accel + recovery all fit comfortably.
    let b1 = budget_for(1000).unwrap();
    assert_eq!(b1.period_us, 1000);
    assert_eq!(b1.period_cycles, 72_000);
    assert_eq!(b1.max_gap_us, 3500);
    assert_eq!(b1.rest_samples, 100);
    assert_eq!(b1.slow_div, 2);
    assert!(b1.gyro_fits_i2c_400khz);
    assert!(b1.full_loop_fits_i2c_400khz);
    assert!(b1.min_iwdg_us() > b1.max_gap_us + b1.period_us);
    assert!(b1.gyro_slot_headroom_us > 750);
    assert!(b1.accel_slot_headroom_us > 500);

    // 2000 Hz: possible on 400 kHz I2C (gyro-only slots have ~287 us; 500 Hz accel slot is tight ~52 us).
    let b2 = budget_for(2000).unwrap();
    assert_eq!(b2.period_us, 500);
    assert_eq!(b2.period_cycles, 36_000);
    assert_eq!(b2.max_gap_us, 3000);
    assert_eq!(b2.rest_samples, 200);
    assert_eq!(b2.slow_div, 4);
    assert!(b2.gyro_fits_i2c_400khz);
    assert!(b2.full_loop_fits_i2c_400khz);
    assert!(b2.min_iwdg_us() > b2.max_gap_us + b2.period_us);
    assert!(b2.gyro_slot_headroom_us >= 250);
    assert!(b2.accel_slot_headroom_us >= 50);

    // 4000 Hz: NOT feasible on 400 kHz I2C (203 us wire / ~213 us gyro leaves only ~37 us;
    // gyro+accel needs ~448 us > 250 us; 250 us OneShot125 pulse fills the entire 250 us slot).
    let b4 = budget_for(4000).unwrap();
    assert_eq!(b4.period_us, 250);
    assert_eq!(b4.period_cycles, 18_000);
    assert_eq!(b4.max_gap_us, 2750);
    assert_eq!(b4.rest_samples, 400);
    assert_eq!(b4.slow_div, 8);
    assert!(!b4.gyro_fits_i2c_400khz);
    assert!(!b4.full_loop_fits_i2c_400khz);
    assert!(b4.min_iwdg_us() > b4.max_gap_us + b4.period_us);

    // Unsupported rates are rejected.
    for bad in [0, 500, 1500, 3000, 8000] {
        assert!(budget_for(bad).is_none(), "hz={bad}");
    }
}

#[test]
fn emit_decision_skips_busy_pulse_counts_it_and_stops_only_after_max_gap_at_1_2_4_khz() {
    // Pure decision function edge cases.
    assert_eq!(decide_emit(false, 1000, None, 3500), EmitAction::Emit);
    // Hardware already busy before we ever launched a pulse -> Stop.
    assert_eq!(decide_emit(true, 1000, None, 3500), EmitAction::Stop);
    // Clock rollback -> Stop.
    assert_eq!(decide_emit(false, 999, Some(1000), 3500), EmitAction::Stop);

    // 1 kHz: late launch near 950 us (250 us pulse finishes at 1200 us),
    // followed by a quick next loop at 1150 us -> MUST Skip & count, NOT stop/halt!
    {
        let b1 = budget_for(1000).unwrap();
        let mut tracker = PulseTracker::new();
        // Slot 0 (t=0): late launch at wall=950 us -> pulse runs 950..1200 us.
        assert_eq!(tracker.step(false, 950, b1.max_gap_us), EmitAction::Emit);
        let pulse_end = 950 + 250;
        // Slot 1 (t=1000): quick loop reaches emit at wall=1150 us (< 1200 -> busy!).
        let busy = 1150 < pulse_end;
        assert!(busy);
        assert_eq!(tracker.step(busy, 1150, b1.max_gap_us), EmitAction::Skip);
        assert_eq!(tracker.skips(), 1);
        // Slot 2 (t=2000): arrives at wall=2250 us (>= 1200 -> free!) -> emits cleanly.
        assert_eq!(tracker.step(false, 2250, b1.max_gap_us), EmitAction::Emit);
        assert_eq!(tracker.skips(), 1);
    }

    // 2 kHz (500 us period) with 250 us full-throttle pulse:
    // normal cadence never skips; one late launch at 460 us skips the next slot and recovers.
    {
        let b2 = budget_for(2000).unwrap();
        let mut tracker = PulseTracker::new();
        let mut pulse_end = 0u64;
        for slot_idx in 0..10u64 {
            let launch = slot_idx * b2.period_us + 220;
            let busy = launch < pulse_end;
            assert_eq!(tracker.step(busy, launch, b2.max_gap_us), EmitAction::Emit);
            pulse_end = launch + 250;
        }
        assert_eq!(tracker.skips(), 0);

        // Late launch at slot 10 (+460 us -> pulse ends at 5710 us).
        let late = 10 * b2.period_us + 460;
        assert_eq!(
            tracker.step(late < pulse_end, late, b2.max_gap_us),
            EmitAction::Emit
        );
        pulse_end = late + 250;
        // Quick slot 11 (+220 us -> 5720? try +200 -> 5700 < 5710 -> busy -> Skip).
        let quick = 11 * b2.period_us + 200;
        assert_eq!(
            tracker.step(quick < pulse_end, quick, b2.max_gap_us),
            EmitAction::Skip
        );
        assert_eq!(tracker.skips(), 1);
        // Slot 12 (+220 us -> 6220 >= 5710 -> free -> Emit).
        let next = 12 * b2.period_us + 220;
        assert_eq!(
            tracker.step(next < pulse_end, next, b2.max_gap_us),
            EmitAction::Emit
        );
    }

    // 4 kHz (250 us period) with 250 us full-throttle pulse:
    // even tiny loop jitter (225 us then 215 us, or 251 us pulse) makes alternating slots collide
    // with the running 250 us pulse -> skips colliding slots without falsely stopping
    // (500 us between emits <= 2750 us max_gap_us).
    {
        let b4 = budget_for(4000).unwrap();
        let mut tracker = PulseTracker::new();
        let mut pulse_end = 0u64;
        let mut emitted = 0u32;
        for slot_idx in 0..20u64 {
            let work = if slot_idx % 2 == 0 { 225 } else { 215 };
            let launch = slot_idx * b4.period_us + work;
            let busy = launch < pulse_end;
            match tracker.step(busy, launch, b4.max_gap_us) {
                EmitAction::Emit => {
                    emitted += 1;
                    pulse_end = launch + 250;
                }
                EmitAction::Skip => {}
                EmitAction::Stop => panic!("4 kHz alternating 250 us pulse must not falsely stop"),
            }
        }
        assert_eq!(emitted, 10);
        assert_eq!(tracker.skips(), 10);
    }

    // Persistent busy beyond max_gap_us MUST Stop at every rate (1, 2, 4 kHz).
    for hz in [1000u32, 2000, 4000] {
        let b = budget_for(hz).unwrap();
        let mut tracker = PulseTracker::new();
        let t0 = 10_000u64;
        assert_eq!(tracker.step(false, t0, b.max_gap_us), EmitAction::Emit);

        let mut t = t0;
        let mut stopped_at = None;
        for _ in 0..30 {
            t += b.period_us;
            match tracker.step(true, t, b.max_gap_us) {
                EmitAction::Skip => assert!(t - t0 <= b.max_gap_us),
                EmitAction::Stop => {
                    stopped_at = Some(t - t0);
                    break;
                }
                EmitAction::Emit => panic!("busy timer cannot emit"),
            }
        }
        let elapsed = stopped_at.expect("must stop after max_gap_us");
        assert!(elapsed > b.max_gap_us && elapsed <= b.max_gap_us + b.period_us);
    }
}

#[test]
fn dwt_phase_cycles_tracks_worst_case_across_u32_wrap() {
    let mut cyc = PhaseCycles::default();
    cyc.record_sensor(1000, 16_000); // 15,000 cycles
    cyc.record_sensor(u32::MAX - 500, 19_500); // 20,001 cycles across u32 wrap
    cyc.record_sensor(50_000, 60_000); // 10,000 cycles (smaller, must not lower max)
    assert_eq!(cyc.sensor_max, 20_001);

    cyc.record_kernel(100, 4_100);
    cyc.record_kernel(u32::MAX - 10, 5_000);
    assert_eq!(cyc.kernel_max, 5_011);

    cyc.record_output(10, 310);
    cyc.record_output(u32::MAX - 100, 400);
    assert_eq!(cyc.output_max, 501);

    cyc.record_accel(0, 17_000);
    assert_eq!(cyc.accel_max, 17_000);
}

#[test]
fn interrupt_priorities_and_fast_slow_mailbox_are_preemption_safe() {
    const {
        assert!(prio::priorities_ok());
        // Lower numeric value = higher urgency on ARM Cortex-M NVIC.
        assert!(prio::TIM2 < prio::I2C2);
        assert!(prio::I2C2 < prio::USART2);
        assert!(prio::USART2 < prio::FAST_LOOP);
        assert!(prio::FAST_LOOP < prio::SLOW_LOOP);
        assert!(prio::SLOW_LOOP <= 15);
    }
    assert_eq!(prio::encode(prio::TIM2), prio::TIM2 << 4);
    assert_eq!(prio::encode(prio::SLOW_LOOP), prio::SLOW_LOOP << 4);

    // Simulate fast loop (TIM3) posting at 500 Hz and slow part (PendSV) being interrupted mid-step.
    let settings = Supervisor::<FakeKernel>::default_settings();
    let mut slow_kernel = FakeSlowKernel::new(&settings);
    let mut mbox = SlowMailbox::new();

    // Fast loop posts seq 1.
    let seq1 = mbox.post_from_fast(
        [0, 0, 2048],
        [1, 2, 3],
        2000,
        FLAG_GYRO_OK | FLAG_ACCEL_OK,
        None,
    );
    assert_eq!(seq1, 1);
    assert_eq!(mbox.overruns(), 0);

    // Slow part (PendSV) takes seq 1 by value into its own stack frame.
    let local_input = mbox.take_for_slow().unwrap();
    assert_eq!(local_input.seq, 1);

    // While PendSV is mid-calculation, fast loop preempts it and posts seq 2 AND seq 3 (1 overrun!).
    let seq2 = mbox.post_from_fast(
        [10, 0, 2048],
        [4, 5, 6],
        4000,
        FLAG_GYRO_OK | FLAG_ACCEL_OK,
        None,
    );
    assert_eq!(seq2, 2);
    assert_eq!(mbox.overruns(), 0);
    let seq3 = mbox.post_from_fast(
        [20, 0, 2048],
        [7, 8, 9],
        6000,
        FLAG_GYRO_OK | FLAG_ACCEL_OK,
        None,
    );
    assert_eq!(seq3, 3);
    assert_eq!(mbox.overruns(), 1);

    // PendSV resumes with its untouched local_input (seq 1) and publishes SlowOutput(seq 1).
    let out1 = slow_kernel.step_slow(&local_input);
    assert_eq!(
        out1,
        SlowOutput {
            seq: 1,
            ..SlowOutput::ZERO
        }
    );
    mbox.publish_from_slow(out1);
    assert_eq!(mbox.latest_for_fast().seq, 1);
    assert_eq!(mbox.slow_steps(), 1);

    // PendSV re-enters for the newer pending input (seq 3).
    let next_input = mbox.take_for_slow().unwrap();
    assert_eq!(next_input.seq, 3);
    assert_eq!(next_input.accel, [20, 0, 2048]);
    let out3 = slow_kernel.step_slow(&next_input);
    mbox.publish_from_slow(out3);
    assert_eq!(mbox.latest_for_fast().seq, 3);
    assert_eq!(mbox.slow_steps(), 2);
    assert_eq!(slow_kernel.steps(), 2);
    assert!(mbox.take_for_slow().is_none());
}

#[test]
fn motor_output_selection_supports_standard_servo_tilt_and_rejects_invalid() {
    // Default selection: PWM1..PWM4 = PA8, PA11, PB6, PB7 (TIM1 CH1/CH4 + TIM4 CH1/CH2).
    assert_eq!(pins::ACTIVE_MOTORS, [0, 1, 2, 3]);
    assert!(pins::motor_selection_ok(pins::ACTIVE_MOTORS));
    let t1_std = pins::timer_masks([0, 1, 2, 3], 1);
    let t4_std = pins::timer_masks([0, 1, 2, 3], 4);
    assert!(
        t1_std.used && t1_std.ccmr1 == 0x0078 && t1_std.ccmr2 == 0x7800 && t1_std.ccer == 0x1001
    );
    assert!(
        t4_std.used && t4_std.ccmr1 == 0x7878 && t4_std.ccmr2 == 0x0000 && t4_std.ccer == 0x0011
    );

    // SERVO_TILT selection: PWM3..PWM6 = PB6, PB7, PB8, PB9 (TIM1 unused, all 4 on TIM4 CH1..4).
    let servo_tilt = [2, 3, 4, 5];
    assert!(pins::motor_selection_ok(servo_tilt));
    assert_eq!(
        pins::motor_pins(servo_tilt),
        [
            Pin::new(Port::B, 6),
            Pin::new(Port::B, 7),
            Pin::new(Port::B, 8),
            Pin::new(Port::B, 9),
        ]
    );
    let t1_st = pins::timer_masks(servo_tilt, 1);
    let t4_st = pins::timer_masks(servo_tilt, 4);
    assert!(!t1_st.used && t1_st.ccer == 0);
    assert!(t4_st.used && t4_st.ccmr1 == 0x7878 && t4_st.ccmr2 == 0x7878 && t4_st.ccer == 0x1111);

    // Reordered outputs are allowed; duplicates or out-of-range (>= 6) are rejected.
    assert!(pins::motor_selection_ok([5, 3, 1, 0]));
    assert!(!pins::motor_selection_ok([0, 0, 2, 3]));
    assert!(!pins::motor_selection_ok([2, 3, 4, 6]));

    // CCR register offsets match ST RM0008 §14.4 / §15.4.
    assert_eq!(pins::ccr_offset(1), 0x34);
    assert_eq!(pins::ccr_offset(2), 0x38);
    assert_eq!(pins::ccr_offset(3), 0x3c);
    assert_eq!(pins::ccr_offset(4), 0x40);
}
