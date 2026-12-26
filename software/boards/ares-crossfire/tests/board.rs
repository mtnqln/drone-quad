use board_f103::{
    boot::{Boot, Rest, REST_READS},
    combine_timer,
    pins::{self, Pin, Port},
    read_us,
    report::{count_resets, Cause, MAX_RESETS},
    select_hse, HseClock, Ring, RxByte, APB1_HZ, APB2_HZ, CLOCK_WAIT, COUNT_WAIT, DOG_WAIT,
    FLASH_ACR, HSE_WAIT, I2C2_CCR_400KHZ, I2C2_FREQ_MHZ, I2C2_TRISE_400KHZ, IWDG_BOOT_PR,
    IWDG_BOOT_RLR, IWDG_RUN_PR, IWDG_RUN_RLR, LOOP_HZ, MOTOR_TIMING, MOTOR_TIM_CLOCK_HZ,
    MOTOR_TIM_PSC, PERIOD_US, SYSCLK_HZ, TIM3_ARR, TIM_APB1_HZ, TIM_APB2_HZ, TIM_US_PSC,
    USART2_SBUS_BRR, USART2_SBUS_CR1, USART2_SBUS_CR2,
};
use drivers::{
    mpu6xxx::{BusError, I2cBus},
    oneshot125::Timing,
};

#[test]
fn clock_and_peripheral_register_math() {
    assert_eq!(SYSCLK_HZ, 72_000_000);
    assert_eq!(APB1_HZ, 36_000_000);
    assert_eq!(APB2_HZ, 72_000_000);
    assert_eq!(TIM_APB1_HZ, 72_000_000);
    assert_eq!(TIM_APB2_HZ, 72_000_000);
    assert_eq!(FLASH_ACR, 0x12);
    assert_eq!(TIM_US_PSC, 71);
    assert_eq!(MOTOR_TIM_PSC, 1);
    assert_eq!(MOTOR_TIM_CLOCK_HZ, 36_000_000);
    assert_eq!((LOOP_HZ, PERIOD_US, TIM3_ARR), (2000, 500, 499));
    assert_eq!(Some(MOTOR_TIMING), Timing::new(MOTOR_TIM_CLOCK_HZ));
    assert_eq!((read_us(6), read_us(7)), (203, 225));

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

    // The watchdog waits longer than the kernel, which stops the motors 3000 us after a fault.
    let ticks = (u64::from(IWDG_RUN_RLR) + 1) * (4 << IWDG_RUN_PR);
    assert_eq!(
        [60, 40, 30].map(|khz| ticks * 1000 / khz),
        [5600, 8400, 11200]
    );

    assert_eq!(combine_timer(0, 0xffff, false), 0x0000_ffff);
    assert_eq!(combine_timer(0, 5, true), 0x0001_0005);
    assert_eq!(combine_timer(1, 0xffff, true), 0x0001_ffff);
    assert_eq!(combine_timer(1, 0, false), 0x0001_0000);
}

/// Even if each wait that works takes nearly its limit, the last one gives its reason in time.
#[test]
fn the_waits_of_the_start_end_before_the_watchdog() {
    // Cycles of one look on the fast buses, on APB1 and in the count. `HSI`: at least 7.8 MHz.
    let us = |looks: u32, cycles: u64, khz: u64| u64::from(looks) * cycles * 1000 / khz;
    let (hsi, hse) = (7_800, 4_000);
    let boot_us = (u64::from(IWDG_BOOT_RLR) + 1) * (4 << IWDG_BOOT_PR) * 1000 / 60;
    // Until its settings are taken, the watchdog has those of its reset: /4 and 4096.
    assert!(us(DOG_WAIT, 15, hsi) < 4096 * 4 * 1000 / 60);
    // Flash, LSI, three times the RTC, first count, crystal.
    let first = us(1_000 + CLOCK_WAIT, 10, hsi)
        + us(4 * CLOCK_WAIT, 15, hsi)
        + us(COUNT_WAIT, 20, hsi)
        + us(HSE_WAIT, 10, hsi);
    // From a crystal of 4 MHz: switch, second count, switch.
    let second = us(2 * CLOCK_WAIT, 10, hse) + us(CLOCK_WAIT, 15, hse) + us(COUNT_WAIT, 20, hse);
    // PLL and switch.
    let third = us(2 * CLOCK_WAIT, 10, hsi);
    println!("{first} {second} {third} of {boot_us} us");
    // The line of the reason takes 5 ms.
    assert!([first, second, third].iter().all(|&t| t < boot_us - 20_000));
    // And long enough for the slowest good part, with the shortest look, 5 cycles.
    assert!(us(CLOCK_WAIT, 5, 8_200) > 10 * 200);
    assert!(us(COUNT_WAIT, 5, 16_000) > 2 * 32 * 4 * 1000 / 30);
    assert!(us(DOG_WAIT, 5, 72_000) > 6 * (4 << IWDG_BOOT_PR) * 1000 / 30);
}

#[test]
fn resets_by_the_watchdog_are_counted() {
    let (dog, power, pin) = (1 << 29 | 1 << 26, 3 << 26, 1 << 26);
    let kept = |n: u32| [n, !n];
    for n in 0..MAX_RESETS {
        assert_eq!(count_resets(dog, kept(n)), n + 1);
    }
    assert_eq!(count_resets(dog, kept(MAX_RESETS)), MAX_RESETS);
    // Power and pin always start normally, whatever the RAM says. With all flags, power wins.
    for csr in [power, pin, 0, power | dog] {
        assert_eq!(count_resets(csr, kept(MAX_RESETS)), 0);
    }
    // A RAM without a count.
    for ram in [[0; 2], [!0; 2], [0xa5a5_a5a5; 2], [3, 3], [MAX_RESETS, 0]] {
        assert_eq!(count_resets(dog, ram), 1);
    }
    assert_eq!(count_resets(dog, kept(1000)), MAX_RESETS);
    for (i, cause) in Cause::ALL.into_iter().enumerate() {
        assert_eq!(cause as usize, i);
    }
}

#[test]
fn hse_crystal_detection_selects_8_or_12_mhz_and_refuses_anything_else() {
    // 8 MHz HSE vs 8 MHz HSI (ratio ~1.00) -> PLL x9 = 72 MHz.
    assert_eq!(select_hse(25_600, 25_600), Some(HseClock::Mhz8));
    assert_eq!(select_hse(25_600, 24_960), Some(HseClock::Mhz8)); // HSI +2.5%
    assert_eq!(select_hse(25_600, 26_130), Some(HseClock::Mhz8)); // HSI -2%
    assert_eq!(HseClock::Mhz8.hz(), 8_000_000);
    assert_eq!(HseClock::Mhz8.pll_mul(), 9);
    assert_eq!(HseClock::Mhz8.hz() * HseClock::Mhz8.pll_mul(), SYSCLK_HZ);
    assert_eq!((HseClock::Mhz8.rcc_cfgr() >> 18) & 0xf, 7);

    // 12 MHz HSE vs 8 MHz HSI (ratio ~1.50) -> PLL x6 = 72 MHz.
    assert_eq!(select_hse(25_600, 38_400), Some(HseClock::Mhz12));
    assert_eq!(select_hse(25_600, 37_440), Some(HseClock::Mhz12)); // HSI +2.5%
    assert_eq!(select_hse(25_600, 39_190), Some(HseClock::Mhz12)); // HSI -2%
    assert_eq!(HseClock::Mhz12.hz(), 12_000_000);
    assert_eq!(HseClock::Mhz12.pll_mul(), 6);
    assert_eq!(HseClock::Mhz12.hz() * HseClock::Mhz12.pll_mul(), SYSCLK_HZ);
    assert_eq!((HseClock::Mhz12.rcc_cfgr() >> 18) & 0xf, 4);

    // Anything else MUST be refused (4, 6, 10, 14, 16, 24 MHz, dead/zero counters).
    for (hsi, hse) in [
        (0, 0),
        (25_600, 0),
        (100, 100),       // too short
        (25_600, 24_800), // 7.75 MHz
        (25_600, 26_400), // 8.25 MHz
        (25_600, 37_200), // 11.6 MHz
        (25_600, 39_600), // 12.4 MHz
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
    // First instructions after a reset: only these six pads become outputs.
    assert_eq!(
        [
            (Port::A, false),
            (Port::A, true),
            (Port::B, false),
            (Port::B, true)
        ]
        .map(|(port, high)| pins::pad_setup(port, high)),
        [0x4444_4444, 0x4444_2442, 0x2244_4444, 0x4444_4422]
    );
    assert_eq!([Port::A, Port::B].map(pins::pad_mask), [0x0900, 0x03c0]);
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

#[test]
fn rest_needs_still_and_level_readings_in_a_row() {
    let (gyro, level) = ([5, -5, 10], [0, 0, 2048]);
    for (g, a) in [
        ([200, 0, 0], level),
        (gyro, [0, 0, -2048]),
        (gyro, [500, 0, 1986]),
        (gyro, [0, 0, 1900]),
        (gyro, [80, 0, 2048]),
    ] {
        let mut r = Rest::default();
        for _ in 1..REST_READS {
            assert!(!r.add(gyro, level));
        }
        assert!(!r.add(g, a));
        for _ in 1..REST_READS {
            assert!(!r.add(gyro, level));
        }
        assert!(r.add(gyro, level));
    }
}

struct FakeMpu {
    registers: [u8; 128],
    dead: bool,
}

impl I2cBus for FakeMpu {
    fn read(&mut self, _: u8, register: u8, out: &mut [u8]) -> Result<(), BusError> {
        let r = usize::from(register);
        out.copy_from_slice(&self.registers[r..r + out.len()]);
        if self.dead {
            return Err(BusError::Nack);
        }
        Ok(())
    }
    fn write(&mut self, _: u8, register: u8, value: u8) -> Result<(), BusError> {
        // The reset bit clears alone.
        self.registers[usize::from(register)] = value & 0x7f;
        Ok(())
    }
    fn recover(&mut self) -> Result<(), BusError> {
        Ok(())
    }
}

#[test]
fn boot_waits_for_the_sensor_and_for_rest_and_reports_a_dead_one() {
    let mut mpu = FakeMpu {
        registers: [0; 128],
        dead: false,
    };
    mpu.registers[0x75] = 0x68;
    mpu.registers[0x3a] = 1;
    mpu.registers[0x3f] = 8; // 2048 counts, 1 g up
    let mut boot = Boot::new().unwrap();
    let done = (1..1000)
        .find(|ms| boot.poll(&mut mpu, ms * 1000).unwrap())
        .unwrap();
    assert!((260..300).contains(&done), "{done} ms");

    // A failure during the rest starts the rest again.
    let mut boot = Boot::new().unwrap();
    for ms in 1..1000 {
        mpu.dead = ms == done - 1;
        let ready = boot.poll(&mut mpu, ms * 1000).unwrap();
        assert_eq!(ready, ms >= done - 1 + u64::from(REST_READS), "{ms} ms");
    }

    mpu.dead = true;
    let mut boot = Boot::new().unwrap();
    let failed = (1..1000).find(|ms| boot.poll(&mut mpu, ms * 1000).is_err());
    assert!(failed.unwrap() < 400);
}

#[test]
fn ring_matches_a_fifo_across_wraps_and_overruns() {
    use std::collections::VecDeque;
    let mut fifo = VecDeque::<RxByte>::new();
    let mut ring = Ring::new();
    let mut seed = 252u32;
    let mut lost = 0;
    for _ in 0..100_000 {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        if seed >> 30 == 0 {
            assert_eq!(ring.take(), fifo.pop_front());
        } else {
            let byte = seed as u8;
            let status = seed >> 8;
            ring.receive(status, byte);
            let damaged = status & 15 != 0;
            lost += u32::from(damaged);
            if status & 32 != 0 {
                if fifo.len() == 64 {
                    lost += 1;
                    fifo.back_mut().unwrap().damaged = true;
                } else {
                    fifo.push_back(RxByte { byte, damaged });
                }
            }
        }
        assert_eq!(ring.lost, lost);
    }
    for item in fifo {
        assert_eq!(ring.take(), Some(item));
    }
    assert_eq!(ring.take(), None);
}
