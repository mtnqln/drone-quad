use drivers::oneshot125::{pulse_us, Timing, MAX_COMMAND, MAX_US, MIN_US};

#[test]
fn clock_limits_and_resolution() {
    // STM32F103 timers: 72 MHz (PSC=0) and 36 MHz (PSC=1) and 1 MHz (PSC=71).
    let t72 = Timing::new(72_000_000).unwrap();
    assert_eq!((t72.min, t72.max, t72.arr()), (9000, 18000, 18000));

    let t36 = Timing::new(36_000_000).unwrap();
    assert_eq!((t36.min, t36.max, t36.arr()), (4500, 9000, 9000));

    let t1 = Timing::new(1_000_000).unwrap();
    assert_eq!((t1.min, t1.max, t1.arr()), (125, 250, 250));

    // Too slow (< 1 MHz) or too fast (max + 1 overflows u16).
    for bad in [0, 500_000, 999_999, 262_140_000, u32::MAX] {
        assert!(Timing::new(bad).is_none(), "{bad}");
    }
    // Just below u16 overflow: 262 MHz -> max = 65500, max + 1 = 65501 <= 65535.
    assert!(Timing::new(262_000_000).is_some());
}

#[test]
fn pulses_stay_in_range_and_are_monotonic() {
    let t = Timing::new(36_000_000).unwrap();
    assert_eq!(t.pulse(Some(0), true, false), t.stop());
    assert_eq!(t.pulse(Some(1000), true, false), 6750);
    assert_eq!(t.pulse(Some(MAX_COMMAND), true, false), t.max);

    let mut last = t.min;
    for cmd in 0..=MAX_COMMAND {
        let p = t.pulse(Some(cmd), true, false);
        assert!((t.min..=t.max).contains(&p), "cmd={cmd} p={p}");
        assert!(p >= last, "non-monotonic at cmd={cmd}: {p} < {last}");
        last = p;

        let us = pulse_us(Some(cmd), true, false);
        assert!((MIN_US..=MAX_US).contains(&us));
    }
    assert_eq!(last, t.max);
}

#[test]
fn any_fault_or_disarm_gives_stop_pulse() {
    let t = Timing::new(36_000_000).unwrap();
    for cmd in [0, 1, 1000, MAX_COMMAND, MAX_COMMAND + 1, u16::MAX] {
        // Disarmed always stops.
        assert_eq!(t.pulse(Some(cmd), false, false), t.stop());
        assert_eq!(pulse_us(Some(cmd), false, false), MIN_US);
        // Any fault always stops, even when armed.
        assert_eq!(t.pulse(Some(cmd), true, true), t.stop());
        assert_eq!(pulse_us(Some(cmd), true, true), MIN_US);
    }
    // Missing command stops.
    assert_eq!(t.pulse(None, true, false), t.stop());
    assert_eq!(pulse_us(None, true, false), MIN_US);
    // Every out-of-range command gives the stop pulse, never full throttle.
    for bad in [MAX_COMMAND + 1, 2001, 4095, 32768, u16::MAX] {
        assert_eq!(t.pulse(Some(bad), true, false), t.stop(), "bad={bad}");
        assert_eq!(pulse_us(Some(bad), true, false), MIN_US, "bad={bad}");
    }
}

#[test]
fn quad_pulses_stop_all_four_if_any_motor_is_invalid() {
    let t = Timing::new(36_000_000).unwrap();
    assert_eq!(
        t.pulses([0, 500, 1000, 2000], true, false),
        [4500, 5625, 6750, 9000]
    );
    assert_eq!(t.pulses([500, 500, 500, 500], false, false), [4500; 4]);
    assert_eq!(t.pulses([500, 500, 500, 500], true, true), [4500; 4]);
    // One corrupted motor command stops all four motors.
    for i in 0..4 {
        let mut cmds = [1000; 4];
        cmds[i] = MAX_COMMAND + 1;
        assert_eq!(t.pulses(cmds, true, false), [4500; 4], "motor {i}");
    }
}

#[test]
fn pwm2_one_pulse_compare_keeps_idle_low_and_exact_width() {
    let t = Timing::new(36_000_000).unwrap();
    // Width in PWM mode 2 (active for CNT >= CCR, CNT in 0..=ARR) is ARR + 1 - CCR.
    for p in [t.min, 6750, t.max] {
        let ccr = t.pwm2_compare(p);
        assert!(ccr >= 1, "CCR must never be 0 so idle CNT=0 stays low");
        assert!(ccr <= t.arr());
        let high_ticks = t.arr() + 1 - ccr;
        assert_eq!(high_ticks, p);
    }
    // Out-of-range pulse ticks fall back to the stop pulse, never a longer pulse.
    let stop_ccr = t.pwm2_compare(t.stop());
    for bad in [0, 1, t.min - 1, t.max + 1, u16::MAX] {
        assert_eq!(t.pwm2_compare(bad), stop_ccr, "bad={bad}");
    }
    // Off compare is strictly greater than ARR so output stays low all cycle.
    assert!(t.off_compare() > t.arr());
}
