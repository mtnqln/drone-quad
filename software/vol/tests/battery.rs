use controle::{
    battery::{
        BatteryFault, BatteryLevel, BatteryLimits, FROZEN_MOVE_US, FROZEN_US, LIMIT_HOLD_US,
        LIMIT_RATE_PER_S, MISSING_US, WARN_HOLD_US,
    },
    guard::{Mode, Request},
    Mesures, Profil, Vol,
};

fn profil() -> Profil {
    Profil {
        gaz_descente: 0.26,
        drag: 0.13,
        angles: [0.; 3],
        frequence: 68.,
        bande: None,
    }
}

fn sample(t_us: u64) -> Mesures {
    Mesures {
        temps_us: t_us,
        imu_us: t_us,
        gyro: [(t_us % 251) as f32 * 0.0002; 3],
        accel: [0., 0., 9.81],
        rpm: None,
        aide_demandee: false,
    }
}

fn radio(enabled: bool, throttle: f32) -> Request {
    Request {
        age_us: 0,
        enabled,
        axes: [0.; 3],
        throttle,
    }
}

/// Slight deterministic ripple so a live battery is not mistaken for a frozen ADC.
fn live(base_v: f32, step: u64) -> f32 {
    base_v + if step.is_multiple_of(2) { 0.0 } else { 0.005 }
}

fn arm_kernel<const F: u32>(limits: BatteryLimits, start_v: f32) -> (Vol<F>, u64) {
    let dt = 1_000_000 / u64::from(F);
    let mut v = Vol::<F>::initialiser(profil()).unwrap();
    v.set_battery(limits).unwrap();
    let s = v.pas_battery(sample(0), Some(radio(true, 0.0)), None, Some(start_v));
    assert_eq!(s.mode, Mode::Pilot);
    (v, dt)
}

#[test]
fn invalid_limits_are_rejected() {
    let mut v = Vol::<400>::initialiser(profil()).unwrap();
    let base = BatteryLimits::GRAND_DRONE;
    for bad in [
        BatteryLimits {
            warn_v: base.arm_min_v,
            ..base
        },
        BatteryLimits {
            limit_v: base.warn_v,
            ..base
        },
        BatteryLimits {
            valid_min_v: 0.0,
            ..base
        },
        BatteryLimits {
            throttle_floor: 1.0,
            ..base
        },
        BatteryLimits {
            throttle_floor: 0.1,
            ..base
        },
        BatteryLimits {
            warn_v: f32::NAN,
            ..base
        },
    ] {
        assert!(v.set_battery(bad).is_none(), "{bad:?}");
    }
}

#[test]
fn arming_refused_under_rest_threshold_for_both_drones() {
    for limits in [BatteryLimits::GRAND_DRONE, BatteryLimits::PETIT_DRONE] {
        let mut v = Vol::<400>::initialiser(profil()).unwrap();
        v.set_battery(limits).unwrap();

        // Low voltage at rest refuses arming immediately.
        let s = v.pas_battery(
            sample(0),
            Some(radio(true, 0.0)),
            None,
            Some(limits.arm_min_v - 0.1),
        );
        assert_eq!(s.mode, Mode::Idle);
        assert_eq!(s.moteurs, [0.; 4]);
        assert!(v.battery().arm_refused);

        // Disarm and plug in a full 3S battery: voltage rises above arm_min_v and arming works.
        let mut t = 2500;
        for step in 1..2000 {
            v.pas_battery(
                sample(t),
                Some(radio(false, 0.0)),
                None,
                Some(live(12.4, step)),
            );
            t += 2500;
        }
        assert!(!v.battery().arm_refused);
        let s = v.pas_battery(sample(t), Some(radio(true, 0.0)), None, Some(12.4));
        assert_eq!(s.mode, Mode::Pilot);
    }
}

#[test]
fn warning_always_comes_first_then_slow_throttle_limit_with_pilot_control() {
    for limits in [BatteryLimits::GRAND_DRONE, BatteryLimits::PETIT_DRONE] {
        let (mut v, dt) = arm_kernel::<400>(limits, 12.2);
        let mut t = dt;
        let mut saw_warn_before_limit = false;
        let mut prev_cap = 1.0_f32;
        let mut limit_start_us = None;

        // Drop straight below limit_v (e.g. dying battery at 9.2 V).
        for step in 1..=(400 * 25) {
            let s = v.pas_battery(
                sample(t),
                Some(radio(true, 0.95)),
                None,
                Some(live(9.2, step)),
            );
            let b = v.battery();
            assert_eq!(s.mode, Mode::Pilot, "low battery must never cut motors");
            assert!(
                b.throttle_cap <= prev_cap + 1e-6,
                "cap must never jump up while armed"
            );
            assert!(
                prev_cap - b.throttle_cap <= LIMIT_RATE_PER_S * (dt as f32 * 1e-6) + 1e-5,
                "cap must lower slowly"
            );
            if b.level == BatteryLevel::Warning {
                saw_warn_before_limit = true;
                assert_eq!(b.throttle_cap, 1.0);
            }
            if b.level == BatteryLevel::Limited && limit_start_us.is_none() {
                assert!(saw_warn_before_limit, "warning must come before limit");
                limit_start_us = Some(t);
            }
            prev_cap = b.throttle_cap;
            t += dt;
        }

        let b = v.battery();
        assert_eq!(b.level, BatteryLevel::Limited);
        assert!((b.throttle_cap - limits.throttle_floor).abs() < 1e-4);
        assert!(limit_start_us.unwrap() >= u64::from(WARN_HOLD_US + LIMIT_HOLD_US));

        // Pilot keeps full control below the floor and can still lower throttle to land.
        let low = v.pas_battery(sample(t), Some(radio(true, 0.20)), None, Some(9.2));
        let high = v.pas_battery(sample(t + dt), Some(radio(true, 0.95)), None, Some(9.21));
        assert_eq!(low.mode, Mode::Pilot);
        assert_eq!(high.mode, Mode::Pilot);
        let mean_low = low.moteurs.iter().sum::<f32>() / 4.0;
        let mean_high = high.moteurs.iter().sum::<f32>() / 4.0;
        assert!((mean_low - 0.20).abs() < 0.05, "mean_low={mean_low}");
        assert!(
            (mean_high - limits.throttle_floor).abs() < 0.05,
            "mean_high={mean_high} vs floor={}",
            limits.throttle_floor
        );
    }
}

#[test]
fn short_full_throttle_sag_does_not_trigger_limit() {
    for limits in [BatteryLimits::GRAND_DRONE, BatteryLimits::PETIT_DRONE] {
        let (mut v, dt) = arm_kernel::<400>(limits, 11.4);
        let mut t = dt;

        // Fly at hover (11.2 V) for 1 s.
        for step in 1..=400 {
            v.pas_battery(
                sample(t),
                Some(radio(true, 0.5)),
                None,
                Some(live(11.2, step)),
            );
            t += dt;
        }
        assert_eq!(v.battery().level, BatteryLevel::Normal);

        // Short 2.0 s full-throttle punch sags voltage by 1.4 V (below limit_v!).
        for step in 1..=800 {
            v.pas_battery(
                sample(t),
                Some(radio(true, 1.0)),
                None,
                Some(live(9.8, step)),
            );
            t += dt;
        }

        // Back to hover (11.1 V) for 3 s.
        for step in 1..=1200 {
            v.pas_battery(
                sample(t),
                Some(radio(true, 0.5)),
                None,
                Some(live(11.1, step)),
            );
            t += dt;
        }

        assert_ne!(
            v.battery().level,
            BatteryLevel::Limited,
            "short sag must not trigger throttle limit"
        );
        assert_eq!(v.battery().throttle_cap, 1.0);
    }
}

#[test]
fn no_flip_flop_when_voltage_rebounds_in_flight() {
    let limits = BatteryLimits::GRAND_DRONE;
    let (mut v, dt) = arm_kernel::<400>(limits, 12.0);
    let mut t = dt;

    // Drive into Warning first.
    for step in 1..=(400 * 5) {
        v.pas_battery(
            sample(t),
            Some(radio(true, 0.6)),
            None,
            Some(live(10.35, step)),
        );
        t += dt;
    }
    assert_eq!(v.battery().level, BatteryLevel::Warning);

    // Voltage rebounds well above warn_v while armed: stays Warning (one-way in flight).
    for step in 1..=(400 * 5) {
        v.pas_battery(
            sample(t),
            Some(radio(true, 0.3)),
            None,
            Some(live(11.8, step)),
        );
        t += dt;
    }
    assert_eq!(v.battery().level, BatteryLevel::Warning);

    // Drive into Limited.
    for step in 1..=(400 * 6) {
        v.pas_battery(
            sample(t),
            Some(radio(true, 0.6)),
            None,
            Some(live(9.5, step)),
        );
        t += dt;
    }
    assert_eq!(v.battery().level, BatteryLevel::Limited);

    // Voltage rebounds strongly because throttle is now lower: stays Limited, no flip-flop!
    for step in 1..=(400 * 5) {
        v.pas_battery(
            sample(t),
            Some(radio(true, 0.3)),
            None,
            Some(live(11.8, step)),
        );
        t += dt;
    }
    assert_eq!(v.battery().level, BatteryLevel::Limited);
}

#[test]
fn missing_absurd_and_frozen_voltage_reported_and_never_change_flight() {
    let limits = BatteryLimits::GRAND_DRONE;
    let dt = 2500u64;

    // Compare a baseline kernel (no battery) against kernels fed missing, absurd, or frozen values.
    for case in [
        "missing",
        "absurd_zero",
        "absurd_high",
        "absurd_nan",
        "frozen",
        "frozen_move",
    ] {
        let mut base = Vol::<400>::initialiser(profil()).unwrap();
        let mut mon = Vol::<400>::initialiser(profil()).unwrap();
        mon.set_battery(limits).unwrap();

        let steps = match case {
            "missing" => (u64::from(MISSING_US) / dt) + 20,
            "frozen" => (u64::from(FROZEN_US) / dt) + 20,
            "frozen_move" => (u64::from(FROZEN_MOVE_US) / dt) + 20,
            _ => 400,
        };

        for step in 0..steps {
            let t = step * dt;
            let throttle = if step == 0 {
                0.0
            } else if case == "frozen_move" && step > 100 {
                0.75
            } else {
                0.45
            };
            let req = Some(radio(true, throttle));
            let m = sample(t);
            let volt = match case {
                "missing" => None,
                "absurd_zero" => Some(0.0),
                "absurd_high" => Some(25.0),
                "absurd_nan" => Some(f32::NAN),
                "frozen" | "frozen_move" => Some(11.6),
                _ => unreachable!(),
            };
            let a = base.pas(m, req, None);
            let b = mon.pas_battery(m, req, None, volt);
            assert_eq!(a.mode, b.mode, "{case} step {step}");
            for i in 0..4 {
                assert_eq!(
                    a.moteurs[i].to_bits(),
                    b.moteurs[i].to_bits(),
                    "{case} step {step} motor {i}"
                );
            }
        }

        let expected = match case {
            "missing" => BatteryFault::Missing,
            "frozen" | "frozen_move" => BatteryFault::Frozen,
            _ => BatteryFault::Absurd,
        };
        assert_eq!(mon.battery().fault, expected, "{case}");
        assert_eq!(mon.battery().throttle_cap, 1.0, "{case}");
    }
}

#[test]
fn steady_voltage_at_rest_is_not_flagged_frozen() {
    let limits = BatteryLimits::GRAND_DRONE;
    let mut v = Vol::<400>::initialiser(profil()).unwrap();
    v.set_battery(limits).unwrap();
    let dt = 2500u64;
    for step in 0..((u64::from(FROZEN_US) / dt) + 200) {
        v.pas_battery(sample(step * dt), Some(radio(false, 0.0)), None, Some(12.2));
    }
    assert_eq!(v.battery().fault, BatteryFault::None);
    assert!(!v.battery().arm_refused);
}

#[test]
fn bit_identical_without_battery_measure_at_8khz() {
    let mut plain = Vol::<8000>::initialiser(profil()).unwrap();
    let mut enabled = Vol::<8000>::initialiser(profil()).unwrap();
    enabled.set_battery(BatteryLimits::GRAND_DRONE).unwrap();

    for step in 0..8000u64 {
        let t = step * 125;
        let req = Some(radio(true, if step == 0 { 0.0 } else { 0.6 }));
        let m = sample(t);
        let a = plain.pas(m, req, None);
        let b = enabled.pas_battery(m, req, None, None);
        assert_eq!(a.mode, b.mode);
        assert_eq!(a.assisted, b.assisted);
        assert_eq!(a.regime_suivi, b.regime_suivi);
        for i in 0..4 {
            assert_eq!(a.moteurs[i].to_bits(), b.moteurs[i].to_bits());
        }
        for i in 0..3 {
            assert_eq!(a.angles[i].to_bits(), b.angles[i].to_bits());
            assert_eq!(a.gyro[i].to_bits(), b.gyro[i].to_bits());
        }
    }
    assert_eq!(enabled.battery().fault, BatteryFault::Missing);
}
