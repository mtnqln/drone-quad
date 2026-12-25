//! Adversarial night review tests: battery + arming + failsafe, guard frozen-gyro recovery,
//! 32-bit times / long gaps / wrap / missed ticks, and realistic quiet ICM-42688-P noise.
use controle::{
    battery::{BatteryFault, BatteryLevel, BatteryLimits, MISSING_US},
    guard::{Guard, Input, Mode, Request},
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

fn live_m(t: u64) -> Mesures {
    Mesures {
        temps_us: t,
        imu_us: t,
        gyro: [(t % 251) as f32 * 0.0002; 3],
        accel: [0., 0., 9.81],
        rpm: None,
        aide_demandee: false,
    }
}

fn req(enabled: bool, throttle: f32) -> Request {
    Request {
        age_us: 0,
        enabled,
        axes: [0.; 3],
        throttle,
    }
}

fn ripple(base: f32, step: u64) -> f32 {
    base + if step.is_multiple_of(2) { 0.0 } else { 0.005 }
}

/// Defect 2a: if a flight reaches Limited, then ADC becomes Missing or Absurd and the pilot
/// lands and disarms, the next flight must NOT stay stuck at Limited / capped throttle.
#[test]
fn limited_battery_clears_on_disarm_even_when_adc_is_missing_or_absurd() {
    for bad in [None, Some(0.0), Some(25.0)] {
        let mut v = Vol::<400>::initialiser(profil()).unwrap();
        v.set_battery(BatteryLimits::GRAND_DRONE).unwrap();
        let dt = 2500u64;
        let mut t = 0u64;

        // Arm on a healthy battery.
        assert_eq!(
            v.pas_battery(live_m(t), Some(req(true, 0.0)), None, Some(12.2))
                .mode,
            Mode::Pilot
        );
        // Drive into Limited (~10 s at 9.2 V).
        for step in 1..=(400 * 10) {
            t += dt;
            v.pas_battery(
                live_m(t),
                Some(req(true, 0.8)),
                None,
                Some(ripple(9.2, step)),
            );
        }
        assert_eq!(v.battery().level, BatteryLevel::Limited);
        assert!(v.battery().throttle_cap < 0.95);

        // Voltage rebounds above arm_min_v while still Limited (one-way in flight).
        for step in 1..=(400 * 5) {
            t += dt;
            v.pas_battery(
                live_m(t),
                Some(req(true, 0.25)),
                None,
                Some(ripple(11.6, step)),
            );
        }
        assert_eq!(v.battery().level, BatteryLevel::Limited);

        // ADC fails (Missing or Absurd), pilot lands and disarms.
        for _ in 0..10 {
            t += dt;
            assert_eq!(
                v.pas_battery(live_m(t), Some(req(false, 0.0)), None, bad)
                    .mode,
                Mode::Idle
            );
        }
        assert_ne!(
            v.battery().level,
            BatteryLevel::Limited,
            "bad={bad:?}: Limited stuck after disarm"
        );
        assert_eq!(
            v.battery().throttle_cap,
            1.0,
            "bad={bad:?}: throttle_cap stuck after disarm"
        );

        // Re-arm with ADC still broken: must NOT cap throttle on the new flight.
        t += dt;
        assert_eq!(
            v.pas_battery(live_m(t), Some(req(true, 0.0)), None, bad)
                .mode,
            Mode::Pilot
        );
        t += dt;
        let out = v.pas_battery(live_m(t), Some(req(true, 0.95)), None, bad);
        assert_eq!(out.mode, Mode::Pilot);
        let mean = out.moteurs.iter().sum::<f32>() / 4.0;
        assert!(
            mean > 0.92,
            "bad={bad:?}: new flight capped at {mean} with cap={}",
            v.battery().throttle_cap
        );
    }
}

/// Defect 2b: unplugging a healthy battery on USB (0 V / None for >= MISSING_US) must clear
/// the stale resting voltage so plugging in a weak 10.0 V pack refuses arming on tick 1.
/// Conversely, a brief 1-tick or 100 ms ADC glitch on a weak pack must NOT bypass refusal.
#[test]
fn unplugging_good_battery_then_plugging_weak_battery_refuses_arming_immediately() {
    for unplugged in [Some(0.0), None] {
        let mut v = Vol::<400>::initialiser(profil()).unwrap();
        v.set_battery(BatteryLimits::GRAND_DRONE).unwrap();
        let dt = 2500u64;
        let mut t = 0u64;

        // Rest with a full 12.4 V battery.
        for step in 0..400 {
            v.pas_battery(
                live_m(t),
                Some(req(false, 0.0)),
                None,
                Some(ripple(12.4, step)),
            );
            t += dt;
        }
        assert!(!v.battery().arm_refused);

        // Unplug battery (0 V or None) for 600 ms (> MISSING_US).
        for _ in 0..(u64::from(MISSING_US) / dt + 40) {
            v.pas_battery(live_m(t), Some(req(false, 0.0)), None, unplugged);
            t += dt;
        }
        assert_eq!(
            v.battery().voltage_v,
            None,
            "unplugged={unplugged:?}: stale 12.4 V must clear after MISSING_US at rest"
        );

        // Plug in a dead 10.0 V pack and immediately try to arm: must refuse on tick 1.
        let out = v.pas_battery(live_m(t), Some(req(true, 0.0)), None, Some(10.0));
        assert_eq!(
            out.mode,
            Mode::Idle,
            "unplugged={unplugged:?}: armed on a 10.0 V pack due to stale filtered_v"
        );
        assert_eq!(out.moteurs, [0.; 4]);
        assert!(v.battery().arm_refused);

        // Brief 100 ms glitch on the weak 10.0 V pack must NOT clear arm_refused.
        for _ in 0..40 {
            t += dt;
            v.pas_battery(live_m(t), Some(req(false, 0.0)), None, unplugged);
        }
        t += dt;
        let out = v.pas_battery(live_m(t), Some(req(true, 0.0)), None, unplugged);
        assert_eq!(
            out.mode,
            Mode::Idle,
            "unplugged={unplugged:?}: brief glitch bypassed low-battery arm refusal"
        );
    }
}

/// Defect 3: after a frozen-gyro Stop (or Cut), cycling the arm switch OFF then ON in < 50 ms
/// while the gyro stays frozen must NEVER spin the motors again.
#[test]
fn frozen_gyro_stop_never_rearms_on_quick_switch_cycle() {
    // 1. Direct Guard at 400 Hz: Stop due to frozen gyro -> 1 tick OFF -> ON stays Idle.
    let mut g = Guard::default();
    let frozen_on = Input {
        radio: Some(req(true, 0.0)),
        assist: None,
        assist_requested: false,
        gyro: [0.04, 0.0, 0.0],
        accel: [0., 0., 9.81],
    };
    let frozen_off = Input {
        radio: Some(req(false, 0.0)),
        ..frozen_on
    };
    for _ in 0..19 {
        assert_eq!(g.step(frozen_on).mode, Mode::Pilot);
    }
    assert_eq!(g.step(frozen_on).mode, Mode::Stop);
    // Stay in Stop for a few ticks with switch still ON, then cycle OFF (1 tick) -> ON.
    for _ in 0..5 {
        assert_eq!(g.step(frozen_on).mode, Mode::Stop);
    }
    assert_eq!(g.step(frozen_off).mode, Mode::Idle);
    for tick in 0..40 {
        let d = g.step(frozen_on);
        assert_eq!(
            d.mode,
            Mode::Idle,
            "Guard re-armed on frozen gyro at tick {tick}"
        );
        assert!(d.request.is_none());
    }

    // 2. Full Vol at 8000 Hz: fly -> gyro freezes -> Stop -> quick OFF (14 ms) -> ON stays Idle.
    let mut v = Vol::<8000>::initialiser(profil()).unwrap();
    let dt = 125u64;
    let mut t = 0u64;
    assert_eq!(
        v.pas(live_m(t), Some(req(true, 0.0)), None).mode,
        Mode::Pilot
    );
    t += dt;
    assert_eq!(
        v.pas(live_m(t), Some(req(true, 0.4)), None).mode,
        Mode::Pilot
    );
    let frozen_m = |t: u64| Mesures {
        gyro: [0.04, 0.0, 0.0],
        ..live_m(t)
    };
    let mut stopped = false;
    for _ in 0..500 {
        t += dt;
        if v.pas(frozen_m(t), Some(req(true, 0.4)), None).mode == Mode::Stop {
            stopped = true;
            break;
        }
    }
    assert!(stopped);
    // Wait 5 ticks in Stop, then 14 ms OFF (112 ticks < 400), then ON while still frozen.
    for _ in 0..5 {
        t += dt;
        assert_eq!(
            v.pas(frozen_m(t), Some(req(true, 0.0)), None).mode,
            Mode::Stop
        );
    }
    for _ in 0..112 {
        t += dt;
        assert_eq!(
            v.pas(frozen_m(t), Some(req(false, 0.0)), None).mode,
            Mode::Idle
        );
    }
    for i in 0..500 {
        t += dt;
        let out = v.pas(frozen_m(t), Some(req(true, 0.0)), None);
        assert_eq!(
            out.mode,
            Mode::Idle,
            "Vol::<8000> spun motors after frozen-gyro Stop at tick {i}"
        );
        assert_eq!(out.moteurs, [0.; 4]);
    }
    // Once the gyro actually moves again, arming succeeds.
    t += dt;
    assert_eq!(
        v.pas(live_m(t), Some(req(true, 0.0)), None).mode,
        Mode::Pilot
    );
}

/// Held-up attack check: 32-bit times in vol.rs survive u32::MAX wrap, long gaps > u32::MAX,
/// and missed ticks across all supported loop rates.
#[test]
fn vol_32bit_times_survive_long_gaps_wrap_and_missed_ticks() {
    fn check_rate<const F: u32>() {
        let period = 1_000_000 / u64::from(F);
        let max_gap = period + 2500;

        // 1. Crossing u32::MAX in flight with normal and max missed ticks matches t=0 flight.
        let base_t = u64::from(u32::MAX) - 10 * period;
        let mut zero = Vol::<F>::initialiser(profil()).unwrap();
        let mut wrap = Vol::<F>::initialiser(profil()).unwrap();
        zero.set_battery(BatteryLimits::GRAND_DRONE).unwrap();
        wrap.set_battery(BatteryLimits::GRAND_DRONE).unwrap();
        let (mut t0, mut tw) = (0u64, base_t);
        for step in 0..80u64 {
            let gap = if step == 0 {
                0
            } else if step % 17 == 0 {
                max_gap
            } else if step % 7 == 0 {
                2 * period
            } else {
                period
            };
            t0 += gap;
            tw += gap;
            let gyro = [
                ((step % 11) as f32 - 5.0) * 0.01,
                ((step % 7) as f32 - 3.0) * 0.01,
                0.15,
            ];
            let m0 = Mesures {
                temps_us: t0,
                imu_us: t0,
                gyro,
                accel: [0., 0., 9.81],
                rpm: None,
                aide_demandee: false,
            };
            let mw = Mesures {
                temps_us: tw,
                imu_us: tw,
                ..m0
            };
            let r = Some(req(true, if step == 0 { 0.0 } else { 0.5 }));
            let a = zero.pas_battery(m0, r, None, Some(ripple(12.0, step)));
            let b = wrap.pas_battery(mw, r, None, Some(ripple(12.0, step)));
            assert_eq!(a.mode, Mode::Pilot, "F={F} step={step}");
            assert_eq!(a.mode, b.mode);
            for i in 0..4 {
                assert_eq!(a.moteurs[i].to_bits(), b.moteurs[i].to_bits());
            }
        }

        // 2. Long gap > u32::MAX (~71.6 min) while flying stops permanently (never wraps to small dt).
        let mut fly = Vol::<F>::initialiser(profil()).unwrap();
        assert_eq!(
            fly.pas(live_m(0), Some(req(true, 0.0)), None).mode,
            Mode::Pilot
        );
        let huge = (1u64 << 32) + period;
        assert_eq!(
            fly.pas(live_m(huge), Some(req(true, 0.0)), None).mode,
            Mode::Stop
        );
        assert_eq!(
            fly.pas(live_m(huge + period), Some(req(false, 0.0)), None)
                .mode,
            Mode::Stop
        );

        // 3. Long gap > u32::MAX while Idle enters late_idle Stop and requires fresh OFF->ON.
        let mut idle = Vol::<F>::initialiser(profil()).unwrap();
        assert_eq!(
            idle.pas(live_m(0), Some(req(false, 0.0)), None).mode,
            Mode::Idle
        );
        assert_eq!(
            idle.pas(live_m(huge), Some(req(true, 0.0)), None).mode,
            Mode::Stop
        );
        assert_eq!(
            idle.pas(live_m(huge + period), Some(req(true, 0.0)), None)
                .mode,
            Mode::Stop
        );
        assert_eq!(
            idle.pas(live_m(huge + 2 * period), Some(req(false, 0.0)), None)
                .mode,
            Mode::Idle
        );
        assert_eq!(
            idle.pas(live_m(huge + 3 * period), Some(req(true, 0.0)), None)
                .mode,
            Mode::Pilot
        );
    }

    check_rate::<400>();
    check_rate::<1000>();
    check_rate::<2000>();
    check_rate::<4000>();
    check_rate::<8000>();
}

/// Held-up attack check: realistic quantized ICM-42688-P noise (±2000 dps, default AAF 536 Hz
/// at 8 kHz -> sigma ~ 1.12 LSB, and even half-noise 0.56 LSB; 400 Hz / 250 Hz BW -> 0.76 LSB)
/// does not falsely block arming or stop flight.
#[test]
fn quiet_icm42688_quantized_noise_does_not_false_stop() {
    const GYRO_SCALE: f32 = 2000. * core::f32::consts::PI / 180. / 32768.;
    struct Rng(u64);
    impl Rng {
        fn unit(&mut self) -> f32 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1);
            ((self.0 >> 40) as f32 + 0.5) / ((1u32 << 24) as f32)
        }
        fn gauss(&mut self) -> f32 {
            let u1 = self.unit().max(1e-7);
            let u2 = self.unit();
            (-2.0 * u1.ln()).sqrt() * (core::f32::consts::TAU * u2).cos()
        }
    }

    fn run<const F: u32>(sigma_lsb: f32, bw_hz: f32) {
        let period = 1_000_000 / u64::from(F);
        let dt = 1.0 / F as f32;
        let alpha = 1.0 - (-core::f32::consts::TAU * bw_hz * dt).exp();
        let gain = sigma_lsb * (1.0 - (1.0 - alpha) * (1.0 - alpha)).sqrt();
        let mut rng = Rng(0x2026_1225);
        let mut x = [0.0f32; 3];
        let mut v = Vol::<F>::initialiser(profil()).unwrap();

        // 5 s quiet on ground, then arm and hold 5 s quiet.
        let half = 5 * u64::from(F);
        for i in 0..(2 * half) {
            for axis in &mut x {
                *axis = (1.0 - alpha) * *axis + gain * rng.gauss();
            }
            let gyro = x.map(|v| v.round() * GYRO_SCALE);
            let m = Mesures {
                temps_us: i * period,
                imu_us: i * period,
                gyro,
                accel: [0., 0., 9.81],
                rpm: None,
                aide_demandee: false,
            };
            let armed = i >= half;
            let s = v.pas(m, Some(req(armed, 0.0)), None);
            assert_eq!(
                s.mode,
                if armed { Mode::Pilot } else { Mode::Idle },
                "false trip at F={F} sigma={sigma_lsb} step={i}"
            );
        }
    }

    run::<8000>(1.12, 600.0);
    run::<8000>(0.56, 600.0);
    run::<400>(0.76, 275.0);
}

/// Cross-part interaction: low battery Limited + radio loss failsafe descent + recovery + cut.
#[test]
fn battery_and_failsafe_descent_interact_cleanly() {
    let mut v = Vol::<400>::initialiser(profil()).unwrap();
    v.set_battery(BatteryLimits::GRAND_DRONE).unwrap();
    let dt = 2500u64;
    let mut t = 0u64;

    assert_eq!(
        v.pas_battery(live_m(t), Some(req(true, 0.0)), None, Some(12.2))
            .mode,
        Mode::Pilot
    );
    for step in 1..=(400 * 10) {
        t += dt;
        v.pas_battery(
            live_m(t),
            Some(req(true, 0.8)),
            None,
            Some(ripple(9.2, step)),
        );
    }
    assert_eq!(v.battery().level, BatteryLevel::Limited);
    let cap_before = v.battery().throttle_cap;

    // Lose radio for 1 s: enters Descent using gaz_descente (0.26), never cut early.
    for step in 1..=400 {
        t += dt;
        let out = v.pas_battery(live_m(t), None, None, Some(ripple(9.5, step)));
        assert_eq!(out.mode, Mode::Descent);
        assert!(out.moteurs.iter().all(|m| *m > 0.15));
    }
    // Recover radio: back to Pilot, cap stays one-way (never jumped up).
    t += dt;
    let out = v.pas_battery(live_m(t), Some(req(true, 0.5)), None, Some(11.5));
    assert_eq!(out.mode, Mode::Pilot);
    assert_eq!(v.battery().level, BatteryLevel::Limited);
    assert!(v.battery().throttle_cap <= cap_before + 1e-6);
    assert_eq!(v.battery().fault, BatteryFault::None);

    // Lose radio > 3 s -> Cut, then disarm -> resets cap to 1.0.
    let mut cut = false;
    for step in 1..=1300 {
        t += dt;
        if v.pas_battery(live_m(t), None, None, Some(ripple(9.5, step)))
            .mode
            == Mode::Cut
        {
            cut = true;
            break;
        }
    }
    assert!(cut);
    t += dt;
    assert_eq!(
        v.pas_battery(live_m(t), Some(req(false, 0.0)), None, Some(11.8))
            .mode,
        Mode::Idle
    );
    assert_eq!(v.battery().throttle_cap, 1.0);
    assert_ne!(v.battery().level, BatteryLevel::Limited);
}
