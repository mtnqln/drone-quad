//! Tests added from the mutation campaign (issue #304). Each test pins one
//! boundary or branch whose mutant passed the existing suite.
use controle::{
    battery::BatteryLimits,
    cascade::Cascade,
    guard::{Mode, Request},
    notch::RpmNotch,
    Mesures, Profil, Vol,
};

fn profil() -> Profil {
    Profil {
        gaz_descente: 0.25,
        drag: 0.1344,
        angles: [0.; 3],
        frequence: 68.,
        bande: None,
    }
}

fn radio(enabled: bool, throttle: f32) -> Option<Request> {
    Some(Request {
        age_us: 0,
        enabled,
        axes: [0.; 3],
        throttle,
    })
}

fn sample(t: u64) -> Mesures {
    Mesures {
        temps_us: t,
        imu_us: t,
        gyro: [(t % 251) as f32 * 1e-6; 3],
        accel: [0., 0., 9.81],
        rpm: None,
        aide_demandee: false,
    }
}

#[test]
fn battery_valid_accepts_floor_just_above_point_2() {
    let limits = BatteryLimits {
        throttle_floor: 0.22,
        ..BatteryLimits::GRAND_DRONE
    };
    assert!(limits.valid());
    let mut v = Vol::<400>::initialiser(profil()).unwrap();
    assert!(v.set_battery(limits).is_some());
    let too_low = BatteryLimits {
        throttle_floor: 0.2,
        ..BatteryLimits::GRAND_DRONE
    };
    assert!(!too_low.valid());
    assert!(v.set_battery(too_low).is_none());
}

#[test]
fn initialiser_rejects_band_top_at_half_sample_rate() {
    assert!(Vol::<400>::initialiser(Profil {
        bande: Some([60., 200.]),
        ..profil()
    })
    .is_none());
    assert!(Vol::<400>::initialiser(Profil {
        bande: Some([60., 199.]),
        ..profil()
    })
    .is_some());
}

#[test]
fn rpm_notch_rejects_equal_band_edges() {
    let mut f = RpmNotch::default();
    assert_eq!(f.update_in_band(1.0, 3600.0, [60., 60.]), None);
    assert!(f.update_in_band(1.0, 3600.0, [60., 90.]).is_some());
}

#[test]
fn rpm_notch_cosine_is_negative_past_quarter_turn() {
    let mut f = RpmNotch::default();
    let first = f.update_in_band(1.0, 24_000.0, [100., 400.]).unwrap();
    assert!((first - 0.98).abs() < 1e-6, "{first}");
    // 24 000 rpm is 144 degrees: cos is negative, so the all-pass state turns
    // negative and the next zero input leaves a negative output.
    let second = f.update_in_band(0.0, 24_000.0, [100., 400.]).unwrap();
    assert!(second > 0.03, "second output {second}");
}

#[test]
fn cascade_saturation_boundary_blocks_integral_growth() {
    let mut pid = Cascade::default();
    let first = pid
        .step([0.2, 0.2, 0.0], [0.; 2], [0.; 3], 0.9, 0.0025)
        .unwrap();
    let mut last = first;
    for _ in 0..20 {
        last = pid
            .step([0.2, 0.2, 0.0], [0.; 2], [0.; 3], 0.9, 0.0025)
            .unwrap();
    }
    assert_eq!(last, first, "integral grew at the high-throttle boundary");
}

#[test]
fn cascade_reset_clears_trim() {
    let mut pid = Cascade::default();
    for _ in 0..2000 {
        pid.step([-0.06, 0.06, 0.0], [0.; 2], [0., 0., -0.15], 0.45, 0.001)
            .unwrap();
    }
    pid.reset();
    let mut fresh = Cascade::default();
    for step in 0..20 {
        let args = ([0.1, 0., 0.], [0.; 2], [0.; 3], 0.45, 0.001);
        let a = pid.step(args.0, args.1, args.2, args.3, args.4).unwrap();
        let b = fresh.step(args.0, args.1, args.2, args.3, args.4).unwrap();
        assert_eq!(a, b, "trim survived reset at step {step}");
    }
}

#[test]
fn soft_descent_first_lost_tick_uses_base_throttle() {
    let mut v = Vol::<400>::initialiser(profil())
        .unwrap()
        .with_soft_descent();
    assert_eq!(v.pas(sample(0), radio(true, 0.02), None).mode, Mode::Pilot);
    assert_eq!(
        v.pas(sample(2500), radio(true, 0.4), None).mode,
        Mode::Pilot
    );
    let out = v.pas(sample(5000), None, None);
    assert_eq!(out.mode, Mode::Descent);
    let mean = out.moteurs.iter().sum::<f32>() / 4.;
    assert!(mean > 0.20, "first lost tick mean throttle {mean}");
}
