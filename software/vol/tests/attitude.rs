use controle::attitude::EstimateurAttitude;
use std::f32::consts::PI;

#[test]
fn integration_wrap_and_invalid_inputs() {
    let mut e = EstimateurAttitude::new([0., 0., PI - 0.25]).unwrap();
    let expected = [0., 0., -PI];
    assert_eq!(e.update([0., 0., 1.], [0.; 3], 0.25), Some(expected));
    for v in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert!(EstimateurAttitude::new([0., v, 0.]).is_none());
        assert_eq!(e.update([v; 3], [0.; 3], 1.), None);
        assert_eq!(e.update([1.; 3], [v; 3], 1.), None);
        assert_eq!(e.update([1.; 3], [0.; 3], v), None);
    }
    for dt in [0., -1., f32::MAX] {
        assert_eq!(e.update([2.; 3], [0.; 3], dt), None);
    }
    assert_eq!(e.angles(), expected);
    assert_eq!(
        e.update([0., 0., -1.], [0.; 3], 0.25).unwrap()[2],
        PI - 0.25
    );
}

#[test]
fn gravity_window_and_complementary_weight() {
    for g in [4.904, 4.905, 9.81, 14.715, 14.716] {
        let mut e = EstimateurAttitude::new([0.; 3]).unwrap();
        let angle = e.update([1., 0., 0.], [0., g, 0.], 2.).unwrap()[0];
        let expected = if (4.905..=14.715).contains(&g) {
            1. + PI / 4.
        } else {
            2.
        };
        assert!((angle - expected).abs() < 1e-14);
    }
}

#[test]
fn compare_all_quadrants_with_host_math() {
    let mut worst = 0_f64;
    for i in -100..=100 {
        for j in -100..=100 {
            let [x, y, z] = [
                if i % 2 == 0 { 5. } else { -5. },
                i as f64 / 10.,
                j as f64 / 10.,
            ];
            let mut e = EstimateurAttitude::new([0.; 3]).unwrap();
            let a = e
                .update([0.; 3], [x as f32, y as f32, z as f32], 2.)
                .unwrap();
            if (0.5 * 9.81..=1.5 * 9.81).contains(&(x * x + y * y + z * z).sqrt()) {
                worst = worst
                    .max((2. * f64::from(a[0]) - y.atan2(z)).abs())
                    .max((2. * f64::from(a[1]) - (-x).atan2(y.hypot(z))).abs());
            }
        }
    }
    println!("Maximum angular error {worst:e} rad");
    // Compare the single-precision grid with a double-precision reference, allowing two ULPs at pi.
    assert!(worst < 4.8e-7);
}

#[test]
fn fixed_weight_or_time_constant() {
    for bad in [f32::NAN, f32::INFINITY, -1., 1.01] {
        assert!(EstimateurAttitude::with_filter([0.; 3], Some(bad), 2.).is_none());
    }
    for bad in [f32::NAN, f32::INFINITY, -1., 0.] {
        assert!(EstimateurAttitude::with_filter([0.; 3], Some(0.), bad).is_none());
    }
    for (alpha, expected) in [
        (Some(0.), 0.),
        (Some(1.), 1.),
        (Some(0.25), 0.25),
        (None, 0.75),
    ] {
        let mut e = EstimateurAttitude::with_filter([1.; 3], alpha, 3.).unwrap();
        assert_eq!(
            e.update([0.; 3], [0., 0., 9.81], 1.),
            Some([expected, expected, 1.])
        );
    }
}

#[test]
fn rounded_norm_at_half_gravity() {
    let (x, y) = (0.004_f64, 4.904998369010942);
    assert_eq!((x * x + y * y).sqrt(), 4.905);
    let mut e = EstimateurAttitude::new([0.; 3]).unwrap();
    assert_eq!(
        e.update([0.; 3], [x as f32, y as f32, 0.], 2.).unwrap()[0],
        PI / 4.
    );
}

#[test]
fn thirty_minutes_at_400_hz() {
    let mut e = EstimateurAttitude::new([0.; 3]).unwrap();
    let mut worst = 0_f64;
    for i in 1..=720_000 {
        let a = e.update([0., 0., 1.], [0.; 3], 1. / 400.).unwrap();
        let t = i as f64 / 400.;
        let yaw = (t + std::f64::consts::PI) % std::f64::consts::TAU - std::f64::consts::PI;
        for (v, expected) in a.into_iter().zip([0., 0., yaw]) {
            let error = (f64::from(v) - expected).abs();
            worst = worst.max(error.min((std::f64::consts::TAU - error).abs()));
        }
    }
    println!("Maximum drift {worst:e} rad");
    assert!(worst < 1e-4);
}

#[test]
fn gyro_filter_rejects_bad_samples_without_changing_history() {
    use controle::gyro::GyroFilter;
    for hz in [0., -1., 200., f32::NAN] {
        assert!(GyroFilter::new(hz).is_none());
    }
    for hz in [45., 68.] {
        let mut f = GyroFilter::new(hz).unwrap();
        assert!(f.update([1., f32::NAN, 0.]).is_none());
        assert_eq!(f.update([0.; 3]), Some([0.; 3]));
    }
}

#[test]
fn thirty_minutes_of_rotation_about_a_tilted_axis() {
    let mut e = EstimateurAttitude::new([0.; 3]).unwrap();
    let norme = 1.000002_f64.sqrt();
    let mut pire = 0_f64;
    for i in 1..=720_000 {
        let a = e.update([0.001, -0.001, 1.], [0.; 3], 1. / 400.).unwrap();
        // Use a fixed-axis quaternion as an independent reference.
        let (s, w) = (norme * f64::from(i) / 800.).sin_cos();
        let z = s / norme;
        let (x, y) = (0.001 * z, -0.001 * z);
        let reference = [
            (2. * (w * x + y * z)).atan2(1. - 2. * (x * x + y * y)),
            (2. * (w * y - x * z)).asin(),
            (2. * (w * z + x * y)).atan2(1. - 2. * (y * y + z * z)),
        ];
        for (v, c) in a.into_iter().zip(reference) {
            let ecart = (f64::from(v) - c).abs();
            pire = pire.max(ecart.min((std::f64::consts::TAU - ecart).abs()));
        }
    }
    assert!(pire < 1e-4, "{pire}");
}

#[test]
fn invalid_gyro_axis_preserves_all_three_histories() {
    use controle::gyro::GyroFilter;
    for axis in 0..3 {
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let mut filter = GyroFilter::new(68.).unwrap();
            let mut reference = GyroFilter::new(68.).unwrap();
            let sample = [1., -2., 3.];
            filter.update(sample).unwrap();
            reference.update(sample).unwrap();
            let mut invalid = sample;
            invalid[axis] = bad;
            assert_eq!(filter.update(invalid), None);
            assert_eq!(
                filter.update(sample).unwrap(),
                reference.update(sample).unwrap()
            );
        }
    }
}
