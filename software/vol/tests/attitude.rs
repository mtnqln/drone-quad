use controle::attitude::EstimateurAttitude;
use std::f64::consts::PI;

#[test]
fn integration_wrap_and_invalid_inputs() {
    let mut e = EstimateurAttitude::new([1., -1., PI - 0.25]).unwrap();
    let expected = [1.25, -1.25, -PI];
    assert_eq!(e.update([1., -1., 1.], [0.; 3], 0.25), Some(expected));
    for v in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(EstimateurAttitude::new([0., v, 0.]).is_none());
        assert_eq!(e.update([v; 3], [0.; 3], 1.), None);
        assert_eq!(e.update([1.; 3], [v; 3], 1.), None);
        assert_eq!(e.update([1.; 3], [0.; 3], v), None);
    }
    for dt in [0., -1., f64::MAX] {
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
            let a = e.update([0.; 3], [x, y, z], 2.).unwrap();
            if (0.5 * 9.81..=1.5 * 9.81).contains(&(x * x + y * y + z * z).sqrt()) {
                worst = worst
                    .max((2. * a[0] - y.atan2(z)).abs())
                    .max((2. * a[1] - (-x).atan2(y.hypot(z))).abs());
            }
        }
    }
    println!("Erreur angulaire maximale {worst:e} rad");
    assert!(worst < 1e-13);
}

#[test]
fn fixed_weight_or_time_constant() {
    for bad in [f64::NAN, f64::INFINITY, -1., 1.01] {
        assert!(EstimateurAttitude::with_filter([0.; 3], Some(bad), 2.).is_none());
    }
    for bad in [f64::NAN, f64::INFINITY, -1., 0.] {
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
    assert_eq!(e.update([0.; 3], [x, y, 0.], 2.).unwrap()[0], PI / 4.);
}
