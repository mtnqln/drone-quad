use controle::cascade::{mix, Cascade};

#[test]
fn quad_x_signs_and_limits() {
    for (axis, signs) in [[-1., -1., 1., 1.], [1., -1., 1., -1.], [1., -1., -1., 1.]]
        .iter()
        .enumerate()
    {
        let mut u = [0.; 3];
        u[axis] = 0.25;
        assert_eq!(mix(0.5, u), Some(signs.map(|s| 0.5 + 0.25 * s)));
        u[axis] = 2.;
        assert_eq!(
            mix(0.5, u),
            Some(signs.map(|s| if s > 0. { 1. } else { 0. }))
        );
    }
    assert!(mix(f32::NAN, [0.; 3]).is_none());
    assert!(mix(0.5, [f32::INFINITY; 3]).is_none());
}

#[test]
fn saturation_reset_and_invalid_frames() {
    let mut pid = Cascade::default();
    let step = |p: &mut Cascade| {
        p.step([0.1, -0.1, 0.2], [0.; 2], [0.; 3], 0.5, 0.0025)
            .unwrap()
    };
    let first = step(&mut pid);
    for _ in 0..10000 {
        step(&mut pid);
    }
    let saturated = step(&mut pid);
    assert_ne!(saturated, first);
    for bad in [0., -1., f32::NAN, f32::INFINITY, 1.] {
        assert!(pid.step([0.; 3], [0.; 2], [0.; 3], 0.5, bad).is_none());
    }
    assert!(pid
        .step([0.; 3], [f32::NAN; 2], [0.; 3], 0.5, 0.0025)
        .is_none());
    assert_eq!(saturated, step(&mut pid));
    pid.reset();
    assert_eq!(first, step(&mut pid));
}

#[test]
fn grid_mix() {
    for n in 0..=10 {
        for x in -10..=10 {
            for y in -10..=10 {
                for z in -10..=10 {
                    let t = n as f32 / 10.;
                    let u = [x, y, z].map(|v| v as f32 / 10.);
                    let values = mix(t, u).unwrap();
                    assert!(values.iter().all(|v| (0.0..=1.0).contains(v)));
                    if u.iter().map(|v| v.abs()).sum::<f32>() <= t.min(1. - t) {
                        assert!((values.iter().sum::<f32>() / 4. - t).abs() < 1e-6);
                    }
                }
            }
        }
    }
}

#[test]
fn yaw_integral_limits_and_low_throttle_reset() {
    for sign in [-1., 1.] {
        let mut pid = Cascade::default();
        let mut step = |yaw, gas| pid.step([0., 0., yaw], [0.; 2], [0.; 3], gas, 0.02);
        for _ in 0..100 {
            step(sign, 0.08).unwrap();
        }
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            assert_eq!(step(bad, 0.5), None);
            assert_eq!(step(0., bad), None);
        }
        assert_eq!(step(0., 0.5), mix(0.5, [0., 0., sign * 0.05 * 0.2]));
        assert_eq!(step(sign, 0.079), mix(0.079, [0., 0., sign * 0.25]));
        assert_eq!(step(0., 0.5), Some([0.5; 4]));
    }
}
