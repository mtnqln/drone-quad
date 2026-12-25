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
        // Unsaturated at throttle = 0.08 (0.25*0.25 + 0.05*0.2 = 0.0725 < 0.08): integral hits +/-0.2.
        for _ in 0..100 {
            step(0.25 * sign, 0.08).unwrap();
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

/// Decode Quad-X motor outputs back to (mean throttle, roll, pitch, yaw).
fn decode(m: [f32; 4]) -> (f32, [f32; 3]) {
    let t = (m[0] + m[1] + m[2] + m[3]) * 0.25;
    let x = (-m[0] - m[1] + m[2] + m[3]) * 0.25;
    let y = (m[0] - m[1] + m[2] - m[3]) * 0.25;
    let z = (m[0] - m[1] - m[2] + m[3]) * 0.25;
    (t, [x, y, z])
}

#[test]
fn high_throttle_preserves_roll_and_pitch_over_throttle_and_yaw() {
    // Full throttle with roll + pitch: must lower throttle to preserve full tilt torque.
    let m = mix(1.0, [0.25, 0.10, 0.0]).unwrap();
    let (t, [x, y, z]) = decode(m);
    assert!((x - 0.25).abs() < 1e-6, "roll={x} m={m:?}");
    assert!((y - 0.10).abs() < 1e-6, "pitch={y} m={m:?}");
    assert!(z.abs() < 1e-6, "yaw={z} m={m:?}");
    assert!((t - 0.65).abs() < 1e-6, "throttle={t} m={m:?}");

    // High throttle with roll + pitch + strong yaw: roll/pitch intact, throttle next, yaw last.
    let m = mix(0.95, [0.20, 0.10, 0.40]).unwrap();
    let (t, [x, y, z]) = decode(m);
    assert!((x - 0.20).abs() < 1e-6, "roll={x} m={m:?}");
    assert!((y - 0.10).abs() < 1e-6, "pitch={y} m={m:?}");
    assert!((t - 0.70).abs() < 1e-6, "throttle={t} m={m:?}");
    assert!((z - 0.20).abs() < 1e-6, "yaw={z} m={m:?}");

    // Pure yaw at high throttle must never steal throttle.
    let m = mix(0.95, [0.0, 0.0, 0.40]).unwrap();
    let (t, [x, y, z]) = decode(m);
    assert!((t - 0.95).abs() < 1e-6, "throttle={t} m={m:?}");
    assert!(x.abs() < 1e-6 && y.abs() < 1e-6);
    assert!((z - 0.05).abs() < 1e-6, "yaw={z} m={m:?}");

    // Extreme roll + pitch: proportional scaling preserves exact 2:1 tilt direction, no yaw.
    let m = mix(0.9, [0.6, 0.3, 0.5]).unwrap();
    let (t, [x, y, z]) = decode(m);
    assert!((x - 1.0 / 3.0).abs() < 1e-5, "roll={x} m={m:?}");
    assert!((y - 1.0 / 6.0).abs() < 1e-5, "pitch={y} m={m:?}");
    assert!(z.abs() < 1e-5, "yaw={z} m={m:?}");
    assert!((t - 0.5).abs() < 1e-5, "throttle={t} m={m:?}");
}

#[test]
fn low_throttle_keeps_tilt_without_climb_or_yaw_spin() {
    // Near zero throttle with roll, pitch, and strong yaw: keep exact tilt, no pitch reversal,
    // no yaw corruption, and mean thrust stays well below hover (<= 0.15).
    let m = mix(0.05, [0.12, 0.03, 0.35]).unwrap();
    let (t, [x, y, z]) = decode(m);
    assert!((x - 0.12).abs() < 1e-6, "roll={x} m={m:?}");
    assert!((y - 0.03).abs() < 1e-6, "pitch={y} m={m:?}");
    assert!(z.abs() < 1e-6, "yaw={z} m={m:?}");
    assert!(t <= 0.15 + 1e-6, "surprise climb throttle={t} m={m:?}");

    // Zero throttle with huge tilt + yaw: tilt direction preserved, no more thrust than needed.
    let m = mix(0.0, [0.40, 0.20, 0.30]).unwrap();
    let (t, [x, y, z]) = decode(m);
    assert!((x - 0.20).abs() < 1e-6, "roll={x} m={m:?}");
    assert!((y - 0.10).abs() < 1e-6, "pitch={y} m={m:?}");
    assert!(z.abs() < 1e-6, "yaw={z} m={m:?}");
    assert!(t <= 0.30 + 1e-6, "surprise climb throttle={t} m={m:?}");

    // Zero throttle with zero tilt: motors stay off, even with yaw demand.
    assert_eq!(mix(0.0, [0.0, 0.0, 0.0]), Some([0.0; 4]));
    assert_eq!(mix(0.0, [0.0, 0.0, 0.5]), Some([0.0; 4]));
    assert_eq!(mix(0.0, [0.0, 0.0, -0.5]), Some([0.0; 4]));

    // Mid-low throttle: raised by roll and pitch only, as much as clamping each motor would.
    let m = mix(0.20, [0.20, 0.05, 0.30]).unwrap();
    let (t, [x, y, z]) = decode(m);
    assert!((t - 0.225).abs() < 1e-6, "throttle={t} m={m:?}");
    assert!((x - 0.18).abs() < 1e-6, "roll={x} m={m:?}");
    assert!((y - 0.045).abs() < 1e-6, "pitch={y} m={m:?}");
    assert!(z.abs() < 1e-6, "yaw={z} m={m:?}");
}

#[test]
fn integral_does_not_grow_at_motor_limits() {
    // 1. Upper motor limit (full throttle with persistent roll/pitch/yaw error).
    let mut pid = Cascade::default();
    for _ in 0..2000 {
        let m = pid
            .step([0.3, -0.2, 2.0], [0.; 2], [0.; 3], 1.0, 0.0025)
            .unwrap();
        assert!(m.iter().any(|&v| v >= 1.0));
    }
    let after = pid.step([0.; 3], [0.; 2], [0.; 3], 0.5, 0.0025).unwrap();
    assert_eq!(
        after, [0.5; 4],
        "integral wound up at upper limit: {after:?}"
    );

    // 2. Lower motor limit (low throttle >= 0.08 with saturating yaw or roll error).
    for (target, label) in [([0.4, 0.0, 1.5], "roll+yaw"), ([0.0, 0.0, 1.0], "yaw")] {
        let mut pid = Cascade::default();
        for _ in 0..2000 {
            let m = pid.step(target, [0.; 2], [0.; 3], 0.08, 0.0025).unwrap();
            assert!(
                m.iter().any(|&v| v <= 0.0),
                "{label} did not saturate: {m:?}"
            );
        }
        let after = pid.step([0.; 3], [0.; 2], [0.; 3], 0.5, 0.0025).unwrap();
        assert_eq!(
            after, [0.5; 4],
            "integral wound up at lower limit ({label}): {after:?}"
        );
    }

    // 3. Existing integral stays frozen (does not grow) when saturated in the same direction,
    //    and can unwind when error reverses.
    let mut pid = Cascade::default();
    for _ in 0..200 {
        pid.step([0.1, 0.0, 0.0], [0.; 2], [0.; 3], 0.5, 0.0025)
            .unwrap();
    }
    let (_, [before_x, _, _]) = decode(pid.step([0.; 3], [0.; 2], [0.; 3], 0.5, 0.0025).unwrap());
    assert!(before_x > 0.002, "expected non-zero integral: {before_x}");
    for _ in 0..1000 {
        pid.step([0.3, 0.0, 0.0], [0.; 2], [0.; 3], 1.0, 0.0025)
            .unwrap();
    }
    let (_, [same_x, _, _]) = decode(pid.step([0.; 3], [0.; 2], [0.; 3], 0.5, 0.0025).unwrap());
    assert!(
        (same_x - before_x).abs() < 1e-6,
        "integral grew while saturated: before={before_x} after={same_x}"
    );
    for _ in 0..200 {
        pid.step([-0.3, 0.0, 0.0], [0.; 2], [0.; 3], 1.0, 0.0025)
            .unwrap();
    }
    let (_, [unwound_x, _, _]) = decode(pid.step([0.; 3], [0.; 2], [0.; 3], 0.5, 0.0025).unwrap());
    assert!(
        unwound_x < before_x && unwound_x >= 0.0,
        "integral should unwind without reversing past zero: before={before_x} unwound={unwound_x}"
    );
}

#[test]
fn priority_mix_invariants_across_full_grid_and_edges() {
    for n in 0..=20 {
        let t = n as f32 / 20.0;
        for ix in -10..=10 {
            let x = ix as f32 / 10.0;
            for iy in -10..=10 {
                let y = iy as f32 / 10.0;
                for iz in [-1.0, -0.3, 0.0, 0.3, 1.0] {
                    let m = mix(t, [x, y, iz]).unwrap();
                    assert!(
                        m.iter().all(|v| (0.0..=1.0).contains(v)),
                        "{t} {x} {y} {iz} -> {m:?}"
                    );
                    let (mt, [rx, ry, rz]) = decode(m);
                    // Zero cross-coupling: roll/pitch direction is always preserved (cross product == 0).
                    assert!(
                        (rx * y - ry * x).abs() < 1e-5,
                        "{t} {x} {y} {iz} -> {rx} {ry}"
                    );
                    assert!(rx * x >= -1e-6 && ry * y >= -1e-6);
                    assert!(rx.abs() <= x.abs() + 1e-5 && ry.abs() <= y.abs() + 1e-5);
                    // Roll/pitch exact whenever within allowed span.
                    let rp_cap = t.max(0.15).min(0.5);
                    if x.abs() + y.abs() <= rp_cap + 1e-6 {
                        assert!((rx - x).abs() < 1e-5 && (ry - y).abs() < 1e-5);
                    }
                    // Throttle rises only for the tilt, never for yaw.
                    let tilt = x.abs() + y.abs();
                    let highest = t.max(0.15_f32.min(tilt)).max(0.5 * (t + tilt));
                    if t <= 0.5 {
                        assert!(mt <= highest + 1e-5, "climb at t={t}: mt={mt}");
                    }
                    // Never less tilt control than clamping each motor alone.
                    let alone = [t - x + y, t - x - y, t + x + y, t + x - y];
                    let spread = |m: [f32; 4]| {
                        let m = m.map(|v| v.clamp(0.0, 1.0));
                        m.iter().fold(0.0, |a: f32, v| a.max(*v))
                            - m.iter().fold(1.0, |a: f32, v| a.min(*v))
                    };
                    let level = mix(t, [x, y, 0.0]).unwrap();
                    assert!(
                        spread(level) >= spread(alone) - 1e-5,
                        "weak at {t} {x} {y}: {level:?}"
                    );
                    if x == 0.0 && y == 0.0 {
                        assert!((mt - t).abs() < 1e-5);
                        if t == 0.0 {
                            assert_eq!(m, [0.0; 4]);
                        }
                    }
                    // Yaw never reverses sign or exceeds request.
                    assert!(rz * iz >= -1e-6 && rz.abs() <= iz.abs() + 1e-5);
                }
            }
        }
    }
    // Invalid and overflow inputs return None.
    assert!(mix(-0.001, [0.; 3]).is_none());
    assert!(mix(1.001, [0.; 3]).is_none());
    assert!(mix(0.5, [f32::MAX, f32::MAX, 0.0]).is_none());
    assert!(mix(0.5, [f32::NAN, 0.0, 0.0]).is_none());
    assert!(mix(0.5, [0.0, f32::NEG_INFINITY, 0.0]).is_none());
    assert_eq!(mix(-0.0, [-0.0, -0.0, -0.0]), Some([0.0; 4]));
}
