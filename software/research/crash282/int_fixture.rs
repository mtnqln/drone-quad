struct Setup;

impl Setup {
    fn safety(confirmed: bool) -> Safety {
        Safety {
            confirmed,
            ..Safety::default()
        }
    }

    fn prime_tumble(safety: &mut Safety, axis: usize) {
        safety.axes[axis] = Axis {
            sign: -1,
            min: 2_000_000,
            tumble: 97500,
            ..Axis::default()
        };
    }

    fn prime_spin(safety: &mut Safety) {
        safety.spin = 97500;
    }

    fn prime_inversion(safety: &mut Safety) {
        safety.z = Some(-10_000_000);
        safety.inverted = 77500;
    }
}

fn native_step(
    safety: &mut Safety,
    axis: usize,
    rate: f64,
    angle: f64,
    drive: f64,
    throttle: f64,
    yaw: f64,
    z: f64,
) -> Option<CutReason> {
    let micro = |value: f64| (value * 1_000_000.).round() as i32;
    let mut gyro = [0, 0, micro(yaw)];
    let mut angles = [0; 3];
    let mut axes = [0; 3];
    gyro[axis] = micro(rate);
    angles[axis] = micro(angle);
    axes[axis] = -micro(drive);
    safety.check(
        [0; 3],
        angles,
        gyro,
        (z * 200.).round() as i32,
        &Drive {
            axes,
            motors: [0; 4],
            error: [0; 3],
        },
        [2500, micro(throttle) as u32],
    )
}
