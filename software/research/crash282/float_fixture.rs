struct Setup;

impl Setup {
    fn safety(confirmed: bool) -> Safety {
        Safety {
            takeoff_confirmed: confirmed,
            ..Safety::default()
        }
    }

    fn prime_tumble(safety: &mut Safety, axis: usize) {
        safety.opp_sign[axis] = -1;
        safety.opp_min[axis] = 2.;
        safety.tumble_us[axis] = 97500;
    }

    fn prime_spin(safety: &mut Safety) {
        safety.spin_us = 97500;
    }

    fn prime_inversion(safety: &mut Safety) {
        safety.accel_ready = true;
        safety.accel_filt[2] = -10.;
        safety.inverted_us = 77500;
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
    let drive = 2. * drive as f32;
    let motors = if axis == 0 {
        [drive, drive, 0., 0.]
    } else {
        [0., drive, 0., drive]
    };
    let mut gyro = [0., 0., yaw as f32];
    let mut angles = [0.; 3];
    gyro[axis] = rate as f32;
    angles[axis] = angle as f32;
    safety.step(
        [0.; 3],
        angles,
        gyro,
        [0., 0., z as f32],
        motors,
        throttle as f32,
        2500,
        0.0025,
    )
}
