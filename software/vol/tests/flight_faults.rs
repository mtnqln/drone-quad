//! Synthetic 400 Hz samples in rad/s and m/s².
use controle::{
    guard::{Mode, Request},
    Mesures, Profil, Vol,
};

const BASE: f32 = 0.25;

fn flight(drag: f32) -> Vol<400> {
    Vol::initialiser(Profil {
        angles: [0.; 3],
        drag,
        frequence: 120.,
        gaz_descente: BASE,
        bande: None,
    })
    .unwrap()
}

fn sample(i: u64, accel: [f32; 3]) -> Mesures {
    Mesures {
        temps_us: i * 2500,
        imu_us: i * 2500,
        gyro: [0., 0., if i.is_multiple_of(2) { 1e-5 } else { -1e-5 }],
        accel,
        rpm: None,
        aide_demandee: false,
    }
}

fn pilot(i: u64) -> Request {
    Request {
        age_us: 0,
        enabled: true,
        throttle: if i == 0 { 0. } else { 0.3 },
        axes: [0.; 3],
    }
}

#[test]
fn gravity_roll_is_accurate_around_twenty_two_and_a_half_degrees() {
    use controle::attitude::EstimateurAttitude;
    let slope = std::f32::consts::SQRT_2 - 1.;
    for ratio in [slope.next_down(), slope, slope.next_up()] {
        let mut a = EstimateurAttitude::with_filter([0.; 3], Some(0.), 1.).unwrap();
        let roll = a.update([0.; 3], [0., 8. * ratio, 8.], 0.0025).unwrap()[0];
        let reference = f64::from(ratio).atan();
        assert!((f64::from(roll) - reference).abs() <= f64::from(roll.next_up() - roll));
    }
}

#[test]
fn side_load_without_rotation_keeps_pitch_within_start_limit() {
    // Level gyro and a half-second lateral pulse. The learned drag must
    // stay bounded even when the acceleration contradicts that model.
    for sign in [-1., 1.] {
        let mut v = flight(0.2);
        for i in 0..1600 {
            let x = if (400..600).contains(&i) {
                sign * 12.
            } else {
                0.
            };
            let out = v.pas(sample(i, [x, 0., 9.81]), Some(pilot(i)), None);
            assert_eq!(out.mode, Mode::Pilot);
            assert!(
                out.angles[1].abs() < controle::START_TILT,
                "pitch {} rad at tick {i}",
                out.angles[1]
            );
        }
    }
}

// Lose the link after raising throttle. Return mean motor thrust at
// the end of each 50 ms acceleration window, past the 250 ms entry delay.
fn descent() -> impl FnMut(f32, f32) -> f32 {
    let mut v = flight(0.2).with_soft_descent();
    for i in 0..102 {
        let out = v.pas(sample(i, [0., 0., 9.81]), (i < 2).then(|| pilot(i)), None);
        assert_eq!(out.mode, if i < 2 { Mode::Pilot } else { Mode::Descent });
    }
    let mut i = 102;
    move |z, last| {
        let mut thrust = 0.;
        for j in 0..20 {
            let reading = if j == 19 { last } else { z };
            let out = v.pas(sample(i, [0., 0., reading]), None, None);
            assert_eq!(out.mode, Mode::Descent);
            thrust = out.moteurs.iter().sum::<f32>() / 4.;
            i += 1;
        }
        thrust
    }
}

#[test]
fn faster_fall_calls_for_more_thrust_below_the_descent_target() {
    // Each live window averages 8.25, 8.35 or 8.45 m/s². At 0.1 m/s²
    // below target the drone gains 5 mm/s extra downward speed in 50 ms.
    // The response is 1.8% thrust per m/s², within 0.01 m/s² here.
    for (last, increase) in [(7.3, 0.0018), (9.3, 0.), (11.3, 0.)] {
        let mut window = descent();
        let thrust = window(8.3, last);
        assert!(
            (thrust - BASE - increase).abs() < 0.00018,
            "thrust {thrust}"
        );
    }
}

#[test]
fn only_an_impact_above_twenty_unloads_the_motors() {
    for z in [19.99, 20., 20.01] {
        let mut window = descent();
        let thrust = window(z, z);
        let expected = if z > 20. { BASE * 0.4 } else { BASE };
        assert!((thrust - expected).abs() < 1e-6);
    }
}

#[test]
fn near_gravity_support_extends_unloading_after_impact() {
    // At 9.309992 m/s² the two-step force estimate rounds to exactly
    // g - 0.5. Use a binary-exact background and set the last sample
    // to put the window on either side of that boundary.
    let edge = 9.309992_f32;
    for mean in [edge.next_down(), edge, edge.next_up()] {
        let mut window = descent();
        let unloaded = BASE * 0.4;
        assert!((window(21., 21.) - unloaded).abs() < 1e-6);
        assert!((window(9.3125, 9.3125 + (mean - 9.3125) * 20.) - unloaded).abs() < 1e-6);
        // A knock alone unloads for just two windows.
        let expected = if mean < edge { BASE } else { unloaded };
        assert!((window(8., 8.) - expected).abs() < 1e-6, "mean {mean}");
    }
}

#[test]
fn finite_gyro_rescaling_preserves_the_filtered_turn_rate() {
    use controle::gyro::GyroFilter;
    // Numerical stress only. Changing rate units by a power of two must
    // preserve a finite response, even in the top finite f32 exponent.
    let scale = 2_f32.powi(127);
    for rate in [1_f32.next_down(), 1., 1_f32.next_up()] {
        let mut normal = GyroFilter::new(100.).unwrap();
        let mut scaled = GyroFilter::new(100.).unwrap();
        for _ in 0..10 {
            let input = [rate, -rate, 0.];
            let reference = normal.update(input).unwrap();
            let output = scaled
                .update(input.map(|v| v * scale))
                .expect("finite scaled turn");
            assert_eq!(output.map(|v| v / scale), reference);
        }
    }
}
