//! Radio loss with the soft descent: the motors must stop on the ground at any tilt.
use controle::{guard::Mode, guard::Request, Mesures, Profil, Vol};

const BASE: f32 = 0.25;

/// Loses the radio with a constant acceleration. Returns the stop time (s) and the most throttle.
fn lost<const F: u32>(accel: [f32; 3]) -> (f32, f32) {
    let mut v = Vol::<F>::initialiser(Profil {
        gaz_descente: BASE,
        drag: 0.1344,
        angles: [0.; 3],
        frequence: 68.,
        bande: None,
    })
    .unwrap()
    .with_soft_descent();
    let dt = 1_000_000 / u64::from(F);
    let mut most = 0_f32;
    for i in 0..u64::from(F) * 14 {
        let t = i * dt;
        let gyro = [(t % 251) as f32 * 1e-6, 0., 0.];
        let flying = t < 500_000;
        let sample = Mesures {
            temps_us: t,
            imu_us: t,
            gyro,
            accel: if flying { [0., 0., 9.81] } else { accel },
            rpm: None,
            aide_demandee: false,
        };
        let radio = flying.then_some(Request {
            age_us: 0,
            enabled: true,
            axes: [0.; 3],
            throttle: if i == 0 { 0. } else { 0.3 },
        });
        let out = v.pas(sample, radio, None);
        if out.mode == Mode::Descent {
            most = most.max(out.moteurs.iter().sum::<f32>() / 4.);
        } else if !flying {
            assert_eq!(out.moteurs, [0.; 4]);
            return ((t - 500_000) as f32 * 1e-6, most);
        }
    }
    panic!("the motors never stop: {accel:?}");
}

#[test]
fn motors_stop_on_the_ground_at_any_tilt() {
    for degrees in [0, 10, 20, 40, 60, 80] {
        let (s, c) = (degrees as f32).to_radians().sin_cos();
        for accel in [[0., 9.81 * s, 9.81 * c], [-9.81 * s, 0., 9.81 * c]] {
            for (stop, most) in [lost::<400>(accel), lost::<8000>(accel)] {
                println!("{degrees} deg: stop {stop:.2} s, throttle {most:.2}");
                assert!(stop < 3.5, "{degrees} deg: {stop} s");
                assert!(most <= BASE + 0.13, "{degrees} deg: {most}");
            }
        }
    }
}

/// A sensor that never shows the ground cannot keep the motors on.
#[test]
fn motors_stop_after_ten_seconds_at_most() {
    for accel in [[0., 0., 7.], [0., 0., 12.], [0.5, 0., 0.5]] {
        let (stop, _) = lost::<400>(accel);
        assert!((3. ..=10.01).contains(&stop), "{accel:?}: {stop} s");
    }
}
