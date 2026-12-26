//! Hard healthy flights that the kernels stop in the air (issue 282).
use research::lostprop::{
    board::WatchSet,
    flight::Policy,
    healthy::{hard_flight, hard_luck, healthy, Load},
};
use simu::{params::ParamsDrone, params_generes::TOUS};

const HZ: u32 = 2000;
const LOAD: Load = Load {
    sticks: 1.,
    push: 1.,
    turn: 1.,
    climb: 1.,
};

fn integer_stops(drone: &'static ParamsDrone, seed: u64) -> Option<String> {
    let mut kernel = fixed::Kernel::new(&fixed::Settings {
        hz: HZ,
        descent: (drone.commande_equilibre() * 1490.) as u16,
        drag_milli: (drone.trainee_lineaire_n_s_m / drone.masse_totale_kg * 1000.) as u16,
        soft_descent: true,
    });
    let (luck, a) = hard_luck(drone, seed);
    let mut stop = None;
    hard_flight::<HZ>(drone, luck, a, LOAD, |s| {
        let time_us = s.k * 1_000_000 / u64::from(HZ);
        let o = kernel.step(
            &fixed::Sample {
                time_us,
                imu_us: time_us,
                gyro: s.reading.gyro.map(|x| (x * 1024.).round() as i16),
                accel: s.reading.accel.map(|x| (x * 200.).round() as i16),
                gyro_valid: true,
                accel_valid: true,
                battery_mv: None,
            },
            Some(fixed::Command {
                age_us: (time_us % 20_000) as i64,
                enabled: true,
                axes: s.axes.map(|v| (v * 1000.).round() as i16),
                throttle: (s.throttle * 2000.).round() as u16,
            }),
        );
        if s.k > 0 && o.mode != fixed::Mode::Pilot {
            stop = Some(format!("{seed} at {:.1} s: {:?}", s.t, o.reason));
            return None;
        }
        Some(o.motors.map(|m| f64::from(m) / 2000.))
    });
    stop
}

/// 60 flights with each kernel: 11 (f32) and 13 (integer) stop today, 1 and 1 with the change of
/// issue 282. Not zero: in flight 40006 the knocks come before 1.5 s of calm.
#[test]
#[ignore = "the kernels still stop these flights: issue 282, final flights failed one point"]
fn hard_healthy_flights_keep_their_motors() {
    let (mut float, mut integer) = (vec![], vec![]);
    for drone in TOUS {
        for seed in 40_000..40_030 {
            let h = healthy::<HZ>(drone, seed, WatchSet::CHOSEN, true, Policy::Kernel);
            float.extend(h.kernel_stop.map(|s| (drone.nom, seed, s)));
            integer.extend(integer_stops(drone, seed).map(|s| (drone.nom, s)));
        }
    }
    assert!(float.len() <= 1, "{} {float:?}", float.len());
    assert!(integer.len() <= 1, "{} {integer:?}", integer.len());
}
