//! The law with switches gives the motor values of the controllers that it replaces.
use contest::{
    classic::ClassicParams,
    fleets::{FlightSpec, Group},
    hard::Setup,
    lab::LabParams,
    sim::{run_flight, ControllerKind},
};
use controle::Gains;
use simu::params_generes::TOUS;

fn same(a: ControllerKind, b: ControllerKind) {
    for drone in TOUS {
        for (hz, n) in [(400, 2), (2000, 2), (8000, 1)] {
            for g in Group::ALL {
                for i in 0..n {
                    let mut s = FlightSpec::sample(drone, 0xC2F0_0000, g, i, hz);
                    s.warm = true;
                    let [x, y] = [a, b].map(|k| {
                        let mut r = run_flight(&s, k, hz);
                        r.g_hat_ratio = 0.0; // Only for INDI.
                        format!("{r:?}")
                    });
                    assert_eq!(x, y, "{} {hz} Hz {} flight {i}", drone.nom, g.name());
                }
            }
        }
    }
}

const NEW: Gains = Gains {
    angle_kp: 4.1,
    kp: 0.136,
    ki: 0.22,
    kd: 0.002,
    yaw_kp: 0.33,
    yaw_ki: 0.33,
};

#[test]
fn same_flights_as_the_kernel_with_two_stages() {
    let kernel = ControllerKind::Kernel(Setup::staged(NEW));
    same(kernel, ControllerKind::Lab(LabParams::ours(NEW), true));
}

#[test]
fn same_flights_as_the_classic_controller() {
    let p = ClassicParams::DEFAULT;
    let lab = ControllerKind::Lab(LabParams::classic(p), false);
    same(ControllerKind::Classic(p), lab);
}

#[test]
fn a_stick_model_changes_nothing_without_the_stick() {
    let ours = LabParams::ours(NEW);
    let model = LabParams {
        rate_ff: 1.0,
        accel_ff: 0.005,
        ref_hz: 6.0,
        ..ours
    };
    let s = FlightSpec::sample(TOUS[0], 0xC2F0_0000, Group::Gust, 0, 2000);
    let [x, y] = [ours, model].map(|p| {
        let k = ControllerKind::Lab(p, true);
        format!("{:?}", run_flight(&s, k, 2000))
    });
    assert_eq!(x, y);
}

#[test]
fn the_settings_survive_the_change_to_an_array() {
    let v = core::array::from_fn(|i| i as f32);
    assert_eq!(LabParams::from_array(v).array(), v);
}
