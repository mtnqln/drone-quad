//! The law with switches gives the motor values of the controllers that it replaces.
use contest::{
    classic::ClassicParams,
    fleets::{FlightSpec, Group},
    hard::Setup,
    lab::{LabLaw, LabParams},
    present::{CascadeGains, TunedCascadeLaw},
    shell::{ControlLaw, LawInput},
    sim::{run_flight, ControllerKind},
};
use controle::Gains;
use simu::{alea::Alea, params_generes::TOUS};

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
        stick_ff: 0.03,
        model_i: 1.0,
        ref_hz: 4.0,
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

/// The law whose cycles are counted is the one that was flown.
#[test]
fn the_small_law_with_stick_feedforward_is_the_same() {
    let gains = CascadeGains {
        angle_kp: 4.1,
        kp: 0.136,
        ki: 0.22,
        kd: 0.002,
        yaw_kp: 0.33,
        yaw_ki: 0.33,
        d_clamp: 0.065,
    };
    let lab = LabParams {
        stick_ff: 0.02,
        ..LabParams::ours(NEW)
    };
    let (mut a, mut b) = (
        TunedCascadeLaw::with_stick(gains, 0.02),
        LabLaw::new(lab, false),
    );
    let mut r = Alea::new(0xC2F0_0000);
    for k in 0..20_000 {
        let gyro = [0; 3].map(|_| r.entre(-0.5, 0.5) as f32);
        let input = LawInput {
            // The stick jumps every 0.1 s, the throttle drops now and then.
            target: [0.3, -0.2, 0.5].map(|x| if k / 200 % 2 == 0 { x } else { 0.0 }),
            angles: [0; 3].map(|_| r.entre(-0.1, 0.1) as f32),
            raw_gyro: gyro,
            filt_gyro: gyro,
            bias: [0.0; 2],
            rpm: None,
            throttle: if k % 3000 < 100 { 0.05 } else { 0.4 },
            dt_us: 500,
            dt: 0.0005,
            hz: 2000.0,
            imu_fresh: true,
            prev_motors: [0.0; 4],
            takeoff_confirmed: true,
        };
        assert_eq!(a.step(&input), b.step(&input), "tick {k}");
    }
}
