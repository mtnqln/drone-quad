//! Determinism across thread counts and `--short` smoke test.

use contest::{
    classic::ClassicParams,
    fleets::{FlightSpec, Group},
    indi::IndiParams,
    sim::{run_fleet, ControllerKind},
};
use simu::params_generes::GRAND_DRONE;

#[test]
fn run_fleet_is_bit_exact_across_thread_counts() {
    let specs = FlightSpec::fleet(&GRAND_DRONE, 0x3200_0000, &[Group::Gust], 4, 2000);
    for kind in [
        ControllerKind::Present,
        ControllerKind::Classic(ClassicParams::DEFAULT),
        ControllerKind::IndiAdapt(IndiParams::DEFAULT_ADAPT),
    ] {
        let r1 = run_fleet(&specs, kind, 2000, 1);
        let r4 = run_fleet(&specs, kind, 2000, 4);
        assert_eq!(r1.len(), r4.len());
        for (a, b) in r1.iter().zip(&r4) {
            assert_eq!(a.crashed, b.crashed);
            assert_eq!(a.gust_err_deg.to_bits(), b.gust_err_deg.to_bits());
            assert_eq!(a.motor_act_du_ms.to_bits(), b.motor_act_du_ms.to_bits());
            assert_eq!(a.g_hat_ratio.to_bits(), b.g_hat_ratio.to_bits());
        }
    }
}
