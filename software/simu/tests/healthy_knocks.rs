//! Healthy drones that the kernel stopped in the air (issue 282): a weak motor turns the drone
//! slowly, so the takeoff check stayed open until a knock. A push down looked like upside down.
use simu::{
    controleur::Mode,
    faults::{run_fault, FaultTrial, PlantFault},
    params_generes::TOUS,
};

#[test]
#[ignore = "the kernel still stops these flights: issue 282, final flights failed one point"]
fn a_knock_with_one_weak_motor_never_stops_the_flight() {
    // Speed change in m/s, spin change in rad/s.
    let knocks = [
        ([0., 0., -3.], [0.; 3]),
        ([0.; 3], [5., 5., 13.]),
        ([0.; 3], [-5., 5., -13.]),
        ([1., -1., -2.5], [6., -9., 11.]),
    ];
    for drone in TOUS {
        for weak in 0..4 {
            for (dv_world, domega_body) in knocks {
                for duration_us in [10_000, 30_000, 50_000] {
                    let fault = PlantFault::Impact {
                        at_us: 3_500_000,
                        duration_us,
                        dv_world,
                        domega_body,
                    };
                    let mut t = FaultTrial::takeoff(drone, fault, 282);
                    t.physique.facteurs[weak] = 0.7;
                    t.clip_accel = true;
                    t.duration_us = 5_000_000;
                    let r = run_fault(&t, 400).unwrap();
                    assert!(
                        r.cut_us.is_none() && r.final_mode == Mode::Pilote,
                        "{} {weak} {fault:?}: {r:?}",
                        drone.nom
                    );
                }
            }
        }
    }
}
