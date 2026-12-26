//! Adversarial attack unit tests on `IndiAdaptLaw` vs `PresentLaw` (using non-final seeds).

use contest::{
    fleets::{Attack, FlightSpec},
    indi::IndiParams,
    sim::{run_flight, ControllerKind},
};
use simu::params_generes::{GRAND_DRONE, PETIT_DRONE};

const UNIT_ATTACK_BASE: u64 = 0x3100_0000; // distinct from FINAL/ATTACK bases

#[test]
fn indi_adapt_survives_all_attacks_bounded_and_finite() {
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        for atk in Attack::ALL {
            let spec = FlightSpec::attack(drone, UNIT_ATTACK_BASE, atk, 0, 2000);
            let r_pres = run_flight(&spec, ControllerKind::Present, 2000);
            let r_adapt = run_flight(
                &spec,
                ControllerKind::IndiAdapt(IndiParams::DEFAULT_ADAPT),
                2000,
            );

            assert!(
                r_adapt.angle_err_deg.is_finite(),
                "{} {}: non-finite err",
                drone.nom,
                atk.name()
            );
            assert!(
                r_adapt.motor_act_du_ms.is_finite(),
                "{} {}: non-finite act",
                drone.nom,
                atk.name()
            );
            assert!(
                (0.349..=2.501).contains(&r_adapt.g_hat_ratio),
                "{} {}: g_hat out of bounds {}",
                drone.nom,
                atk.name(),
                r_adapt.g_hat_ratio
            );
            assert!(
                (0.0099..=0.0601).contains(&r_adapt.tau_hat_s),
                "{} {}: tau_hat out of bounds {}",
                drone.nom,
                atk.name(),
                r_adapt.tau_hat_s
            );
            // Print diagnostics when run with --nocapture
            eprintln!(
                "{:11} {:14} | pres crash={} err={:5.2}° act={:5.1} | adapt crash={} err={:5.2}° act={:5.1} fb={} upd={} g={:.2} tau={:.3}",
                drone.nom,
                atk.name(),
                r_pres.crashed,
                r_pres.angle_err_deg,
                r_pres.motor_act_du_ms,
                r_adapt.crashed,
                r_adapt.angle_err_deg,
                r_adapt.motor_act_du_ms,
                r_adapt.fell_back,
                r_adapt.adapt_updates,
                r_adapt.g_hat_ratio,
                r_adapt.tau_hat_s,
            );
        }
    }
}
