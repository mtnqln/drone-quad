use simu::{
    effects::Effects,
    modele::{Dynamique, Erreur, Etat, ParamsPhysique},
    params_generes::{GRAVITE_M_S2 as G, TOUS},
};

#[test]
fn lift_changes_with_clearance_and_descent_relative_to_air() {
    for drone in TOUS {
        let mut p = ParamsPhysique::nominal(drone);
        assert_eq!(p.effects, Effects::default());
        p.trainee = 0.;
        let lift = |mut p: ParamsPhysique, z, vz, wind| {
            let mut s = Etat::stationnaire(drone, z, [0.; 3]);
            s.vitesse[2] = vz;
            p.vent[2] = wind;
            let mut d = Dynamique::new(p, s, 0.000125).unwrap();
            let a = d.force()[2];
            d.pas([drone.commande_equilibre(); 4]).unwrap();
            assert!(((d.etat().vitesse[2] - vz) / 0.000125 - (a - G)).abs() < 0.01);
            a / G
        };
        p.effects.ground = true;
        let h = p.bras;
        assert!((lift(p, h, 0., 0.) - 1.075).abs() < 1e-12);
        assert!((lift(p, 2. * h, 0., 0.) - 1.).abs() < 1e-12);
        p.effects.wash = true;
        assert!((lift(p, 3., -3.5, 0.) - 0.875).abs() < 1e-12);
        assert!((lift(p, 3., -2., 0.) - 1.).abs() < 1e-12);
        assert!((lift(p, 3., -5., -3.) - 1.).abs() < 1e-12);
        assert!((lift(p, 3., -10., 0.) - 0.75).abs() < 1e-12);
        assert!((lift(p, h, -5., 0.) - 1.075 * 0.75).abs() < 1e-12);
    }
}

#[test]
fn only_falling_motors_get_twice_the_time_constant() {
    for drone in TOUS {
        let mut p = ParamsPhysique::nominal(drone);
        p.effects.slow_brake = true;
        let s = Etat::stationnaire(drone, 5., [0.; 3]);
        let mut d = Dynamique::new(p, s, p.tau_moteur).unwrap();
        assert_eq!(d.pas([f64::NAN; 4]), Err(Erreur::Commande));
        d.pas([0., 1., 0., 1.]).unwrap();
        let f = s.poussees[0];
        let max = p.poussee_max_moteur.min(p.poussee_max_chassis);
        assert!((d.etat().poussees[0] - f * (-0.5_f64).exp()).abs() < 1e-12);
        assert!((d.etat().poussees[1] - (max + (f - max) * (-1_f64).exp())).abs() < 1e-12);
        p.tau_moteur = 0.;
        p.trainee = 0.;
        // The fault rig also integrates the final approach to the ramp.
        for landing in [false, true] {
            p.effects.landing = landing;
            let near = Etat::stationnaire(drone, 0.2, [0.; 3]);
            let mut d = Dynamique::new(p, near, 0.001).unwrap();
            d.pas([0.; 4]).unwrap();
            assert!((d.etat().vitesse[2] + G * 0.001).abs() < 1e-12);
        }
    }
}

#[test]
fn inclined_contact_rotates_rebounds_and_dissipates() {
    for drone in TOUS {
        for hz in [400, 8000] {
            let mut p = ParamsPhysique::nominal(drone);
            p.effects.landing = true;
            let mut s = Etat::stationnaire(drone, 0.8, [0.; 3]);
            s.poussees = [0.; 4];
            let mut d = Dynamique::new(p, s, 1. / hz as f64).unwrap();
            let mut hit = false;
            let mut bounce = false;
            let mut pitch = 0_f64;
            for _ in 0..2 * hz {
                d.pas([0.; 4]).unwrap();
                let e = d.etat();
                hit |= e.au_sol;
                bounce |= hit && !e.au_sol && e.vitesse[2] > 0.1;
                pitch = pitch.min(e.angles()[1]);
                if hit {
                    assert!(e.position[2] < 0.8);
                }
            }
            assert!(bounce && pitch < -0.05, "{bounce} {pitch}");
            assert!(d.etat().au_sol && d.etat().vitesse[2].abs() < 0.1);
        }
    }
}
