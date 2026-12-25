//! A knock turns the drone fast in flight. The throttle share must not slow the recovery.
use simu::{
    boucle::{simuler, Essai},
    controleur::{Mode, Noyau},
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
    pilote::Pilote,
};

/// Largest tilt (deg), time to come back under 5 deg (s), lost height (m).
fn knock(drone: &'static ParamsDrone, rate: f64, diagonal: f64, share: f64) -> (f64, f64, f64) {
    let mut start = Etat::stationnaire(drone, 20.0, [0.0; 3]);
    start.omega = [rate, rate * diagonal, 0.0];
    let mut e = Essai::new(drone, start, 4_000_000, 7);
    e.periode_us = 2_500; // the low throttle needed to start lasts one step
    let mut pilot = Pilote::new(drone, None);
    pilot.gaz_bas_us = 2_500;
    pilot.equilibre *= share;
    let mut kernel = Noyau::<400>::new(drone, [0.0; 3]).unwrap();
    let (mut worst, mut back, mut low, mut mode) = (0.0_f64, 0.0, 20.0_f64, Mode::Repos);
    simuler(&e, 400, &mut kernel, &pilot, None, |t| {
        let tilt = t
            .apres
            .cos_inclinaison()
            .clamp(-1.0, 1.0)
            .acos()
            .to_degrees();
        worst = worst.max(tilt);
        if tilt > 5.0 {
            back = t.t_us as f64 * 1e-6;
        }
        low = low.min(t.apres.position[2]);
        mode = t.sortie.mode;
    })
    .unwrap();
    assert_eq!(mode, Mode::Pilote);
    (worst, back, 20.0 - low)
}

/// The limits are 3 % over what clamping each motor alone gives, in simulation.
/// A first priority mixer passed every other test and reached 105 deg instead of 63.
#[test]
fn recovery_after_a_knock() {
    for drone in TOUS {
        let wanted = match drone.nom {
            "grand-drone" => [20.0, 50.2, 42.3, 115.5],
            _ => [12.6, 29.4, 24.6, 63.0],
        };
        for share in [1.0, 0.6, 0.15] {
            for (i, limit) in wanted.into_iter().enumerate() {
                let (rate, diagonal) = ([10.0, 18.0][i % 2], (i / 2) as f64);
                let (tilt, back, lost) = knock(drone, rate, diagonal, share);
                println!("{:<11} throttle {share} diagonal {diagonal} {rate} rad/s: {tilt:.1} deg, back {back:.2} s, lost {lost:.2} m", drone.nom);
                assert!(
                    tilt <= limit * 1.03 && back < 0.8,
                    "{tilt:.1} deg, {back:.2} s"
                );
            }
        }
    }
}
