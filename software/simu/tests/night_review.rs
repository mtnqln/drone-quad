//! Adversarial night review tests for low-battery throttle limits across weight,
//! battery voltage, and wrong-scale extremes.
use controle::battery::{BatteryLevel, BatteryLimits};
use simu::{
    boucle::Essai,
    campagne::observer,
    controleur::{Consigne, Controleur, Mesures, Noyau, Sortie},
    effects::{Gusts, Power},
    modele::Etat,
    params::ParamsDrone,
    params_generes::{GRAND_DRONE, PETIT_DRONE},
    pilote::Pilote,
    study::trim,
};

fn leak_heavier(base: &'static ParamsDrone, mass_kg: f64) -> &'static ParamsDrone {
    let scale = mass_kg / base.masse_totale_kg;
    Box::leak(Box::new(ParamsDrone {
        masse_totale_kg: mass_kg,
        inertie_kg_m2: base.inertie_kg_m2.map(|i| i * scale),
        ratio_poussee_poids: (4.0 * base.poussee_max_moteur_n) / (mass_kg * 9.81),
        ..*base
    }))
}

/// Human pilot holding 2 m altitude with full stick authority (0.10..=0.95) and voltage scaling.
struct HoverPilot {
    kernel: Noyau<400>,
    z: f64,
    vz: f64,
    trim: f64,
    scale: f64,
}

impl HoverPilot {
    fn new(drone: &'static ParamsDrone, limits: Option<BatteryLimits>, scale: f64) -> Self {
        let kernel = match limits {
            Some(l) => Noyau::<400>::with_battery(drone, [0.0; 3], l).unwrap(),
            None => Noyau::<400>::new(drone, [0.0; 3]).unwrap(),
        };
        Self {
            kernel,
            z: 2.0,
            vz: 0.0,
            trim: drone.commande_equilibre(),
            scale,
        }
    }
}

impl Controleur for HoverPilot {
    fn etat(&mut self, _t_us: u64, e: &Etat) {
        self.z = e.position[2];
        self.vz = e.vitesse[2];
    }
    fn tension(&mut self, v: Option<f64>) {
        self.kernel.tension(v.map(|x| x * self.scale));
    }
    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let dt = 1.0 / 400.0;
        let radio = radio.map(|mut r| {
            if m.temps_us < 20_000 {
                r.gaz = 0.02;
                return r;
            }
            let err_z = 2.0 - self.z;
            self.trim = (self.trim + 0.15 * err_z.clamp(-1.0, 1.0) * dt).clamp(0.15, 0.92);
            let corr = 0.35 * err_z - 0.25 * self.vz;
            r.gaz = (self.trim + corr).clamp(0.10, 0.95);
            r
        });
        self.kernel.pas(m, radio, aide)
    }
}

/// Petit-drone at 810 g (partage/interfaces/petit-drone/chassis.yaml: poussée/poids >= 2 à 810 g)
/// with a low 3S battery (~9.8 V, inside Limited) must still hold hover in gusts under the cap.
#[test]
fn petit_drone_at_chassis_max_mass_holds_hover_under_throttle_limit() {
    let heavy_petit = leak_heavier(&PETIT_DRONE, 0.810);
    let start = Etat::stationnaire(heavy_petit, 2.0, [0.0; 3]);
    let mut e = Essai::new(heavy_petit, start, 35_000_000, 7);
    e.physique.vent = [2.0, 0.0, 0.0];
    e.gusts = Some(Gusts::STRONG.scaled(0.5));
    // Starts at ~11.2 V (passes arming), drains quickly to ~9.6 V and stays Limited.
    e.power = Some(Power {
        curve: 0.5,
        charge: 0.50,
        empty_drop: 2.8 / 12.6,
        load_drop: 0.08,
        full_thrust_s: 8.0,
    });
    let mut pilot = Pilote::new(heavy_petit, Some(2.0));
    trim(&mut pilot, e.power);

    let mut uncapped = HoverPilot::new(heavy_petit, None, 1.0);
    let baseline = observer(&e, 400, &mut uncapped, &pilot, None).unwrap();
    assert!(
        baseline.impact.is_none() && baseline.fin.position[2] > 1.0,
        "uncapped 810 g petit-drone should hover: {baseline:?}"
    );

    let mut capped = HoverPilot::new(heavy_petit, Some(BatteryLimits::PETIT_DRONE), 1.0);
    let b = observer(&e, 400, &mut capped, &pilot, None).unwrap();
    let st = capped.kernel.battery();
    assert_eq!(st.level, BatteryLevel::Limited);
    assert!(
        (st.throttle_cap - BatteryLimits::PETIT_DRONE.throttle_floor).abs() < 0.02,
        "cap={}",
        st.throttle_cap
    );
    assert!(
        b.impact.is_none() && b.fin.position[2] > 1.0,
        "810 g petit-drone fell because throttle_floor={} is too low: impact={:?}, z={:.2}",
        BatteryLimits::PETIT_DRONE.throttle_floor,
        b.impact,
        b.fin.position[2]
    );
}

/// Grand-drone at 1322 g (partage/interfaces/chassis.yaml: batterie.masse_max_simulee = 376 g)
/// with a low 3S battery (~9.8 V, inside Limited) must still hold hover in gusts under the cap.
#[test]
fn grand_drone_at_chassis_max_battery_mass_holds_hover_under_throttle_limit() {
    let heavy_grand = leak_heavier(&GRAND_DRONE, 1.322);
    let start = Etat::stationnaire(heavy_grand, 2.0, [0.0; 3]);
    let mut e = Essai::new(heavy_grand, start, 35_000_000, 9);
    e.physique.vent = [3.0, 0.0, 0.0];
    e.gusts = Some(Gusts::STRONG.scaled(0.7));
    // Starts at ~11.3 V (passes arming), drains quickly to ~9.8 V and stays Limited.
    e.power = Some(Power {
        curve: 0.5,
        charge: 0.52,
        empty_drop: 2.7 / 12.6,
        load_drop: 0.08,
        full_thrust_s: 8.0,
    });
    let mut pilot = Pilote::new(heavy_grand, Some(2.0));
    trim(&mut pilot, e.power);

    let mut uncapped = HoverPilot::new(heavy_grand, None, 1.0);
    let baseline = observer(&e, 400, &mut uncapped, &pilot, None).unwrap();
    assert!(
        baseline.impact.is_none() && baseline.fin.position[2] > 1.0,
        "uncapped 1322 g grand-drone should hover: {baseline:?}"
    );

    let mut capped = HoverPilot::new(heavy_grand, Some(BatteryLimits::GRAND_DRONE), 1.0);
    let b = observer(&e, 400, &mut capped, &pilot, None).unwrap();
    let st = capped.kernel.battery();
    assert_eq!(st.level, BatteryLevel::Limited);
    assert!(
        (st.throttle_cap - BatteryLimits::GRAND_DRONE.throttle_floor).abs() < 0.02,
        "cap={}",
        st.throttle_cap
    );
    assert!(
        b.impact.is_none() && b.fin.position[2] > 1.0,
        "1322 g grand-drone fell because throttle_floor={} is too low: impact={:?}, z={:.2}",
        BatteryLimits::GRAND_DRONE.throttle_floor,
        b.impact,
        b.fin.position[2]
    );
}

/// If the unverified 11:1 VBAT divider reads ~12% low (e.g. real board is 12.5:1),
/// a loaded 810 g petit-drone on a healthy pack arms (11.09 V >= 10.8 V), falsely enters
/// Limited, and must still hold hover cleanly instead of dropping out of the sky.
#[test]
fn wrong_vbat_scale_falsely_limiting_loaded_petit_drone_still_hovers() {
    let heavy_petit = leak_heavier(&PETIT_DRONE, 0.810);
    let start = Etat::stationnaire(heavy_petit, 2.0, [0.0; 3]);
    let mut e = Essai::new(heavy_petit, start, 35_000_000, 13);
    e.physique.vent = [2.0, 0.0, 0.0];
    e.gusts = Some(Gusts::STRONG.scaled(0.5));
    // Healthy 3S pack (12.39 V at rest -> 10.90 V scaled -> arms on petit-drone),
    // drops in normal flight to ~10.9 V (-> 9.59 V scaled < 9.90 V -> falsely enters Limited).
    e.power = Some(Power {
        curve: 0.5,
        charge: 0.90,
        empty_drop: 2.1 / 12.6,
        load_drop: 0.10,
        full_thrust_s: 12.0,
    });
    let mut pilot = Pilote::new(heavy_petit, Some(2.0));
    trim(&mut pilot, e.power);

    let mut ctrl = HoverPilot::new(heavy_petit, Some(BatteryLimits::PETIT_DRONE), 11.0 / 12.5);
    let b = observer(&e, 400, &mut ctrl, &pilot, None).unwrap();
    assert_eq!(ctrl.kernel.battery().level, BatteryLevel::Limited);
    assert!(
        b.impact.is_none() && b.fin.position[2] > 1.0,
        "wrong VBAT scale dropped loaded petit-drone: impact={:?}, z={:.2}",
        b.impact,
        b.fin.position[2]
    );
}
