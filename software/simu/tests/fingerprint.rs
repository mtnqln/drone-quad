//! Exact fingerprint of the simulator alone: physics, sensors, faults, wind and battery.
//! The motor commands are fixed, so a change of the flight kernel does not change it.
use simu::{
    boucle::{simuler, Essai},
    capteurs::{Injecteur, Panne, TypePanne},
    controleur::Fixe,
    effects::{Gusts, Power},
    modele::Etat,
    params::ParamsDrone,
    params_generes::{GRAND_DRONE, PETIT_DRONE},
    pilote::Pilote,
};

fn fingerprint(drone: &'static ParamsDrone, hz: u32) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    let mut mix = |v: u64| h = (h ^ v).wrapping_mul(0x1000_0000_01b3);
    let hover = drone.commande_equilibre();
    let faults = [
        Panne {
            amplitude: 3.0,
            ..Panne::new(TypePanne::GyroPic, 300_000, 320_000)
        },
        Panne::new(TypePanne::GyroFige, 600_000, 700_000),
        Panne::new(TypePanne::PerteRadio, 500_000, 800_000),
        Panne::new(TypePanne::AccelInvalide, 900_000, 910_000),
    ];
    for seed in 1..=3 {
        let mut e = Essai::new(
            drone,
            Etat::stationnaire(drone, 4.0, [0.1, -0.05, 1.0]),
            1_500_000,
            seed,
        );
        e.gusts = Some(Gusts::STRONG);
        e.power = Some(Power::weak(0.5));
        e.injecteur = Injecteur::new(&faults);
        let mut motors = Fixe([hover * 1.2, hover * 1.19, hover * 1.21, hover * 1.2]);
        simuler(
            &e,
            hz,
            &mut motors,
            &Pilote::new(drone, Some(4.0)),
            None,
            |t| {
                let s = t.apres;
                let state = s
                    .position
                    .iter()
                    .chain(&s.vitesse)
                    .chain(&s.q)
                    .chain(&s.omega);
                for x in state.chain(&s.poussees).chain(&t.radio.axes) {
                    mix(x.to_bits());
                }
                // A NaN has no fixed bits.
                for x in t.imu.gyro.iter().chain(&t.imu.accel) {
                    mix(if x.is_nan() { 1 } else { x.to_bits() });
                }
                mix(t.radio.gaz.to_bits());
                mix(u64::from(s.au_sol) + 2 * u64::from(t.radio.lien_ok));
            },
        )
        .unwrap();
    }
    h
}

/// Captured on the simulator of 301d48f, before the speed changes of issue 184.
#[test]
fn simulator_is_bit_exact() {
    let seen = [&GRAND_DRONE, &PETIT_DRONE].map(|d| [400, 8000].map(|hz| fingerprint(d, hz)));
    let wanted = [
        [0x5727_a59c_5090_0b1b, 0x9e8f_f3a4_eeb8_a3ac],
        [0xc2ea_b4b8_0839_1086, 0xba7d_eea6_771a_564c],
    ];
    assert_eq!(seen, wanted, "{seen:#x?}");
}
