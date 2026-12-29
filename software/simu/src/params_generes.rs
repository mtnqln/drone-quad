// FICHIER GÉNÉRÉ par software/simu/reference/generer_params.py : ne pas modifier.
// Sources : software/specs.py, partage/interfaces/*.yaml et valeurs par défaut
// de software/simulation/modele.py et capteurs.py.
use crate::params::ParamsDrone;
use controle::battery::BatteryLimits;

pub const GRAVITE_M_S2: f64 = 9.81;

/// Signe de chaque moteur (M1..M4) sur le couple de roulis, de tangage et de lacet.
pub const SIGNES_ROULIS: [f64; 4] = [-1.0, -1.0, 1.0, 1.0];
pub const SIGNES_TANGAGE: [f64; 4] = [1.0, -1.0, 1.0, -1.0];
pub const SIGNES_LACET: [f64; 4] = [1.0, -1.0, -1.0, 1.0];

pub const GRAND_DRONE: ParamsDrone = ParamsDrone {
    nom: "grand-drone",
    masse_totale_kg: 1.116,
    inertie_kg_m2: [0.007950150000000001, 0.007950150000000001, 0.01564515],
    bras_levier_xy_m: 0.15556349186104046,
    poussee_max_moteur_n: 7.848000000000001,
    poussee_max_chassis_n: 12.0,
    constante_temps_moteur_s: 0.025,
    ratio_couple_poussee_m: 0.016,
    trainee_lineaire_n_s_m: 0.15,
    amortissement_angulaire: 0.002,
    premier_mode_vibration_hz: 68.0,
    amplitude_vibration_gyro_rad_s: 0.15,
    amplitude_vibration_accel_m_s2: 1.5,
    bruit_gyro_rad_s: 0.004,
    bruit_accel_m_s2: 0.05,
    ponderation_vibration_gyro: [1.0, 0.85, 0.35],
    ponderation_vibration_accel: [0.4, 0.4, 1.0],
    ratio_poussee_poids: 2.867383512544803,
    filtre_coupe_bande_hz: 68.0,
    tension_nominale_v: 11.1,
    timeout_failsafe_radio_s: 0.5,
    timeout_superviseur_ia_s: 0.2,
    rotation_stationnaire_hz: [66.0, 80.0],
    fraction_descente: 0.746,
    batterie: BatteryLimits {
        valid_min_v: 5.0,
        valid_max_v: 14.0,
        arm_min_v: 11.1,
        warn_v: 10.65,
        limit_v: 10.2,
        throttle_floor: 0.85,
    },
    statuts: &[
        ("amortissement_angulaire_N_m_s_rad", "hypothese"),
        ("amplitude_vibration_accel_m_s2", "hypothese"),
        ("amplitude_vibration_gyro_rad_s", "hypothese"),
        ("bruit_accel_m_s2", "hypothese"),
        ("bruit_gyro_rad_s", "hypothese"),
        ("constante_temps_moteur_s", "hypothese"),
        ("inertie_kg_m2", "calcule"),
        ("masse_totale_kg", "hypothese"),
        ("poussee_max_chassis_N", "calcule"),
        ("poussee_max_moteur_N", "hypothese"),
        ("premier_mode_vibration_hz", "calcule"),
        ("ratio_couple_poussee_m", "hypothese"),
        ("rayon_moteur_m", "calcule"),
        ("trainee_lineaire_N_s_m", "hypothese"),
    ],
};

pub const PETIT_DRONE: ParamsDrone = ParamsDrone {
    nom: "petit-drone",
    masse_totale_kg: 0.526,
    inertie_kg_m2: [0.001339551962809917, 0.001339551962809917, 0.002635972262396694],
    bras_levier_xy_m: 0.09192388155425117,
    poussee_max_moteur_n: 4.905,
    poussee_max_chassis_n: 12.0,
    constante_temps_moteur_s: 0.025,
    ratio_couple_poussee_m: 0.016,
    trainee_lineaire_n_s_m: 0.15,
    amortissement_angulaire: 0.002,
    premier_mode_vibration_hz: 45.0,
    amplitude_vibration_gyro_rad_s: 0.15,
    amplitude_vibration_accel_m_s2: 1.5,
    bruit_gyro_rad_s: 0.004,
    bruit_accel_m_s2: 0.05,
    ponderation_vibration_gyro: [1.0, 0.85, 0.35],
    ponderation_vibration_accel: [0.4, 0.4, 1.0],
    ratio_poussee_poids: 3.8022813688212924,
    filtre_coupe_bande_hz: 45.0,
    tension_nominale_v: 11.1,
    timeout_failsafe_radio_s: 0.5,
    timeout_superviseur_ia_s: 0.2,
    rotation_stationnaire_hz: [180.0, 220.0],
    fraction_descente: 0.744,
    batterie: BatteryLimits {
        valid_min_v: 5.0,
        valid_max_v: 14.0,
        arm_min_v: 10.8,
        warn_v: 10.5,
        limit_v: 9.9,
        throttle_floor: 0.85,
    },
    statuts: &[
        ("amortissement_angulaire_N_m_s_rad", "hypothese"),
        ("amplitude_vibration_accel_m_s2", "hypothese"),
        ("amplitude_vibration_gyro_rad_s", "hypothese"),
        ("bruit_accel_m_s2", "hypothese"),
        ("bruit_gyro_rad_s", "hypothese"),
        ("constante_temps_moteur_s", "hypothese"),
        ("inertie_kg_m2", "calcule"),
        ("masse_totale_kg", "hypothese"),
        ("poussee_max_chassis_N", "calcule"),
        ("poussee_max_moteur_N", "hypothese"),
        ("premier_mode_vibration_hz", "calcule"),
        ("ratio_couple_poussee_m", "hypothese"),
        ("rayon_moteur_m", "calcule"),
        ("trainee_lineaire_N_s_m", "hypothese"),
    ],
};

pub const TOUS: [&ParamsDrone; 2] = [&GRAND_DRONE, &PETIT_DRONE];
