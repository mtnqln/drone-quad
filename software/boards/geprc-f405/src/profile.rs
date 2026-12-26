//! Kernel settings of the selected drone. Values are published in
//! `partage/interfaces/software.yaml` and `partage/interfaces/petit-drone/software.yaml`.
//! They are simulation assumptions, not bench measurements.

use controle::{battery::BatteryLimits, Gains, Profil};

#[cfg(not(any(feature = "grand-drone", feature = "petit-drone")))]
compile_error!("enable exactly one feature: `grand-drone` or `petit-drone`");

#[cfg(all(feature = "grand-drone", feature = "petit-drone"))]
compile_error!("enable exactly one feature: `grand-drone` or `petit-drone`, not both");

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settings {
    pub name: &'static str,
    pub gaz_descente: f32,
    pub drag: f32,
    pub frequence: f32,
}

/// Sources: software.yaml gaz_descente, drag_over_mass and filtre_coupe_bande
/// (from chassis.vibrations.premier_mode). *Not verified* on a board.
pub const GRAND_DRONE: Settings = Settings {
    name: "grand-drone",
    gaz_descente: 0.2601675,
    drag: 0.1344,
    frequence: 68.0,
};

/// Sources: petit-drone/software.yaml gaz_descente and drag_over_mass, and
/// filtre_coupe_bande premier_mode (petit-drone/chassis.vibrations.premier_mode).
/// *Not verified* on a board.
pub const PETIT_DRONE: Settings = Settings {
    name: "petit-drone",
    gaz_descente: 0.195672,
    drag: 0.2852,
    frequence: 45.0,
};

#[cfg(feature = "grand-drone")]
pub const CURRENT: Settings = GRAND_DRONE;

#[cfg(not(feature = "grand-drone"))]
pub const CURRENT: Settings = PETIT_DRONE;

/// Per-drone battery thresholds, all assumptions (not verified on hardware).
#[cfg(feature = "grand-drone")]
pub const BATTERY: BatteryLimits = BatteryLimits::GRAND_DRONE;

#[cfg(not(feature = "grand-drone"))]
pub const BATTERY: BatteryLimits = BatteryLimits::PETIT_DRONE;

/// Per-drone cascade PID gains. Kept at `Gains::DEFAULT`: Round 3 winning gains
/// failed 4 existing `simu` tests (see `software/contest/README.md`).
#[cfg(feature = "grand-drone")]
pub const GAINS: Gains = Gains::DEFAULT;

#[cfg(not(feature = "grand-drone"))]
pub const GAINS: Gains = Gains::DEFAULT;

pub const DRONE: &str = CURRENT.name;

#[cfg(feature = "grand-drone")]
#[used]
pub static DRONE_NAME: [u8; 11] = *b"grand-drone";

#[cfg(not(feature = "grand-drone"))]
#[used]
pub static DRONE_NAME: [u8; 11] = *b"petit-drone";

/// Speed band stays None: the firmware has no RPM telemetry yet.
pub fn profil(angles: [f32; 3]) -> Profil {
    let _ = core::hint::black_box(&DRONE_NAME);
    Profil {
        gaz_descente: CURRENT.gaz_descente,
        angles,
        drag: CURRENT.drag,
        frequence: CURRENT.frequence,
        bande: None,
    }
}
