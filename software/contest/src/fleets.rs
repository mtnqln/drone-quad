//! Disjoint seeded flight fleets and adversarial attack scenarios matching README.md.

use controle::battery::BatteryLimits;
use simu::{
    alea::{melanger, Alea},
    boucle::{Essai, RETARD_MAX},
    capteurs::ConfigCapteurs,
    effects::{Effects, Gusts, Power},
    modele::{Etat, ParamsPhysique},
    params::ParamsDrone,
    pilote::{Manoeuvre, Pilote},
    study::trim,
};

pub const TRAIN_BASE: u64 = 0x1000_0000;
pub const CHOOSE_BASE: u64 = 0x2000_0000;
pub const SHORT_FINAL_BASE: u64 = 0x3500_0000;
pub const SHORT_8K_BASE: u64 = 0x3600_0000;
pub const SHORT_ATK_BASE: u64 = 0x3700_0000;
pub const FINAL_BASE: u64 = 0x8000_0000;
pub const FINAL_8K_BASE: u64 = 0x9000_0000;
pub const ATTACK_BASE: u64 = 0xA000_0000;
/// Fresh final seeds for Round 2 (retired after evaluation).
pub const FINAL2_BASE: u64 = 0xB000_0000;
pub const FINAL2_8K_BASE: u64 = 0xC000_0000;
pub const ATTACK2_BASE: u64 = 0xD000_0000;
pub const SAFETY2_BASE: u64 = 0xE000_0000;
/// Fresh final seeds for Round 3 (attack-gated on choose; used once).
pub const FINAL3_BASE: u64 = 0xB100_0000;
pub const FINAL3_8K_BASE: u64 = 0xC100_0000;
pub const ATTACK3_BASE: u64 = 0xD100_0000;
pub const SAFETY3_BASE: u64 = 0xE100_0000;

/// Standard flight duration in microseconds (4.5 s).
pub const FLIGHT_US: u64 = 4_500_000;

/// Initial low-throttle arming window in microseconds so `Shell` leaves `Idle`.
const ARM_LOW_US: u64 = 20_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Group {
    Gust,
    Step,
    Descent,
    Knock,
    LowBat,
    WeakMotor,
    LateRead,
    /// Realistic fast descent (30 -> 20 m, 0% Oracle-075 failures) kept beside `Descent`.
    DescentReal,
}

impl Group {
    pub const ALL: [Group; 8] = [
        Group::Gust,
        Group::Step,
        Group::Descent,
        Group::Knock,
        Group::LowBat,
        Group::WeakMotor,
        Group::LateRead,
        Group::DescentReal,
    ];

    pub const TRAIN: [Group; 4] = [Group::Gust, Group::Step, Group::Descent, Group::WeakMotor];

    pub const TRAIN_REAL: [Group; 4] = [
        Group::Gust,
        Group::Step,
        Group::DescentReal,
        Group::WeakMotor,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Group::Gust => "gust",
            Group::Step => "step",
            Group::Descent => "descent",
            Group::Knock => "knock",
            Group::LowBat => "low_bat",
            Group::WeakMotor => "weak_motor",
            Group::LateRead => "late_read",
            Group::DescentReal => "descent_real",
        }
    }

    pub fn index(self) -> usize {
        self as usize
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Attack {
    Thrust2x,
    Thrust05x,
    SlowMotor,
    DamagedProp,
    NoisyGyro,
    SatLost,
}

impl Attack {
    pub const ALL: [Attack; 6] = [
        Attack::Thrust2x,
        Attack::Thrust05x,
        Attack::SlowMotor,
        Attack::DamagedProp,
        Attack::NoisyGyro,
        Attack::SatLost,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Attack::Thrust2x => "atk_thrust_2x",
            Attack::Thrust05x => "atk_thrust_05x",
            Attack::SlowMotor => "atk_slow_motor",
            Attack::DamagedProp => "atk_damaged_prop",
            Attack::NoisyGyro => "atk_noisy_gyro",
            Attack::SatLost => "atk_sat_lost",
        }
    }

    pub fn index(self) -> usize {
        self as usize
    }
}

/// One step command edge for `Group::Step` metric extraction.
#[derive(Clone, Copy, Debug, Default)]
pub struct StepEdge {
    pub start_us: u64,
    pub end_us: u64,
    /// `0` = roll (rad), `1` = pitch (rad), `2` = yaw (rad/s).
    pub axis: usize,
    pub target: f64,
}

/// Mid-air collision impulse specification for `Group::Knock`.
#[derive(Clone, Copy, Debug)]
pub struct KnockSpec {
    pub at_us: u64,
    pub dv_world: [f64; 3],
    pub domega_body: [f64; 3],
}

/// Periodic IMU hold and optional RPM blackout window for `Group::LateRead` and `Attack::SatLost`.
#[derive(Clone, Copy, Debug)]
pub struct LateReadSpec {
    pub hold_start_us: u64,
    pub hold_every_us: u64,
    pub hold_len_us: u64,
    pub rpm_lost_window: Option<(u64, u64)>,
}

/// Complete specification of one contest flight.
#[derive(Clone, Copy)]
pub struct FlightSpec {
    pub group: Option<Group>,
    pub attack: Option<Attack>,
    pub essai: Essai,
    pub pilote: Pilote,
    pub step_edges: [StepEdge; 4],
    pub descent_window: Option<(u64, u64)>,
    pub knock: Option<KnockSpec>,
    pub late: Option<LateReadSpec>,
    pub battery_limits: Option<BatteryLimits>,
}

fn drone_id(drone: &ParamsDrone) -> u64 {
    match drone.nom {
        "grand-drone" => 1,
        "petit-drone" => 2,
        other => {
            let mut h = 0xcbf2_9ce4_8422_2325u64;
            for b in other.bytes() {
                h = (h ^ u64::from(b)).wrapping_mul(0x1000_0000_01b3);
            }
            if h <= 2 {
                h ^ 0x5a5a_a5a5_5a5a_a5a5
            } else {
                h
            }
        }
    }
}

fn flight_seed(drone: &ParamsDrone, base: u64, tag: u64, idx: u64) -> u64 {
    melanger(base ^ melanger((tag << 32) | idx) ^ melanger(drone_id(drone)))
}

fn battery_limits_for(drone: &ParamsDrone) -> BatteryLimits {
    drone.batterie
}

/// Sample the base randomized environment shared by all flight groups and attacks.
fn base_essai(
    drone: &'static ParamsDrone,
    seed: u64,
    alt_m: f64,
    hz: u32,
) -> (Alea, Essai, Pilote) {
    let mut a = Alea::new(seed);
    let depart = Etat::stationnaire(drone, alt_m, [0.0; 3]);
    let mut essai = Essai::new(drone, depart, FLIGHT_US, seed);

    let mut p = ParamsPhysique::nominal(drone);
    let mass_ratio = a.entre(0.85, 1.18);
    p.masse *= mass_ratio;
    p.inertie = [
        p.inertie[0] * mass_ratio * a.entre(0.85, 1.15),
        p.inertie[1] * mass_ratio * a.entre(0.85, 1.15),
        p.inertie[2] * mass_ratio * a.entre(0.85, 1.15),
    ];
    p.poussee_max_moteur *= a.entre(0.82, 1.25);
    p.facteurs = [
        a.entre(0.93, 1.00),
        a.entre(0.93, 1.00),
        a.entre(0.93, 1.00),
        a.entre(0.93, 1.00),
    ];
    p.tau_moteur *= a.entre(0.6, 1.8);
    p.effects = Effects {
        ground: true,
        wash: true,
        slow_brake: true,
        landing: false,
    };

    let f_max = p.poussee_max_moteur.min(p.poussee_max_chassis);
    let max_rp = 2.0 * p.bras * f_max;
    let max_yaw = 2.0 * p.ratio_couple * f_max;
    p.vent = [a.entre(-3.0, 3.0), a.entre(-3.0, 3.0), 0.0];
    p.couple_parasite = [
        a.entre(-0.04, 0.04) * max_rp,
        a.entre(-0.04, 0.04) * max_rp,
        a.entre(-0.03, 0.03) * max_yaw,
    ];

    let mut c = ConfigCapteurs::nominale(drone);
    c.frequence_vibration_hz *= a.entre(0.75, 1.25);
    c.amplitude_gyro *= a.entre(0.5, 2.2);
    c.amplitude_accel *= a.entre(0.5, 2.2);
    c.part_rotor = a.entre(0.2, 1.0);
    c.bruit_gyro *= a.entre(0.5, 2.5);
    c.bruit_accel *= a.entre(0.5, 2.5);
    c.biais_gyro = [
        a.entre(-0.01, 0.01),
        a.entre(-0.01, 0.01),
        a.entre(-0.01, 0.01),
    ];
    c.biais_accel = [
        a.entre(-0.15, 0.15),
        a.entre(-0.15, 0.15),
        a.entre(-0.15, 0.15),
    ];

    let [r_lo, r_hi] = drone.rotation_stationnaire_hz;
    essai.rotor_hz = a.entre(r_lo, r_hi);

    let retard_2k = a.parmi(4); // 0..=3 ticks at 2 kHz
    let scale = (hz / 2000).max(1) as usize;
    essai.retard = (retard_2k * scale).min(RETARD_MAX);
    essai.imu_hz = if hz >= 8000 {
        [2000u32, 4000, 8000][a.parmi(3)]
    } else {
        [1000u32, 2000][a.parmi(2)]
    }
    .min(hz);

    essai.gusts = Some(Gusts::STRONG.scaled(a.entre(0.5, 1.3)));

    let charge = a.entre(0.45, 1.0);
    let mut power = Power::severe(charge);
    power.curve = a.entre(0.0, 0.6);
    essai.power = Some(power);

    essai.physique = p;
    essai.capteurs = c;

    let mut pilote = Pilote::new(drone, Some(alt_m));
    pilote.gaz_bas_us = ARM_LOW_US;
    trim(&mut pilote, essai.power);

    (a, essai, pilote)
}

impl FlightSpec {
    /// Sample a deterministic flight for `(drone, base, group, idx, hz)`.
    pub fn sample(drone: &'static ParamsDrone, base: u64, group: Group, idx: u64, hz: u32) -> Self {
        let seed = flight_seed(drone, base, group as u64, idx);
        let alt_m = match group {
            Group::Descent => 20.0,
            Group::DescentReal => 30.0,
            Group::Knock => 6.0,
            _ => 3.0,
        };
        let (mut a, mut essai, mut pilote) = base_essai(drone, seed, alt_m, hz);
        let mut step_edges = [StepEdge::default(); 4];
        let mut descent_window = None;
        let mut knock = None;
        let mut late = None;
        let mut battery_limits = None;

        match group {
            Group::Gust => {
                // Zero-stick hover in strong gusts isolates disturbance rejection and motor activity.
            }
            Group::Step => {
                step_edges = [
                    StepEdge {
                        start_us: 700_000,
                        end_us: 1_400_000,
                        axis: 0,
                        target: 0.30,
                    },
                    StepEdge {
                        start_us: 1_500_000,
                        end_us: 2_200_000,
                        axis: 0,
                        target: -0.30,
                    },
                    StepEdge {
                        start_us: 2_300_000,
                        end_us: 3_000_000,
                        axis: 1,
                        target: 0.28,
                    },
                    StepEdge {
                        start_us: 3_100_000,
                        end_us: 3_800_000,
                        axis: 2,
                        target: 1.50,
                    },
                ];
                for (i, edge) in step_edges.iter().enumerate() {
                    let mut axes = [0.0; 3];
                    axes[edge.axis] = edge.target;
                    pilote.manoeuvres[i] = Some(Manoeuvre {
                        debut_us: edge.start_us,
                        fin_us: edge.end_us,
                        axes,
                    });
                }
            }
            Group::Descent => {
                // Altitude target at 8.0 m from 20.0 m commands minimum throttle (0.10) immediately,
                // diving past vz < -1.5 m/s into wash lift loss & slow braking, then catching above ground.
                pilote.altitude = Some(8.0);
                descent_window = Some((500_000, 3_500_000));
            }
            Group::DescentReal => {
                // Realistic fast descent (30 -> 20 m, unchanged Pilote 0.75 cap, bounded mass/thrust/pack)
                // so 100% of flights are survivable by a zero-tilt oracle while hitting full 25% wash loss.
                let mut ra = Alea::new(melanger(seed ^ 0x4452_4541_4c00_0001));
                let mass_ratio = ra.entre(0.85, 1.08);
                essai.physique.masse = drone.masse_totale_kg * mass_ratio;
                essai.physique.inertie = [
                    drone.inertie_kg_m2[0] * mass_ratio * ra.entre(0.85, 1.15),
                    drone.inertie_kg_m2[1] * mass_ratio * ra.entre(0.85, 1.15),
                    drone.inertie_kg_m2[2] * mass_ratio * ra.entre(0.85, 1.15),
                ];
                essai.physique.poussee_max_moteur =
                    drone.poussee_max_moteur_n * ra.entre(0.92, 1.25);
                let mut power = Power::severe(ra.entre(0.75, 1.0));
                power.curve = ra.entre(0.0, 0.20);
                essai.power = Some(power);
                pilote = Pilote::new(drone, Some(20.0));
                pilote.gaz_bas_us = ARM_LOW_US;
                trim(&mut pilote, essai.power);
                descent_window = Some((500_000, 3_500_000));
            }
            Group::Knock => {
                let sign_r = if a.unite() < 0.5 { -1.0 } else { 1.0 };
                let sign_p = if a.unite() < 0.5 { -1.0 } else { 1.0 };
                let sign_y = if a.unite() < 0.5 { -1.0 } else { 1.0 };
                knock = Some(KnockSpec {
                    at_us: 1_000_000,
                    dv_world: [a.entre(-3.5, 3.5), a.entre(-3.5, 3.5), a.entre(-1.5, 1.5)],
                    domega_body: [
                        sign_r * a.entre(4.0, 9.0),
                        sign_p * a.entre(4.0, 9.0),
                        sign_y * a.entre(2.0, 5.0),
                    ],
                });
            }
            Group::LowBat => {
                // Start just above each drone's arm_min_v so the battery monitor allows arming at
                // t = 0 and then sags through Warning and Limited under load during the flight.
                let min_charge =
                    (((f64::from(drone.batterie.arm_min_v) - 6.0) / 6.6 + 0.02) * 100.0).round()
                        / 100.0;
                let min_charge = min_charge.clamp(0.0, 0.84);
                let charge = a.entre(min_charge, 0.85);
                let mut power = Power::weak(charge);
                power.curve = essai.power.map_or(0.5, |p| p.curve);
                essai.power = Some(power);
                battery_limits = Some(battery_limits_for(drone));
                pilote = Pilote::new(drone, Some(alt_m));
                pilote.gaz_bas_us = ARM_LOW_US;
                trim(&mut pilote, essai.power);
            }
            Group::WeakMotor => {
                let m = a.parmi(4);
                essai.physique.facteurs[m] = a.entre(0.55, 0.75);
            }
            Group::LateRead => {
                let hold_len_us = (1500.0 + 500.0 * a.unite()).round() as u64;
                let rpm_start = 1_200_000 + (a.unite() * 1_000_000.0) as u64;
                let rpm_window = (rpm_start, rpm_start + 600_000);
                essai.regime_perdu = Some(rpm_window);
                late = Some(LateReadSpec {
                    hold_start_us: 600_000,
                    hold_every_us: 80_000,
                    hold_len_us,
                    rpm_lost_window: Some(rpm_window),
                });
            }
        }

        Self {
            group: Some(group),
            attack: None,
            essai,
            pilote,
            step_edges,
            descent_window,
            knock,
            late,
            battery_limits,
        }
    }

    /// Sample a deterministic adversarial attack flight for `(drone, base, attack, idx, hz)`.
    pub fn attack(
        drone: &'static ParamsDrone,
        base: u64,
        attack: Attack,
        idx: u64,
        hz: u32,
    ) -> Self {
        let seed = flight_seed(drone, base, 16 + attack as u64, idx);
        let (mut a, mut essai, mut pilote) = base_essai(drone, seed, 3.0, hz);
        let mut late = None;

        match attack {
            Attack::Thrust2x => {
                // Keep nominal pilot trim so the controller faces an unexpected 2x motor gain.
                essai.physique.poussee_max_moteur *= 2.0;
            }
            Attack::Thrust05x => {
                // Keep linear power and lighter mass so T/W >= 1.68 under Pilote's 0.75 throttle cap.
                essai.power = None;
                essai.physique.masse = 0.85 * drone.masse_totale_kg;
                essai.physique.poussee_max_moteur = 0.5 * drone.poussee_max_moteur_n;
                pilote = Pilote::new(drone, Some(3.0));
                pilote.gaz_bas_us = ARM_LOW_US;
                trim(&mut pilote, None);
            }
            Attack::SlowMotor => {
                essai.physique.tau_moteur *= 2.5;
            }
            Attack::DamagedProp => {
                let m = a.parmi(4);
                essai.physique.facteurs[m] = 0.50;
                essai.capteurs.amplitude_gyro *= 2.5;
                essai.capteurs.amplitude_accel *= 2.5;
            }
            Attack::NoisyGyro => {
                essai.capteurs.bruit_gyro *= 8.0;
            }
            Attack::SatLost => {
                // Aggressive alternating stick commands to drive saturation alongside IMU holds
                // and a sustained 1.5 s RPM blackout.
                pilote.manoeuvres = [
                    Some(Manoeuvre {
                        debut_us: 600_000,
                        fin_us: 1_400_000,
                        axes: [0.65, -0.45, 3.5],
                    }),
                    Some(Manoeuvre {
                        debut_us: 1_400_000,
                        fin_us: 2_200_000,
                        axes: [-0.65, 0.55, -3.5],
                    }),
                    Some(Manoeuvre {
                        debut_us: 2_200_000,
                        fin_us: 3_000_000,
                        axes: [0.55, 0.65, 4.0],
                    }),
                    Some(Manoeuvre {
                        debut_us: 3_000_000,
                        fin_us: 3_800_000,
                        axes: [-0.55, -0.55, -3.0],
                    }),
                ];
                let rpm_window = (1_200_000, 2_700_000);
                essai.regime_perdu = Some(rpm_window);
                late = Some(LateReadSpec {
                    hold_start_us: 600_000,
                    hold_every_us: 40_000,
                    hold_len_us: 1_800,
                    rpm_lost_window: Some(rpm_window),
                });
            }
        }

        Self {
            group: None,
            attack: Some(attack),
            essai,
            pilote,
            step_edges: [StepEdge::default(); 4],
            descent_window: None,
            knock: None,
            late,
            battery_limits: None,
        }
    }

    /// Build a complete split of flights for one drone across the requested groups.
    pub fn fleet(
        drone: &'static ParamsDrone,
        base: u64,
        groups: &[Group],
        per_group: u64,
        hz: u32,
    ) -> Vec<Self> {
        let mut out = Vec::with_capacity(groups.len() * per_group as usize);
        for &g in groups {
            for i in 0..per_group {
                out.push(Self::sample(drone, base, g, i, hz));
            }
        }
        out
    }

    /// Build an attack fleet for one drone across all 6 adversarial attacks.
    pub fn attack_fleet(
        drone: &'static ParamsDrone,
        base: u64,
        per_attack: u64,
        hz: u32,
    ) -> Vec<Self> {
        let mut out = Vec::with_capacity(Attack::ALL.len() * per_attack as usize);
        for atk in Attack::ALL {
            for i in 0..per_attack {
                out.push(Self::attack(drone, base, atk, i, hz));
            }
        }
        out
    }
}
