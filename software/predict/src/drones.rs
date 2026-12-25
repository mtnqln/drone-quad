//! Disjoint randomized Crossfire-class (petit-drone) fleets and scenarios.
//!
//! Train, tune, old-final (now tune-only), new final V2, strong-delay, 2 kHz, and safety
//! use disjoint seed bases so both seeds AND drones differ across splits.

use crate::model::{PhysicsParams, HORIZON_TICKS, RETARD_NOM};
use simu::{
    alea::{melanger, Alea},
    boucle::Essai,
    capteurs::ConfigCapteurs,
    effects::{Effects, Gusts},
    modele::{Etat, ParamsPhysique},
    params_generes::PETIT_DRONE,
    pilote::{Manoeuvre, Pilote},
    V3,
};

pub const TRAIN_SEED_BASE: u64 = 0x1000_0000;
pub const TUNE_SEED_BASE: u64 = 0x2000_0000;
/// Round 1 final set — already seen, so in Round 2 it may serve for tuning ONLY.
pub const OLD_FINAL_SEED_BASE: u64 = 0x3000_0000;
pub const SAFETY_SEED_BASE: u64 = 0x4000_0000;
/// Brand-new Round 2 final held-out set (1 kHz nominal), used ONCE.
pub const FINAL_SEED_BASE_V2: u64 = 0x5000_0000;
/// Brand-new Round 2 held-out set for strong delay (tau = 45 ms, retard = 4 ms), used ONCE.
pub const STRONG_DELAY_FINAL_SEED_BASE: u64 = 0x6000_0000;
/// Brand-new Round 2 held-out set for 2 kHz check, used ONCE.
pub const HZ2K_FINAL_SEED_BASE: u64 = 0x7000_0000;
/// Disjoint train/tune bases for auxiliary checks (strong delay and 2 kHz).
pub const STRONG_DELAY_TUNE_SEED_BASE: u64 = 0x2100_0000;
pub const HZ2K_TRAIN_SEED_BASE: u64 = 0x1200_0000;
pub const HZ2K_TUNE_SEED_BASE: u64 = 0x2200_0000;

pub const FLIGHT_US: u64 = 6_000_000; // 6 s per flight

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimConfig {
    pub loop_hz: u32,
    pub force_tau_s: Option<f64>,
    pub force_retard_ms: Option<usize>,
}

impl SimConfig {
    pub const HZ1K: Self = Self {
        loop_hz: 1_000,
        force_tau_s: None,
        force_retard_ms: None,
    };
    pub const STRONG_DELAY_1K: Self = Self {
        loop_hz: 1_000,
        force_tau_s: Some(0.045),
        force_retard_ms: Some(4),
    };
    pub const HZ2K: Self = Self {
        loop_hz: 2_000,
        force_tau_s: None,
        force_retard_ms: None,
    };

    pub fn dt_s(self) -> f64 {
        1.0 / self.loop_hz as f64
    }

    pub fn ticks_per_ms(self) -> usize {
        (self.loop_hz / 1_000).max(1) as usize
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scenario {
    Tracking,
    Gust,
    Damaged,
}

#[derive(Clone, Copy, Debug)]
pub struct DroneConfig {
    pub seed: u64,
    pub scenario: Scenario,
    pub mass_kg: f64,
    pub inertia: V3,
    pub thrust_per_motor_g: f64,
    pub tau_s: f64,
    pub vib_amp_scale: f64,
    pub vib_freq_hz: f64,
    pub noise_scale: f64,
    pub gyro_bias: V3,
    pub wind_const: V3,
    pub gust_scale: f64,
    pub damaged_motor: Option<usize>,
    pub damaged_factor: f64,
    pub parasitic_torque: V3,
    pub retard: usize,
    pub slow_brake: bool,
}

impl DroneConfig {
    /// Sample a fresh randomized drone + flight environment from a unique seed.
    pub fn sample(seed_base: u64, idx: u64, scenario: Scenario, sim: SimConfig) -> Self {
        let seed = melanger(seed_base ^ idx.wrapping_mul(0x9e37_79b9_7f4a_7c15));
        let mut rng = Alea::new(seed ^ 0xd1b5_4a32_d192_ed03);

        // Mass from 0.48 to 0.78 kg (nominal petit-drone is 0.526 kg; up to ~250 g payload).
        let mass_kg = rng.entre(0.48, 0.78);
        let mass_ratio = mass_kg / PETIT_DRONE.masse_totale_kg;
        let inertia = [
            PETIT_DRONE.inertie_kg_m2[0] * mass_ratio * rng.entre(0.85, 1.15),
            PETIT_DRONE.inertie_kg_m2[1] * mass_ratio * rng.entre(0.85, 1.15),
            PETIT_DRONE.inertie_kg_m2[2] * mass_ratio * rng.entre(0.85, 1.15),
        ];

        // Exact prompt ranges: thrust 300..500 g, motor lag 25..45 ms.
        let thrust_per_motor_g = rng.entre(300.0, 500.0);
        let sampled_tau = rng.entre(0.025, 0.045);
        let tau_s = sim.force_tau_s.unwrap_or(sampled_tau);

        let mut vib_amp_scale = rng.entre(0.5, 2.2);
        let vib_freq_hz = rng.entre(35.0, 85.0);
        let noise_scale = rng.entre(0.6, 2.0);
        let gyro_bias = [
            rng.entre(-0.015, 0.015),
            rng.entre(-0.015, 0.015),
            rng.entre(-0.015, 0.015),
        ];

        let wind_angle = rng.entre(-std::f64::consts::PI, std::f64::consts::PI);
        let wind_speed = match scenario {
            Scenario::Tracking => rng.entre(0.0, 1.0),
            Scenario::Gust => rng.entre(0.5, 2.0),
            Scenario::Damaged => rng.entre(0.0, 1.5),
        };
        let wind_const = [
            wind_speed * wind_angle.cos(),
            wind_speed * wind_angle.sin(),
            0.0,
        ];

        let gust_scale = match scenario {
            Scenario::Tracking => rng.entre(0.2, 0.6),
            Scenario::Gust => rng.entre(0.8, 1.3),
            Scenario::Damaged => rng.entre(0.4, 1.0),
        };

        let force_damage = scenario == Scenario::Damaged || rng.unite() < 0.25;
        let (damaged_motor, damaged_factor, parasitic_torque) = if force_damage {
            let m = rng.parmi(4);
            let f = rng.entre(0.72, 0.90);
            vib_amp_scale *= rng.entre(1.2, 1.7);
            let pt = [
                rng.entre(-0.008, 0.008),
                rng.entre(-0.008, 0.008),
                rng.entre(-0.004, 0.004),
            ];
            (Some(m), f, pt)
        } else {
            (None, 1.0, [0.0; 3])
        };

        // Pure loop + sensor + ESC delay: 2 to 4 ms scaled to loop ticks.
        let retard_ms = sim.force_retard_ms.unwrap_or_else(|| 2 + rng.parmi(3));
        let retard = retard_ms * sim.ticks_per_ms();
        let slow_brake = rng.unite() < 0.5;

        Self {
            seed,
            scenario,
            mass_kg,
            inertia,
            thrust_per_motor_g,
            tau_s,
            vib_amp_scale,
            vib_freq_hz,
            noise_scale,
            gyro_bias,
            wind_const,
            gust_scale,
            damaged_motor,
            damaged_factor,
            parasitic_torque,
            retard,
            slow_brake,
        }
    }

    pub fn build_trial(&self, sim: SimConfig) -> (Essai, Pilote) {
        let mut phys = ParamsPhysique::nominal(&PETIT_DRONE);
        phys.masse = self.mass_kg;
        phys.inertie = self.inertia;
        phys.poussee_max_moteur = self.thrust_per_motor_g * 0.001 * 9.81;
        phys.tau_moteur = self.tau_s;
        phys.vent = self.wind_const;
        phys.couple_parasite = self.parasitic_torque;
        phys.effects = Effects {
            ground: true,
            wash: true,
            slow_brake: self.slow_brake,
            landing: false,
        };
        if let Some(m) = self.damaged_motor {
            phys.facteurs[m] = self.damaged_factor;
        }

        let mut cap = ConfigCapteurs::nominale(&PETIT_DRONE);
        cap.frequence_vibration_hz = self.vib_freq_hz;
        cap.amplitude_gyro *= self.vib_amp_scale;
        cap.amplitude_accel *= self.vib_amp_scale;
        cap.bruit_gyro *= self.noise_scale;
        cap.bruit_accel *= self.noise_scale;
        cap.biais_gyro = self.gyro_bias;

        let hover_thrust = self.mass_kg * 9.81 / 4.0;
        let max_t = phys.poussee_max_moteur.min(phys.poussee_max_chassis);
        let hover_cmd = (hover_thrust / max_t).clamp(0.1, 0.9);
        let start = Etat {
            position: [0.0, 0.0, 3.0],
            vitesse: [0.0; 3],
            q: [1.0, 0.0, 0.0, 0.0],
            omega: [0.0; 3],
            poussees: [hover_thrust; 4],
            au_sol: false,
        };

        let mut essai = Essai::new(&PETIT_DRONE, start, FLIGHT_US, self.seed);
        essai.physique = phys;
        essai.capteurs = cap;
        essai.imu_hz = sim.loop_hz;
        essai.retard = self.retard;
        essai.gusts = Some(Gusts::STRONG.scaled(self.gust_scale));

        let mut pilot = Pilote::new(&PETIT_DRONE, Some(3.0));
        pilot.equilibre = hover_cmd;
        match self.scenario {
            Scenario::Tracking => {
                let mut rng = Alea::new(self.seed ^ 0x51a7_c0de);
                let mut s = |a: f64| rng.entre(-a, a);
                pilot.manoeuvres = [
                    Some(Manoeuvre {
                        debut_us: 800_000,
                        fin_us: 1_800_000,
                        axes: [s(0.35), s(0.25), s(1.2)],
                    }),
                    Some(Manoeuvre {
                        debut_us: 2_000_000,
                        fin_us: 3_000_000,
                        axes: [s(0.35), s(0.35), s(1.5)],
                    }),
                    Some(Manoeuvre {
                        debut_us: 3_200_000,
                        fin_us: 4_400_000,
                        axes: [s(0.35), s(0.35), s(1.2)],
                    }),
                    Some(Manoeuvre {
                        debut_us: 4_600_000,
                        fin_us: 5_500_000,
                        axes: [s(0.25), s(0.35), s(1.0)],
                    }),
                ];
            }
            Scenario::Gust => {
                pilot.manoeuvres = [
                    Some(Manoeuvre {
                        debut_us: 4_000_000,
                        fin_us: 4_800_000,
                        axes: [0.20, -0.20, 0.5],
                    }),
                    None,
                    None,
                    None,
                ];
            }
            Scenario::Damaged => {
                pilot.manoeuvres = [
                    Some(Manoeuvre {
                        debut_us: 1_000_000,
                        fin_us: 2_400_000,
                        axes: [0.25, -0.20, 0.8],
                    }),
                    Some(Manoeuvre {
                        debut_us: 3_000_000,
                        fin_us: 4_600_000,
                        axes: [-0.25, 0.25, -0.8],
                    }),
                    None,
                    None,
                ];
            }
        }
        (essai, pilot)
    }
}

/// Analytical physics model B for midpoint drone parameters (NOT fitted to data):
/// mass = 0.63 kg, thrust = 400 g/motor, tau = 35 ms, retard = 3 ms, horizon = 5 ms.
pub fn analytical_physics_params(loop_hz: u32) -> (PhysicsParams, PhysicsParams) {
    let dt = 1.0 / loop_hz as f64;
    let tpm = (loop_hz / 1_000).max(1) as usize;
    let mass_mid = 0.63;
    let ratio = mass_mid / PETIT_DRONE.masse_totale_kg;
    let f_max = 0.400 * 9.81;
    let tau = 0.035;
    let damp = PETIT_DRONE.amortissement_angulaire;
    let alpha_q15 = ((dt / tau) * 32_768.0).round() as i16;
    let horizon_ticks = HORIZON_TICKS * tpm;

    let build = |b: f64, d: f64| -> PhysicsParams {
        let sub = 100usize;
        let h = dt / sub as f64;
        let step_resp = |w0: f64, q0: f64, u0: f64| -> f64 {
            let (mut w, mut q) = (w0, q0);
            for _ in 0..(horizon_ticks * sub) {
                let dw = b * q - d * w;
                let dq = (u0 - q) / tau;
                w += h * dw;
                q += h * dq;
            }
            w - w0
        };
        let c_u = step_resp(0.0, 0.0, 1.0);
        let c_q = step_resp(0.0, 1.0, 0.0);
        let c_w = -step_resp(1.0, 0.0, 0.0);
        let to_q12 = |v: f64| (v * 4096.0).round().clamp(-32_000.0, 32_000.0) as i16;
        PhysicsParams {
            c_u_q12: to_q12(c_u),
            c_q_q12: to_q12(c_q),
            c_w_q12: to_q12(c_w),
            alpha_q15,
            retard: (RETARD_NOM * tpm) as u8,
        }
    };

    let i_rp = PETIT_DRONE.inertie_kg_m2[0] * ratio;
    let b_rp = 4.0 * PETIT_DRONE.bras_levier_xy_m * f_max / i_rp;
    let d_rp = damp / i_rp;

    let i_yaw = PETIT_DRONE.inertie_kg_m2[2] * ratio;
    let b_yaw = 4.0 * PETIT_DRONE.ratio_couple_poussee_m * f_max / i_yaw;
    let d_yaw = damp / i_yaw;

    (build(b_rp, d_rp), build(b_yaw, d_yaw))
}
