//! Looping real-time demo fed by the Rust flight simulator (`simu`, `controle`, `drivers`).
use crate::state::{ArmingState, FlightMode, RadioLink, Source, State, Sticks};
use controle::{
    guard::{Mode as KernelMode, Request},
    Mesures, Profil, Vol,
};
use drivers::arming::{accel_level, angles_level, Gate, State as GateState};
use simu::{
    alea::Alea,
    capteurs::{Capteurs, ConfigCapteurs},
    controleur::bande_regime,
    effects::{Battery, Power},
    modele::{Dynamique, Etat, ParamsPhysique},
    params::ParamsDrone,
};
use std::{f64::consts::TAU, time::Instant};

pub const STEP_HZ: u32 = 400;
pub const UI_HZ: u32 = 20;
const STEPS_PER_FRAME: u32 = STEP_HZ / UI_HZ;
const STEP_US: u64 = 1_000_000 / STEP_HZ as u64;
const RADIO_PERIOD_US: u64 = 20_000;
const LOOP_DURATION_US: u64 = 26_000_000;
const LOOP_FRAMES: usize = (LOOP_DURATION_US / (STEP_US * STEPS_PER_FRAME as u64)) as usize;

/// Max stick command limits of `controle::guard` (rad, rad, rad/s) for normalized display.
const MAX_TILT_RAD: f32 = 0.65;
const MAX_YAW_RAD_S: f32 = 4.5;

struct FlightRig {
    dynamique: Dynamique,
    capteurs: Capteurs,
    alea: Alea,
    battery: Battery,
    gate: Gate,
    kernel: Vol<STEP_HZ>,
    rotor: f64,
    t_us: u64,
    last_radio_us: u64,
    last_angles: Option<[f32; 3]>,
    lost_imu: u32,
    lost_radio: u32,
    loop_max_us: u32,
    full_thrust: f64,
    poids: f64,
    rotor_hz: f64,
}

impl FlightRig {
    fn new(drone: &'static ParamsDrone) -> Self {
        let dt = 1.0 / f64::from(STEP_HZ);
        let physique = ParamsPhysique::nominal(drone);
        let dynamique =
            Dynamique::new(physique, Etat::default(), dt).expect("nominal physics must be valid");
        let mut alea = Alea::new(42);
        let phases = Capteurs::phases(&mut alea);
        let capteurs = Capteurs::new(drone, ConfigCapteurs::nominale(drone), phases);
        let battery = Battery::new(Power::severe(0.85)).expect("demo battery power must be valid");
        let fraction = if drone.nom == "grand-drone" {
            0.746
        } else {
            0.744
        };
        let kernel = Vol::<STEP_HZ>::initialiser(Profil {
            gaz_descente: (drone.commande_equilibre() * fraction) as f32,
            angles: [0.0; 3],
            drag: (drone.trainee_lineaire_n_s_m / drone.masse_totale_kg) as f32,
            frequence: drone.filtre_coupe_bande_hz as f32,
            bande: bande_regime(drone, STEP_HZ),
        })
        .expect("demo flight profile must be valid")
        .with_soft_descent();

        let full_thrust = 4.0
            * physique
                .poussee_max_moteur
                .min(physique.poussee_max_chassis);
        let [ra, rb] = drone.rotation_stationnaire_hz;

        Self {
            dynamique,
            capteurs,
            alea,
            battery,
            gate: Gate::default(),
            kernel,
            rotor: 0.0,
            t_us: 0,
            last_radio_us: 0,
            last_angles: None,
            lost_imu: 0,
            lost_radio: 0,
            loop_max_us: 0,
            full_thrust,
            poids: drone.poids_n(),
            rotor_hz: 0.5 * (ra + rb),
        }
    }
}

struct PilotPlan {
    event: &'static str,
    radio_ok: bool,
    imu_fault: bool,
    arm_switch: bool,
    throttle: f32,
    axes: [f32; 3],
}

fn plan_at(t_us: u64, drone: &'static ParamsDrone, etat: &Etat) -> PilotPlan {
    let hover = |target_z: f64| -> f32 {
        let corr = 0.25 * (target_z - etat.position[2]) - 0.15 * etat.vitesse[2];
        (drone.commande_equilibre() + corr).clamp(0.10, 0.75) as f32
    };

    match t_us {
        // 0.0s .. 1.2s: startup radio stabilization (Gate waits 1 s steady radio)
        0..1_200_000 => PilotPlan {
            event: "Startup — waiting for steady radio link",
            radio_ok: true,
            imu_fault: false,
            arm_switch: false,
            throttle: 0.02,
            axes: [0.0; 3],
        },
        // 1.2s .. 3.5s: pilot tries to arm with high throttle -> refused by Gate!
        1_200_000..3_500_000 => PilotPlan {
            event: "Refused arming — throttle stick is too high",
            radio_ok: true,
            imu_fault: false,
            arm_switch: t_us >= 1_500_000,
            throttle: 0.42,
            axes: [0.0; 3],
        },
        // 3.5s .. 5.0s: pilot lowers throttle & disarms -> Ready to fly
        3_500_000..5_000_000 => PilotPlan {
            event: "Ready to fly — all checks passed",
            radio_ok: true,
            imu_fault: false,
            arm_switch: false,
            throttle: 0.02,
            axes: [0.0; 3],
        },
        // 5.0s .. 5.3s: arm on ground with low throttle
        5_000_000..5_300_000 => PilotPlan {
            event: "Arming motors on the ground",
            radio_ok: true,
            imu_fault: false,
            arm_switch: true,
            throttle: 0.02,
            axes: [0.0; 3],
        },
        // 5.3s .. 9.5s: take-off and hover at 2.0 m
        5_300_000..9_500_000 => PilotPlan {
            event: "Take-off and steady hover",
            radio_ok: true,
            imu_fault: false,
            arm_switch: true,
            throttle: hover(2.0),
            axes: [0.0; 3],
        },
        // 9.5s .. 11.5s: right banking turn
        9_500_000..11_500_000 => PilotPlan {
            event: "Banking right turn",
            radio_ok: true,
            imu_fault: false,
            arm_switch: true,
            throttle: hover(2.2),
            axes: [0.28, 0.14, -0.90],
        },
        // 11.5s .. 13.5s: left banking turn
        11_500_000..13_500_000 => PilotPlan {
            event: "Banking left turn",
            radio_ok: true,
            imu_fault: false,
            arm_switch: true,
            throttle: hover(2.2),
            axes: [-0.26, 0.12, 0.90],
        },
        // 13.5s .. 15.0s: level back out
        13_500_000..15_000_000 => PilotPlan {
            event: "Level flight",
            radio_ok: true,
            imu_fault: false,
            arm_switch: true,
            throttle: hover(2.5),
            axes: [0.0; 3],
        },
        // 15.0s .. 17.2s: radio link lost -> kernel enters soft descent
        15_000_000..17_200_000 => PilotPlan {
            event: "Radio loss — failsafe soft descent",
            radio_ok: false,
            imu_fault: false,
            arm_switch: true,
            throttle: hover(2.5),
            axes: [0.0; 3],
        },
        // 17.2s .. 19.2s: radio link returns -> pilot back in control
        17_200_000..19_200_000 => PilotPlan {
            event: "Radio recovered — pilot back in control",
            radio_ok: true,
            imu_fault: false,
            arm_switch: true,
            throttle: hover(2.2),
            axes: [0.0; 3],
        },
        // 19.2s .. 23.0s: sensor fault (IMU invalid) -> immediate stop & cut
        19_200_000..23_000_000 => PilotPlan {
            event: "Sensor fault — flight controller cut motors",
            radio_ok: true,
            imu_fault: true,
            arm_switch: true,
            throttle: hover(2.2),
            axes: [0.0; 3],
        },
        // 23.0s .. 26.0s: sensor recovered, resting on ground blocked until disarm
        _ => PilotPlan {
            event: "Stopped after fault — waiting for disarm",
            radio_ok: true,
            imu_fault: false,
            arm_switch: true,
            throttle: 0.02,
            axes: [0.0; 3],
        },
    }
}

/// Real-time looping demo backed by `simu`, `controle::Vol`, and `drivers::arming::Gate`.
pub struct DemoSource {
    drone: &'static ParamsDrone,
    rig: FlightRig,
    seq: u64,
    frame_in_loop: usize,
}

impl DemoSource {
    pub fn new(drone: &'static ParamsDrone) -> Self {
        Self {
            drone,
            rig: FlightRig::new(drone),
            seq: 0,
            frame_in_loop: 0,
        }
    }

    pub fn loop_frames(&self) -> usize {
        LOOP_FRAMES
    }

    fn map_arming(s: GateState) -> ArmingState {
        match s {
            GateState::Disarmed => ArmingState::Disarmed,
            GateState::Armed => ArmingState::Armed,
            GateState::Blocked(_) => ArmingState::Blocked,
        }
    }

    fn map_mode(m: KernelMode) -> FlightMode {
        match m {
            KernelMode::Idle => FlightMode::Idle,
            KernelMode::Pilot => FlightMode::Pilot,
            KernelMode::Descent => FlightMode::Descent,
            KernelMode::Cut => FlightMode::Cut,
            KernelMode::Stop => FlightMode::Stop,
        }
    }
}

impl Source for DemoSource {
    fn next(&mut self) -> State {
        if self.frame_in_loop >= LOOP_FRAMES {
            self.rig = FlightRig::new(self.drone);
            self.frame_in_loop = 0;
        }
        self.frame_in_loop += 1;
        self.seq += 1;

        let dt = 1.0 / f64::from(STEP_HZ);
        let mut last_plan = plan_at(self.rig.t_us, self.drone, self.rig.dynamique.etat());
        let mut last_out = None;
        let mut last_motors = [0.0f32; 4];
        let mut last_gyro = [0.0f32; 3];
        let mut last_accel = [0.0f32; 3];
        let mut last_imu_ok = true;
        let mut last_reasons = drivers::arming::ReasonSet::EMPTY;
        let mut last_loop_us = 0u32;

        for _ in 0..STEPS_PER_FRAME {
            let t_us = self.rig.t_us;
            let avant = *self.rig.dynamique.etat();
            let plan = plan_at(t_us, self.drone, &avant);

            let radio_tick = t_us.is_multiple_of(RADIO_PERIOD_US);
            if radio_tick {
                if plan.radio_ok {
                    self.rig.last_radio_us = t_us;
                } else {
                    self.rig.lost_radio = self.rig.lost_radio.saturating_add(1);
                }
            }

            let radio_req = plan.radio_ok.then(|| Request {
                age_us: (t_us.saturating_sub(self.rig.last_radio_us)) as i64,
                enabled: plan.arm_switch,
                axes: plan.axes,
                throttle: plan.throttle,
            });

            let thrust_sum: f64 = avant.poussees.iter().sum();
            let tours_hz = self.rig.rotor_hz * (thrust_sum.max(0.0) / self.rig.poids).sqrt();
            self.rig.rotor = (self.rig.rotor + TAU * tours_hz * dt) % TAU;

            let imu_sample = self.rig.capteurs.mesurer(
                t_us as f64 * 1e-6,
                &avant,
                self.rig.dynamique.force(),
                self.rig.rotor,
                &self.rig.alea.bruit(),
            );
            let imu_ok = imu_sample.valide && !plan.imu_fault;
            if !imu_ok {
                self.rig.lost_imu = self.rig.lost_imu.saturating_add(1);
            }
            let gyro = if imu_ok {
                imu_sample.gyro.map(|v| v as f32)
            } else {
                [f32::NAN; 3]
            };
            let accel = if imu_ok {
                imu_sample.accel.map(|v| v as f32)
            } else {
                [f32::NAN; 3]
            };

            let tilt_ok =
                imu_ok && accel_level(accel) && self.rig.last_angles.is_none_or(angles_level);

            let tick_start = Instant::now();
            let gated_req = self
                .rig
                .gate
                .update(t_us, radio_req, imu_ok, tilt_ok, false);
            let kernel_out = self.rig.kernel.pas_battery(
                Mesures {
                    temps_us: t_us,
                    imu_us: t_us,
                    gyro,
                    accel,
                    rpm: Some((t_us, (tours_hz * 60.0) as f32)),
                    aide_demandee: false,
                },
                gated_req,
                None,
                Some(self.rig.battery.voltage_v() as f32),
            );
            let motors = self
                .rig
                .gate
                .motors(kernel_out.mode, kernel_out.moteurs)
                .unwrap_or([0.0; 4]);
            let elapsed_us = tick_start.elapsed().as_micros().min(u128::from(u32::MAX)) as u32;
            self.rig.loop_max_us = self.rig.loop_max_us.max(elapsed_us);
            self.rig.last_angles = Some(kernel_out.angles);

            let load = thrust_sum / self.rig.full_thrust;
            let effective = self.rig.battery.step(motors.map(f64::from), load, dt);
            let _ = self.rig.dynamique.pas(effective);

            last_reasons = self
                .rig
                .gate
                .reasons(t_us, radio_req, imu_ok, tilt_ok, false);
            last_plan = plan;
            last_out = Some(kernel_out);
            last_motors = motors;
            last_gyro = gyro;
            last_accel = accel;
            last_imu_ok = imu_ok;
            last_loop_us = elapsed_us;
            self.rig.t_us += STEP_US;
        }

        let out = last_out.expect("STEPS_PER_FRAME > 0");
        let age_ms = (self
            .rig
            .t_us
            .saturating_sub(STEP_US)
            .saturating_sub(self.rig.last_radio_us)) as f32
            * 1e-3;

        State {
            source_name: format!("Simulated flight ({})", self.drone.nom),
            is_demo: true,
            no_motors: false,
            demo_event: Some(last_plan.event),
            seq: self.seq,
            time_us: Some(self.rig.t_us.saturating_sub(STEP_US)),
            arming: Some(Self::map_arming(self.rig.gate.state())),
            mode: Some(Self::map_mode(out.mode)),
            arming_reasons: Some(last_reasons),
            attitude_rad: last_imu_ok.then(|| out.angles.map(Some)),
            attitude_note: None,
            stale: None,
            source_alarms: Vec::new(),
            extra_details: Vec::new(),
            sticks: last_plan.radio_ok.then(|| Sticks {
                roll: Some((last_plan.axes[0] / MAX_TILT_RAD).clamp(-1.0, 1.0)),
                pitch: Some((last_plan.axes[1] / MAX_TILT_RAD).clamp(-1.0, 1.0)),
                // The kernel counts left as positive.
                yaw: Some((-last_plan.axes[2] / MAX_YAW_RAD_S).clamp(-1.0, 1.0)),
                throttle: Some(last_plan.throttle.clamp(0.0, 1.0)),
                arm_switch: Some(last_plan.arm_switch),
                assist_switch: Some(false),
            }),
            radio: Some(RadioLink {
                ok: Some(last_plan.radio_ok),
                rssi_pct: Some(if last_plan.radio_ok { 96.0 } else { 0.0 }),
                age_ms: Some(age_ms),
            }),
            motors: last_motors.map(Some),
            imu_ok: Some(last_imu_ok),
            gyro_rad_s: last_imu_ok.then_some(last_gyro),
            accel_m_s2: last_imu_ok.then_some(last_accel),
            battery_v: Some(self.rig.battery.voltage_v() as f32),
            // A bare IMU-only flight controller does not measure altitude: leave unknown.
            altitude_m: None,
            loop_us: Some(last_loop_us),
            loop_max_us: Some(self.rig.loop_max_us),
            loop_target_us: Some(STEP_US as u32),
            lost_imu: Some(self.rig.lost_imu),
            lost_radio: Some(self.rig.lost_radio),
        }
    }
}
