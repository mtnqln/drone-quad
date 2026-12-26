//! 6-DOF rigid-body simulator with physical ground/wall contact, wiring/propeller/board faults,
//! blocked/upside-down ground states, crashes, hard landings and fast manoeuvres.
//!
//! Shares parameters, sensors, gusts and battery models with `simu::boucle` without altering
//! historical `modele.rs` traces. All contact stiffnesses and fault efficiencies are simulation
//! assumptions, never measured on a real drone.
use crate::{
    alea::Alea,
    capteurs::{Capteurs, ConfigCapteurs, Radio},
    controleur::{Consigne, Controleur, Mesures, Mode, Noyau, Sortie},
    effects::{Battery, Gusts, Power, Wind},
    modele::{quaternion, Erreur, Etat, ParamsPhysique},
    params::ParamsDrone,
    params_generes::{GRAVITE_M_S2 as G, SIGNES_LACET, SIGNES_ROULIS, SIGNES_TANGAGE},
    pilote::Pilote,
    V3, V4,
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Hardware / mounting / physical fault injected into the plant or IMU.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PlantFault {
    None,
    /// Two ESC/motor wires swapped (`a` and `b` in 0..4).
    SwappedMotors(usize, usize),
    /// Command index for each physical motor, a permutation of 0..4.
    MotorOrder([usize; 4]),
    /// Same thrust and yaw model as ReversedMotor, for any subset.
    ReversedMotors([bool; 4]),
    /// Board rolled by pi on an upright vehicle.
    BoardInverted,
    /// Sign error on one gyro axis only.
    GyroInverted(usize),
    /// One wrong-handed or upside-down propeller: pushes down (`-0.5` thrust), normal yaw drag.
    WrongProp(usize),
    /// One motor spinning backwards with normal prop: pushes down (`-0.5` thrust), inverted yaw.
    ReversedMotor(usize),
    /// One propeller missing or jammed (`0` thrust and `0` yaw torque).
    MissingProp(usize),
    /// All four motors/props reversed in yaw (props-in vs props-out): thrust still up, yaw inverted.
    AllYawReversed,
    /// Board rotated around Z (yaw) relative to frame: `+90`, `-90`, or `180` degrees.
    BoardYawDeg(i16),
    /// Drone starts upside down (`roll = pi`) on the ground; board may be unaware (`unaware = true`).
    UpsideDown {
        unaware: bool,
    },
    /// Drone blocked on the ground: one arm snagged (`arm = Some(i)`) or pinned flat (`arm = None`).
    BlockedGround {
        arm: Option<usize>,
    },
    /// Mid-flight loss of one motor/prop at `at_us`.
    MidAirPropLoss {
        motor: usize,
        at_us: u64,
    },
    /// Rigid vertical wall at `x = wall_x` (m); drone flies into it.
    WallAt {
        x_m: f64,
    },
    /// Sudden mid-flight collision impulse (branch/obstacle strike) at `at_us`:
    /// body-frame velocity change `dv` (m/s) and angular velocity change `domega` (rad/s)
    /// applied over `duration_us` (producing realistic impact acceleration and tumble).
    Impact {
        at_us: u64,
        duration_us: u64,
        dv_world: V3,
        domega_body: V3,
    },
}

/// Optional scripted pilot override for takeoff, hard landing, crash, or fast manoeuvres.
#[derive(Clone, Copy, Debug)]
pub enum StickProgram {
    /// Use the standard `Pilote` (altitude hold + manoeuvres).
    Standard,
    /// Slow linear throttle ramp from 0.02 to `peak` over `ramp_us`, then hold `peak`.
    SlowTakeoff { ramp_us: u64, peak: f64 },
    /// Start armed, hold idle `idle_us`, then climb with `Pilote`, then cut/switch off at `disarm_us`
    /// and re-arm at `rearm_us` to verify switch-off-then-on recovery.
    RestartCycle { disarm_us: u64, rearm_us: u64 },
    /// Hard upright landing from flight: descend quickly (`throttle = low`), touch ground,
    /// then recover or hover again.
    HardLanding {
        drop_us: u64,
        low_throttle: f64,
        catch_z: f64,
        touch_and_go: bool,
    },
    /// Aggressive stick reversals, full yaw spins, and throttle punches.
    FastManoeuvres { seed: u64 },
    /// Fly forward aggressively into a wall at `x_m`.
    FlyIntoWall { pitch_rad: f64 },
    /// Dive tilted into the ground at high speed (ground crash).
    GroundCrash { dive_us: u64, roll_rad: f64 },
}

/// Configuration for one fault / crash / stress flight.
#[derive(Clone, Copy)]
pub struct FaultTrial {
    pub drone: &'static ParamsDrone,
    pub physique: ParamsPhysique,
    pub capteurs: ConfigCapteurs,
    /// Clip each accelerometer axis at the approximate 16 g sensor rail.
    pub clip_accel: bool,
    pub start: Etat,
    pub seed: u64,
    pub duration_us: u64,
    pub fault: PlantFault,
    pub program: StickProgram,
    pub gusts: Option<Gusts>,
    pub power: Option<Power>,
    /// Initial angles passed to the kernel (defaults to true `start.angles()` unless overridden).
    pub kernel_angles: Option<V3>,
}

impl FaultTrial {
    pub fn takeoff(drone: &'static ParamsDrone, fault: PlantFault, seed: u64) -> Self {
        let mut start = Etat::default();
        let mut kernel_angles = None;
        if let PlantFault::UpsideDown { unaware } = fault {
            start.q = quaternion([PI, 0.0, 0.0]);
            start.position[2] = 0.03;
            if unaware {
                kernel_angles = Some([0.0; 3]);
            }
        } else {
            start.position[2] = 0.03;
        }
        Self {
            drone,
            physique: ParamsPhysique::nominal(drone),
            capteurs: ConfigCapteurs::nominale(drone),
            clip_accel: false,
            start,
            seed,
            duration_us: 3_000_000,
            fault,
            program: StickProgram::Standard,
            gusts: None,
            power: None,
            kernel_angles,
        }
    }

    pub fn in_flight(drone: &'static ParamsDrone, fault: PlantFault, seed: u64) -> Self {
        Self {
            drone,
            physique: ParamsPhysique::nominal(drone),
            capteurs: ConfigCapteurs::nominale(drone),
            clip_accel: false,
            start: Etat::stationnaire(drone, 2.5, [0.0; 3]),
            seed,
            duration_us: 4_000_000,
            fault,
            program: StickProgram::Standard,
            gusts: None,
            power: None,
            kernel_angles: None,
        }
    }
}

/// Detailed measurements from one fault / stress simulation.
#[derive(Clone, Copy, Debug)]
pub struct FaultReport {
    /// Whether the kernel refused to arm (`Idle` entire run) or cut (`Stop` / `Cut`).
    pub final_mode: Mode,
    /// First time throttle exceeded 0.05 (armed throttle raised), in us.
    pub raised_us: Option<u64>,
    /// First time an in-flight wall or crash ground contact occurred, in us.
    pub first_impact_us: Option<u64>,
    /// First time kernel entered `Mode::Arret` or `Mode::Coupure`, in us.
    pub cut_us: Option<u64>,
    /// All four commands zero while the pilot requests thrust.
    pub zero_output: bool,
    /// Reason reported by `Vol::cut_reason()`, if any.
    pub cut_reason: Option<controle::safety::CutReason>,
    /// Peak absolute accelerometer axis at first stop, for checking the IMU limit.
    pub accel_axis_at_cut: Option<f64>,
    /// Time from `raised_us` (or fault/impact trigger) to `cut_us`, in ms.
    pub time_to_cut_ms: Option<f64>,
    /// Maximum true tilt angle (from vertical, deg) up to the cut (or full flight if uncut).
    pub max_tilt_before_cut_deg: f64,
    /// True tilt angle at the exact tick of cut (deg).
    pub tilt_at_cut_deg: Option<f64>,
    /// Maximum true tilt angle over the whole simulation (deg).
    pub max_tilt_total_deg: f64,
    /// Maximum true angular speed norm (rad/s) before cut.
    pub max_omega_before_cut: f64,
    /// Maximum accelerometer norm (m/s^2) observed during the run.
    pub max_accel_m_s2: f64,
    /// Worst touchdown vertical speed (m/s, negative) during the run.
    pub hardest_landing_m_s: f64,
    /// Peak altitude reached (m).
    pub max_altitude_m: f64,
    /// Any non-zero motor command while cut/stopped/idle.
    pub motors_after_cut: bool,
    /// Whether motors stayed zero after cut while switch remained ON.
    pub stayed_cut_while_on: bool,
    /// Whether switching OFF then ON successfully restarted the kernel (for `RestartCycle`).
    pub restarted_after_cycle: bool,
    /// Final true state.
    pub end: Etat,
}

fn unit(q: V4) -> V4 {
    let n = q.iter().map(|x| x * x).sum::<f64>().sqrt();
    if n <= 0.0 || !n.is_finite() {
        [1.0, 0.0, 0.0, 0.0]
    } else {
        q.map(|x| x / n)
    }
}

fn body_to_world([w, x, y, z]: V4, v: V3) -> V3 {
    let t = [
        2.0 * (y * v[2] - z * v[1]),
        2.0 * (z * v[0] - x * v[2]),
        2.0 * (x * v[1] - y * v[0]),
    ];
    [
        v[0] + w * t[0] + (y * t[2] - z * t[1]),
        v[1] + w * t[1] + (z * t[0] - x * t[2]),
        v[2] + w * t[2] + (x * t[1] - y * t[0]),
    ]
}

fn world_to_body([w, x, y, z]: V4, v: V3) -> V3 {
    body_to_world([w, -x, -y, -z], v)
}

fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn add3(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale3(k: f64, v: V3) -> V3 {
    [k * v[0], k * v[1], k * v[2]]
}

/// Rotate an IMU body vector to simulate a mis-mounted flight controller board.
pub fn rotate_board(v: V3, deg: i16) -> V3 {
    match deg.rem_euclid(360) {
        90 => [v[1], -v[0], v[2]],
        180 => [-v[0], -v[1], v[2]],
        270 => [-v[1], v[0], v[2]],
        _ => v,
    }
}

/// 6-DOF rigid body with 8-point spring-damper ground/wall/tether contact and motor faults.
struct ContactBody {
    p: ParamsPhysique,
    etat: Etat,
    force: V3,
    half_h: f64,
    motor_map: [usize; 4],
    thrust_sign: [f64; 4],
    yaw_sign: [f64; 4],
    wall_x: Option<f64>,
    snag_arm: Option<(usize, V3)>,
    pin_flat: Option<(V3, V3)>,
    impact: Option<(u64, u64, V3, V3)>,
    midair_loss: Option<(usize, u64)>,
}

// Dynamique tracks skid height. The fault rig tracks the centre of mass.
const HALF_HEIGHT: f64 = 0.03;

pub(crate) fn landing_step(
    p: ParamsPhysique,
    mut e: Etat,
    cmd: V4,
    dt: f64,
) -> Result<(Etat, V3), Erreur> {
    e.position[2] += HALF_HEIGHT;
    let mut body = ContactBody::new(p, e, PlantFault::None);
    body.step(cmd, dt, 0)?;
    body.etat.position[2] -= HALF_HEIGHT;
    Ok((body.etat, body.force))
}

impl ContactBody {
    fn new(p: ParamsPhysique, start: Etat, fault: PlantFault) -> Self {
        let half_h = HALF_HEIGHT;
        let mut motor_map = [0, 1, 2, 3];
        let mut thrust_sign = [1.0; 4];
        let mut yaw_sign = [1.0; 4];
        let mut wall_x = None;
        let mut snag_arm = None;
        let mut pin_flat = None;
        let mut impact = None;
        let mut midair_loss = None;

        match fault {
            PlantFault::None | PlantFault::BoardYawDeg(_) | PlantFault::UpsideDown { .. } => {}
            PlantFault::SwappedMotors(a, b) => motor_map.swap(a, b),
            PlantFault::MotorOrder(order) => motor_map = order,
            PlantFault::ReversedMotors(mask) => {
                for (i, reversed) in mask.into_iter().enumerate() {
                    if reversed {
                        thrust_sign[i] = -0.5;
                        yaw_sign[i] = -1.;
                    }
                }
            }
            PlantFault::BoardInverted | PlantFault::GyroInverted(_) => {}
            PlantFault::WrongProp(m) => thrust_sign[m] = -0.5,
            PlantFault::ReversedMotor(m) => {
                thrust_sign[m] = -0.5;
                yaw_sign[m] = -1.0;
            }
            PlantFault::MissingProp(m) => {
                thrust_sign[m] = 0.0;
                yaw_sign[m] = 0.0;
            }
            PlantFault::AllYawReversed => yaw_sign = [-1.0; 4],
            PlantFault::BlockedGround { arm: Some(i) } => {
                let r = Self::arm_point(p.bras, half_h, i, false);
                let anchor = add3(start.position, body_to_world(start.q, r));
                snag_arm = Some((i, anchor));
            }
            PlantFault::BlockedGround { arm: None } => {
                pin_flat = Some((start.position, start.angles()));
            }
            PlantFault::MidAirPropLoss { motor, at_us } => midair_loss = Some((motor, at_us)),
            PlantFault::WallAt { x_m } => wall_x = Some(x_m),
            PlantFault::Impact {
                at_us,
                duration_us,
                dv_world,
                domega_body,
            } => impact = Some((at_us, duration_us.max(1), dv_world, domega_body)),
        }

        Self {
            p,
            etat: start,
            force: [0.0, 0.0, G],
            half_h,
            motor_map,
            thrust_sign,
            yaw_sign,
            wall_x,
            snag_arm,
            pin_flat,
            impact,
            midair_loss,
        }
    }

    fn arm_point(bras: f64, half_h: f64, motor: usize, top: bool) -> V3 {
        // M1 rear-right (-x,-y), M2 front-right (+x,-y), M3 rear-left (-x,+y), M4 front-left (+x,+y).
        let x = -SIGNES_TANGAGE[motor] * bras;
        let y = SIGNES_ROULIS[motor] * bras;
        let z = if top { half_h } else { -half_h };
        [x, y, z]
    }

    /// Returns `(specific_force_body, world_accel, torque_body, touching_ground)`.
    fn compute_forces(
        &self,
        pos: V3,
        vel: V3,
        q: V4,
        omega: V3,
        thrusts: V4,
        t_us: u64,
    ) -> (V3, V3, V3, bool) {
        let p = &self.p;
        let q = unit(q);

        // 1. Motor thrust & torque (in body frame).
        let gain = p.effects.lift(
            [pos[0], pos[1], pos[2] - self.half_h],
            p.vent[2] - vel[2],
            p.bras,
        );
        let mut total_thrust = 0.0;
        let mut torque_body = p.couple_parasite;
        for i in 0..4 {
            let f_i = gain * thrusts[i] * self.thrust_sign[i];
            total_thrust += f_i;
            torque_body[0] += p.bras * SIGNES_ROULIS[i] * f_i;
            torque_body[1] += p.bras * SIGNES_TANGAGE[i] * f_i;
            torque_body[2] += p.ratio_couple * SIGNES_LACET[i] * self.yaw_sign[i] * thrusts[i];
        }
        let thrust_world = body_to_world(q, [0.0, 0.0, total_thrust]);

        // 2. Aerodynamic drag & angular damping.
        let drag_world = std::array::from_fn(|i| -p.trainee * (vel[i] - p.vent[i]));
        torque_body = add3(torque_body, scale3(-p.amortissement, omega));

        // 3. 8-point ground (z = 0) and optional wall (x = wall_x) Hunt-Crossley contact.
        // Compliant gear/turf (~28 rad/s across 4 feet, zeta ~0.85, 25 mm ramp): a -3 m/s hard
        // landing gives a realistic ~7-10 g deceleration well inside the ±16 g IMU range.
        let k_n = 0.25 * p.masse * 28.0 * 28.0;
        let c_n = 2.0 * 0.85 * (k_n * 0.25 * p.masse).sqrt();
        let mu = 0.85;
        let mut contact_world = [0.0; 3];
        let mut touching_ground = false;

        for top in [false, true] {
            for m in 0..4 {
                let r_body = Self::arm_point(p.bras, self.half_h, m, top);
                let r_world = body_to_world(q, r_body);
                let pt_world = add3(pos, r_world);
                let v_pt = add3(vel, body_to_world(q, cross(omega, r_body)));

                let (height, slope) = p.effects.terrain(pt_world[0]);
                if pt_world[2] < height {
                    // Work in the local tangent/normal frame. Less damping allows a rebound.
                    let c = (1. + slope * slope).sqrt().recip();
                    let s = slope * c;
                    let v_pt = [
                        c * v_pt[0] + s * v_pt[2],
                        v_pt[1],
                        c * v_pt[2] - s * v_pt[0],
                    ];
                    let c_n = if p.effects.landing { 0.4 * c_n } else { c_n };
                    touching_ground = true;
                    let pen = (height - pt_world[2]) * c;
                    let damp = (pen / 0.025).min(1.0);
                    let fn_z = (k_n * pen - c_n * damp * v_pt[2]).max(0.0);
                    // Viscous-coulomb horizontal friction.
                    let vh = v_pt[0].hypot(v_pt[1]);
                    let ft_max = mu * fn_z;
                    let (fx, fy) = if vh > 1e-6 {
                        let mag = (c_n * damp * vh).min(ft_max);
                        (-mag * v_pt[0] / vh, -mag * v_pt[1] / vh)
                    } else {
                        (0.0, 0.0)
                    };
                    let f_w = [c * fx - s * fn_z, fy, s * fx + c * fn_z];
                    contact_world = add3(contact_world, f_w);
                    let f_b = world_to_body(q, f_w);
                    torque_body = add3(torque_body, cross(r_body, f_b));
                }

                // Vertical wall plane x >= wall_x.
                if let Some(wx) = self.wall_x {
                    if pt_world[0] > wx {
                        let pen = pt_world[0] - wx;
                        let damp = (pen / 0.025).min(1.0);
                        let fn_x = (k_n * pen + c_n * damp * v_pt[0]).max(0.0);
                        let vt = v_pt[1].hypot(v_pt[2]);
                        let ft_max = mu * fn_x;
                        let (fy, fz) = if vt > 1e-6 {
                            let mag = (c_n * damp * vt).min(ft_max);
                            (-mag * v_pt[1] / vt, -mag * v_pt[2] / vt)
                        } else {
                            (0.0, 0.0)
                        };
                        let f_w = [-fn_x, fy, fz];
                        contact_world = add3(contact_world, f_w);
                        let f_b = world_to_body(q, f_w);
                        torque_body = add3(torque_body, cross(r_body, f_b));
                    }
                }
            }
        }

        // 4. Snagged arm tether (e.g. caught in grass/branch/cord).
        if let Some((arm, anchor)) = self.snag_arm {
            let r_body = Self::arm_point(p.bras, self.half_h, arm, false);
            let pt_world = add3(pos, body_to_world(q, r_body));
            let v_pt = add3(vel, body_to_world(q, cross(omega, r_body)));
            let k_t = p.masse * 160.0 * 160.0;
            let c_t = 2.0 * 0.9 * (k_t * p.masse).sqrt();
            let f_w = std::array::from_fn(|i| -k_t * (pt_world[i] - anchor[i]) - c_t * v_pt[i]);
            contact_world = add3(contact_world, f_w);
            torque_body = add3(torque_body, cross(r_body, world_to_body(q, f_w)));
        }

        // 5. Pinned on the ground at its initial pose (cannot lift or rotate freely).
        if let Some((pos0, ang0)) = self.pin_flat {
            let k_p = p.masse * 160.0 * 160.0;
            let c_p = 2.0 * 0.9 * (k_p * p.masse).sqrt();
            let f_w = std::array::from_fn(|i| -k_p * (pos[i] - pos0[i]) - c_p * vel[i]);
            contact_world = add3(contact_world, f_w);
            let angles = Etat {
                q,
                ..Etat::default()
            }
            .angles();
            for axis in 0..3 {
                let k_r = p.inertie[axis] * 140.0 * 140.0;
                let c_r = 2.0 * 0.9 * (k_r * p.inertie[axis]).sqrt();
                torque_body[axis] += -k_r * (angles[axis] - ang0[axis]) - c_r * omega[axis];
            }
        }

        // 6. Optional mid-flight impact pulse.
        if let Some((at_us, dur_us, dv, domega)) = self.impact {
            if (at_us..at_us + dur_us).contains(&t_us) {
                let dur_s = dur_us as f64 * 1e-6;
                let f_imp = scale3(p.masse / dur_s, dv);
                contact_world = add3(contact_world, f_imp);
                for axis in 0..3 {
                    torque_body[axis] += p.inertie[axis] * domega[axis] / dur_s;
                }
            }
        }

        let non_grav = add3(add3(thrust_world, drag_world), contact_world);
        let spec_world = scale3(1.0 / p.masse, non_grav);
        let acc_world = [spec_world[0], spec_world[1], spec_world[2] - G];
        let spec_body = world_to_body(q, spec_world);
        (spec_body, acc_world, torque_body, touching_ground)
    }

    fn step(&mut self, commands: V4, dt: f64, t_us: u64) -> Result<(), Erreur> {
        if !commands.iter().all(|c| (0.0..=1.0).contains(c)) {
            return Err(Erreur::Commande);
        }
        if let Some((m, at)) = self.midair_loss {
            if t_us >= at {
                self.thrust_sign[m] = 0.0;
                self.yaw_sign[m] = 0.0;
            }
        }
        let mapped: V4 = std::array::from_fn(|i| commands[self.motor_map[i]]);
        let p = self.p;
        let max = p.poussee_max_moteur.min(p.poussee_max_chassis);
        let target: V4 = std::array::from_fn(|i| {
            (mapped[i] * max * p.facteurs[i]).clamp(0.0, p.poussee_max_chassis)
        });

        // Substep so contact integration stays rock-solid even at 400 Hz (dt_sub <= 0.5 ms).
        let substeps = ((dt / 0.0005).ceil() as usize).max(1);
        let h = dt / substeps as f64;
        let up = p.response(h, false);
        let down = p.response(h, true);

        let mut last_force = self.force;
        let mut touching = false;
        for _ in 0..substeps {
            let f0 = if p.tau_moteur == 0. {
                target
            } else {
                self.etat.poussees
            };
            let f1: V4 = std::array::from_fn(|i| {
                let alpha = if target[i] < f0[i] { down } else { up };
                f0[i] + alpha * (target[i] - f0[i])
            });
            let f_mid: V4 = std::array::from_fn(|i| 0.5 * (f0[i] + f1[i]));

            let deriv = |pos: V3, vel: V3, q: V4, o: V3, th: V4| -> (V3, V3, V4, V3, V3, bool) {
                let (spec_b, acc_w, tau_b, ground) = self.compute_forces(pos, vel, q, o, th, t_us);
                let [w, x, y, z] = unit(q);
                let dq = [
                    0.5 * (-x * o[0] - y * o[1] - z * o[2]),
                    0.5 * (w * o[0] + y * o[2] - z * o[1]),
                    0.5 * (w * o[1] - x * o[2] + z * o[0]),
                    0.5 * (w * o[2] + x * o[1] - y * o[0]),
                ];
                let [ix, iy, iz] = p.inertie;
                let d_o = [
                    (tau_b[0] - (iz - iy) * o[1] * o[2]) / ix,
                    (tau_b[1] - (ix - iz) * o[2] * o[0]) / iy,
                    (tau_b[2] - (iy - ix) * o[0] * o[1]) / iz,
                ];
                (vel, acc_w, dq, d_o, spec_b, ground)
            };

            let (pos, vel, q, o) = (
                self.etat.position,
                self.etat.vitesse,
                self.etat.q,
                self.etat.omega,
            );
            let k1 = deriv(pos, vel, q, o, f0);
            let k2 = deriv(
                add3(pos, scale3(0.5 * h, k1.0)),
                add3(vel, scale3(0.5 * h, k1.1)),
                std::array::from_fn(|i| q[i] + 0.5 * h * k1.2[i]),
                add3(o, scale3(0.5 * h, k1.3)),
                f_mid,
            );
            let k3 = deriv(
                add3(pos, scale3(0.5 * h, k2.0)),
                add3(vel, scale3(0.5 * h, k2.1)),
                std::array::from_fn(|i| q[i] + 0.5 * h * k2.2[i]),
                add3(o, scale3(0.5 * h, k2.3)),
                f_mid,
            );
            let k4 = deriv(
                add3(pos, scale3(h, k3.0)),
                add3(vel, scale3(h, k3.1)),
                std::array::from_fn(|i| q[i] + h * k3.2[i]),
                add3(o, scale3(h, k3.3)),
                f1,
            );

            let s = h / 6.0;
            for i in 0..3 {
                self.etat.position[i] += s * (k1.0[i] + 2.0 * k2.0[i] + 2.0 * k3.0[i] + k4.0[i]);
                self.etat.vitesse[i] += s * (k1.1[i] + 2.0 * k2.1[i] + 2.0 * k3.1[i] + k4.1[i]);
                self.etat.omega[i] += s * (k1.3[i] + 2.0 * k2.3[i] + 2.0 * k3.3[i] + k4.3[i]);
            }
            let q_raw: V4 = std::array::from_fn(|i| {
                q[i] + s * (k1.2[i] + 2.0 * k2.2[i] + 2.0 * k3.2[i] + k4.2[i])
            });
            if !self.etat.est_fini() || !q_raw.iter().all(|x| x.is_finite()) {
                return Err(Erreur::Divergence);
            }
            self.etat.q = unit(q_raw);
            self.etat.poussees = f1;
            last_force = k4.4;
            touching = k4.5;
        }
        self.etat.au_sol = touching;
        self.force = last_force;
        Ok(())
    }
}

fn pilot_frame(
    program: StickProgram,
    pilote: &Pilote,
    t_us: u64,
    state: &Etat,
    touched: bool,
    rng_axes: &mut (u64, V3, f64),
) -> Radio {
    let mut r = pilote.trame(t_us, state);
    match program {
        StickProgram::Standard => r,
        StickProgram::SlowTakeoff { ramp_us, peak } => {
            if t_us < 20_000 {
                r.gaz = 0.02;
            } else {
                let frac = ((t_us - 20_000) as f64 / ramp_us.max(1) as f64).clamp(0.0, 1.0);
                r.gaz = 0.02 + frac * (peak - 0.02);
            }
            r.axes = [0.0; 3];
            r
        }
        StickProgram::RestartCycle {
            disarm_us,
            rearm_us,
        } => {
            if t_us >= disarm_us && t_us < rearm_us {
                r.armement = false;
                r.gaz = 0.0;
                r.axes = [0.0; 3];
            } else if t_us >= rearm_us && t_us < rearm_us + 20_000 {
                r.armement = true;
                r.gaz = 0.02;
                r.axes = [0.0; 3];
            }
            r
        }
        StickProgram::HardLanding {
            drop_us,
            low_throttle,
            catch_z,
            touch_and_go,
        } => {
            if t_us < drop_us {
                r
            } else if !touched && state.position[2] > catch_z {
                r.gaz = low_throttle;
                r.axes = [0.0; 3];
                r
            } else if touch_and_go {
                // Take off again right after hard touchdown!
                r
            } else {
                // Keep armed at low idle after hard landing.
                r.gaz = 0.04;
                r.axes = [0.0; 3];
                r
            }
        }
        StickProgram::FastManoeuvres { seed } => {
            if t_us < 20_000 {
                r.gaz = 0.02;
                r.axes = [0.0; 3];
                return r;
            }
            // Change stick aggressively every 180 ms (including full sign reversals!).
            let slot = t_us / 180_000;
            if slot != rng_axes.0 || slot == 0 {
                let mut a = Alea::new(seed ^ slot.wrapping_mul(0x9e37_79b9_7f4a_7c15));
                let flip = if slot.is_multiple_of(2) { 1.0 } else { -1.0 };
                let roll = flip * a.entre(0.35, 0.65);
                let pitch = -flip * a.entre(0.35, 0.65);
                let yaw = if slot.is_multiple_of(3) {
                    flip * a.entre(2.5, 4.5)
                } else {
                    a.entre(-2.0, 2.0)
                };
                // Alternate throttle punches and drops while keeping above ground.
                let thr_bias = if state.position[2] < 1.2 {
                    0.30
                } else if state.position[2] > 5.0 {
                    -0.18
                } else if slot % 4 == 1 {
                    0.45
                } else if slot % 4 == 2 {
                    -0.15
                } else {
                    0.10
                };
                *rng_axes = (slot, [roll, pitch, yaw], thr_bias);
            }
            r.axes = rng_axes.1;
            let base = if state.position[2] < 1.0 {
                (pilote.equilibre + 0.35).min(0.95)
            } else {
                (r.gaz + rng_axes.2).clamp(0.10, 0.98)
            };
            r.gaz = base;
            r
        }
        StickProgram::FlyIntoWall { pitch_rad } => {
            if t_us >= 200_000 {
                r.axes = [0.0, pitch_rad, 0.0];
            }
            r
        }
        StickProgram::GroundCrash { dive_us, roll_rad } => {
            if t_us >= dive_us {
                r.axes = [roll_rad, 0.35, 0.0];
                r.gaz = 0.12;
            }
            r
        }
    }
}

/// Run a `FaultTrial` at `hz` (400 or 8000 Hz) using the real `controle::Vol<F>`.
pub fn run_fault(trial: &FaultTrial, hz: u32) -> Result<FaultReport, Erreur> {
    fn run_const<const F: u32>(trial: &FaultTrial) -> Result<FaultReport, Erreur> {
        let angles = trial.kernel_angles.unwrap_or_else(|| trial.start.angles());
        let mut kernel = Noyau::<F>::new(trial.drone, angles).ok_or(Erreur::Parametre)?;
        run_fault_with(trial, F, &mut kernel)
    }

    match hz {
        400 => run_const::<400>(trial),
        1000 => run_const::<1000>(trial),
        2000 => run_const::<2000>(trial),
        4000 => run_const::<4000>(trial),
        8000 => run_const::<8000>(trial),
        _ => Err(Erreur::Parametre),
    }
}

/// The same with another controller. It must already know `kernel_angles`.
pub fn run_fault_with(
    trial: &FaultTrial,
    hz: u32,
    kernel: &mut impl Controleur,
) -> Result<FaultReport, Erreur> {
    let period = u64::from(1_000_000 / hz);
    let dt = 1.0 / f64::from(hz);
    let mut start = trial.start;
    start.position[2] = start.position[2].max(HALF_HEIGHT);
    match trial.fault {
        PlantFault::MotorOrder(mut order) => {
            order.sort_unstable();
            if order != [0, 1, 2, 3] {
                return Err(Erreur::Parametre);
            }
        }
        PlantFault::GyroInverted(3..) => return Err(Erreur::Parametre),
        _ => {}
    }
    let mut body = ContactBody::new(trial.physique, start, trial.fault);
    body.force = body
        .compute_forces(
            start.position,
            start.vitesse,
            start.q,
            start.omega,
            start.poussees,
            0,
        )
        .0;
    let mut alea = Alea::new(trial.seed);
    let phases = Capteurs::phases(&mut alea);
    let sensors = Capteurs::new(trial.drone, trial.capteurs, phases);
    let mut wind = trial.gusts.map(|g| Wind::new(g, trial.seed)).transpose()?;
    let mut battery = trial.power.map(Battery::new).transpose()?;
    let full_thrust = 4.0
        * trial
            .physique
            .poussee_max_moteur
            .min(trial.physique.poussee_max_chassis);

    let hold_z = if trial.start.position[2] < 0.2 {
        2.0
    } else {
        trial.start.position[2]
    };
    let mut pilote = Pilote::new(trial.drone, Some(hold_z));
    crate::study::trim(&mut pilote, trial.power);

    let fault_ref_us = match trial.fault {
        PlantFault::MidAirPropLoss { at_us, .. } | PlantFault::Impact { at_us, .. } => Some(at_us),
        _ => None,
    };

    let mut report = FaultReport {
        final_mode: Mode::Repos,
        raised_us: None,
        first_impact_us: None,
        cut_us: None,
        zero_output: false,
        cut_reason: None,
        accel_axis_at_cut: None,
        time_to_cut_ms: None,
        max_tilt_before_cut_deg: 0.0,
        tilt_at_cut_deg: None,
        max_tilt_total_deg: 0.0,
        max_omega_before_cut: 0.0,
        max_accel_m_s2: 0.0,
        hardest_landing_m_s: 0.0,
        max_altitude_m: trial.start.position[2],
        motors_after_cut: false,
        stayed_cut_while_on: true,
        restarted_after_cycle: false,
        end: trial.start,
    };

    let [ra, rb] = trial.drone.rotation_stationnaire_hz;
    let rotor_hz_base = 0.5 * (ra + rb);
    let weight = trial.drone.poids_n();
    let mut rotor = 0.0;
    let mut touched_after_drop = false;
    let mut prev_on_ground = body.etat.au_sol;
    let mut radio = pilote.trame(0, &body.etat);
    let mut rng_axes = (u64::MAX, [0.0; 3], 0.0);
    let mut saw_disarm_after_cut = false;

    for k in 0..trial.duration_us / period {
        let t_us = k * period;
        let state = body.etat;
        if t_us.is_multiple_of(20_000u64.max(period)) {
            radio = pilot_frame(
                trial.program,
                &pilote,
                t_us,
                &state,
                touched_after_drop,
                &mut rng_axes,
            );
        }
        if radio.armement && radio.gaz > 0.05 {
            report.raised_us.get_or_insert(t_us);
        }
        let consigne = radio.lien_ok.then(|| Consigne {
            age_us: t_us as i64 - radio.date_us as i64,
            active: radio.armement,
            axes: radio.axes,
            gaz: radio.gaz,
        });

        let mut imu = sensors.mesurer(t_us as f64 * 1e-6, &state, body.force, rotor, &alea.bruit());
        match trial.fault {
            PlantFault::BoardYawDeg(deg) => {
                imu.gyro = rotate_board(imu.gyro, deg);
                imu.accel = rotate_board(imu.accel, deg);
            }
            PlantFault::BoardInverted => {
                let flip = |[x, y, z]: V3| [x, -y, -z];
                imu.gyro = flip(imu.gyro);
                imu.accel = flip(imu.accel);
            }
            PlantFault::GyroInverted(axis) => imu.gyro[axis] *= -1.,
            _ => {}
        }
        if trial.clip_accel {
            imu.accel = imu.accel.map(|v| v.clamp(-157., 157.));
        }
        let accel_norm =
            (imu.accel[0].powi(2) + imu.accel[1].powi(2) + imu.accel[2].powi(2)).sqrt();
        report.max_accel_m_s2 = report.max_accel_m_s2.max(accel_norm);

        let tours_hz =
            rotor_hz_base * (state.poussees.iter().sum::<f64>().max(0.0) / weight).sqrt();
        rotor = (rotor + TAU * tours_hz * dt) % TAU;

        let mesures = Mesures {
            temps_us: t_us,
            imu_us: t_us,
            gyro: imu.gyro,
            accel: imu.accel,
            regime: Some(tours_hz * 60.0),
            aide_demandee: false,
        };
        kernel.etat(t_us, &state);
        kernel.tension(battery.as_ref().map(Battery::voltage_v));
        let sortie: Sortie = kernel.pas(&mesures, consigne, None);
        report.final_mode = sortie.mode;
        report.zero_output |= radio.armement && radio.gaz > 0.05 && sortie.moteurs == [0.; 4];

        let tilt_deg = state.cos_inclinaison().clamp(-1.0, 1.0).acos().to_degrees();
        let omega_norm =
            (state.omega[0].powi(2) + state.omega[1].powi(2) + state.omega[2].powi(2)).sqrt();
        report.max_tilt_total_deg = report.max_tilt_total_deg.max(tilt_deg);
        report.max_altitude_m = report.max_altitude_m.max(state.position[2]);

        if matches!(sortie.mode, Mode::Arret | Mode::Coupure) && report.cut_us.is_none() {
            report.cut_us = Some(t_us);
            report.cut_reason = kernel.cut_reason();
            report.accel_axis_at_cut = Some(imu.accel.map(f64::abs).into_iter().fold(0., f64::max));
            report.tilt_at_cut_deg = Some(tilt_deg);
            let start_ref = fault_ref_us
                .or(report.first_impact_us)
                .or(report.raised_us)
                .unwrap_or(0);
            report.time_to_cut_ms = Some(t_us.saturating_sub(start_ref) as f64 * 1e-3);
        }
        if report.cut_us.is_none() {
            report.max_tilt_before_cut_deg = report.max_tilt_before_cut_deg.max(tilt_deg);
            report.max_omega_before_cut = report.max_omega_before_cut.max(omega_norm);
        } else {
            if !radio.armement {
                saw_disarm_after_cut = true;
            }
            if radio.armement && !saw_disarm_after_cut && sortie.mode == Mode::Pilote {
                report.stayed_cut_while_on = false;
            }
            if saw_disarm_after_cut && radio.armement && sortie.mode == Mode::Pilote {
                report.restarted_after_cycle = true;
            }
        }
        if matches!(sortie.mode, Mode::Repos | Mode::Arret | Mode::Coupure) {
            report.motors_after_cut |= sortie.moteurs != [0.0; 4];
        }

        let mut cmd = sortie.moteurs;
        if let Some(w) = &mut wind {
            let (mean, gust) = (trial.physique.vent, w.at(t_us));
            body.p.vent = std::array::from_fn(|i| mean[i] + gust[i]);
        }
        if let Some(b) = &mut battery {
            let load = state.poussees.iter().sum::<f64>() / full_thrust;
            cmd = b.step(cmd, load, dt);
        }
        body.step(cmd, dt, t_us)?;

        let wall_hit = body
            .wall_x
            .is_some_and(|wx| body.etat.position[0] + trial.physique.bras >= wx);
        if wall_hit {
            report.first_impact_us.get_or_insert(t_us);
        }
        if !prev_on_ground && body.etat.au_sol {
            report.hardest_landing_m_s = report.hardest_landing_m_s.min(state.vitesse[2]);
            if matches!(trial.program, StickProgram::GroundCrash { .. }) {
                report.first_impact_us.get_or_insert(t_us);
            }
            if let StickProgram::HardLanding { drop_us, .. } = trial.program {
                if t_us >= drop_us {
                    touched_after_drop = true;
                }
            }
        }
        prev_on_ground = body.etat.au_sol;
    }
    report.end = body.etat;
    Ok(report)
}

/// Helper to make a rotated initial-tilt state for tests (e.g. slope or ground crash).
pub fn tilted_ground(roll: f64, pitch: f64) -> Etat {
    let mut e = Etat {
        q: quaternion([roll, pitch, 0.0]),
        ..Etat::default()
    };
    e.position[2] = 0.03 + 0.16 * (roll.abs().sin() + pitch.abs().sin());
    e
}

/// Helper: check if angle exceeds right angle (`> 90 deg`).
pub fn is_inverted(e: &Etat) -> bool {
    e.cos_inclinaison() < 0.0 || e.angles()[0].abs() > FRAC_PI_2 || e.angles()[1].abs() > FRAC_PI_2
}
