//! Local copy of OUR contest simulation runner (`software/contest/src/sim.rs`).
//!
//! `MetricsAcc`, `StepTracker`, `LateWrapper`, and `run_knock_loop` are private in
//! `contest::sim`, and `contest` must not be edited here. This module copies only our
//! own repository code and generalizes it to any `simu::controleur::Controleur`,
//! adding optional `DelayWrapper` (extra motor delay) and `NoRpmWrapper` (no RPM feed).

use std::f64::consts::TAU;

use contest::{
    fleets::{FlightSpec, Group, KnockSpec, LateReadSpec, StepEdge},
    sim::FlightResult,
};
use controle::{battery::BatteryLimits, Gains};
use simu::{
    alea::Alea,
    boucle::{simuler, RETARD_MAX},
    capteurs::{Capteurs, Radio},
    controleur::{Consigne, Controleur, Mesures as SimMesures, Mode, Noyau, Sortie},
    effects::{Battery, Wind},
    modele::{Dynamique, Etat},
    params::ParamsDrone,
};

/// Which of OUR flight kernels to run as baseline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KernelKind {
    /// Active kernel of today (`controle::Gains::DEFAULT`).
    Present,
    /// Contest Round 3 candidate — NOT active, refused by its safety rule.
    PresentTuned,
}

impl KernelKind {
    pub fn name(self) -> &'static str {
        match self {
            KernelKind::Present => "Present",
            KernelKind::PresentTuned => "PresentTuned",
        }
    }
}

/// Round 3 `PresentTuned` gains from `software/contest/README.md` (not active, refused by its safety rule).
pub fn present_tuned_gains(drone: &ParamsDrone) -> Gains {
    if drone.nom == "grand-drone" {
        Gains {
            angle_kp: 3.45,
            kp: 0.16,
            ki: 0.28,
            kd: 0.0019,
            yaw_kp: 0.72,
            yaw_ki: 0.35,
        }
    } else {
        Gains {
            angle_kp: 3.05,
            kp: 0.16,
            ki: 0.28,
            kd: 0.0016,
            yaw_kp: 0.85,
            yaw_ki: 0.35,
        }
    }
}

/// Wrapper adding `delay_ticks` of output delay (zero-order initialized at idle/0.0).
pub struct DelayWrapper<C: Controleur> {
    inner: C,
    delay_ticks: usize,
    ring: Vec<[f64; 4]>,
    head: usize,
}

impl<C: Controleur> DelayWrapper<C> {
    pub fn new(inner: C, delay_ticks: usize) -> Self {
        Self {
            inner,
            delay_ticks,
            ring: vec![[0.0; 4]; delay_ticks.max(1)],
            head: 0,
        }
    }

    pub fn inner(&self) -> &C {
        &self.inner
    }
}

impl<C: Controleur> Controleur for DelayWrapper<C> {
    fn etat(&mut self, t_us: u64, e: &Etat) {
        self.inner.etat(t_us, e);
    }

    fn tension(&mut self, v: Option<f64>) {
        self.inner.tension(v);
    }

    fn cut_reason(&self) -> Option<controle::safety::CutReason> {
        self.inner.cut_reason()
    }

    fn pas(&mut self, m: &SimMesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let mut s = self.inner.pas(m, radio, aide);
        if self.delay_ticks == 0 {
            return s;
        }
        let delayed = self.ring[self.head];
        self.ring[self.head] = s.moteurs;
        self.head = (self.head + 1) % self.delay_ticks;
        s.moteurs = delayed;
        s
    }
}

/// Wrapper that optionally strips motor RPM telemetry (`m.regime = None`).
pub struct NoRpmWrapper<C: Controleur> {
    inner: C,
    drop_rpm: bool,
}

impl<C: Controleur> NoRpmWrapper<C> {
    pub fn new(inner: C, drop_rpm: bool) -> Self {
        Self { inner, drop_rpm }
    }
}

impl<C: Controleur> Controleur for NoRpmWrapper<C> {
    fn etat(&mut self, t_us: u64, e: &Etat) {
        self.inner.etat(t_us, e);
    }

    fn tension(&mut self, v: Option<f64>) {
        self.inner.tension(v);
    }

    fn cut_reason(&self) -> Option<controle::safety::CutReason> {
        self.inner.cut_reason()
    }

    fn pas(&mut self, m: &SimMesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let mut msg = *m;
        if self.drop_rpm {
            msg.regime = None;
        }
        self.inner.pas(&msg, radio, aide)
    }
}

/// Local copy of `contest::sim::LateWrapper` (bounded IMU holds & RPM blackout).
struct LateWrapper<C: Controleur> {
    inner: C,
    late: Option<LateReadSpec>,
    held: Option<(u64, [f64; 3], [f64; 3])>,
}

impl<C: Controleur> LateWrapper<C> {
    fn new(inner: C, late: Option<LateReadSpec>) -> Self {
        Self {
            inner,
            late,
            held: None,
        }
    }

    fn in_hold(&self, t_us: u64) -> Option<u64> {
        let spec = self.late?;
        if t_us < spec.hold_start_us || spec.hold_every_us == 0 {
            return None;
        }
        let phase = (t_us - spec.hold_start_us) % spec.hold_every_us;
        (phase < spec.hold_len_us).then_some(spec.hold_len_us.min(2_400))
    }
}

impl<C: Controleur> Controleur for LateWrapper<C> {
    fn etat(&mut self, t_us: u64, e: &Etat) {
        self.inner.etat(t_us, e);
    }

    fn tension(&mut self, v: Option<f64>) {
        self.inner.tension(v);
    }

    fn cut_reason(&self) -> Option<controle::safety::CutReason> {
        self.inner.cut_reason()
    }

    fn pas(&mut self, m: &SimMesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let mut msg = *m;
        if let Some(spec) = self.late {
            if spec
                .rpm_lost_window
                .is_some_and(|(a, b)| (a..b).contains(&m.temps_us))
            {
                msg.regime = None;
            }
        }
        if let Some(max_age) = self.in_hold(m.temps_us) {
            if let Some((held_us, gyro, accel)) = self.held {
                if m.temps_us.saturating_sub(held_us) <= max_age {
                    msg.imu_us = held_us;
                    msg.gyro = gyro;
                    msg.accel = accel;
                } else {
                    self.held = Some((msg.imu_us, msg.gyro, msg.accel));
                }
            } else {
                self.held = Some((msg.imu_us, msg.gyro, msg.accel));
            }
        } else {
            self.held = Some((msg.imu_us, msg.gyro, msg.accel));
        }
        self.inner.pas(&msg, radio, aide)
    }
}

struct StepTracker {
    edge: StepEdge,
    base_omega: Option<f64>,
    samples: Vec<(u64, f64)>,
    /// Value when the stick moved, and time when half of the way was covered.
    from: Option<f64>,
    halfway: Option<u64>,
    peak_signed: f64,
    saw_angle: bool,
}

impl StepTracker {
    fn new(edge: StepEdge) -> Self {
        Self {
            edge,
            base_omega: None,
            samples: Vec::new(),
            from: None,
            halfway: None,
            peak_signed: f64::NEG_INFINITY,
            saw_angle: false,
        }
    }

    fn observe(&mut self, t_us: u64, angles: [f64; 3], omega: [f64; 3]) {
        if self.edge.end_us <= self.edge.start_us || t_us < self.edge.start_us {
            return;
        }
        let axis = self.edge.axis;
        if t_us <= self.edge.start_us + 400_000 {
            let base = *self.base_omega.get_or_insert(omega[axis]);
            let delta = (omega[axis] - base).abs();
            let now = if axis < 2 { angles[axis] } else { omega[axis] };
            let from = *self.from.get_or_insert(now);
            let way = self.edge.target - from;
            if self.halfway.is_none() && (now - from) * way.signum() >= 0.5 * way.abs() {
                self.halfway = Some(t_us - self.edge.start_us);
            }
            self.samples.push((t_us - self.edge.start_us, delta));
        }
        if t_us <= self.edge.end_us && axis < 2 {
            let sign = self.edge.target.signum();
            let signed = sign * angles[axis];
            if !self.saw_angle || signed > self.peak_signed {
                self.peak_signed = signed;
                self.saw_angle = true;
            }
        }
    }

    fn delay_ms(&self) -> f64 {
        self.halfway.map_or(400.0, |t| t as f64 * 1e-3)
    }

    fn delay_old_ms(&self) -> f64 {
        let peak = self.samples.iter().map(|&(_, d)| d).fold(0.0_f64, f64::max);
        if peak <= 0.1 {
            return 200.0;
        }
        let half = 0.5 * peak;
        self.samples
            .iter()
            .find(|&&(_, d)| d >= half)
            .map_or(200.0, |&(t_rel, _)| t_rel as f64 * 1e-3)
    }

    fn overshoot_pct(&self) -> Option<f64> {
        if self.edge.axis >= 2 || self.edge.target.abs() < 1e-9 || !self.saw_angle {
            return None;
        }
        let target_abs = self.edge.target.abs();
        Some(100.0 * (self.peak_signed - target_abs).max(0.0) / target_abs)
    }
}

/// Detailed diagnostics for knock recovery and oscillation analysis.
#[derive(Clone, Copy, Debug, Default)]
pub struct KnockDetail {
    pub fell: bool,
    pub still_shaking: bool,
    pub rms_omega_pre: f64,
    pub rms_omega_end: f64,
    pub rms_axis_end: [f64; 3],
    pub zero_crossings_end: [u32; 3],
    pub end_max_tilt_deg: f64,
    pub end_z_m: f64,
    pub motor_min: f64,
    pub motor_mean: f64,
    pub motor_max: f64,
    pub stopped_or_cut: bool,
    pub impacted: bool,
}

/// Complete flight output pairing frozen `FlightResult` with diagnostic details.
#[derive(Clone, Copy, Debug, Default)]
pub struct FlightDiag {
    pub res: FlightResult,
    pub knock: KnockDetail,
    /// Simulator-side UDP receive timeouts during this flight (not a controller fault).
    pub sim_timeouts: u64,
    /// True when the simulator bridge aborted (external program stopped answering).
    /// Counted and shown as a simulator abort, never as a crash of the controller.
    pub sim_aborted: bool,
}

/// Record simulator-side diagnostics on a flight flown by an external program.
///
/// A simulator abort is counted and shown through `sim_timeouts`/`sim_aborted` and is
/// never taken as a crash of the controller under test: the crash/fell flags that the
/// abort itself caused are cleared. Timeouts without abort leave the flight untouched.
pub fn set_sim_diag(d: &mut FlightDiag, timeouts: u64, aborted: bool) {
    d.sim_timeouts = timeouts;
    d.sim_aborted = aborted;
    if aborted {
        d.res.crashed = false;
        d.knock.fell = false;
        d.knock.still_shaking = false;
    }
}

struct MetricsAcc {
    group: Option<Group>,
    duree_us: u64,
    knock_at_us: Option<u64>,
    dt_s: f64,
    crashed: bool,
    stopped_or_cut: bool,
    impacted: bool,
    angle_err_sq: f64,
    angle_err_n: u64,
    wobble_sq: f64,
    wobble_n: u64,
    motor_dm_sq: f64,
    motor_n: u64,
    prev_motors: Option<[f64; 4]>,
    motor_min: f64,
    motor_max: f64,
    motor_sum: f64,
    motor_val_n: u64,
    steps: [StepTracker; 4],
    pre_omega_sq: f64,
    pre_n: u64,
    knock_max_tilt_end: f64,
    knock_omega_sq_end: f64,
    knock_axis_sq_end: [f64; 3],
    knock_last_sign_end: [i8; 3],
    knock_zero_crossings_end: [u32; 3],
    knock_n_end: u64,
    last_z: f64,
}

impl MetricsAcc {
    fn new(spec: &FlightSpec, hz: u32) -> Self {
        Self {
            group: spec.group,
            duree_us: spec.essai.duree_us,
            knock_at_us: spec.knock.map(|k| k.at_us),
            dt_s: 1.0 / f64::from(hz),
            crashed: false,
            stopped_or_cut: false,
            impacted: false,
            angle_err_sq: 0.0,
            angle_err_n: 0,
            wobble_sq: 0.0,
            wobble_n: 0,
            motor_dm_sq: 0.0,
            motor_n: 0,
            prev_motors: None,
            motor_min: f64::INFINITY,
            motor_max: f64::NEG_INFINITY,
            motor_sum: 0.0,
            motor_val_n: 0,
            steps: spec.step_edges.map(StepTracker::new),
            pre_omega_sq: 0.0,
            pre_n: 0,
            knock_max_tilt_end: 0.0,
            knock_omega_sq_end: 0.0,
            knock_axis_sq_end: [0.0; 3],
            knock_last_sign_end: [0; 3],
            knock_zero_crossings_end: [0; 3],
            knock_n_end: 0,
            last_z: spec.essai.depart.position[2],
        }
    }

    fn observe(&mut self, t_us: u64, avant: &Etat, apres: &Etat, radio: &Radio, sortie: &Sortie) {
        self.last_z = apres.position[2];
        if matches!(sortie.mode, Mode::Arret | Mode::Coupure) {
            self.stopped_or_cut = true;
            self.crashed = true;
        }
        if !avant.au_sol && apres.au_sol {
            self.impacted = true;
            self.crashed = true;
        }
        let angles = avant.angles();
        let tilt = angles[0].abs().max(angles[1].abs());
        if self.group != Some(Group::Knock) && tilt > 70.0_f64.to_radians() {
            self.crashed = true;
        }
        if t_us < 500_000 {
            return;
        }

        if !matches!(sortie.mode, Mode::Arret | Mode::Coupure) && !avant.au_sol {
            let er = angles[0] - radio.axes[0];
            let ep = angles[1] - radio.axes[1];
            self.angle_err_sq += er * er + ep * ep;
            self.angle_err_n += 1;
        }

        if self.group == Some(Group::Step) {
            for s in &mut self.steps {
                s.observe(t_us, angles, avant.omega);
            }
        }

        if matches!(self.group, Some(Group::Descent | Group::DescentReal))
            && !avant.au_sol
            && avant.vitesse[2] < -1.5
        {
            let [wx, wy, wz] = avant.omega;
            self.wobble_sq += (wx * wx + wy * wy + wz * wz) / 3.0;
            self.wobble_n += 1;
        }

        if sortie.mode == Mode::Pilote {
            for m in sortie.moteurs {
                self.motor_min = self.motor_min.min(m);
                self.motor_max = self.motor_max.max(m);
                self.motor_sum += m;
                self.motor_val_n += 1;
            }
            if let Some(prev) = self.prev_motors {
                let d2: f64 = sortie
                    .moteurs
                    .iter()
                    .zip(prev)
                    .map(|(a, b)| {
                        let d = a - b;
                        d * d
                    })
                    .sum();
                self.motor_dm_sq += d2 * 0.25;
                self.motor_n += 1;
            }
            self.prev_motors = Some(sortie.moteurs);
        }

        if let Some(at_us) = self.knock_at_us {
            if t_us >= 500_000 && t_us < at_us {
                let [wx, wy, wz] = avant.omega;
                self.pre_omega_sq += (wx * wx + wy * wy + wz * wz) / 3.0;
                self.pre_n += 1;
            }
        } else if self.group == Some(Group::Knock) && (500_000..1_000_000).contains(&t_us) {
            let [wx, wy, wz] = avant.omega;
            self.pre_omega_sq += (wx * wx + wy * wy + wz * wz) / 3.0;
            self.pre_n += 1;
        }

        if self.group == Some(Group::Knock) && t_us >= self.duree_us.saturating_sub(500_000) {
            self.knock_max_tilt_end = self.knock_max_tilt_end.max(tilt);
            let w = avant.omega;
            self.knock_omega_sq_end += (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]) / 3.0;
            for (i, &wi) in w.iter().enumerate() {
                self.knock_axis_sq_end[i] += wi * wi;
                let s = if wi > 0.0 {
                    1
                } else if wi < 0.0 {
                    -1
                } else {
                    0
                };
                if s != 0 {
                    if self.knock_last_sign_end[i] != 0 && s != self.knock_last_sign_end[i] {
                        self.knock_zero_crossings_end[i] += 1;
                    }
                    self.knock_last_sign_end[i] = s;
                }
            }
            self.knock_n_end += 1;
        }
    }

    fn finish_diag(mut self) -> FlightDiag {
        let rms_omega_pre = if self.pre_n > 0 {
            (self.pre_omega_sq / self.pre_n as f64).sqrt()
        } else {
            0.0
        };
        let rms_omega_end = if self.knock_n_end > 0 {
            (self.knock_omega_sq_end / self.knock_n_end as f64).sqrt()
        } else if self.group == Some(Group::Knock) {
            f64::INFINITY
        } else {
            0.0
        };
        let rms_axis_end = if self.knock_n_end > 0 {
            std::array::from_fn(|i| (self.knock_axis_sq_end[i] / self.knock_n_end as f64).sqrt())
        } else {
            [0.0; 3]
        };
        let (fell, still_shaking) = if self.group == Some(Group::Knock) {
            let fell = self.stopped_or_cut
                || self.impacted
                || self.last_z < 0.5
                || self.knock_max_tilt_end > 45.0_f64.to_radians();
            let shaking = !fell && rms_omega_end > 0.5;
            self.crashed = fell || shaking;
            (fell, shaking)
        } else {
            (self.crashed, false)
        };

        let err_deg = if self.angle_err_n > 0 {
            (self.angle_err_sq / self.angle_err_n as f64)
                .sqrt()
                .to_degrees()
        } else {
            90.0
        };

        let (delay_ms, delay_old_ms) = if self.group == Some(Group::Step) {
            let mut sum = 0.0;
            let mut sum_old = 0.0;
            let mut cnt = 0.0;
            for s in &self.steps {
                if s.edge.end_us > s.edge.start_us {
                    sum += s.delay_ms();
                    sum_old += s.delay_old_ms();
                    cnt += 1.0;
                }
            }
            if cnt > 0.0 {
                (sum / cnt, sum_old / cnt)
            } else {
                (200.0, 200.0)
            }
        } else {
            (0.0, 0.0)
        };

        let overshoot_pct = if self.group == Some(Group::Step) {
            let mut sum = 0.0;
            let mut cnt = 0.0;
            for s in &self.steps {
                if let Some(o) = s.overshoot_pct() {
                    sum += o;
                    cnt += 1.0;
                }
            }
            if cnt > 0.0 {
                sum / cnt
            } else {
                0.0
            }
        } else {
            0.0
        };

        let wobble_rad_s = if matches!(self.group, Some(Group::Descent | Group::DescentReal))
            && self.wobble_n > 0
        {
            (self.wobble_sq / self.wobble_n as f64).sqrt()
        } else {
            0.0
        };

        let motor_act_du_ms = if self.motor_n > 0 {
            (self.motor_dm_sq / self.motor_n as f64).sqrt() / self.dt_s
        } else {
            0.0
        };

        let res = FlightResult {
            crashed: self.crashed,
            gust_err_deg: err_deg,
            delay_ms,
            delay_old_ms,
            overshoot_pct,
            wobble_rad_s,
            motor_act_du_ms,
            angle_err_deg: err_deg,
            ..FlightResult::default()
        };
        let knock = KnockDetail {
            fell,
            still_shaking,
            rms_omega_pre,
            rms_omega_end,
            rms_axis_end,
            zero_crossings_end: self.knock_zero_crossings_end,
            end_max_tilt_deg: self.knock_max_tilt_end.to_degrees(),
            end_z_m: self.last_z,
            motor_min: if self.motor_val_n > 0 {
                self.motor_min
            } else {
                0.0
            },
            motor_mean: if self.motor_val_n > 0 {
                self.motor_sum / self.motor_val_n as f64
            } else {
                0.0
            },
            motor_max: if self.motor_val_n > 0 {
                self.motor_max
            } else {
                0.0
            },
            stopped_or_cut: self.stopped_or_cut,
            impacted: self.impacted,
        };
        FlightDiag {
            res,
            knock,
            sim_timeouts: 0,
            sim_aborted: false,
        }
    }
}

/// Local copy of `contest::sim::run_knock_loop`, generalized to call `ctrl.etat`.
fn run_knock_loop(
    spec: &FlightSpec,
    hz: u32,
    knock: KnockSpec,
    ctrl: &mut impl Controleur,
    acc: &mut MetricsAcc,
) {
    let essai = &spec.essai;
    let periode = u64::from(1_000_000 / hz);
    let diviseur_imu = u64::from((hz / essai.imu_hz).max(1));
    let dt = 1.0 / f64::from(hz);
    let poids = essai.drone.poids_n();
    let mut cur_physique = essai.physique;
    let Ok(mut dynamique) = Dynamique::new(cur_physique, essai.depart, dt) else {
        acc.crashed = true;
        return;
    };
    let mut alea = Alea::new(essai.graine);
    let phases = Capteurs::phases(&mut alea);
    let capteurs = Capteurs::new(essai.drone, essai.capteurs, phases);
    let mut wind = match essai.gusts.map(|g| Wind::new(g, essai.graine)).transpose() {
        Ok(w) => w,
        Err(_) => {
            acc.crashed = true;
            return;
        }
    };
    let mut battery = match essai.power.map(Battery::new).transpose() {
        Ok(b) => b,
        Err(_) => {
            acc.crashed = true;
            return;
        }
    };
    let full_thrust = 4.0
        * cur_physique
            .poussee_max_moteur
            .min(cur_physique.poussee_max_chassis);
    let radio_periode = essai.periode_us.max(periode);
    let mut attente = [[0.0; 4]; RETARD_MAX + 1];
    let mut trame = spec.pilote.trame(0, &essai.depart);
    let mut brute = None;
    let mut date_imu = 0;
    let mut precedente = None;
    let mut rotor = 0.0;
    let mut next_radio_us = 0u64;
    let mut next_imu_k = 0u64;
    let mut knocked = false;

    for k in 0..essai.duree_us / periode {
        let t_us = k * periode;
        if !knocked && t_us >= knock.at_us {
            knocked = true;
            let mut st = *dynamique.etat();
            for i in 0..3 {
                st.vitesse[i] += knock.dv_world[i];
                st.omega[i] += knock.domega_body[i];
            }
            match Dynamique::new(cur_physique, st, dt) {
                Ok(d) => dynamique = d,
                Err(_) => {
                    acc.crashed = true;
                    return;
                }
            }
        }
        let avant = *dynamique.etat();

        if t_us == next_radio_us {
            next_radio_us += radio_periode;
            trame = spec.pilote.trame(t_us, &avant);
        }
        let consigne = trame.lien_ok.then_some(Consigne {
            age_us: t_us as i64 - trame.date_us as i64,
            active: trame.armement,
            axes: trame.axes,
            gaz: trame.gaz,
        });

        let imu_tick = k == next_imu_k;
        if imu_tick {
            next_imu_k += diviseur_imu;
        }
        let mut lue = match brute {
            Some(m) if !imu_tick => m,
            _ => capteurs.mesurer(
                t_us as f64 * 1e-6,
                &avant,
                dynamique.force(),
                rotor,
                &alea.bruit(),
            ),
        };
        brute = Some(lue);
        if (knock.at_us..knock.at_us + 5_000).contains(&t_us) {
            let norm = (knock.dv_world[0] * knock.dv_world[0]
                + knock.dv_world[1] * knock.dv_world[1]
                + knock.dv_world[2] * knock.dv_world[2])
                .sqrt()
                .max(1e-6);
            lue.accel = [
                (157.0 * knock.dv_world[0] / norm).clamp(-157.0, 157.0),
                (157.0 * knock.dv_world[1] / norm).clamp(-157.0, 157.0),
                (157.0 * knock.dv_world[2] / norm).clamp(-157.0, 157.0),
            ];
        }
        if imu_tick || precedente != Some(lue) {
            date_imu = t_us;
        }
        precedente = Some(lue);

        let thrust_sum =
            avant.poussees[0] + avant.poussees[1] + avant.poussees[2] + avant.poussees[3];
        let tours_hz = essai.rotor_hz * (thrust_sum.max(0.0) / poids).sqrt();
        let next_rotor = rotor + TAU * tours_hz * dt;
        rotor = if next_rotor < TAU {
            next_rotor
        } else if next_rotor < 2.0 * TAU {
            next_rotor - TAU
        } else {
            next_rotor % TAU
        };

        let mesures = SimMesures {
            temps_us: t_us,
            imu_us: date_imu,
            gyro: if lue.valide { lue.gyro } else { [f64::NAN; 3] },
            accel: lue.accel,
            regime: Some(tours_hz * 60.0),
            aide_demandee: false,
        };
        ctrl.etat(t_us, &avant);
        ctrl.tension(battery.as_ref().map(Battery::voltage_v));
        let sortie = ctrl.pas(&mesures, consigne, None);

        let i = k as usize % (RETARD_MAX + 1);
        attente[i] = sortie.moteurs;
        let mut effet = attente[(i + RETARD_MAX + 1 - essai.retard) % (RETARD_MAX + 1)];
        if let Some(w) = &mut wind {
            let (mean, gust) = (essai.physique.vent, w.at(t_us));
            let total = [mean[0] + gust[0], mean[1] + gust[1], mean[2] + gust[2]];
            cur_physique.vent = total;
            if dynamique.set_wind(total).is_err() {
                acc.crashed = true;
                return;
            }
        }
        if let Some(b) = &mut battery {
            let load = thrust_sum / full_thrust;
            effet = b.step(effet, load, dt);
        }
        if dynamique.pas(effet).is_err() {
            acc.crashed = true;
            return;
        }
        acc.observe(t_us, &avant, dynamique.etat(), &trame, &sortie);
    }
}

/// Run a single contest flight with any `Controleur` and return full diagnostics.
pub fn run_controller_flight_diag(
    spec: &FlightSpec,
    hz: u32,
    ctrl: &mut impl Controleur,
) -> FlightDiag {
    let mut wrapped = LateWrapper::new(MutRef(ctrl), spec.late);
    let mut acc = MetricsAcc::new(spec, hz);

    if let Some(knock) = spec.knock {
        run_knock_loop(spec, hz, knock, &mut wrapped, &mut acc);
    } else {
        let res = simuler(&spec.essai, hz, &mut wrapped, &spec.pilote, None, |tour| {
            acc.observe(tour.t_us, tour.avant, tour.apres, tour.radio, tour.sortie);
        });
        if res.is_err() {
            acc.crashed = true;
        }
    }
    acc.finish_diag()
}

/// Run a single contest flight with any `Controleur`.
pub fn run_controller_flight(
    spec: &FlightSpec,
    hz: u32,
    ctrl: &mut impl Controleur,
) -> FlightResult {
    run_controller_flight_diag(spec, hz, ctrl).res
}

/// Forward `Controleur` for `&mut C`.
struct MutRef<'a, C: Controleur>(&'a mut C);

impl<C: Controleur> Controleur for MutRef<'_, C> {
    fn etat(&mut self, t_us: u64, e: &Etat) {
        self.0.etat(t_us, e);
    }
    fn tension(&mut self, v: Option<f64>) {
        self.0.tension(v);
    }
    fn cut_reason(&self) -> Option<controle::safety::CutReason> {
        self.0.cut_reason()
    }
    fn pas(&mut self, m: &SimMesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        self.0.pas(m, radio, aide)
    }
}

fn make_noyau<const F: u32>(
    drone: &ParamsDrone,
    angles: [f64; 3],
    battery: Option<BatteryLimits>,
    kind: KernelKind,
) -> Option<Noyau<F>> {
    let mut n = match battery {
        Some(lim) => Noyau::with_battery(drone, angles, lim)?,
        None => Noyau::new(drone, angles)?,
    };
    if kind == KernelKind::PresentTuned {
        n = n.with_gains(present_tuned_gains(drone))?;
    }
    Some(n)
}

fn dispatch_kernel<const F: u32>(
    spec: &FlightSpec,
    kind: KernelKind,
    extra_delay_ticks: usize,
    drop_rpm: bool,
) -> FlightDiag {
    let Some(noyau) = make_noyau::<F>(
        spec.essai.drone,
        spec.essai.depart.angles(),
        spec.battery_limits,
        kind,
    ) else {
        return FlightDiag {
            res: FlightResult {
                crashed: true,
                ..FlightResult::default()
            },
            knock: KnockDetail {
                fell: true,
                ..KnockDetail::default()
            },
            sim_timeouts: 0,
            sim_aborted: false,
        };
    };
    let mut wrapped = DelayWrapper::new(NoRpmWrapper::new(noyau, drop_rpm), extra_delay_ticks);
    let inner = MutRef(&mut wrapped);
    let mut late = LateWrapper::new(inner, spec.late);
    let mut acc = MetricsAcc::new(spec, F);

    if let Some(knock) = spec.knock {
        run_knock_loop(spec, F, knock, &mut late, &mut acc);
    } else {
        let res = simuler(&spec.essai, F, &mut late, &spec.pilote, None, |tour| {
            acc.observe(tour.t_us, tour.avant, tour.apres, tour.radio, tour.sortie);
        });
        if res.is_err() {
            acc.crashed = true;
        }
    }
    acc.finish_diag()
}

/// Run one flight using `Noyau<F>` and return full diagnostics.
pub fn run_kernel_flight_diag(
    spec: &FlightSpec,
    kind: KernelKind,
    hz: u32,
    extra_delay_ticks: usize,
    drop_rpm: bool,
) -> FlightDiag {
    match hz {
        400 => dispatch_kernel::<400>(spec, kind, extra_delay_ticks, drop_rpm),
        1000 => dispatch_kernel::<1000>(spec, kind, extra_delay_ticks, drop_rpm),
        2000 => dispatch_kernel::<2000>(spec, kind, extra_delay_ticks, drop_rpm),
        4000 => dispatch_kernel::<4000>(spec, kind, extra_delay_ticks, drop_rpm),
        8000 => dispatch_kernel::<8000>(spec, kind, extra_delay_ticks, drop_rpm),
        _ => FlightDiag {
            res: FlightResult {
                crashed: true,
                ..FlightResult::default()
            },
            knock: KnockDetail {
                fell: true,
                ..KnockDetail::default()
            },
            sim_timeouts: 0,
            sim_aborted: false,
        },
    }
}

/// Run one flight using `Noyau<F>` with optional extra output delay and optional RPM blackout.
pub fn run_kernel_flight(
    spec: &FlightSpec,
    kind: KernelKind,
    hz: u32,
    extra_delay_ticks: usize,
    drop_rpm: bool,
) -> FlightResult {
    run_kernel_flight_diag(spec, kind, hz, extra_delay_ticks, drop_rpm).res
}

#[cfg(test)]
mod tests {
    use super::*;
    use contest::present::CascadeGains;
    use contest::sim::{run_flight, ControllerKind};
    use simu::params_generes::{GRAND_DRONE, PETIT_DRONE};

    fn tuned_cascade(drone: &ParamsDrone) -> CascadeGains {
        let g = present_tuned_gains(drone);
        CascadeGains {
            angle_kp: g.angle_kp,
            kp: g.kp,
            ki: g.ki,
            kd: g.kd,
            yaw_kp: g.yaw_kp,
            yaw_ki: g.yaw_ki,
            d_clamp: 0.065,
        }
    }

    fn assert_close(label: &str, a: FlightResult, b: FlightResult) {
        assert_eq!(a.crashed, b.crashed, "{label}: crashed mismatch");
        assert!(
            (a.gust_err_deg - b.gust_err_deg).abs() < 1e-9,
            "{label}: gust_err {} vs {}",
            a.gust_err_deg,
            b.gust_err_deg
        );
        assert!(
            (a.delay_ms - b.delay_ms).abs() < 1e-9,
            "{label}: delay_ms {} vs {}",
            a.delay_ms,
            b.delay_ms
        );
        assert!(
            (a.delay_old_ms - b.delay_old_ms).abs() < 1e-9,
            "{label}: delay_old_ms {} vs {}",
            a.delay_old_ms,
            b.delay_old_ms
        );
        assert!(
            (a.overshoot_pct - b.overshoot_pct).abs() < 1e-9,
            "{label}: overshoot {} vs {}",
            a.overshoot_pct,
            b.overshoot_pct
        );
        assert!(
            (a.wobble_rad_s - b.wobble_rad_s).abs() < 1e-9,
            "{label}: wobble {} vs {}",
            a.wobble_rad_s,
            b.wobble_rad_s
        );
        assert!(
            (a.motor_act_du_ms - b.motor_act_du_ms).abs() < 1e-9,
            "{label}: motor_act {} vs {}",
            a.motor_act_du_ms,
            b.motor_act_du_ms
        );
    }

    #[test]
    fn local_runner_matches_contest_sim_exact() {
        let groups = [
            Group::Gust,
            Group::Step,
            Group::DescentReal,
            Group::Knock,
            Group::LowBat,
            Group::WeakMotor,
            Group::LateRead,
        ];
        for drone in [&GRAND_DRONE, &PETIT_DRONE] {
            for hz in [1000u32, 2000] {
                for g in groups {
                    let spec = FlightSpec::sample(drone, 0xD100_0042, g, 0, hz);

                    let ours_p = run_kernel_flight(&spec, KernelKind::Present, hz, 0, false);
                    let ref_p = run_flight(&spec, ControllerKind::Present, hz);
                    assert_close(
                        &format!("{} {}Hz {} Present", drone.nom, hz, g.name()),
                        ours_p,
                        ref_p,
                    );

                    let ours_t = run_kernel_flight(&spec, KernelKind::PresentTuned, hz, 0, false);
                    let ref_t = run_flight(
                        &spec,
                        ControllerKind::PresentTuned(tuned_cascade(drone)),
                        hz,
                    );
                    assert_close(
                        &format!("{} {}Hz {} PresentTuned", drone.nom, hz, g.name()),
                        ours_t,
                        ref_t,
                    );
                }
            }
        }
    }

    #[test]
    fn diag_separates_fell_and_shaking_and_matches_flight_result() {
        let groups = [
            Group::Gust,
            Group::Step,
            Group::DescentReal,
            Group::Knock,
            Group::LowBat,
            Group::WeakMotor,
            Group::LateRead,
        ];
        for drone in [&GRAND_DRONE, &PETIT_DRONE] {
            for g in groups {
                let spec = FlightSpec::sample(drone, 0xD102_0000, g, 0, 1000);
                let diag = run_kernel_flight_diag(&spec, KernelKind::Present, 1000, 0, false);
                let res = run_kernel_flight(&spec, KernelKind::Present, 1000, 0, false);
                assert_close("diag vs res", diag.res, res);
                assert_eq!(
                    diag.knock.fell || diag.knock.still_shaking,
                    diag.res.crashed,
                    "{} {}: fell={} shaking={} crashed={}",
                    drone.nom,
                    g.name(),
                    diag.knock.fell,
                    diag.knock.still_shaking,
                    diag.res.crashed
                );
                if g == Group::Knock {
                    assert!(
                        diag.knock.rms_omega_pre.is_finite() && diag.knock.rms_omega_pre >= 0.0
                    );
                    assert!(
                        diag.knock.rms_omega_end.is_finite() && diag.knock.rms_omega_end >= 0.0
                    );
                }
            }
        }
    }
}
