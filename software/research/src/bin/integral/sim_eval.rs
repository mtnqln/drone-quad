#![allow(dead_code)]
//! Evaluation helpers mirroring `contest/src/sim.rs` metrics for the 7 groups of issue 291
//! and 6 adversarial attacks, supporting both `controle::Vol` (`f32`), `fixed::Kernel` (`i32`),
//! and the private `mirror::Shell` for Step 1–2 diagnosis.

use crate::fleets::{FlightSpec, Group, KnockSpec, LateReadSpec, StepEdge};
use crate::mirror::{ControlLaw, Shell};
use controle::{
    battery::BatteryLimits,
    guard::{Mode as VolMode, Request},
    Mesures as VolMesures, Profil,
};
use core::f64::consts::TAU;
use fixed::{Command, Kernel, Mode as FixMode, Sample, Settings};
use simu::{
    alea::Alea,
    boucle::{simuler, RETARD_MAX},
    capteurs::{Capteurs, Radio},
    controleur::{bande_regime, Consigne, Controleur, Mesures as SimMesures, Mode, Noyau, Sortie},
    effects::{Battery, Wind},
    modele::{Dynamique, Etat},
    params::ParamsDrone,
};

#[derive(Clone, Copy, Debug, Default)]
pub struct FlightResult {
    pub crashed: bool,
    pub fell: bool,
    pub shake: bool,
    pub stopped_or_cut: bool,
    pub impacted: bool,
    pub delay_ms: f64,
    /// Time to cover half of the way to the commanded angle (yaw: half of the commanded rate).
    pub halfway_ms: f64,
    pub overshoot_pct: f64,
    pub wobble_rad_s: f64,
    pub motor_act_du_ms: f64,
    pub angle_err_deg: f64,
    pub max_dm: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct GroupSummary {
    pub n: usize,
    pub crashes: usize,
    pub fell: usize,
    pub shake: usize,
    pub err_deg: f64,
    pub delay_ms: f64,
    pub overshoot_pct: f64,
    pub wobble_rad_s: f64,
    pub motor_act_du_ms: f64,
    pub max_dm: f64,
}

pub fn summarize(xs: &[FlightResult]) -> GroupSummary {
    let n = xs.len();
    if n == 0 {
        return GroupSummary::default();
    }
    let inv = 1.0 / n as f64;
    GroupSummary {
        n,
        crashes: xs.iter().filter(|r| r.crashed).count(),
        fell: xs.iter().filter(|r| r.fell).count(),
        shake: xs.iter().filter(|r| r.shake).count(),
        err_deg: xs.iter().map(|r| r.angle_err_deg).sum::<f64>() * inv,
        delay_ms: xs.iter().map(|r| r.delay_ms).sum::<f64>() * inv,
        overshoot_pct: xs.iter().map(|r| r.overshoot_pct).sum::<f64>() * inv,
        wobble_rad_s: xs.iter().map(|r| r.wobble_rad_s).sum::<f64>() * inv,
        motor_act_du_ms: xs.iter().map(|r| r.motor_act_du_ms).sum::<f64>() * inv,
        max_dm: xs.iter().map(|r| r.max_dm).fold(0.0, f64::max),
    }
}

pub fn make_profil<const F: u32>(p: &ParamsDrone, angles: [f64; 3]) -> Profil {
    let fraction = if p.nom == "grand-drone" { 0.746 } else { 0.744 };
    Profil {
        gaz_descente: (p.commande_equilibre() * fraction) as f32,
        angles: angles.map(|x| x as f32),
        drag: (p.trainee_lineaire_n_s_m / p.masse_totale_kg) as f32,
        frequence: p.filtre_coupe_bande_hz as f32,
        bande: bande_regime(p, F),
    }
}

pub fn map_vol_mode(m: VolMode) -> Mode {
    match m {
        VolMode::Idle => Mode::Repos,
        VolMode::Pilot => Mode::Pilote,
        VolMode::Descent => Mode::Descente,
        VolMode::Cut => Mode::Coupure,
        VolMode::Stop => Mode::Arret,
    }
}

pub fn map_fix_mode(m: FixMode) -> Mode {
    match m {
        FixMode::Idle => Mode::Repos,
        FixMode::Pilot => Mode::Pilote,
        FixMode::Descent => Mode::Descente,
        FixMode::Cut => Mode::Coupure,
        FixMode::Stop => Mode::Arret,
    }
}

pub struct LateWrapper<C: Controleur> {
    pub inner: C,
    late: Option<LateReadSpec>,
    held: Option<(u64, [f64; 3], [f64; 3])>,
}

impl<C: Controleur> LateWrapper<C> {
    pub fn new(inner: C, late: Option<LateReadSpec>) -> Self {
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

struct MetricsAcc {
    group: Option<Group>,
    duree_us: u64,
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
    max_dm: f64,
    steps: [StepTracker; 4],
    knock_max_tilt_end: f64,
    knock_omega_sq_end: f64,
    knock_n_end: u64,
    last_z: f64,
}

impl MetricsAcc {
    fn new(spec: &FlightSpec, hz: u32) -> Self {
        Self {
            group: spec.group,
            duree_us: spec.essai.duree_us,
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
            max_dm: 0.0,
            steps: spec.step_edges.map(StepTracker::new),
            knock_max_tilt_end: 0.0,
            knock_omega_sq_end: 0.0,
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
            if let Some(prev) = self.prev_motors {
                let mut d2 = 0.0;
                for (a, b) in sortie.moteurs.iter().zip(prev) {
                    let d = (a - b).abs();
                    self.max_dm = self.max_dm.max(d);
                    d2 += d * d;
                }
                self.motor_dm_sq += d2 * 0.25;
                self.motor_n += 1;
            }
            self.prev_motors = Some(sortie.moteurs);
        }

        if self.group == Some(Group::Knock) && t_us >= self.duree_us.saturating_sub(500_000) {
            self.knock_max_tilt_end = self.knock_max_tilt_end.max(tilt);
            let [wx, wy, wz] = avant.omega;
            self.knock_omega_sq_end += (wx * wx + wy * wy + wz * wz) / 3.0;
            self.knock_n_end += 1;
        }
    }

    fn finish(mut self) -> FlightResult {
        let mut fell = self.stopped_or_cut || self.impacted || self.crashed;
        let mut shake = false;
        if self.group == Some(Group::Knock) {
            let rms_w = if self.knock_n_end > 0 {
                (self.knock_omega_sq_end / self.knock_n_end as f64).sqrt()
            } else {
                f64::INFINITY
            };
            let is_fell = self.stopped_or_cut
                || self.impacted
                || self.last_z < 0.5
                || self.knock_max_tilt_end > 45.0_f64.to_radians();
            let is_shake = !is_fell && rms_w > 0.5;
            fell = is_fell;
            shake = is_shake;
            self.crashed = is_fell || is_shake;
        }

        let err_deg = if self.angle_err_n > 0 {
            (self.angle_err_sq / self.angle_err_n as f64)
                .sqrt()
                .to_degrees()
        } else {
            90.0
        };

        let delay_ms = if self.group == Some(Group::Step) {
            let mut sum = 0.0;
            let mut cnt = 0.0;
            for s in &self.steps {
                if s.edge.end_us > s.edge.start_us {
                    sum += s.delay_ms();
                    cnt += 1.0;
                }
            }
            if cnt > 0.0 {
                sum / cnt
            } else {
                200.0
            }
        } else {
            0.0
        };
        let halfway_ms = if self.group == Some(Group::Step) {
            let mut sum = 0.0;
            let mut cnt = 0.0;
            for s in &self.steps {
                if s.edge.end_us > s.edge.start_us {
                    sum += s.halfway.map_or(400.0, |t| t as f64 * 1e-3);
                    cnt += 1.0;
                }
            }
            if cnt > 0.0 {
                sum / cnt
            } else {
                200.0
            }
        } else {
            0.0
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

        FlightResult {
            crashed: self.crashed,
            fell,
            shake,
            stopped_or_cut: self.stopped_or_cut,
            impacted: self.impacted,
            delay_ms,
            halfway_ms,
            overshoot_pct,
            wobble_rad_s,
            motor_act_du_ms,
            angle_err_deg: err_deg,
            max_dm: self.max_dm,
        }
    }
}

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

pub fn run_ctrl_flight(spec: &FlightSpec, hz: u32, ctrl: impl Controleur) -> FlightResult {
    let mut wrapped = LateWrapper::new(ctrl, spec.late);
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
    acc.finish()
}

pub struct MirrorCtrl<const F: u32, C: ControlLaw> {
    pub shell: Shell<F, C>,
    tension_v: Option<f32>,
}

impl<const F: u32, C: ControlLaw> MirrorCtrl<F, C> {
    pub fn new(
        drone: &ParamsDrone,
        angles: [f64; 3],
        battery: Option<BatteryLimits>,
        law: C,
    ) -> Self {
        let mut shell = Shell::initialiser(make_profil::<F>(drone, angles), law)
            .expect("valid shell")
            .with_soft_descent();
        if let Some(lim) = battery {
            shell.set_battery(lim).expect("valid battery");
        }
        Self {
            shell,
            tension_v: None,
        }
    }
}

impl<const F: u32, C: ControlLaw> Controleur for MirrorCtrl<F, C> {
    fn cut_reason(&self) -> Option<controle::safety::CutReason> {
        self.shell.cut_reason()
    }
    fn tension(&mut self, v: Option<f64>) {
        self.tension_v = v.map(|x| x as f32);
    }

    fn pas(&mut self, m: &SimMesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let req = |c: Consigne| Request {
            age_us: c.age_us,
            enabled: c.active,
            axes: c.axes.map(|x| x as f32),
            throttle: c.gaz as f32,
        };
        let s = self.shell.pas_battery(
            VolMesures {
                temps_us: m.temps_us,
                imu_us: m.imu_us,
                gyro: m.gyro.map(|x| x as f32),
                accel: m.accel.map(|x| x as f32),
                rpm: m.regime.map(|r| (m.temps_us, r as f32)),
                aide_demandee: m.aide_demandee,
            },
            radio.map(req),
            aide.map(req),
            self.tension_v,
        );
        Sortie {
            moteurs: s.moteurs.map(f64::from),
            angles: s.angles.map(f64::from),
            mode: map_vol_mode(s.mode),
            aide_suivie: s.assisted,
            regime_suivi: s.regime_suivi,
        }
    }
}

pub struct FixedCtrl {
    kernel: Kernel,
    battery_mv: Option<u16>,
    use_battery: bool,
}

impl FixedCtrl {
    pub fn new(drone: &ParamsDrone, hz: u32, use_battery: bool) -> Self {
        let fraction = if drone.nom == "grand-drone" {
            0.746
        } else {
            0.744
        };
        let cfg = Settings {
            hz,
            descent: (2000.0 * fraction * drone.commande_equilibre()).round() as u16,
            drag_milli: (1000.0 * drone.trainee_lineaire_n_s_m / drone.masse_totale_kg).round()
                as u16,
            soft_descent: true,
        };
        Self {
            kernel: Kernel::new(&cfg),
            battery_mv: None,
            use_battery,
        }
    }
}

impl Controleur for FixedCtrl {
    fn tension(&mut self, v: Option<f64>) {
        self.battery_mv = if self.use_battery {
            v.map(|x| (x * 1000.0).round().clamp(0.0, u16::MAX as f64) as u16)
        } else {
            None
        };
    }

    fn pas(&mut self, m: &SimMesures, radio: Option<Consigne>, _: Option<Consigne>) -> Sortie {
        let imu = Sample {
            time_us: m.temps_us,
            imu_us: m.imu_us,
            gyro: m
                .gyro
                .map(|x| (x * 1024.0).round().clamp(-32768.0, 32767.0) as i16),
            accel: m
                .accel
                .map(|x| (x * 200.0).round().clamp(-32768.0, 32767.0) as i16),
            gyro_valid: m.gyro.into_iter().all(f64::is_finite),
            accel_valid: m.accel.into_iter().all(f64::is_finite),
            battery_mv: self.battery_mv,
        };
        let cmd = radio.map(|p| Command {
            age_us: p.age_us,
            enabled: p.active,
            axes: p
                .axes
                .map(|x| (x * 1000.0).round().clamp(-32768.0, 32767.0) as i16),
            throttle: (p.gaz * 2000.0).round().clamp(0.0, 2000.0) as u16,
        });
        let out = self.kernel.step(&imu, cmd);
        Sortie {
            moteurs: out.motors.map(|x| f64::from(x) / 2000.0),
            angles: out
                .angles_urad
                .unwrap_or([0; 3])
                .map(|x| f64::from(x) * 1e-6),
            mode: map_fix_mode(out.mode),
            aide_suivie: false,
            regime_suivi: false,
        }
    }
}

pub fn run_vol_real<const F: u32>(spec: &FlightSpec) -> FlightResult {
    let ctrl = match spec.battery_limits {
        Some(lim) => Noyau::<F>::with_battery(spec.essai.drone, spec.essai.depart.angles(), lim)
            .expect("valid noyau"),
        None => Noyau::<F>::new(spec.essai.drone, spec.essai.depart.angles()).expect("valid noyau"),
    };
    run_ctrl_flight(spec, F, ctrl)
}

pub fn run_fixed_real(spec: &FlightSpec, hz: u32) -> FlightResult {
    let ctrl = FixedCtrl::new(spec.essai.drone, hz, spec.battery_limits.is_some());
    run_ctrl_flight(spec, hz, ctrl)
}
