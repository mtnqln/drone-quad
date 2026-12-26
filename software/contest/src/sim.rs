//! Simulation runner adapting any `ControlLaw` inside `Shell<F, C>` to `simu`.

use crate::{
    classic::{ClassicLaw, ClassicParams},
    fleets::{FlightSpec, Group, KnockSpec, LateReadSpec, StepEdge},
    hard::{warm_up, Later, Setup},
    indi::{DronePrior, IndiAdaptLaw, IndiLaw, IndiParams},
    lab::{LabLaw, LabParams},
    present::{predictor_gains, present, CascadeGains, TunedCascadeLaw},
    shell::{ControlLaw, Shell},
};
use controle::{guard, Mesures as VolMesures, Profil};
use simu::{
    alea::Alea,
    boucle::{simuler, RETARD_MAX},
    capteurs::{Capteurs, Radio},
    controleur::{bande_regime, Consigne, Controleur, Mesures as SimMesures, Mode, Sortie},
    effects::{Battery, Wind},
    modele::{Dynamique, Etat},
    params::ParamsDrone,
};
use std::f64::consts::TAU;

/// Compute analytical `DronePrior` for INDI controllers from `ParamsDrone`.
pub fn drone_prior(drone: &'static ParamsDrone, hz: u32) -> DronePrior {
    let f_max = drone.poussee_max_moteur_n.min(drone.poussee_max_chassis_n);
    let [ix, iy, iz] = drone.inertie_kg_m2;
    let l = drone.bras_levier_xy_m;
    let k_tau = drone.ratio_couple_poussee_m;
    let g0 = [
        (4.0 * l * f_max / ix) as f32,
        (4.0 * l * f_max / iy) as f32,
        (4.0 * k_tau * f_max / iz) as f32,
    ];
    let tau0 = drone.constante_temps_moteur_s as f32;
    let notch_hz = drone.filtre_coupe_bande_hz as f32;
    let rpm_band = bande_regime(drone, hz);
    DronePrior::new(g0, tau0, notch_hz, rpm_band)
}

#[derive(Clone, Copy, Debug)]
pub enum ControllerKind {
    Present,
    PredictorGains,
    PresentTuned(CascadeGains),
    Classic(ClassicParams),
    Indi(IndiParams),
    IndiAdapt(IndiParams),
    /// The real kernel of `software/vol`, with its two stages of gains.
    Kernel(Setup),
    /// The law with switches of issue 278. With `true`, today's gains fly first and after a knock.
    Lab(LabParams, bool),
}

impl ControllerKind {
    pub fn name(self) -> &'static str {
        match self {
            ControllerKind::Present => "Present",
            ControllerKind::PredictorGains => "PredictorGains",
            ControllerKind::PresentTuned(_) => "PresentTuned",
            ControllerKind::Classic(_) => "Classic",
            ControllerKind::Indi(_) => "Indi",
            ControllerKind::IndiAdapt(_) => "IndiAdapt",
            ControllerKind::Kernel(_) => "Kernel",
            ControllerKind::Lab(..) => "Lab",
        }
    }
}

/// Any controller behind one type.
pub struct Any(Box<dyn Controleur>);

impl Controleur for Any {
    fn tension(&mut self, v: Option<f64>) {
        self.0.tension(v);
    }
    fn cut_reason(&self) -> Option<controle::safety::CutReason> {
        self.0.cut_reason()
    }
    fn pas(&mut self, m: &SimMesures, r: Option<Consigne>, a: Option<Consigne>) -> Sortie {
        self.0.pas(m, r, a)
    }
}

impl ControllerKind {
    /// The controller for the hard flights: the kernel or the classic one.
    pub fn controller<const F: u32>(&self, drone: &ParamsDrone, angles: [f64; 3]) -> Any {
        fn shell<const F: u32, C: ControlLaw + 'static>(
            drone: &ParamsDrone,
            angles: [f64; 3],
            law: C,
        ) -> Any {
            let shell = Shell::<F, C>::initialiser(make_profil::<F>(drone, angles), law)
                .expect("valid profile")
                .with_soft_descent();
            Any(Box::new(ShellCtrl {
                shell,
                tension_v: None,
            }))
        }
        match self {
            Self::Kernel(s) => Any(Box::new(s.kernel::<F>(drone, angles))),
            Self::Classic(p) => shell::<F, _>(drone, angles, ClassicLaw::new(*p)),
            Self::Lab(p, staged) => shell::<F, _>(drone, angles, LabLaw::new(*p, *staged)),
            Self::PresentTuned(g) => shell::<F, _>(drone, angles, TunedCascadeLaw::new(*g)),
            _ => shell::<F, _>(drone, angles, present()),
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct FlightResult {
    pub crashed: bool,
    pub gust_err_deg: f64,
    pub delay_ms: f64,
    pub overshoot_pct: f64,
    /// Time to turn 80 % of the way to the pilot's angle (700 ms if never, the length of a step). Not in the score.
    pub rise_ms: f64,
    pub wobble_rad_s: f64,
    pub motor_act_du_ms: f64,
    pub angle_err_deg: f64,
    pub fell_back: bool,
    pub adapt_updates: u32,
    pub g_hat_ratio: f64,
    pub tau_hat_s: f64,
}

fn make_profil<const F: u32>(p: &ParamsDrone, angles: [f64; 3]) -> Profil {
    let fraction = if p.nom == "grand-drone" { 0.746 } else { 0.744 };
    Profil {
        gaz_descente: (p.commande_equilibre() * fraction) as f32,
        angles: angles.map(|x| x as f32),
        drag: (p.trainee_lineaire_n_s_m / p.masse_totale_kg) as f32,
        frequence: p.filtre_coupe_bande_hz as f32,
        bande: bande_regime(p, F),
    }
}

fn map_mode(m: guard::Mode) -> Mode {
    match m {
        guard::Mode::Idle => Mode::Repos,
        guard::Mode::Pilot => Mode::Pilote,
        guard::Mode::Descent => Mode::Descente,
        guard::Mode::Cut => Mode::Coupure,
        guard::Mode::Stop => Mode::Arret,
    }
}

struct ShellCtrl<const F: u32, C: ControlLaw> {
    shell: Shell<F, C>,
    tension_v: Option<f32>,
}

impl<const F: u32, C: ControlLaw> ShellCtrl<F, C> {
    fn new(spec: &FlightSpec, law: C) -> Option<Self> {
        let mut shell = Shell::initialiser(
            make_profil::<F>(spec.essai.drone, spec.essai.depart.angles()),
            law,
        )?
        .with_soft_descent();
        if let Some(limits) = spec.battery_limits {
            shell.set_battery(limits)?;
        }
        Some(Self {
            shell,
            tension_v: None,
        })
    }
}

impl<const F: u32, C: ControlLaw> Controleur for ShellCtrl<F, C> {
    fn tension(&mut self, v: Option<f64>) {
        self.tension_v = v.map(|x| x as f32);
    }

    fn pas(&mut self, m: &SimMesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let req = |c: Consigne| guard::Request {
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
            mode: map_mode(s.mode),
            aide_suivie: s.assisted,
            regime_suivi: s.regime_suivi,
        }
    }
}

/// Wrapper that injects bounded IMU zero-order holds strictly within `Shell`'s 2.5 ms limit.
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
    peak_signed: f64,
    saw_angle: bool,
    first_angle: Option<f64>,
    rise_us: Option<u64>,
}

impl StepTracker {
    fn new(edge: StepEdge) -> Self {
        Self {
            edge,
            base_omega: None,
            samples: Vec::new(),
            peak_signed: f64::NEG_INFINITY,
            saw_angle: false,
            first_angle: None,
            rise_us: None,
        }
    }

    fn rise_ms(&self) -> Option<f64> {
        (self.edge.axis < 2 && self.edge.end_us > self.edge.start_us)
            .then(|| self.rise_us.map_or(700.0, |t| t as f64 * 1e-3))
    }

    fn observe(&mut self, t_us: u64, angles: [f64; 3], omega: [f64; 3]) {
        if self.edge.end_us <= self.edge.start_us || t_us < self.edge.start_us {
            return;
        }
        let axis = self.edge.axis;
        if t_us <= self.edge.start_us + 400_000 {
            let base = *self.base_omega.get_or_insert(omega[axis]);
            let delta = (omega[axis] - base).abs();
            self.samples.push((t_us - self.edge.start_us, delta));
        }
        if t_us <= self.edge.end_us && axis < 2 {
            let from = *self.first_angle.get_or_insert(angles[axis]);
            let done = (angles[axis] - from) / (self.edge.target - from);
            if done >= 0.8 && self.rise_us.is_none() {
                self.rise_us = Some(t_us - self.edge.start_us);
            }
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

        if self.group == Some(Group::Knock) && t_us >= self.duree_us.saturating_sub(500_000) {
            self.knock_max_tilt_end = self.knock_max_tilt_end.max(tilt);
            let [wx, wy, wz] = avant.omega;
            self.knock_omega_sq_end += (wx * wx + wy * wy + wz * wz) / 3.0;
            self.knock_n_end += 1;
        }
    }

    fn finish(mut self) -> FlightResult {
        if self.group == Some(Group::Knock) {
            let rms_w = if self.knock_n_end > 0 {
                (self.knock_omega_sq_end / self.knock_n_end as f64).sqrt()
            } else {
                f64::INFINITY
            };
            let recovered = !self.stopped_or_cut
                && !self.impacted
                && self.last_z >= 0.5
                && self.knock_max_tilt_end <= 45.0_f64.to_radians()
                && rms_w <= 0.5;
            self.crashed = !recovered;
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

        let rises: Vec<f64> = self.steps.iter().filter_map(StepTracker::rise_ms).collect();
        let rise_ms = rises.iter().sum::<f64>() / rises.len().max(1) as f64;

        let wobble_rad_s = if matches!(self.group, Some(Group::Descent | Group::DescentReal))
            && self.wobble_n > 0
        {
            (self.wobble_sq / self.wobble_n as f64).sqrt()
        } else {
            0.0
        };

        // Unit: (1000 * dm) / (1000 * dt_s) = dm / dt_s (permille / ms).
        let motor_act_du_ms = if self.motor_n > 0 {
            (self.motor_dm_sq / self.motor_n as f64).sqrt() / self.dt_s
        } else {
            0.0
        };

        FlightResult {
            crashed: self.crashed,
            gust_err_deg: err_deg,
            delay_ms,
            overshoot_pct,
            rise_ms,
            wobble_rad_s,
            motor_act_du_ms,
            angle_err_deg: err_deg,
            ..FlightResult::default()
        }
    }
}

/// Knock simulation loop reusing `simu`'s exact physics, sensor, wind, and battery models.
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
        // Synthetic 5 ms clipped accelerometer impact spike at the collision.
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

/// Flies one spec, after a calm flight if it is `warm`. Gives the controller back.
fn fly<const F: u32, C: Controleur>(spec: &FlightSpec, ctrl: C) -> (FlightResult, C) {
    let mut spec = *spec;
    let ctrl = if spec.warm {
        warm_up(&mut spec.essai, &mut spec.pilote, F, ctrl)
    } else {
        Later(ctrl, 0)
    };
    let mut wrapped = LateWrapper::new(ctrl, spec.late);
    let mut acc = MetricsAcc::new(&spec, F);
    acc.impacted = spec.essai.depart.au_sol;
    acc.crashed = acc.impacted;

    if let Some(knock) = spec.knock {
        run_knock_loop(&spec, F, knock, &mut wrapped, &mut acc);
    } else {
        let res = simuler(&spec.essai, F, &mut wrapped, &spec.pilote, None, |tour| {
            acc.observe(tour.t_us, tour.avant, tour.apres, tour.radio, tour.sortie);
        });
        if res.is_err() {
            acc.crashed = true;
        }
    }
    (acc.finish(), wrapped.inner.0)
}

fn run_with_law<const F: u32, C: ControlLaw>(
    spec: &FlightSpec,
    law: C,
    extract_adapt: impl FnOnce(&C) -> (bool, u32, f64, f64),
) -> FlightResult {
    let Some(shell_ctrl) = ShellCtrl::<F, C>::new(spec, law) else {
        return FlightResult {
            crashed: true,
            ..FlightResult::default()
        };
    };
    let (mut out, ctrl) = fly::<F, _>(spec, shell_ctrl);
    let (fell_back, adapt_updates, g_hat_ratio, tau_hat_s) = extract_adapt(ctrl.shell.law());
    out.fell_back = fell_back;
    out.adapt_updates = adapt_updates;
    out.g_hat_ratio = g_hat_ratio;
    out.tau_hat_s = tau_hat_s;
    out
}

fn run_kernel<const F: u32>(spec: &FlightSpec, setup: &Setup) -> FlightResult {
    let e = &spec.essai;
    let mut kernel = setup.kernel::<F>(e.drone, e.depart.angles());
    if let Some(limits) = spec.battery_limits {
        kernel = kernel.battery_limits(limits).expect("valid limits");
    }
    fly::<F, _>(spec, kernel).0
}

fn dispatch_law<const F: u32>(spec: &FlightSpec, kind: ControllerKind) -> FlightResult {
    let none = |_: &TunedCascadeLaw| (false, 0, 1.0, 0.0);
    match kind {
        ControllerKind::Kernel(setup) => run_kernel::<F>(spec, &setup),
        ControllerKind::Present => run_with_law::<F, _>(spec, present(), none),
        ControllerKind::PredictorGains => run_with_law::<F, _>(spec, predictor_gains(), none),
        ControllerKind::PresentTuned(g) => {
            run_with_law::<F, _>(spec, TunedCascadeLaw::new(g), none)
        }
        ControllerKind::Classic(p) => {
            run_with_law::<F, _>(spec, ClassicLaw::new(p), |_| (false, 0, 1.0, 0.0))
        }
        ControllerKind::Lab(p, staged) => {
            run_with_law::<F, _>(spec, LabLaw::new(p, staged), |_| (false, 0, 0.0, 0.0))
        }
        ControllerKind::Indi(p) => {
            let prior = drone_prior(spec.essai.drone, F);
            run_with_law::<F, _>(spec, IndiLaw::new(prior, p), |_| (false, 0, 1.0, 0.0))
        }
        ControllerKind::IndiAdapt(p) => {
            let prior = drone_prior(spec.essai.drone, F);
            let f_max = spec
                .essai
                .drone
                .poussee_max_moteur_n
                .min(spec.essai.drone.poussee_max_chassis_n);
            let g0_roll = (4.0 * spec.essai.drone.bras_levier_xy_m * f_max
                / spec.essai.drone.inertie_kg_m2[0]) as f32;
            run_with_law::<F, _>(spec, IndiAdaptLaw::new(prior, p), |law| {
                let g_ratio = if g0_roll > 0.0 {
                    f64::from(law.g_hat()[0] / g0_roll)
                } else {
                    1.0
                };
                (
                    law.fell_back(),
                    law.updates(),
                    g_ratio,
                    f64::from(law.tau_hat()),
                )
            })
        }
    }
}

/// Run a single flight at `hz` (supports 400, 1000, 2000, 4000, 8000 Hz).
pub fn run_flight(spec: &FlightSpec, kind: ControllerKind, hz: u32) -> FlightResult {
    match hz {
        400 => dispatch_law::<400>(spec, kind),
        1000 => dispatch_law::<1000>(spec, kind),
        2000 => dispatch_law::<2000>(spec, kind),
        4000 => dispatch_law::<4000>(spec, kind),
        8000 => dispatch_law::<8000>(spec, kind),
        _ => FlightResult {
            crashed: true,
            ..FlightResult::default()
        },
    }
}

/// Run a fleet of flights across `jobs` threads (clamped to `1..=5`), preserving input order.
pub fn run_fleet(
    specs: &[FlightSpec],
    kind: ControllerKind,
    hz: u32,
    jobs: usize,
) -> Vec<FlightResult> {
    use std::sync::atomic::{AtomicUsize, Ordering};
    let n = specs.len();
    if n == 0 {
        return Vec::new();
    }
    let threads = jobs.clamp(1, 5).min(n);
    if threads == 1 {
        return specs.iter().map(|s| run_flight(s, kind, hz)).collect();
    }
    let next = AtomicUsize::new(0);
    let mut indexed: Vec<(usize, FlightResult)> = std::thread::scope(|s| {
        let workers: Vec<_> = (0..threads)
            .map(|_| {
                s.spawn(|| {
                    let mut local = Vec::new();
                    loop {
                        let i = next.fetch_add(1, Ordering::Relaxed);
                        if i >= n {
                            return local;
                        }
                        local.push((i, run_flight(&specs[i], kind, hz)));
                    }
                })
            })
            .collect();
        workers
            .into_iter()
            .flat_map(|w| w.join().expect("contest worker thread panicked"))
            .collect()
    });
    indexed.sort_unstable_by_key(|(i, _)| *i);
    indexed.into_iter().map(|(_, r)| r).collect()
}
