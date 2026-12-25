//! Rigid body with 6 degrees of freedom, first-order motors, RK4 integration.
//!
//! Same model as `modele.py`. Attitude stays in quaternion form between two steps: the
//! Python goes back through Euler angles, which is expensive and gives the same result.
use crate::{
    effects::Effects,
    params::ParamsDrone,
    params_generes::{GRAVITE_M_S2 as G, SIGNES_LACET, SIGNES_ROULIS, SIGNES_TANGAGE},
    V3, V4,
};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Etat {
    pub position: V3,
    pub vitesse: V3,
    /// Body to world, unit, in order w, x, y, z.
    pub q: V4,
    /// Body angular velocities, rad/s.
    pub omega: V3,
    /// Motor thrust from M1 to M4 in newtons, before ground effect and wash.
    pub poussees: V4,
    pub au_sol: bool,
}

impl Default for Etat {
    fn default() -> Self {
        Self {
            position: [0.0; 3],
            vitesse: [0.0; 3],
            q: [1.0, 0.0, 0.0, 0.0],
            omega: [0.0; 3],
            poussees: [0.0; 4],
            au_sol: true,
        }
    }
}

impl Etat {
    /// In flight, stationary, thrust equal to weight. Roll, pitch, yaw angles in rad.
    pub fn stationnaire(p: &ParamsDrone, altitude: f64, angles: V3) -> Self {
        Self {
            position: [0.0, 0.0, altitude],
            q: quaternion(angles),
            poussees: [p.poids_n() / 4.0; 4],
            au_sol: false,
            ..Self::default()
        }
    }
    /// Roll, pitch, yaw (rad), ZYX order.
    pub fn angles(&self) -> V3 {
        let [w, x, y, z] = self.q;
        [
            (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y)),
            (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin(),
            (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z)),
        ]
    }
    /// Cosine of the angle between the propeller axis and vertical.
    pub fn cos_inclinaison(&self) -> f64 {
        1.0 - 2.0 * (self.q[1] * self.q[1] + self.q[2] * self.q[2])
    }
    pub fn est_fini(&self) -> bool {
        let v = [self.position, self.vitesse, self.omega];
        v.iter().flatten().chain(&self.q).all(|x| x.is_finite())
    }
    fn poser(&mut self) {
        self.position[2] = 0.0;
        self.vitesse = [0.0; 3];
        self.omega = [0.0; 3];
        if self.q[1] != 0.0 || self.q[2] != 0.0 {
            self.q = quaternion([0.0, 0.0, self.angles()[2]]);
        }
        self.au_sol = true;
    }
}

pub fn quaternion([roulis, tangage, lacet]: V3) -> V4 {
    let (sr, cr) = (0.5 * roulis).sin_cos();
    let (sp, cp) = (0.5 * tangage).sin_cos();
    let (sy, cy) = (0.5 * lacet).sin_cos();
    [
        cy * cp * cr + sy * sp * sr,
        cy * cp * sr - sy * sp * cr,
        cy * sp * cr + sy * cp * sr,
        sy * cp * cr - cy * sp * sr,
    ]
}

fn unitaire(q: V4) -> V4 {
    let n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    let n = n2.sqrt();
    if n <= 0.0 || !n.is_finite() {
        return [1.0, 0.0, 0.0, 0.0];
    }
    let inv = 1.0 / n;
    [q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv]
}

/// Vertical body axis expressed in world.
fn axe_haut([w, x, y, z]: V4) -> V3 {
    [
        2.0 * (x * z + w * y),
        2.0 * (y * z - w * x),
        1.0 - 2.0 * (x * x + y * y),
    ]
}

fn monde_vers_corps([w, x, y, z]: V4, v: V3) -> V3 {
    let (x, y, z) = (-x, -y, -z);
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

fn plus<const N: usize>(a: [f64; N], k: f64, b: [f64; N]) -> [f64; N] {
    std::array::from_fn(|i| a[i] + k * b[i])
}

fn rk4<const N: usize>(a: [f64; N], s6: f64, k: [[f64; N]; 4]) -> [f64; N] {
    std::array::from_fn(|i| a[i] + s6 * (k[0][i] + 2.0 * k[1][i] + 2.0 * k[2][i] + k[3][i]))
}

#[derive(Clone, Copy)]
pub struct ParamsPhysique {
    pub masse: f64,
    pub inertie: V3,
    pub bras: f64,
    pub poussee_max_moteur: f64,
    pub poussee_max_chassis: f64,
    pub tau_moteur: f64,
    pub effects: Effects,
    pub ratio_couple: f64,
    pub trainee: f64,
    pub amortissement: f64,
    /// 1 for a healthy motor, less for a weakened motor.
    pub facteurs: V4,
    pub vent: V3,
    pub couple_parasite: V3,
}

impl ParamsPhysique {
    pub fn nominal(p: &ParamsDrone) -> Self {
        Self {
            masse: p.masse_totale_kg,
            inertie: p.inertie_kg_m2,
            bras: p.bras_levier_xy_m,
            poussee_max_moteur: p.poussee_max_moteur_n,
            poussee_max_chassis: p.poussee_max_chassis_n,
            tau_moteur: p.constante_temps_moteur_s,
            effects: Effects::default(),
            ratio_couple: p.ratio_couple_poussee_m,
            trainee: p.trainee_lineaire_n_s_m,
            amortissement: p.amortissement_angulaire,
            facteurs: [1.0; 4],
            vent: [0.0; 3],
            couple_parasite: [0.0; 3],
        }
    }
    pub(crate) fn response(&self, dt: f64, braking: bool) -> f64 {
        if self.tau_moteur == 0. {
            return 1.;
        }
        let tau = if braking && self.effects.slow_brake {
            2. * self.tau_moteur
        } else {
            self.tau_moteur
        };
        1. - (-dt / tau).exp()
    }

    fn valides(&self) -> bool {
        let positif = |x: f64| x.is_finite() && x > 0.0;
        positif(self.masse)
            && self.inertie.iter().all(|x| positif(*x))
            && positif(self.bras)
            && positif(self.poussee_max_moteur)
            && positif(self.poussee_max_chassis)
            && self.tau_moteur.is_finite()
            && self.tau_moteur >= 0.0
            && self.facteurs.iter().all(|x| x.is_finite() && *x >= 0.0)
            && self.trainee.is_finite()
            && self.trainee >= 0.0
            && self.amortissement.is_finite()
            && self.amortissement >= 0.0
            && self.ratio_couple.is_finite()
            && self
                .vent
                .iter()
                .chain(&self.couple_parasite)
                .all(|x| x.is_finite())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Erreur {
    /// Parameter, duration or time step out of domain.
    Parametre,
    /// Motor command not finite or outside [0, 1].
    Commande,
    /// Simulated state is no longer finite.
    Divergence,
}

/// The step is fixed at creation, which avoids two exponentials per step.
#[derive(Clone, Copy)]
pub struct Dynamique {
    p: ParamsPhysique,
    dt: f64,
    inv_masse: f64,
    drag_sur_masse: f64,
    max_poussee: f64,
    /// Share of thrust gap caught up in half a step and in one step.
    reponse: [f64; 2],
    braking: [f64; 2],
    etat: Etat,
    force: V3,
}

impl Dynamique {
    pub fn new(p: ParamsPhysique, etat: Etat, dt: f64) -> Result<Self, Erreur> {
        if !p.valides() || !(dt.is_finite() && dt > 0.0) || !etat.est_fini() {
            return Err(Erreur::Parametre);
        }
        let response = |braking| [0.5 * dt, dt].map(|s| p.response(s, braking));
        let mut etat = etat;
        let qn = etat.q.iter().map(|x| x * x).sum::<f64>().sqrt();
        if !(qn.is_finite() && qn > 0.0) {
            return Err(Erreur::Parametre);
        }
        if (qn - 1.0).abs() > 1e-12 {
            etat.q = etat.q.map(|x| x * (1.0 / qn));
        }
        etat.poussees = etat.poussees.map(|f| f.clamp(0.0, p.poussee_max_chassis));
        etat.position[2] = etat.position[2].max(0.0);
        etat.au_sol &= etat.position[2] <= 0.0;
        let mut d = Self {
            p,
            dt,
            inv_masse: 1.0 / p.masse,
            drag_sur_masse: p.trainee / p.masse,
            max_poussee: p.poussee_max_moteur.min(p.poussee_max_chassis),
            reponse: response(false),
            braking: response(true),
            etat,
            force: [0.0; 3],
        };
        d.force = d.force_specifique();
        Ok(d)
    }
    /// New air speed, world axes, m/s. It acts from the next step.
    pub fn set_wind(&mut self, wind: V3) -> Result<(), Erreur> {
        if !wind.iter().all(|x| x.is_finite()) {
            return Err(Erreur::Parametre);
        }
        self.p.vent = wind;
        Ok(())
    }
    pub fn etat(&self) -> &Etat {
        &self.etat
    }
    /// What a perfect accelerometer would measure, body frame, m/s².
    pub fn force(&self) -> V3 {
        self.force
    }

    fn force_specifique(&self) -> V3 {
        let (e, p) = (&self.etat, &self.p);
        if e.au_sol {
            return monde_vers_corps(e.q, [0.0, 0.0, G]);
        }
        let k = self.drag_sur_masse;
        let air = monde_vers_corps(
            e.q,
            [
                k * (e.vitesse[0] - p.vent[0]),
                k * (e.vitesse[1] - p.vent[1]),
                k * (e.vitesse[2] - p.vent[2]),
            ],
        );
        let poussee = (e.poussees[0] + e.poussees[1] + e.poussees[2] + e.poussees[3]) / p.masse;
        let gain = p.effects.lift(e.position, p.vent[2] - e.vitesse[2], p.bras);
        [-air[0], -air[1], poussee * gain - air[2]]
    }

    /// Derivatives of velocity, quaternion and rotation.
    #[inline(always)]
    fn derivees(&self, v: V3, q: V4, o: V3, poussee: f64, couple: V3) -> (V3, V4, V3) {
        let p = &self.p;
        let [w, x, y, z] = unitaire(q);
        let haut = axe_haut([w, x, y, z]);
        let inv = self.inv_masse;
        let a: V3 = [
            (haut[0] * poussee - p.trainee * (v[0] - p.vent[0])) * inv,
            (haut[1] * poussee - p.trainee * (v[1] - p.vent[1])) * inv,
            (haut[2] * poussee - p.trainee * (v[2] - p.vent[2])) * inv - G,
        ];
        let dq = [
            0.5 * (-x * o[0] - y * o[1] - z * o[2]),
            0.5 * (w * o[0] + y * o[2] - z * o[1]),
            0.5 * (w * o[1] - x * o[2] + z * o[0]),
            0.5 * (w * o[2] + x * o[1] - y * o[0]),
        ];
        let t = [
            couple[0] - p.amortissement * o[0],
            couple[1] - p.amortissement * o[1],
            couple[2] - p.amortissement * o[2],
        ];
        let [ix, iy, iz] = p.inertie;
        let d_o = [
            (t[0] - (iz - iy) * o[1] * o[2]) / ix,
            (t[1] - (ix - iz) * o[2] * o[0]) / iy,
            (t[2] - (iy - ix) * o[0] * o[1]) / iz,
        ];
        (a, dq, d_o)
    }

    /// Sum of thrusts and motor torque, without damping.
    #[inline(always)]
    fn effort(&self, f: V4, gain: f64) -> (f64, V3) {
        let p = &self.p;
        let somme = |s: [f64; 4]| s[0] * f[0] + s[1] * f[1] + s[2] * f[2] + s[3] * f[3];
        let couple = [
            gain * p.bras * somme(SIGNES_ROULIS) + p.couple_parasite[0],
            gain * p.bras * somme(SIGNES_TANGAGE) + p.couple_parasite[1],
            p.ratio_couple * somme(SIGNES_LACET) + p.couple_parasite[2],
        ];
        (gain * (f[0] + f[1] + f[2] + f[3]), couple)
    }

    /// Advances one step with constant commands from 0 to 1.
    pub fn pas(&mut self, commandes: V4) -> Result<(), Erreur> {
        self.pas_avec_force(commandes, true)
    }

    /// Same as `pas`, but skips refreshing `force()` when the caller will not read it.
    pub(crate) fn pas_avec_force(
        &mut self,
        commandes: V4,
        calculer_force: bool,
    ) -> Result<(), Erreur> {
        if !commandes.iter().all(|c| (0.0..=1.0).contains(c)) {
            return Err(Erreur::Commande);
        }
        let (p, dt, e) = (self.p, self.dt, self.etat);
        // Reuse the fault rig near the ramp, including its contact substeps.
        if p.effects.landing && e.position[2] + dt * e.vitesse[2].min(0.) <= 2. * p.bras + 0.1 {
            (self.etat, self.force) = crate::faults::landing_step(p, e, commandes, dt)?;
            return Ok(());
        }
        let max = self.max_poussee;
        let cible: V4 = [
            (commandes[0] * max * p.facteurs[0]).clamp(0.0, p.poussee_max_chassis),
            (commandes[1] * max * p.facteurs[1]).clamp(0.0, p.poussee_max_chassis),
            (commandes[2] * max * p.facteurs[2]).clamp(0.0, p.poussee_max_chassis),
            (commandes[3] * max * p.facteurs[3]).clamp(0.0, p.poussee_max_chassis),
        ];
        // An instantaneous motor has reached its target even at RK4 k1.
        let f0 = if p.tau_moteur == 0. {
            cible
        } else {
            e.poussees
        };
        let thrust = |stage: usize| {
            std::array::from_fn(|i| {
                let r = if p.effects.slow_brake && cible[i] < f0[i] {
                    self.braking[stage]
                } else {
                    self.reponse[stage]
                };
                f0[i] + r * (cible[i] - f0[i])
            })
        };
        let f_mid = thrust(0);
        let f_fin = thrust(1);
        self.etat.poussees = f_fin;

        // Hold the air correction over this tick. RPM and battery load still use motor thrust.
        let gain = p.effects.lift(e.position, p.vent[2] - e.vitesse[2], p.bras);
        let (t_fin, c_fin) = self.effort(f_fin, gain);
        if e.au_sol
            && e.position[2] <= 0.0
            && e.vitesse[2] <= 0.0
            && axe_haut(e.q)[2] * t_fin <= p.masse * G
        {
            self.etat.poser();
            self.force = [0.0, 0.0, G];
            return Ok(());
        }
        let (t0, c0) = self.effort(f0, gain);
        let (t_mid, c_mid) = self.effort(f_mid, gain);

        let (v, q, o) = (e.vitesse, e.q, e.omega);
        let h = 0.5 * dt;
        let k1 = self.derivees(v, q, o, t0, c0);
        let v1 = plus(v, h, k1.0);
        let k2 = self.derivees(v1, plus(q, h, k1.1), plus(o, h, k1.2), t_mid, c_mid);
        let v2 = plus(v, h, k2.0);
        let k3 = self.derivees(v2, plus(q, h, k2.1), plus(o, h, k2.2), t_mid, c_mid);
        let v3 = plus(v, dt, k3.0);
        let k4 = self.derivees(v3, plus(q, dt, k3.1), plus(o, dt, k3.2), t_fin, c_fin);

        let s = dt / 6.0;
        self.etat.position = rk4(e.position, s, [v, v1, v2, v3]);
        self.etat.vitesse = rk4(v, s, [k1.0, k2.0, k3.0, k4.0]);
        let q_brut = rk4(q, s, [k1.1, k2.1, k3.1, k4.1]);
        self.etat.omega = rk4(o, s, [k1.2, k2.2, k3.2, k4.2]);
        // Check before normalization, which would hide an infinite quaternion.
        if !self.etat.est_fini() || !q_brut.iter().all(|x| x.is_finite()) {
            return Err(Erreur::Divergence);
        }
        self.etat.q = unitaire(q_brut);
        if self.etat.position[2] <= 0.0 {
            self.etat.poser();
            self.force = [0.0, 0.0, G];
        } else {
            self.etat.au_sol = false;
            if calculer_force {
                self.force = self.force_specifique();
            }
        }
        Ok(())
    }
}
