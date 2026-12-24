use crate::{
    attitude::EstimateurAttitude,
    cascade::Cascade,
    guard::{Guard, Input, Mode, Request},
    gyro::GyroFilter,
    Acquisition,
};
pub struct Profil {
    pub gaz_descente: f32,
    pub angles: [f32; 3],
    pub frequence: f32,
    pub bande: Option<[f32; 2]>,
}
#[derive(Clone, Copy)]
pub struct Mesures {
    pub temps_us: u64,
    pub imu_us: u64,
    /// rad/s
    pub gyro: [f32; 3],
    /// m/s²
    pub accel: [f32; 3],
    /// Date en µs et régime mécanique en tr/min.
    pub rpm: Option<(u64, f32)>,
    pub aide_demandee: bool,
}
pub struct Sortie {
    pub moteurs: [f32; 4],
    pub angles: [f32; 3],
    pub gyro: [f32; 3],
    pub mode: Mode,
    pub assisted: bool,
    /// Faux si la mesure de régime manque ou sort de la bande : le filtre de régime est sauté.
    pub regime_suivi: bool,
}
pub struct Vol<const F: u32> {
    garde: Guard,
    gaz_descente: f32,
    filtre: GyroFilter,
    capteurs: Acquisition,
    bande: Option<[f32; 2]>,
    attitude: EstimateurAttitude,
    pid: Cascade,
    somme: [f32; 3],
    fenetre_us: u32,
    imu: Option<(u64, [f32; 3], [f32; 3])>,
    correction_us: Option<u64>,

    radio_precedente: Option<(i64, [f32; 3])>,
    panne: bool,
}
impl<const F: u32> Vol<F> {
    // Moyenne du gyro sur une fenêtre entière, sans perdre les rotations intermédiaires.
    // À 1 kHz, 500 Hz est le sous-multiple le plus proche de 400 Hz.
    const N: u32 = if F == 400 {
        1
    } else if F == 1000 {
        2
    } else {
        F / 400
    };

    pub fn initialiser(p: Profil) -> Option<Self> {
        if !matches!(F, 400 | 1000 | 2000 | 4000 | 8000)
            || !(0. < p.gaz_descente && p.gaz_descente < 1.)
            || p.bande
                .is_some_and(|[a, b]| !(0. < a && a < b && b < F as f32 * 0.5))
        {
            return None;
        }
        Some(Self {
            garde: Guard::default(),
            gaz_descente: p.gaz_descente,
            filtre: GyroFilter::at::<F>(p.frequence)?,
            capteurs: Acquisition::default(),
            bande: p.bande,
            attitude: EstimateurAttitude::new(p.angles)?,
            pid: Cascade::default(),
            somme: [0.; 3],
            fenetre_us: 0,
            imu: None,
            correction_us: None,

            radio_precedente: None,
            panne: false,
        })
    }
    pub fn pas(&mut self, m: Mesures, radio: Option<Request>, aide: Option<Request>) -> Sortie {
        if !self.panne {
            if let Some(s) = self.avancer(m, radio, aide) {
                return s;
            }
            self.panne = true;
        }
        Sortie {
            mode: Mode::Stop,
            assisted: false,
            regime_suivi: false,
            gyro: [0.; 3],
            angles: self.attitude.angles(),
            moteurs: [0.; 4],
        }
    }
    fn avancer(
        &mut self,
        m: Mesures,
        radio: Option<Request>,
        assist: Option<Request>,
    ) -> Option<Sortie> {
        let periode = 1_000_000 / F.max(1) as u64;
        // Un tour à 400 Hz de retard au plus. Une date identique
        // signifie maintien à ordre zéro, jamais une nouvelle observation.
        let ecart = match self.capteurs.precedent {
            Some(t) => m.temps_us.checked_sub(t)?,
            None => periode,
        };
        if !(periode..=periode + 2500).contains(&ecart) || m.temps_us.checked_sub(m.imu_us)? > 2500
        {
            return None;
        }
        self.capteurs.precedent = Some(m.temps_us);
        if let Some((date, g, a)) = self.imu {
            if m.imu_us < date || (m.imu_us == date && (m.gyro != g || m.accel != a)) {
                return None;
            }
        }
        // Les filtres discrets gardent leur cadence. Sur les tops absents,
        // prolonger la dernière entrée sans fabriquer de correction inertielle.
        let mut reste = ecart;
        if ecart >= 2 * periode {
            let (_, ancien, _) = self.imu?;
            while reste >= 2 * periode {
                let filtre = self.filtre.filter::<F>(ancien)?;
                for (s, x) in self.somme.iter_mut().zip(filtre) {
                    *s += x * periode as f32;
                }
                reste -= periode;
            }
        }
        self.imu = Some((m.imu_us, m.gyro, m.accel));
        let dt_us = ecart as u32;
        let input = Input {
            radio,
            assist,
            assist_requested: m.aide_demandee,
            gyro: m.gyro,
            accel: m.accel,
        };
        let mut radio = input.radio_valide();
        // Trame plus vieille que possible, ou modifiée à date égale : traitée comme une perte radio.
        if let Some((age, axes)) = &mut self.radio_precedente {
            *age = age.saturating_add(ecart as i64);
            if let Some(r) = radio {
                if r.age_us > *age || (r.age_us == *age && r.axes != *axes) {
                    radio = None;
                }
            }
        }
        if let Some(r) = radio {
            self.radio_precedente = Some((r.age_us, r.axes));
        }
        let valide = input.valid_imu();
        let d = self.garde.at(
            input,
            radio,
            valide,
            self.gaz_descente,
            dt_us,
            periode as u32,
        );
        let mut g = if valide { input.gyro } else { [0.; 3] };
        // Sans régime exploitable, le vol continue avec le seul filtre fixe.
        let regime_suivi = self.bande.is_some()
            && self
                .capteurs
                .filtrer::<F>(&mut g, m.temps_us, m.rpm, self.bande)
                .is_ok();
        if valide {
            g = self.filtre.filter::<F>(g)?;
            for (s, x) in self.somme.iter_mut().zip(g) {
                *s += x * reste as f32;
            }
            self.fenetre_us += dt_us;
            if self.fenetre_us >= Self::N * periode as u32 {
                let dt = self.fenetre_us as f32 * 1e-6;
                // En translation la poussée ne donne pas la verticale. Correction
                // lente près du niveau uniquement, si la norme est proche de g.
                let [r, t, _] = self.attitude.angles();
                let [x, y, z] = m.accel;
                let confiance = self.correction_us != Some(m.imu_us)
                    && r * r + t * t < 0.08 * 0.08
                    && (9.3 * 9.3..10.3 * 10.3).contains(&(x * x + y * y + z * z))
                    && z > 9.;
                self.correction_us = Some(m.imu_us);
                self.attitude.integrer(
                    self.somme.map(|x| x * (1. / self.fenetre_us as f32)),
                    m.accel,
                    dt,
                    if confiance { dt / (30. + dt) } else { 0. },
                )?;
                self.fenetre_us = 0;
                self.somme = [0.; 3];
            }
        }
        let angles = self.attitude.angles();
        let moteurs = if let Some(r) = d.request {
            self.pid.control(
                r.axes,
                [angles[0], angles[1]],
                g,
                r.throttle,
                dt_us as f32 * 1e-6,
                1e6 / dt_us as f32,
            )?
        } else {
            self.pid.reset();
            [0.; 4]
        };
        Some(Sortie {
            moteurs,
            angles,
            gyro: g,
            mode: d.mode,
            assisted: d.assisted,
            regime_suivi,
        })
    }
}
