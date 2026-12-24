use crate::{
    attitude::EstimateurAttitude,
    cascade::Cascade,
    guard::{Guard, Input, Mode, Request},
    gyro::GyroFilter,
    Acquisition,
};
pub struct Profil {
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
    filtre: GyroFilter,
    capteurs: Acquisition,
    bande: Option<[f32; 2]>,
    attitude: EstimateurAttitude,
    pid: Cascade,
    somme: [f32; 3],
    compte: u32,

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
    const DT: f32 = Self::N as f32 / F as f32;
    pub fn initialiser(p: Profil) -> Option<Self> {
        if !matches!(F, 400 | 1000 | 2000 | 4000 | 8000)
            || p.bande
                .is_some_and(|[a, b]| !(0. < a && a < b && b < F as f32 * 0.5))
        {
            return None;
        }
        Some(Self {
            garde: Guard::default(),
            filtre: GyroFilter::at::<F>(p.frequence)?,
            capteurs: Acquisition::default(),
            bande: p.bande,
            attitude: EstimateurAttitude::new(p.angles)?,
            pid: Cascade::default(),
            somme: [0.; 3],
            compte: 0,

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
        self.capteurs.top(m.temps_us, periode).ok()?;
        let input = Input {
            radio,
            assist,
            assist_requested: m.aide_demandee,
            gyro: if m.imu_us == m.temps_us {
                m.gyro
            } else {
                [f32::NAN; 3]
            },
            accel: m.accel,
        };
        let mut radio = input.radio_valide();
        // Trame plus vieille que possible, ou modifiée à date égale : traitée comme une perte radio.
        if let Some((age, axes)) = &mut self.radio_precedente {
            *age = age.saturating_add(periode as i64);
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
        let d = self.garde.at::<F>(input, radio, valide);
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
                *s += x;
            }
            self.compte += 1;
            if self.compte == Self::N {
                self.attitude.integrer(
                    self.somme.map(|x| x * (1. / Self::N as f32)),
                    m.accel,
                    Self::DT,
                    Self::DT / (2. + Self::DT),
                )?;
                self.compte = 0;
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
                1. / F as f32,
                F as f32,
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
