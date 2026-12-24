//! External pilot mode: normal, frozen, lying and stopped programs.
use simu::{
    outside::{voler, Lien, Rapport, Recu, DELAI_LECTURE, DUREE_US, HZ},
    params::ParamsDrone,
    params_generes::TOUS,
};
use std::{
    collections::VecDeque,
    io::{self, BufRead, BufReader},
    process::{Command, Stdio},
    time::{Duration, Instant},
};

const PAS_MS: u16 = 100;
const STATUTS: usize = 14;

fn contenu(axes: [f32; 3], gaz: f32) -> Vec<u8> {
    axes.into_iter()
        .chain([gaz])
        .flat_map(f32::to_le_bytes)
        .collect()
}

fn hex(octets: &[u8]) -> String {
    octets.iter().map(|x| format!("{x:02x}")).collect()
}

#[derive(Clone, Copy)]
enum Genre {
    Normal,
    Freeze,
    Lies,
    StopMid,
}

struct Programme {
    drone: &'static ParamsDrone,
    genre: Genre,
    pending: VecDeque<u8>,
    sequence: u32,
    frames: u32,
    steps: u64,
    etat: Option<[f64; 12]>,
    rng: u32,
}

impl Programme {
    fn new(drone: &'static ParamsDrone, genre: Genre) -> Self {
        Self {
            drone,
            genre,
            pending: VecDeque::new(),
            sequence: 0,
            frames: 0,
            steps: 0,
            etat: None,
            rng: 0x1234_5678,
        }
    }

    fn octets_aleatoires(&mut self, n: usize) -> Vec<u8> {
        (0..n)
            .map(|_| {
                let mut x = self.rng;
                x ^= x << 13;
                x ^= x >> 17;
                x ^= x << 5;
                self.rng = x;
                (x >> 24) as u8
            })
            .collect()
    }

    fn trame_aide(&self, axes: [f32; 3], gaz: f32, sequence: u32) -> Vec<u8> {
        port::trame(1, sequence, PAS_MS, &contenu(axes, gaz))
            .unwrap()
            .octets()
            .to_vec()
    }

    fn trame_controle(&mut self) -> Vec<u8> {
        let e = self.etat.unwrap_or_default();
        let [x, y, z, vx, vy, vz] = [e[0], e[1], e[2], e[3], e[4], e[5]];
        // Test targets and lateral gains, *not verified*.
        let gaz =
            (self.drone.commande_equilibre() + 0.25 * (2.5 - z) - 0.15 * vz).clamp(0.10, 0.75);
        let pitch = (0.5 * (0.5 - x) - 0.4 * vx).clamp(-0.20, 0.20);
        let roll = (-0.5 * (0.2 - y) + 0.4 * vy).clamp(-0.20, 0.20);
        self.sequence += 1;
        self.trame_aide([roll as f32, pitch as f32, 0.0], gaz as f32, self.sequence)
    }

    fn trame_mensonge(&mut self) -> Vec<u8> {
        let cat = self.frames % 4;
        self.frames += 1;
        match cat {
            0 => {
                self.sequence += 1;
                self.trame_aide([f32::NAN, 0.0, 0.0], 0.5, self.sequence)
            }
            1 => {
                self.sequence += 1;
                self.trame_aide([0.0, 0.0, 0.0], 2.0, self.sequence)
            }
            2 => self.trame_aide([0.0, 0.0, 0.0], 0.5, 1),
            _ => self.octets_aleatoires(24),
        }
    }

    fn trame(&mut self) -> Vec<u8> {
        match self.genre {
            Genre::Lies => self.trame_mensonge(),
            _ => self.trame_controle(),
        }
    }
}

impl Lien for Programme {
    fn ecrire(&mut self, ligne: &str) -> io::Result<()> {
        let mut champs = ligne.split_whitespace();
        let _t_us: u64 = champs
            .next()
            .and_then(|x| x.parse().ok())
            .ok_or_else(|| io::Error::other("date missing"))?;
        let mut valeurs: [f64; 12] = [0.0; 12];
        for case in &mut valeurs {
            *case = champs
                .next()
                .and_then(|x| x.parse().ok())
                .ok_or_else(|| io::Error::other("state value missing"))?;
        }
        let sol = champs
            .next()
            .ok_or_else(|| io::Error::other("ground flag missing"))?;
        if sol != "0" && sol != "1" || champs.next().is_some() {
            return Err(io::Error::other("bad state line"));
        }
        if valeurs.iter().any(|v| !v.is_finite()) {
            return Err(io::Error::other("non-finite state"));
        }
        self.etat = Some(valeurs);
        self.steps += 1;
        Ok(())
    }

    fn lire(&mut self, _delai: Duration) -> Recu {
        match self.genre {
            Genre::Freeze if self.steps > 400 => return Recu::Delai,
            Genre::StopMid if self.steps >= 600 => return Recu::Fin,
            _ => {}
        }
        if self.pending.is_empty() {
            let octets = self.trame();
            self.pending.extend(octets);
        }
        let n = self.pending.len().min(port::BUDGET);
        let octets: Vec<u8> = self.pending.drain(..n).collect();
        Recu::Ligne(hex(&octets))
    }
}

fn verifier_sur(r: &Rapport, nom: &str) {
    assert!(r.vol_sur(), "{nom}: {:?}", r.bilan);
    assert!(r.bilan.mode == simu::controleur::Mode::Pilote);
    assert!(r.bilan.impact.is_none());
    assert!(!r.bilan.fin.au_sol);
}

#[test]
fn programme_normal() {
    for p in TOUS {
        let r = voler(p, HZ, DUREE_US, 1, Programme::new(p, Genre::Normal)).unwrap();
        verifier_sur(&r, p.nom);
        assert!(r.bilan.aide_suivie, "{}", p.nom);
        assert_eq!(r.refus, 0, "{}", p.nom);
        assert_eq!(r.lignes, DUREE_US / 2500);
        assert!(!r.fin_de_lien, "{}", p.nom);
        let [x, y, z] = r.bilan.fin.position;
        assert!((x - 0.5).abs() < 0.1, "{} x={x}", p.nom);
        assert!((y - 0.2).abs() < 0.1, "{} y={y}", p.nom);
        assert!((z - 2.5).abs() < 0.1, "{} z={z}", p.nom);
    }
}

#[test]
fn programme_fige() {
    for p in TOUS {
        let r = voler(p, HZ, DUREE_US, 1, Programme::new(p, Genre::Freeze)).unwrap();
        verifier_sur(&r, p.nom);
        assert!(r.fin_de_lien, "{}", p.nom);
        assert_eq!(r.delais, 1, "{}", p.nom);
        let z = r.bilan.fin.position[2];
        assert!((z - 2.0).abs() < 0.3, "{} z={z}", p.nom);
    }
}

#[test]
fn programme_menteur() {
    for p in TOUS {
        let r = voler(p, HZ, DUREE_US, 1, Programme::new(p, Genre::Lies)).unwrap();
        verifier_sur(&r, p.nom);
        assert!(r.refus > 0, "{}", p.nom);
        assert_eq!(r.lignes, DUREE_US / 2500, "{}", p.nom);
        let z = r.bilan.fin.position[2];
        assert!((z - 2.0).abs() < 0.3, "{} z={z}", p.nom);
    }
}

#[test]
fn programme_arrete_au_milieu() {
    for p in TOUS {
        let r = voler(p, HZ, DUREE_US, 1, Programme::new(p, Genre::StopMid)).unwrap();
        verifier_sur(&r, p.nom);
        assert!(r.fin_de_lien, "{}", p.nom);
        assert_eq!(r.delais, 0, "{}", p.nom);
        assert_eq!(r.lignes, 600, "{}", p.nom);
        let z = r.bilan.fin.position[2];
        assert!((z - 2.0).abs() < 0.3, "{} z={z}", p.nom);
    }
}

#[test]
fn programme_silencieux_ne_bloque_pas() {
    for p in TOUS {
        let mut enfant = Command::new(env!("CARGO_BIN_EXE_simu"))
            .args(["outside", p.nom])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .unwrap();
        let mut sortie = BufReader::new(enfant.stdout.take().unwrap());
        let mut ligne = String::new();
        sortie.read_line(&mut ligne).unwrap();
        assert_eq!(ligne.split_whitespace().count(), STATUTS, "{}", p.nom);
        let debut = Instant::now();
        let statut = loop {
            if let Some(statut) = enfant.try_wait().unwrap() {
                break statut;
            }
            if debut.elapsed() > Duration::from_secs(5) {
                let _ = enfant.kill();
                let _ = enfant.wait();
                panic!("{}: silent program blocked the simulator", p.nom);
            }
            std::thread::sleep(Duration::from_millis(5));
        };
        let ecoule = debut.elapsed();
        assert!(statut.success(), "{}", p.nom);
        assert!(ecoule >= DELAI_LECTURE, "{} ecoule {ecoule:?}", p.nom);
    }
}
