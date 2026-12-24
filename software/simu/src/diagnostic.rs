//! Recherche hors ligne d'un pic de vibration dans un journal de gyro.
use crate::params::ParamsDrone;
use std::f64::consts::TAU;

/// Modules de la transformée de Fourier d'un signal réel, de 0 à n/2, en n² opérations.
fn spectre(x: &[f64]) -> Vec<f64> {
    let n = x.len();
    let table: Vec<_> = (0..n)
        .map(|i| (TAU * i as f64 / n as f64).sin_cos())
        .collect();
    (0..=n / 2)
        .map(|k| {
            let (mut re, mut im) = (0.0, 0.0);
            for (i, v) in x.iter().enumerate() {
                let (s, c) = table[i * k % n];
                re += v * c;
                im -= v * s;
            }
            f64::hypot(re, im)
        })
        .collect()
}

fn centrer(x: &[f64]) -> Vec<f64> {
    let m = x.iter().sum::<f64>() / x.len() as f64;
    x.iter().map(|v| v - m).collect()
}

fn mediane(x: &[f64]) -> f64 {
    let mut v = x.to_vec();
    v.sort_by(f64::total_cmp);
    let n = v.len();
    0.5 * (v[(n - 1) / 2] + v[n / 2])
}

/// Indice du pic au-dessus de `f_min` et médiane de la même bande.
fn pic(s: &[f64], df: f64, f_min: f64) -> Option<(usize, f64)> {
    let debut = (0..s.len()).find(|k| *k as f64 * df >= f_min)?;
    let bande = &s[debut..];
    let max = bande.iter().copied().fold(f64::MIN, f64::max);
    let i = bande.iter().position(|v| *v == max)?;
    Some((debut + i, mediane(bande)))
}

/// Fréquence dominante au-dessus de 5 Hz et rapport entre le pic et la médiane.
pub fn pic_spectral(x: &[f64], fs: f64) -> Option<(f64, f64)> {
    if x.len() < 4 || !x.iter().all(|v| v.is_finite()) {
        return None;
    }
    let s = spectre(&centrer(x));
    let df = fs / x.len() as f64;
    let (i, m) = pic(&s, df, 5.0)?;
    Some((i as f64 * df, s[i] / (m + 1e-12)))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Statut {
    ConformeModele,
    DecalageDetecte,
    HorsToleranceModele,
    SignalCalme,
}

#[derive(Clone, Copy, Debug)]
pub struct Diagnostic {
    pub statut: Statut,
    pub frequence_hz: Option<f64>,
    pub amplitude: f64,
    pub rapport: f64,
    /// Réglage conseillé du coupe-bande, arrondi à 0,01 Hz.
    pub filtre_conseille_hz: Option<f64>,
    pub changer_filtre: bool,
}

/// Mêmes seuils que `AnalyseurVibrations`. `None` si le signal ou la cadence ne convient pas.
pub fn analyser(p: &ParamsDrone, x: &[f64], fs: f64) -> Option<Diagnostic> {
    const F_MIN: f64 = 10.0;
    if !(fs.is_finite() && fs > 2.0 * F_MIN) || x.len() < 64 || !x.iter().all(|v| v.is_finite()) {
        return None;
    }
    let n = x.len();
    let mut y = centrer(x);
    let mut somme = 0.0;
    for (i, v) in y.iter_mut().enumerate() {
        let hann = 0.5 - 0.5 * (TAU * i as f64 / (n - 1) as f64).cos();
        somme += hann;
        *v *= hann;
    }
    let s: Vec<_> = spectre(&y).iter().map(|v| v * (2.0 / somme)).collect();
    let df = fs / n as f64;
    let (i, bruit) = pic(&s, df, F_MIN)?;
    let amplitude = s[i];
    let rapport = if amplitude == 0.0 {
        0.0
    } else if bruit <= 1e-12 {
        f64::INFINITY
    } else {
        amplitude / bruit
    };
    if amplitude < 0.05 || rapport < 3.0 {
        return Some(Diagnostic {
            statut: Statut::SignalCalme,
            frequence_hz: None,
            amplitude,
            rapport,
            filtre_conseille_hz: None,
            changer_filtre: false,
        });
    }
    // Sommet de la parabole passant par le pic et ses deux voisins.
    let mut f = i as f64 * df;
    if i > 0 && i + 1 < s.len() {
        let creux = s[i - 1] - 2.0 * s[i] + s[i + 1];
        if creux < 0.0 {
            f += df * (0.5 * (s[i - 1] - s[i + 1]) / creux).clamp(-0.5, 0.5);
        }
    }
    let mode = p.premier_mode_vibration_hz;
    let statut = if (f - mode).abs() <= 2.0 {
        Statut::ConformeModele
    } else if (mode * (1.0 - 0.15)..=mode * (1.0 + 0.15)).contains(&f) {
        Statut::DecalageDetecte
    } else {
        Statut::HorsToleranceModele
    };
    Some(Diagnostic {
        statut,
        frequence_hz: Some(f),
        amplitude,
        rapport,
        filtre_conseille_hz: Some((f * 100.0).round() / 100.0),
        changer_filtre: statut != Statut::ConformeModele,
    })
}
