//! Steps simulated per second. Same flight as Python's `stationnaire_equilibre`, then campaign.
//! To compare with `python3 -B software/simu/reference/vitesse.py`.
use simu::{
    boucle::{simuler, Essai},
    campagne::campagne,
    controleur::Fixe,
    modele::Etat,
    params_generes::TOUS,
    pilote::Pilote,
};
use std::{hint::black_box, time::Instant};

fn main() {
    let p = TOUS[0];
    let essai = Essai::new(p, Etat::stationnaire(p, 2.0, [0.0; 3]), 2_000_000, 102);
    let mut fixe = Fixe([p.commande_equilibre(); 4]);
    let pilote = Pilote::new(p, None);
    let mut meilleur = f64::MAX;
    for _ in 0..20 {
        let debut = Instant::now();
        for _ in 0..200 {
            let fin = simuler(&essai, 400, &mut fixe, &pilote, None, |t| {
                black_box(t);
            });
            black_box(fin).expect("vol nominal");
        }
        meilleur = meilleur.min(debut.elapsed().as_secs_f64() / (200.0 * 800.0));
    }
    println!(
        "boucle ouverte, 1 fil : {:.2} millions de pas/s",
        1e-6 / meilleur
    );
    let coeurs = std::thread::available_parallelism().map_or(1, |n| n.get());
    for fils in [1, coeurs] {
        let vols = 64 * fils;
        let debut = Instant::now();
        black_box(campagne(p, 8000, 1, vols, fils));
        let pas = vols as f64 * 56_000.0;
        let debit = 1e-6 * pas / debut.elapsed().as_secs_f64();
        println!("noyau à 8 kHz, {fils} fils : {debit:.2} millions de pas/s");
    }
}
