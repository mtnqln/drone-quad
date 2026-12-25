//! Paired radio losses. No ground truth reaches the kernel.
use simu::{
    alea::Alea,
    boucle::{simuler, Essai},
    controleur::{Consigne, Controleur, Mesures, Mode, Noyau, Sortie},
    effects::{Gusts, Power},
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
    pilote::Pilote,
};

// Counterfactual lower bound on rise for an upright aircraft, PC only.
struct Coast<const F: u32>(Noyau<F>);
impl<const F: u32> Controleur for Coast<F> {
    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, aide: Option<Consigne>) -> Sortie {
        let mut out = self.0.pas(m, radio, aide);
        if out.mode != Mode::Pilote {
            out.moteurs = [0.; 4];
        }
        out
    }
}

#[derive(Clone, Copy)]
struct Case {
    p: &'static ParamsDrone,
    seed: u64,
    z: f64,
    v: f64,
    charge: f64,
    gust: f64,
    mass: f64,
    bias: f64,
    full: bool,
}
struct ResultRow {
    speed: f64,
    rise: f64,
    time: u64,
    cut: u64,
}

fn run<const F: u32>(c: Case) {
    let fixed = std::env::args().nth(1).as_deref() == Some("fixed");
    let row = fly::<F>(c, fixed, true);
    if !fixed {
        let old = fly::<F>(c, true, false);
        assert!(row.speed < old.speed && row.rise <= old.rise);
        assert!((row.time..=row.time + 3_000_000).contains(&row.cut));
    }
}

fn fly<const F: u32>(c: Case, fixed: bool, print: bool) -> ResultRow {
    let Case {
        p,
        seed,
        z,
        v,
        charge,
        gust,
        mass,
        bias,
        full,
    } = c;
    let mut start = Etat::stationnaire(p, z + 3., [0.; 3]);
    start.vitesse[2] = v;
    let power = Power::severe(charge);
    let mut e = Essai::new(p, start, 12_000_000, seed);
    e.power = Some(power);
    e.physique.masse *= mass;
    e.capteurs.biais_accel[2] = bias;
    e.gusts = (gust > 0.).then(|| Gusts::STRONG.scaled(gust));
    e.radio_muette = Some((40_000, u64::MAX));
    let mut pilot = Pilote::new(p, None);
    pilot.equilibre = if full {
        1.
    } else {
        power
            .command_for(
                p.commande_equilibre() * mass / (1. - power.empty_drop * (1. - charge)).powi(2),
            )
            .min(1.)
    };
    let loss = 520_000 + 1_000_000 / F as u64;
    let kernel = || {
        if fixed {
            let fraction = if p.nom == "grand-drone" { 0.746 } else { 0.744 };
            Noyau::<F>::avec_descente(p, [0.; 3], fraction).unwrap()
        } else {
            Noyau::<F>::new(p, [0.; 3]).unwrap()
        }
    };
    // Translate the whole trajectory to set the exact height at entry.
    let before = simuler(
        &Essai {
            duree_us: loss,
            ..e
        },
        F,
        &mut kernel(),
        &pilot,
        None,
        |_| {},
    )
    .unwrap();
    e.depart.position[2] += z - before.position[2];
    if e.depart.position[2] <= 0. {
        panic!("start below ground")
    }
    let mut coast = 0_f64;
    if full && !fixed {
        simuler(&e, F, &mut Coast(kernel()), &pilot, None, |t| {
            if t.t_us >= loss {
                coast = coast.max(t.avant.position[2] - z);
            }
        })
        .unwrap();
        eprintln!("seed {seed} zero command rise {coast:.6} m");
    }
    let mut impact = None;
    let mut stop = None;
    let mut rise = 0_f64;
    let mut vz = 0.;
    simuler(&e, F, &mut kernel(), &pilot, None, |t| {
        if t.t_us == loss {
            assert_eq!(t.sortie.mode, Mode::Descente);
            assert!((t.avant.position[2] - z).abs() < 1e-8);
            vz = t.avant.vitesse[2];
        }
        if t.t_us >= loss {
            rise = rise.max(t.avant.position[2] - z);
            if t.sortie.moteurs == [0.; 4] {
                stop.get_or_insert(t.t_us - loss);
            }
            if t.apres.au_sol {
                impact.get_or_insert((t.t_us + 1_000_000 / F as u64 - loss, -t.avant.vitesse[2]));
            }
        }
    })
    .unwrap();
    let (time, speed) = impact.expect("no contact");
    let cut = stop.expect("no stop");
    if print {
        println!("{},{F},{seed},{z:.4},{charge:.4},{gust:.4},{mass:.4},{bias:.2},{full},{vz:.5},{speed:.6},{time},{cut},{},{rise:.6}",p.nom,cut<time);
    }
    if !fixed && coast <= 1. {
        assert!(rise <= 1.);
    }
    ResultRow {
        speed,
        rise,
        time,
        cut,
    }
}
fn main() {
    println!("drone,hz,seed,height_m,charge,gust,mass_ratio,bias,full_stick,vz,impact_m_s,ground_us,stop_us,air_stop,rise_m");
    for p in TOUS {
        for z in [1., 2., 5., 10., 20.] {
            for charge in [1., 0.5, 0.2] {
                for gust in [0., 1.] {
                    for v in [-1.2, 1.2] {
                        let case = || Case {
                            p,
                            z,
                            charge,
                            gust,
                            v,
                            mass: 1.,
                            seed: 1,
                            bias: 0.,
                            full: false,
                        };
                        run::<400>(case());
                        run::<8000>(case());
                    }
                }
            }
        }
    }
    for seed in 2..=101 {
        let mut r = Alea::new(seed);
        let full = seed % 10 == 0;
        let c = Case {
            p: TOUS[r.parmi(2)],
            seed,
            z: r.entre(if full { 8. } else { 2. }, 20.),
            charge: r.entre(0.2, 1.),
            gust: r.entre(0., 1.5),
            mass: r.entre(0.85, 1.15),
            bias: if seed % 2 == 0 { 0.2 } else { -0.2 },
            v: r.entre(-3., if full { 0. } else { 1.5 }),
            full,
        };
        if r.parmi(2) == 0 {
            run::<400>(c)
        } else {
            run::<8000>(c)
        }
    }
}
