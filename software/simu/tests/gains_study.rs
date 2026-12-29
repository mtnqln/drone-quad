//! Baseline verification for the flight gains study (issue 216, see `gains.md`).
//!
//! Fast test checks that pure-gust hover tilt error is dominated by the attitude
//! observer rather than the PID controller. Ignored test reproduces the present
//! baseline delay/thrust stability margins.
use simu::{
    alea::{melanger, Alea},
    boucle::{simuler, Essai},
    campagne::graine_du_vol,
    controleur::{Mode, Noyau},
    effects::{Effects, Gusts, Power},
    modele::Etat,
    params::ParamsDrone,
    params_generes::TOUS,
    pilote::{Manoeuvre, Pilote},
};

const BASE_FINAL: u64 = 0x5000_0000;

struct GustStats {
    tilt_rmse_deg: f64,
    ctrl_rmse_deg: f64,
    est_rmse_deg: f64,
    peak_tilt_deg: f64,
    omega_end: f64,
    failed: bool,
}

fn fly_stats<const F: u32>(e: &Essai, pilote: &Pilote, skip_us: u64) -> GustStats {
    let mut k = Noyau::<F>::new(e.drone, e.depart.angles()).expect("valid kernel");
    let (mut err_sq, mut ctrl_sq, mut est_sq) = (0.0, 0.0, 0.0);
    let mut n = 0u64;
    let (mut omega_sq, mut omega_n) = (0.0, 0u64);
    let mut peak_tilt = 0.0_f64;
    let mut final_mode = Mode::Repos;
    let mut impact = false;

    let res = simuler(e, F, &mut k, pilote, None, |t| {
        let s = t.sortie;
        final_mode = s.mode;
        if !t.avant.au_sol && t.apres.au_sol {
            impact = true;
        }
        if s.mode == Mode::Pilote && !t.avant.au_sol {
            let tilt = t.avant.cos_inclinaison().clamp(-1.0, 1.0).acos();
            peak_tilt = peak_tilt.max(tilt);
            if t.t_us >= skip_us {
                let true_a = t.avant.angles();
                let (er, ep) = (true_a[0] - t.radio.axes[0], true_a[1] - t.radio.axes[1]);
                let (cr, cp) = (s.angles[0] - t.radio.axes[0], s.angles[1] - t.radio.axes[1]);
                let (or, op) = (true_a[0] - s.angles[0], true_a[1] - s.angles[1]);
                err_sq += er * er + ep * ep;
                ctrl_sq += cr * cr + cp * cp;
                est_sq += or * or + op * op;
                n += 1;
            }
            if t.t_us + 1_000_000 >= e.duree_us {
                omega_sq += t.avant.omega.iter().map(|o| o * o).sum::<f64>() / 3.0;
                omega_n += 1;
            }
        }
    });

    let failed = res.is_err() || final_mode != Mode::Pilote || impact;
    GustStats {
        tilt_rmse_deg: if n > 0 {
            (err_sq / n as f64).sqrt().to_degrees()
        } else {
            90.0
        },
        ctrl_rmse_deg: if n > 0 {
            (ctrl_sq / n as f64).sqrt().to_degrees()
        } else {
            90.0
        },
        est_rmse_deg: if n > 0 {
            (est_sq / n as f64).sqrt().to_degrees()
        } else {
            90.0
        },
        peak_tilt_deg: peak_tilt.to_degrees(),
        omega_end: if omega_n > 0 {
            (omega_sq / omega_n as f64).sqrt()
        } else {
            0.0
        },
        failed,
    }
}

fn fly_stats_hz(e: &Essai, hz: u32, pilote: &Pilote, skip_us: u64) -> GustStats {
    match hz {
        400 => fly_stats::<400>(e, pilote, skip_us),
        8000 => fly_stats::<8000>(e, pilote, skip_us),
        _ => panic!("unsupported hz {hz}"),
    }
}

fn gust_hover_trial(drone: &'static ParamsDrone, hz: u32, seed: u64) -> (Essai, Pilote) {
    let a = &mut Alea::new(melanger(seed ^ 0x517c_c1b7_2722_0a95));
    let start = Etat::stationnaire(drone, 4.0, [0.0; 3]);
    let mut e = Essai::new(drone, start, 8_000_000, melanger(seed));
    e.physique.masse *= a.entre(0.95, 1.05);
    e.physique.inertie = e.physique.inertie.map(|v| v * a.entre(0.9, 1.1));
    e.physique.tau_moteur *= a.entre(0.9, 1.1);
    e.physique.effects = Effects::ALL;
    e.physique.vent = [a.entre(-4.0, 4.0), a.entre(-4.0, 4.0), 0.0];
    let vib = a.entre(0.5, 1.5);
    e.capteurs.amplitude_gyro *= vib;
    e.capteurs.amplitude_accel *= vib;
    let noise = a.entre(0.8, 1.5);
    e.capteurs.bruit_gyro *= noise;
    e.capteurs.bruit_accel *= noise;
    e.capteurs.biais_gyro = e.capteurs.biais_gyro.map(|_| a.entre(-0.01, 0.01));
    e.imu_hz = hz.min(8000);
    e.gusts = Some(Gusts::STRONG.scaled(a.entre(0.8, 1.4)));
    let pw = Power::severe(a.entre(0.25, 1.0));
    e.power = Some(pw);
    let mut p = Pilote::new(drone, Some(4.0));
    p.equilibre = pw.command_for(p.equilibre);
    (e, p)
}

/// Pure-gust hover error is dominated by the attitude estimator, not the PID loop.
#[test]
fn pure_gust_error_is_observer_limited() {
    for drone in TOUS {
        let mut tilt_sum = 0.0;
        let mut ctrl_sum = 0.0;
        let mut est_sum = 0.0;
        let n = 8usize;
        for i in 0..n {
            let seed = graine_du_vol(BASE_FINAL ^ 0x9e37, i as u64);
            let (e, p) = gust_hover_trial(drone, 400, seed);
            let st = fly_stats_hz(&e, 400, &p, 500_000);
            assert!(!st.failed, "{} seed {seed} failed", drone.nom);
            tilt_sum += st.tilt_rmse_deg;
            ctrl_sum += st.ctrl_rmse_deg;
            est_sum += st.est_rmse_deg;
        }
        let (tilt, ctrl, est) = (tilt_sum / n as f64, ctrl_sum / n as f64, est_sum / n as f64);
        assert!(ctrl < 0.35, "{}: ctrl={ctrl:.3} deg", drone.nom);
        assert!(est > 1.0, "{}: est={est:.3} deg", drone.nom);
        // Even an ideal ctrl=0 controller cannot lower total error by 10%.
        assert!(
            (tilt - est) / tilt < 0.05,
            "{}: tilt={tilt:.3} est={est:.3}",
            drone.nom
        );
    }
}

fn is_unstable(
    drone: &'static ParamsDrone,
    hz: u32,
    retard: usize,
    thrust_k: f64,
    effects: Effects,
) -> bool {
    let start = Etat::stationnaire(drone, 4.0, [0.0; 3]);
    let mut e = Essai::new(drone, start, 4_000_000, 1);
    e.physique.effects = effects;
    e.physique.poussee_max_moteur *= thrust_k;
    e.physique.poussee_max_chassis *= thrust_k;
    e.retard = retard;
    e.capteurs.bruit_gyro = 1e-4;
    e.capteurs.bruit_accel = 0.0;
    e.capteurs.amplitude_gyro = 0.0;
    e.capteurs.amplitude_accel = 0.0;
    let mut p = Pilote::new(drone, Some(4.0));
    p.equilibre = drone.poids_n() / (4.0 * e.physique.poussee_max_moteur);
    p.manoeuvres[0] = Some(Manoeuvre {
        debut_us: 400_000,
        fin_us: 700_000,
        axes: [0.15, 0.0, 0.0],
    });
    let st = fly_stats_hz(&e, hz, &p, 500_000);
    st.failed || st.peak_tilt_deg > 35.0 || st.omega_end > 0.25
}

/// Checks baseline delay and thrust margins documented in `gains.md`.
#[test]
#[ignore]
fn present_margins_hold() {
    let grand = ParamsDrone::par_nom("grand-drone").unwrap();
    let petit = ParamsDrone::par_nom("petit-drone").unwrap();
    let expected = [
        (grand, 400, 17.5, 11.4, 17.5, 9.2),
        (grand, 8000, 19.0, 20.0, 19.5, 17.6),
        (petit, 400, 5.0, 3.4, 7.5, 3.5),
        (petit, 8000, 8.0, 6.1, 10.0, 7.8),
    ];
    for (drone, hz, nom_d, nom_k, all_d, all_k) in expected {
        let tick_ms = 1000.0 / f64::from(hz);
        let step = if hz == 400 { 1 } else { 4 };
        for (effects, exp_d, exp_k, lbl) in [
            (Effects::default(), nom_d, nom_k, "nom"),
            (Effects::ALL, all_d, all_k, "all"),
        ] {
            let mut delay_ms = 0.0;
            let mut r = step;
            while r <= 200 {
                if is_unstable(drone, hz, r, 1.0, effects) {
                    break;
                }
                delay_ms = r as f64 * tick_ms;
                r += step;
            }
            let mut thrust_k = 1.0;
            let mut k = 1.1;
            while k <= 20.01 {
                if is_unstable(drone, hz, 0, k, effects) {
                    break;
                }
                thrust_k = k;
                k += 0.1;
            }
            assert!(
                delay_ms >= exp_d - 1e-6 && thrust_k >= exp_k - 1e-6,
                "{} {hz} {lbl}: delay={delay_ms:.1} (exp {exp_d:.1}) thrust={thrust_k:.1} (exp {exp_k:.1})",
                drone.nom
            );
        }
    }
}
