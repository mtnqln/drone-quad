//! Independent physics check against closed-form hand formulas.
//! Does not reuse any helper from `simu::modele` (no `quaternion`, `axe_haut`, `rk4`, etc.).
use simu::{
    modele::{Dynamique, Erreur, Etat, ParamsPhysique},
    params_generes::{GRAND_DRONE, GRAVITE_M_S2 as G, PETIT_DRONE, TOUS},
};

const DT: f64 = 0.001; // 1 ms step

fn norm3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn max_err3(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] - b[0])
        .abs()
        .max((a[1] - b[1]).abs())
        .max((a[2] - b[2]).abs())
}

/// Hand-written ZYX Euler -> quaternion (w, x, y, z) for check setup only.
fn hand_quat(roll: f64, pitch: f64, yaw: f64) -> [f64; 4] {
    let (sr, cr) = (0.5 * roll).sin_cos();
    let (sp, cp) = (0.5 * pitch).sin_cos();
    let (sy, cy) = (0.5 * yaw).sin_cos();
    [
        cy * cp * cr + sy * sp * sr,
        cy * cp * sr - sy * sp * cr,
        cy * sp * cr + sy * cp * sr,
        sy * cp * cr - cy * sp * sr,
    ]
}

fn print_row(name: &str, drone: &str, hand: &str, model: &str, err: f64, unit: &str, tol: f64) {
    println!(
        "| {name:<28} | {drone:<11} | {hand:<22} | {model:<22} | {err:.2e} {unit:<5} | {:.0e} |",
        tol
    );
}

#[test]
fn check_free_fall() {
    for p in TOUS {
        // Without drag, initial upward velocity v0 = 3 m/s.
        let (z0, v0, t_end) = (50.0, 3.0, 2.0);
        let mut phys = ParamsPhysique::nominal(p);
        phys.trainee = 0.0;
        let start = Etat {
            position: [0.0, 0.0, z0],
            vitesse: [0.0, 0.0, v0],
            au_sol: false,
            ..Etat::default()
        };
        let mut d = Dynamique::new(phys, start, DT).unwrap();
        let mut max_spec = 0.0_f64;
        for _ in 0..(t_end / DT).round() as usize {
            d.pas([0.0; 4]).unwrap();
            max_spec = max_spec.max(norm3(d.force()));
        }
        let z_hand = z0 + v0 * t_end - 0.5 * G * t_end * t_end;
        let v_hand = v0 - G * t_end;
        let ez = (d.etat().position[2] - z_hand).abs();
        let ev = (d.etat().vitesse[2] - v_hand).abs();
        print_row(
            "Free fall (no drag) z",
            p.nom,
            &format!("{z_hand:.9} m"),
            &format!("{:.9} m", d.etat().position[2]),
            ez,
            "m",
            1e-9,
        );
        print_row(
            "Free fall (no drag) vz",
            p.nom,
            &format!("{v_hand:.9} m/s"),
            &format!("{:.9} m/s", d.etat().vitesse[2]),
            ev,
            "m/s",
            1e-9,
        );
        assert!(ez < 1e-9 && ev < 1e-9 && max_spec == 0.0);

        // With linear drag: terminal velocity v_inf = -mg / c_d.
        let phys_drag = ParamsPhysique::nominal(p);
        let (m, cd) = (phys_drag.masse, phys_drag.trainee);
        let tau_v = m / cd;
        let v_inf = -m * G / cd;
        let (z_s, t_fall) = (1000.0, 5.0);
        let start_d = Etat {
            position: [0.0, 0.0, z_s],
            au_sol: false,
            ..Etat::default()
        };
        let mut d = Dynamique::new(phys_drag, start_d, DT).unwrap();
        for _ in 0..(t_fall / DT).round() as usize {
            d.pas([0.0; 4]).unwrap();
        }
        let vf_hand = v_inf * (1.0 - (-t_fall / tau_v).exp());
        let zf_hand = z_s + v_inf * (t_fall - tau_v * (1.0 - (-t_fall / tau_v).exp()));
        let evf = (d.etat().vitesse[2] - vf_hand).abs();
        let ezf = (d.etat().position[2] - zf_hand).abs();
        print_row(
            "Free fall (linear drag) vz",
            p.nom,
            &format!("{vf_hand:.9} m/s"),
            &format!("{:.9} m/s", d.etat().vitesse[2]),
            evf,
            "m/s",
            1e-9,
        );
        print_row(
            "Free fall (linear drag) z",
            p.nom,
            &format!("{zf_hand:.9} m"),
            &format!("{:.9} m", d.etat().position[2]),
            ezf,
            "m",
            1e-9,
        );
        assert!(evf < 1e-9 && ezf < 1e-9);
    }
}

#[test]
fn check_hover_level_and_tilted() {
    for p in TOUS {
        let m = p.masse_totale_kg;
        let u_eq = p.commande_equilibre();
        let mut d = Dynamique::new(
            ParamsPhysique::nominal(p),
            Etat::stationnaire(p, 5.0, [0.0; 3]),
            DT,
        )
        .unwrap();
        for _ in 0..5000 {
            d.pas([u_eq; 4]).unwrap();
        }
        let ez = (d.etat().position[2] - 5.0).abs();
        let ev = norm3(d.etat().vitesse);
        let ef = max_err3(d.force(), [0.0, 0.0, G]);
        print_row(
            "Hover (5 s) z",
            p.nom,
            "5.000000000 m",
            &format!("{:.9} m", d.etat().position[2]),
            ez,
            "m",
            1e-12,
        );
        assert!(ez < 1e-12 && ev < 1e-12 && ef < 1e-12);

        // Tilted hover: roll = 0.3 rad, T = mg / cos(0.3), no drag -> ay = -g tan(0.3), az = 0.
        let phi = 0.3_f64;
        let t_tilt = m * G / phi.cos();
        let u_tilt = t_tilt / (4.0 * p.poussee_max_moteur_n.min(p.poussee_max_chassis_n));
        let mut phys_nd = ParamsPhysique::nominal(p);
        phys_nd.trainee = 0.0;
        let tilt_start = Etat {
            position: [0.0, 0.0, 10.0],
            q: hand_quat(phi, 0.0, 0.0),
            poussees: [t_tilt / 4.0; 4],
            au_sol: false,
            ..Etat::default()
        };
        let mut d = Dynamique::new(phys_nd, tilt_start, DT).unwrap();
        let t_end = 1.0;
        for _ in 0..(t_end / DT).round() as usize {
            d.pas([u_tilt; 4]).unwrap();
        }
        let y_hand = -0.5 * G * phi.tan() * t_end * t_end;
        let vy_hand = -G * phi.tan() * t_end;
        let ey = (d.etat().position[1] - y_hand).abs();
        let etz = (d.etat().position[2] - 10.0).abs();
        let evy = (d.etat().vitesse[1] - vy_hand).abs();
        print_row(
            "Tilted hover (roll 0.3) y",
            p.nom,
            &format!("{y_hand:.9} m"),
            &format!("{:.9} m", d.etat().position[1]),
            ey,
            "m",
            1e-11,
        );
        assert!(ey < 1e-11 && etz < 1e-11 && evy < 1e-11);
    }
}

#[test]
fn check_steady_climb() {
    for p in TOUS {
        let m = p.masse_totale_kg;
        let cd = p.trainee_lineaire_n_s_m;
        let tau_v = m / cd;
        let u_eq = p.commande_equilibre();
        let u_climb = (1.5 * u_eq).min(1.0);
        let t_climb = 4.0 * u_climb * p.poussee_max_moteur_n.min(p.poussee_max_chassis_n);
        let v_inf = (t_climb - m * G) / cd;
        let t_c = 4.0;
        let start = Etat {
            position: [0.0, 0.0, 10.0],
            poussees: [t_climb / 4.0; 4],
            au_sol: false,
            ..Etat::default()
        };
        let mut d = Dynamique::new(ParamsPhysique::nominal(p), start, DT).unwrap();
        for _ in 0..(t_c / DT).round() as usize {
            d.pas([u_climb; 4]).unwrap();
        }
        let v_hand = v_inf * (1.0 - (-t_c / tau_v).exp());
        let z_hand = 10.0 + v_inf * (t_c - tau_v * (1.0 - (-t_c / tau_v).exp()));
        let f_hand = t_climb / m - (cd / m) * v_hand;
        let ev = (d.etat().vitesse[2] - v_hand).abs();
        let ez = (d.etat().position[2] - z_hand).abs();
        let ef = (d.force()[2] - f_hand).abs();
        print_row(
            "Steady climb (4 s) vz",
            p.nom,
            &format!("{v_hand:.9} m/s"),
            &format!("{:.9} m/s", d.etat().vitesse[2]),
            ev,
            "m/s",
            1e-9,
        );
        print_row(
            "Steady climb (4 s) z",
            p.nom,
            &format!("{z_hand:.9} m"),
            &format!("{:.9} m", d.etat().position[2]),
            ez,
            "m",
            1e-9,
        );
        assert!(ev < 1e-9 && ez < 1e-9 && ef < 1e-9);
    }
}

#[test]
fn check_motor_spin_up_and_down() {
    for p in TOUS {
        let tau_m = p.constante_temps_moteur_s;
        let f_max = p.poussee_max_moteur_n.min(p.poussee_max_chassis_n);
        let f0 = p.poids_n() / 4.0;
        let mut d = Dynamique::new(
            ParamsPhysique::nominal(p),
            Etat::stationnaire(p, 50.0, [0.0; 3]),
            DT,
        )
        .unwrap();
        let t_up = 0.05; // 2 * tau_m
        for _ in 0..(t_up / DT).round() as usize {
            d.pas([1.0; 4]).unwrap();
        }
        let f_up_hand = f0 + (f_max - f0) * (1.0 - (-t_up / tau_m).exp());
        let e_up = (d.etat().poussees[0] - f_up_hand).abs();
        print_row(
            "Motor spin-up (2*tau) F",
            p.nom,
            &format!("{f_up_hand:.9} N"),
            &format!("{:.9} N", d.etat().poussees[0]),
            e_up,
            "N",
            1e-12,
        );
        assert!(e_up < 1e-12);

        let f_mid = d.etat().poussees[0];
        let t_dn = 0.075; // 3 * tau_m
        for _ in 0..(t_dn / DT).round() as usize {
            d.pas([0.0; 4]).unwrap();
        }
        let f_dn_hand = f_mid * (-t_dn / tau_m).exp();
        let e_dn = (d.etat().poussees[0] - f_dn_hand).abs();
        print_row(
            "Motor spin-down (3*tau) F",
            p.nom,
            &format!("{f_dn_hand:.9} N"),
            &format!("{:.9} N", d.etat().poussees[0]),
            e_dn,
            "N",
            1e-12,
        );
        assert!(e_dn < 1e-12);
    }
}

#[test]
fn check_turn_rate_from_torque_instant_motor() {
    for p in TOUS {
        let m = p.masse_totale_kg;
        let f_max = p.poussee_max_moteur_n.min(p.poussee_max_chassis_n);
        let delta_f = 0.1;
        let arm = p.bras_levier_xy_m;
        let kq = p.ratio_couple_poussee_m;
        let c_w = p.amortissement_angulaire;
        let t_rot = 0.5;
        let cases = [
            (
                "Turn rate roll (damped)",
                0usize,
                [-1.0, -1.0, 1.0, 1.0],
                4.0 * arm * delta_f,
            ),
            (
                "Turn rate pitch (damped)",
                1usize,
                [1.0, -1.0, 1.0, -1.0],
                4.0 * arm * delta_f,
            ),
            (
                "Turn rate yaw (damped)",
                2usize,
                [1.0, -1.0, -1.0, 1.0],
                4.0 * kq * delta_f,
            ),
        ];
        for (label, axis, signs, torque) in cases {
            // Verify exact hand formula for constant torque (no step discontinuity at k1)
            // using `couple_parasite`, because both Python `modele.py` and Rust `modele.rs`
            // evaluate RK4 k1 at the previous step's thrust even when `tau_moteur == 0`.
            let mut phys_c = ParamsPhysique::nominal(p);
            phys_c.tau_moteur = 0.0;
            let mut cp = [0.0; 3];
            cp[axis] = torque;
            phys_c.couple_parasite = cp;
            let mut d_c =
                Dynamique::new(phys_c, Etat::stationnaire(p, 100.0, [0.0; 3]), DT).unwrap();
            let u_eq = [m * G / (4.0 * f_max); 4];
            for _ in 0..(t_rot / DT).round() as usize {
                d_c.pas(u_eq).unwrap();
            }
            let inertia = p.inertie_kg_m2[axis];
            let tau_w = inertia / c_w;
            let w_inf = torque / c_w;
            let w_hand = w_inf * (1.0 - (-t_rot / tau_w).exp());
            let th_hand = w_inf * (t_rot - tau_w * (1.0 - (-t_rot / tau_w).exp()));
            let q_hand = match axis {
                0 => [(0.5 * th_hand).cos(), (0.5 * th_hand).sin(), 0.0, 0.0],
                1 => [(0.5 * th_hand).cos(), 0.0, (0.5 * th_hand).sin(), 0.0],
                _ => [(0.5 * th_hand).cos(), 0.0, 0.0, (0.5 * th_hand).sin()],
            };
            let eq = (0..4)
                .map(|i| (d_c.etat().q[i] - q_hand[i]).abs())
                .fold(0.0_f64, f64::max);
            let ew = (d_c.etat().omega[axis] - w_hand).abs();
            print_row(
                label,
                p.nom,
                &format!("{w_hand:.9} r/s"),
                &format!("{:.9} r/s", d_c.etat().omega[axis]),
                ew,
                "rad/s",
                1e-9,
            );
            assert!(
                ew < 1e-9 && eq < 1e-9,
                "{label} {}: ew={ew:.3e} eq={eq:.3e}",
                p.nom
            );

            // Document known shared Python/Rust bug on a thrust step with `tau_moteur == 0`:
            // k1 uses the previous thrust `f0` instead of `cible`, losing (dt/6) * (torque/I)
            // on the first step, decayed by exp(-t_rot / tau_w).
            let mut phys = ParamsPhysique::nominal(p);
            phys.tau_moteur = 0.0;
            let f_base = m * G / 4.0;
            let u = signs.map(|s| (f_base + s * delta_f) / f_max);
            let mut d = Dynamique::new(phys, Etat::stationnaire(p, 100.0, [0.0; 3]), DT).unwrap();
            for _ in 0..(t_rot / DT).round() as usize {
                d.pas(u).unwrap();
            }
            let expected_loss = (DT / 6.0) * (torque / inertia) * (-t_rot / tau_w).exp();
            let actual_loss = w_hand - d.etat().omega[axis];
            assert!(
                (actual_loss - expected_loss).abs() < 1e-5,
                "{label} {}: actual_loss={actual_loss:.3e} expected={expected_loss:.3e}",
                p.nom
            );

            // Undamped constant torque: omega = (torque / I) * t.
            let mut phys_u = phys_c;
            phys_u.amortissement = 0.0;
            let mut d = Dynamique::new(phys_u, Etat::stationnaire(p, 100.0, [0.0; 3]), DT).unwrap();
            for _ in 0..(t_rot / DT).round() as usize {
                d.pas(u_eq).unwrap();
            }
            let wu_hand = (torque / inertia) * t_rot;
            let ewu = (d.etat().omega[axis] - wu_hand).abs();
            assert!(ewu < 1e-11, "{label} undamped {}: ewu={ewu:.3e}", p.nom);
        }
    }
}

#[test]
fn check_energy_and_angular_momentum() {
    for p in TOUS {
        let m = p.masse_totale_kg;
        let cd = p.trainee_lineaire_n_s_m;
        let tau_v = m / cd;
        let u_eq = p.commande_equilibre();
        let u_climb = (1.5 * u_eq).min(1.0);
        let t_climb = 4.0 * u_climb * p.poussee_max_moteur_n.min(p.poussee_max_chassis_n);
        let v_inf = (t_climb - m * G) / cd;
        let energy = |st: &Etat| {
            let v2 = st.vitesse[0].powi(2) + st.vitesse[1].powi(2) + st.vitesse[2].powi(2);
            let e_rot = 0.5
                * (p.inertie_kg_m2[0] * st.omega[0].powi(2)
                    + p.inertie_kg_m2[1] * st.omega[1].powi(2)
                    + p.inertie_kg_m2[2] * st.omega[2].powi(2));
            0.5 * m * v2 + m * G * st.position[2] + e_rot
        };

        // 6a. Free fall energy conservation.
        let mut phys_e = ParamsPhysique::nominal(p);
        phys_e.trainee = 0.0;
        phys_e.amortissement = 0.0;
        let start = Etat {
            position: [0.0, 0.0, 100.0],
            vitesse: [4.0, -3.0, 5.0],
            q: hand_quat(0.2, -0.3, 0.5),
            au_sol: false,
            ..Etat::default()
        };
        let mut d = Dynamique::new(phys_e, start, DT).unwrap();
        let e0 = energy(&start);
        for _ in 0..2000 {
            d.pas([0.0; 4]).unwrap();
        }
        let drift = (energy(d.etat()) - e0).abs();
        print_row(
            "Energy: free fall (2 s)",
            p.nom,
            &format!("{e0:.9} J"),
            &format!("{:.9} J", energy(d.etat())),
            drift,
            "J",
            1e-10,
        );
        assert!(drift < 1e-10);

        // 6b. Work-energy in steady climb with linear drag.
        let climb_start = Etat {
            position: [0.0, 0.0, 10.0],
            poussees: [t_climb / 4.0; 4],
            au_sol: false,
            ..Etat::default()
        };
        let mut d = Dynamique::new(ParamsPhysique::nominal(p), climb_start, DT).unwrap();
        let t_w = 4.0;
        for _ in 0..(t_w / DT).round() as usize {
            d.pas([u_climb; 4]).unwrap();
        }
        let ex = (-t_w / tau_v).exp();
        let w_drag =
            cd * v_inf * v_inf * (t_w - 2.0 * tau_v * (1.0 - ex) + 0.5 * tau_v * (1.0 - ex * ex));
        let w_thrust = t_climb * (d.etat().position[2] - 10.0);
        let de_model = energy(d.etat()) - energy(&climb_start);
        let de_hand = w_thrust - w_drag;
        let e_we = (de_model - de_hand).abs();
        print_row(
            "Work-energy: climb (4 s)",
            p.nom,
            &format!("{de_hand:.9} J"),
            &format!("{de_model:.9} J",),
            e_we,
            "J",
            1e-8,
        );
        assert!(e_we < 1e-8);

        // 6c. Rotational work-energy with angular damping (using constant torque via couple_parasite
        // so tau_m step does not interfere).
        let iz = p.inertie_kg_m2[2];
        let c_w = p.amortissement_angulaire;
        let torque_z = 0.01;
        let tau_wz = iz / c_w;
        let w_inf_z = torque_z / c_w;
        let mut phys_rw = ParamsPhysique::nominal(p);
        phys_rw.couple_parasite = [0.0, 0.0, torque_z];
        let mut d = Dynamique::new(phys_rw, Etat::stationnaire(p, 100.0, [0.0; 3]), DT).unwrap();
        let t_rw = 1.0;
        for _ in 0..(t_rw / DT).round() as usize {
            d.pas([u_eq; 4]).unwrap();
        }
        let exw = (-t_rw / tau_wz).exp();
        let th_rw = w_inf_z * (t_rw - tau_wz * (1.0 - exw));
        let w_damp = c_w
            * w_inf_z
            * w_inf_z
            * (t_rw - 2.0 * tau_wz * (1.0 - exw) + 0.5 * tau_wz * (1.0 - exw * exw));
        let e_rot_hand = torque_z * th_rw - w_damp;
        let e_rot_model = 0.5 * iz * d.etat().omega[2].powi(2);
        let e_rw = (e_rot_model - e_rot_hand).abs();
        print_row(
            "Work-energy: yaw rot (1 s)",
            p.nom,
            &format!("{e_rot_hand:.9} J"),
            &format!("{e_rot_model:.9} J"),
            e_rw,
            "J",
            1e-10,
        );
        assert!(e_rw < 1e-10);
    }

    // 6d. Torque-free asymmetric rigid body (Ix != Iy != Iz): E_rot and |L| conserved.
    let mut phys_asym = ParamsPhysique::nominal(&GRAND_DRONE);
    phys_asym.inertie = [0.005, 0.009, 0.015];
    phys_asym.trainee = 0.0;
    phys_asym.amortissement = 0.0;
    let asym_start = Etat {
        position: [0.0, 0.0, 500.0],
        q: hand_quat(0.3, -0.2, 0.4),
        omega: [1.5, 0.8, 2.2],
        au_sol: false,
        ..Etat::default()
    };
    let mut d = Dynamique::new(phys_asym, asym_start, DT).unwrap();
    let e_rot_fn = |o: [f64; 3]| {
        0.5 * (phys_asym.inertie[0] * o[0].powi(2)
            + phys_asym.inertie[1] * o[1].powi(2)
            + phys_asym.inertie[2] * o[2].powi(2))
    };
    let l_norm_fn = |o: [f64; 3]| {
        norm3([
            phys_asym.inertie[0] * o[0],
            phys_asym.inertie[1] * o[1],
            phys_asym.inertie[2] * o[2],
        ])
    };
    let er0 = e_rot_fn(asym_start.omega);
    let l0 = l_norm_fn(asym_start.omega);
    for _ in 0..5000 {
        d.pas([0.0; 4]).unwrap();
    }
    let e_er = (e_rot_fn(d.etat().omega) - er0).abs();
    let e_l = (l_norm_fn(d.etat().omega) - l0).abs();
    print_row(
        "Asym rigid body E_rot (5 s)",
        "asym",
        &format!("{er0:.9} J"),
        &format!("{:.9} J", e_rot_fn(d.etat().omega)),
        e_er,
        "J",
        1e-11,
    );
    print_row(
        "Asym rigid body |L| (5 s)",
        "asym",
        &format!("{l0:.9} Nms"),
        &format!("{:.9} Nms", l_norm_fn(d.etat().omega)),
        e_l,
        "Nms",
        1e-11,
    );
    assert!(e_er < 1e-11 && e_l < 1e-11);
}

#[test]
fn check_step_halving_convergence() {
    let mut phys = ParamsPhysique::nominal(&PETIT_DRONE);
    phys.inertie = [0.0011, 0.0016, 0.0028];
    phys.tau_moteur = 0.0;
    phys.vent = [2.0, -1.0, 0.5];
    let f_max = PETIT_DRONE
        .poussee_max_moteur_n
        .min(PETIT_DRONE.poussee_max_chassis_n);
    let u_eq = PETIT_DRONE.commande_equilibre();
    let u_conv = [u_eq + 0.08, u_eq - 0.05, u_eq + 0.03, u_eq - 0.06];
    // Pre-spin thrusts to the commanded target so the test measures RK4 integration order
    // without triggering the known shared Python/Rust k1=f0 step bug when tau_moteur == 0.
    let f_conv = u_conv.map(|u| u * f_max);
    let start = Etat {
        position: [0.0, 0.0, 100.0],
        vitesse: [1.0, 0.5, -0.5],
        q: hand_quat(0.4, -0.3, 0.7),
        omega: [2.0, -1.5, 3.0],
        poussees: f_conv,
        au_sol: false,
    };
    let run = |dt: f64| {
        let mut d = Dynamique::new(phys, start, dt).unwrap();
        for _ in 0..(1.0 / dt).round() as usize {
            d.pas(u_conv).unwrap();
        }
        *d.etat()
    };
    let ref_st = run(0.0005);
    println!(
        "\nConvergence when halving dt (coupled 6-DOF asymmetric body, 1 s, ref dt = 0.0005 s):"
    );
    println!("| dt (s) | pos err (m) | ratio | q err       | ratio | omega err (rad/s) | ratio |");
    println!("|--------|-------------|-------|-------------|-------|-------------------|-------|");
    let mut prev: Option<(f64, f64, f64)> = None;
    for dt in [0.04, 0.02, 0.01, 0.005] {
        let st = run(dt);
        let ep = max_err3(st.position, ref_st.position);
        let eq = (0..4)
            .map(|i| (st.q[i] - ref_st.q[i]).abs())
            .fold(0.0_f64, f64::max);
        let eo = max_err3(st.omega, ref_st.omega);
        let (rp, rq, ro) = prev.map_or((0.0, 0.0, 0.0), |(pp, pq, po)| (pp / ep, pq / eq, po / eo));
        println!("| {dt:<6} | {ep:.3e}   | {rp:>5.1} | {eq:.3e}   | {rq:>5.1} | {eo:.3e}         | {ro:>5.1} |");
        if prev.is_some() {
            assert!(
                rp >= 12.0,
                "pos ratio too low: {rp} (first-step thrust bug when tau=0?)"
            );
            assert!(rq >= 12.0, "q ratio too low: {rq}");
            assert!(ro >= 12.0, "omega ratio too low: {ro}");
        }
        prev = Some((ep, eq, eo));
    }
    let _ = f_max;
}

/// Negative linear drag or angular damping creates energy instead of dissipating it.
#[test]
fn reject_negative_drag_and_damping() {
    let base = ParamsPhysique::nominal(&GRAND_DRONE);
    let e = Etat::default();

    let mut neg_drag = base;
    neg_drag.trainee = -0.1;
    assert_eq!(
        Dynamique::new(neg_drag, e, 0.001).err(),
        Some(Erreur::Parametre),
        "negative linear drag must be rejected"
    );

    let mut neg_damp = base;
    neg_damp.amortissement = -0.001;
    assert_eq!(
        Dynamique::new(neg_damp, e, 0.001).err(),
        Some(Erreur::Parametre),
        "negative angular damping must be rejected"
    );
}

/// Non-unit initial quaternion corrupts `cos_inclinaison()` and initial specific force.
#[test]
fn normalize_initial_quaternion() {
    let p = &GRAND_DRONE;
    let base = ParamsPhysique::nominal(p);
    let bad_q = Etat {
        position: [0.0, 0.0, 5.0],
        q: [0.0, 2.0, 0.0, 0.0],
        poussees: [p.poids_n() / 4.0; 4],
        au_sol: false,
        ..Etat::default()
    };
    let d = Dynamique::new(base, bad_q, 0.001).unwrap();
    let qn: f64 = d.etat().q.iter().map(|x| x * x).sum::<f64>().sqrt();
    assert!((qn - 1.0).abs() < 1e-12, "initial q norm={qn}");
    assert!(
        d.etat().cos_inclinaison().abs() <= 1.0 + 1e-12,
        "cos_inclinaison={}",
        d.etat().cos_inclinaison()
    );

    let zero_q = Etat {
        position: [0.0, 0.0, 5.0],
        q: [0.0; 4],
        au_sol: false,
        ..Etat::default()
    };
    assert_eq!(
        Dynamique::new(base, zero_q, 0.001).err(),
        Some(Erreur::Parametre),
        "zero quaternion must be rejected"
    );
}

#[test]
fn check_step_halving_convergence_with_motor_lag() {
    let mut phys = ParamsPhysique::nominal(&PETIT_DRONE);
    phys.inertie = [0.0011, 0.0016, 0.0028];
    phys.vent = [2.0, -1.0, 0.5];
    let u_eq = PETIT_DRONE.commande_equilibre();
    let u_conv = [u_eq + 0.08, u_eq - 0.05, u_eq + 0.03, u_eq - 0.06];
    let start = Etat {
        position: [0.0, 0.0, 100.0],
        vitesse: [1.0, 0.5, -0.5],
        q: hand_quat(0.4, -0.3, 0.7),
        omega: [2.0, -1.5, 3.0],
        poussees: [PETIT_DRONE.poids_n() / 4.0; 4],
        au_sol: false,
    };
    let run = |dt: f64| {
        let mut d = Dynamique::new(phys, start, dt).unwrap();
        for _ in 0..(1.0 / dt).round() as usize {
            d.pas(u_conv).unwrap();
        }
        *d.etat()
    };
    let ref_st = run(0.0005);
    println!(
        "\nConvergence when halving dt (tau_m = 25 ms, coupled 6-DOF, 1 s, ref dt = 0.0005 s):"
    );
    let mut prev: Option<(f64, f64, f64)> = None;
    for dt in [0.04, 0.02, 0.01, 0.005] {
        let st = run(dt);
        let ep = max_err3(st.position, ref_st.position);
        let eq = (0..4)
            .map(|i| (st.q[i] - ref_st.q[i]).abs())
            .fold(0.0_f64, f64::max);
        let eo = max_err3(st.omega, ref_st.omega);
        let (rp, rq, ro) = prev.map_or((0.0, 0.0, 0.0), |(pp, pq, po)| (pp / ep, pq / eq, po / eo));
        println!("| {dt:<6} | {ep:.3e}   | {rp:>5.1} | {eq:.3e}   | {rq:>5.1} | {eo:.3e}         | {ro:>5.1} |");
        if prev.is_some() {
            assert!(rp >= 12.0 && rq >= 12.0 && ro >= 12.0, "{rp} {rq} {ro}");
        }
        prev = Some((ep, eq, eo));
    }
}
