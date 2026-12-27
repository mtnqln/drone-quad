// Included inside a private copy of integral::review for access to trial and both.
pub(super) fn run(args: &[String]) {
    let cell: usize = args[0].parse().unwrap();
    let drone = [&GRAND_DRONE, &PETIT_DRONE][cell / 2];
    let hz = [1000, 2000][cell % 2];
    let base: u64 = args[1].parse().unwrap();
    let n: u64 = args[2].parse().unwrap();
    let group: usize = args[3].parse().unwrap();
    let mut f = File::create(&args[4]).unwrap();
    if group < 14 {
        for i in 0..n {
            let (spec, name, set) = if group < 7 {
                let g = GROUPS_7[group];
                (FlightSpec::sample(drone, base, g, i, hz), g.name(), "fleet")
            } else if group < 13 {
                let a = Attack::ALL[group - 7];
                (
                    FlightSpec::attack(drone, base + 1000, a, i, hz),
                    a.name(),
                    "attack",
                )
            } else {
                let mut s = FlightSpec::sample(drone, base + 2000, Group::WeakMotor, i, hz);
                s.knock = Some(fleets::KnockSpec {
                    at_us: 2_500_000,
                    dv_world: [0.; 3],
                    domega_body: [6., -6., 0.],
                });
                (s, "weak_knock", "probe")
            };
            let v = if hz == 1000 {
                run_vol_real::<1000>(&spec)
            } else {
                run_vol_real::<2000>(&spec)
            };
            for (k, r) in [("vol", v), ("fixed", run_fixed_real(&spec, hz))] {
                write_final_flight(&mut f, (set, hz), drone.nom, k, name, i, &r).unwrap();
            }
        }
        return;
    }
    for i in 0..n {
        let seed = base + 3000 + i;
        let motor = simu::alea::Alea::new(seed).parmi(4);
        let ramp = [0, 1_500_000, 3_000_000, 5_000_000][(group - 14) % 4];
        let (name, mut t) = if group < 38 {
            let (name, fault) = [
                ("wrong_prop", PlantFault::WrongProp(motor)),
                ("missing_prop", PlantFault::MissingProp(motor)),
                ("reversed", PlantFault::ReversedMotor(motor)),
                ("snag", PlantFault::BlockedGround { arm: Some(motor) }),
                ("pinned", PlantFault::BlockedGround { arm: None }),
                ("healthy", PlantFault::None),
            ][(group - 14) / 4];
            let t = if ramp > 0 {
                trial(drone, Case::Slow(fault, ramp), seed).0
            } else if name == "healthy" {
                trial(drone, Case::Healthy, seed).0
            } else {
                FaultTrial::takeoff(drone, fault, seed)
            };
            (name, t)
        } else if group >= 42 {
            let fault = PlantFault::BoardYawDeg(180);
            let t = if ramp == 0 {
                FaultTrial::takeoff(drone, fault, seed)
            } else {
                trial(drone, Case::Slow(fault, ramp), seed).0
            };
            ("board_180", t)
        } else if group == 38 {
            ("lost_prop", trial(drone, Case::Loss, seed).0)
        } else if group <= 40 {
            let at_us = (group as u64 - 38) * 1_000_000;
            let mut t =
                FaultTrial::in_flight(drone, PlantFault::MidAirPropLoss { motor, at_us }, seed);
            t.duration_us = at_us + 1_500_000;
            (if group == 39 { "loss_1s" } else { "loss_2s" }, t)
        } else {
            let mut t = FaultTrial::in_flight(drone, PlantFault::None, seed);
            t.program = StickProgram::HardLanding {
                drop_us: 800_000,
                low_throttle: drone.commande_equilibre() * 0.60,
                catch_z: 0.,
                touch_and_go: i % 2 == 0,
            };
            ("landing", t)
        };
        t.clip_accel = true;
        let rs = if hz == 1000 {
            both::<1000>(&t)
        } else {
            both::<2000>(&t)
        };
        for (k, r) in ["vol", "fixed"].into_iter().zip(rs) {
            assert!(!r.motors_after_cut && r.stayed_cut_while_on);
            if name == "landing" {
                assert!(r.hardest_landing_m_s < -1.8);
            }
            let us = r
                .time_to_cut_ms
                .map_or(-1, |ms| (ms * 1000.).round() as i64);
            assert_eq!(us >= 0, r.cut_us.is_some());
            if let Some(cut) = r.cut_us {
                println!("{seed} {k} {cut}");
            }
            writeln!(
                f,
                "{hz} {} {name} {} {k} {seed} {us}",
                drone.nom,
                if !(38..42).contains(&group) {
                    ramp / 1000
                } else {
                    0
                }
            )
            .unwrap();
        }
    }
}
