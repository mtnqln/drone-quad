// Included in integral::review in the disposable campaign copies.
pub(super) fn restraints(args: &[String]) {
    let base: u64 = args[0].parse().unwrap();
    println!("drone hz arm ramp_us reverse kernel cut_us delay_us");
    for drone in [&GRAND_DRONE, &PETIT_DRONE] {
        for hz in [1000, 2000] {
            for arm in 0..=4 {
                for ramp in [1_500_000, 3_000_000, 5_000_000] {
                    for reverse in [false, true] {
                        let fault = PlantFault::BlockedGround {
                            arm: (arm < 4).then_some(arm),
                        };
                        let seed = base + arm as u64;
                        let mut t = trial(drone, Case::Slow(fault, ramp), seed).0;
                        t.clip_accel = true;
                        // Apply opposite initial roll/pitch rates to the same anchored leg.
                        let sign = if reverse { -1. } else { 1. };
                        t.start.omega = [sign * 0.10, -sign * 0.10, 0.];
                        let results = if hz == 1000 {
                            both::<1000>(&t)
                        } else {
                            both::<2000>(&t)
                        };
                        for (kernel, result) in ["vol", "fixed"].into_iter().zip(results) {
                            assert!(!result.motors_after_cut && result.stayed_cut_while_on);
                            println!(
                                "{} {hz} {arm} {ramp} {reverse} {kernel} {} {}",
                                drone.nom,
                                result.cut_us.map_or(-1, |us| us as i64),
                                result
                                    .time_to_cut_ms
                                    .map_or(-1, |ms| (ms * 1000.).round() as i64)
                            );
                        }
                    }
                }
            }
        }
    }
}
