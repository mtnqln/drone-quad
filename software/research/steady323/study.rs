use super::*;

thread_local! {
    static BINS: std::cell::RefCell<[[f64;16];16]> = const {std::cell::RefCell::new([[0.;16];16])};
}

pub fn observe(t: u64, truth: [f64; 3], est: [f64; 3], cmd: [f64; 3]) {
    BINS.with_borrow_mut(|bins| {
        let b = &mut bins[((t - 500_000) / 250_000) as usize];
        b[0] += 1.;
        for i in 0..2 {
            let e = (est[i] - truth[i]).to_degrees();
            let c = (cmd[i] - est[i]).to_degrees();
            b[2] += e * e;
            b[3] += c * c;
            b[4] += (truth[i] - cmd[i]).to_degrees().powi(2);
            b[5] += e * c;
        }
        if let Some(tap) = controle::TAP.take().or_else(|| fixed::TAP.take()) {
            b[1] += 1.;
            for (dest, v) in b[6..].iter_mut().zip(tap) {
                *dest += v;
            }
        }
    });
}

pub fn run(args: &[String]) {
    let cell: usize = args[0].parse().unwrap();
    let drone = [&GRAND_DRONE, &PETIT_DRONE][cell / 2];
    let hz = [1000, 2000][cell % 2];
    let base = args[1].parse().unwrap();
    let n = args[2].parse().unwrap();
    for g in GROUPS_7 {
        for i in 0..n {
            let spec = FlightSpec::sample(drone, base, g, i, hz);
            for k in ["vol", "fixed"] {
                controle::TAP.take();
                fixed::TAP.take();
                let r = if k == "fixed" {
                    run_fixed_real(&spec, hz)
                } else if hz == 1000 {
                    run_vol_real::<1000>(&spec)
                } else {
                    run_vol_real::<2000>(&spec)
                };
                let bins = BINS.replace([[0.; 16]; 16]);
                let sum = |i: usize| bins.iter().map(|b| b[i]).sum::<f64>();
                assert!(((sum(4) / sum(0)).sqrt() - r.angle_err_deg).abs() < 1e-7);
                print!("{} {hz} {k} {}|", drone.nom, g.name());
                for (j, b) in bins.iter().enumerate() {
                    if j > 0 {
                        print!(";");
                    }
                    for v in b {
                        print!(" {v}");
                    }
                }
                println!();
            }
        }
    }
}
