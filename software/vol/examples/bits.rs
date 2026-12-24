//! Run the same example against each revision with separate Cargo targets.
//! Compare stdout with cmp. Each tick emits ten LE floats, mode and two flags.
use controle::{
    guard::{Mode, Request},
    Mesures, Profil, Sortie, Vol,
};
use std::io::{self, Write};

fn emit(out: &mut impl Write, s: Sortie) {
    for x in s.moteurs.into_iter().chain(s.angles).chain(s.gyro) {
        out.write_all(&x.to_le_bytes()).unwrap();
    }
    out.write_all(&[s.mode as u8, s.assisted as u8, s.regime_suivi as u8])
        .unwrap();
}

// Rounded simulation profiles from partage/interfaces and simu/src/params_generes.rs.
fn profile(small: bool, angles: [f32; 3], rpm: bool) -> Profil {
    let (gaz_descente, drag, frequence, band) = if small {
        (0.195672, 0.2852, 45., [135.94, 371.51])
    } else {
        (0.2601675, 0.1344, 68., [43.28, 117.32])
    };
    Profil {
        gaz_descente,
        drag,
        frequence,
        angles,
        bande: rpm.then_some(band),
    }
}

// Sparse IMU records become consecutive 400 Hz samples. No radio where absent.
fn recorded(out: &mut impl Write, small: bool, trace: &str) {
    let mut kernel = None;
    let mut time = 0;
    let mut counts = [0; 2];
    let mut lines = trace.lines().peekable();
    while let Some(line) = lines.next() {
        let v: Vec<_> = line.split_whitespace().collect();
        let vector = |i| [i, i + 1, i + 2].map(|j: usize| v[j].parse().unwrap());
        match v[0] {
            "INIT" => {
                kernel = Vol::<400>::initialiser(profile(small, vector(8), false));
                time = 0;
            }
            "M" => {
                counts[0] += 1;
                let mut m = Mesures {
                    temps_us: time,
                    imu_us: time,
                    gyro: if v[14] == "1" {
                        vector(8)
                    } else {
                        [f32::NAN; 3]
                    },
                    accel: vector(11),
                    rpm: None,
                    aide_demandee: false,
                };
                let radio = lines.next_if(|l| l.starts_with("R ")).and_then(|line| {
                    counts[1] += 1;
                    let r: Vec<_> = line.split_whitespace().collect();
                    assert_eq!(v[1], r[1]);
                    m.aide_demandee = r[4] == "1";
                    (r[2] == "1").then(|| Request {
                        age_us: 0,
                        enabled: r[3] == "1",
                        throttle: r[5].parse().unwrap(),
                        axes: [6, 7, 8].map(|j: usize| r[j].parse().unwrap()),
                    })
                });
                emit(out, kernel.as_mut().unwrap().pas(m, radio, None));
                time += 2500;
            }
            _ => {}
        }
    }
    assert_eq!(counts, [148, 104]);
}

fn random(out: &mut impl Write, mut seed: u32, small: bool) {
    let rpm = seed.is_multiple_of(2);
    let mut draw = || {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        seed as f32 / u32::MAX as f32
    };
    let p = profile(small, [0.8 * draw() - 0.4, 0.8 * draw() - 0.4, 3.1], rpm);
    let mut kernel = Vol::<8000>::initialiser(p).unwrap();
    let mut time = 0;
    for tick in 0..8000 {
        time += match tick {
            500 => 2625,
            2500 => 249,
            4500 => 250,
            _ => 125,
        };
        let m = Mesures {
            temps_us: time,
            imu_us: time,
            gyro: [draw() - 0.5, draw() - 0.5, 4. * draw()],
            accel: [draw() - 0.5, draw() - 0.5, 9.31 + draw()],
            rpm: rpm.then(|| (time, if small { 12000. } else { 4200. } + draw() * 600.)),
            aide_demandee: tick % 4 == 0,
        };
        let req = Request {
            age_us: 0,
            enabled: true,
            throttle: if tick == 0 { 0. } else { draw() },
            axes: [2. * draw() - 1., 2. * draw() - 1., 10. * draw() - 5.],
        };
        let pilot = Request {
            axes: if m.aide_demandee { [0.; 3] } else { req.axes },
            ..req
        };
        let radio = (!(6000..6100).contains(&tick)).then_some(pilot);
        let s = kernel.pas(m, radio, Some(req));
        assert_eq!(
            s.mode,
            if radio.is_some() {
                Mode::Pilot
            } else {
                Mode::Descent
            }
        );
        assert_eq!(s.regime_suivi, rpm);
        emit(out, s);
    }
}

fn main() {
    let mut out = io::BufWriter::new(io::stdout().lock());
    for (small, trace) in [
        (
            false,
            include_str!("../../simu/reference/traces/grand-drone.txt"),
        ),
        (
            true,
            include_str!("../../simu/reference/traces/petit-drone.txt"),
        ),
    ] {
        recorded(&mut out, small, trace);
        for seed in 1..=128 {
            random(&mut out, seed, small);
        }
    }
    out.flush().unwrap();
}
