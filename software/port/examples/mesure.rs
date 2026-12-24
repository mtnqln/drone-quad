use controle::{guard::Request, Mesures, Profil, Vol};
use port::{trame, Port, BUDGET};
use std::{hint::black_box, time::Instant};
fn main() {
    let mut d = [0; 16];
    d[12..].copy_from_slice(&0.5f32.to_le_bytes());
    let frames: Vec<_> = (0..1_000_000)
        .map(|i| trame(1, i, 100, &d).unwrap())
        .collect();
    run(&frames, false);
    run(&frames, true);
    let mut p = Port::default();
    let start = Instant::now();
    for f in &frames {
        for c in f.octets().chunks(BUDGET) {
            black_box(p.pas(0, black_box(c)));
        }
    }
    let ns = start.elapsed().as_nanos() as f64 / 1e6;
    assert_eq!(p.refus(), 0);
    assert_eq!(p.derniere(), Some(999999));
    println!("{ns} ns/trame, {} ns/octet", ns / 29.);
}
fn run(frames: &[port::Trame], port: bool) {
    let mut p = Port::default();
    let mut v = Vol::<8000>::initialiser(Profil {
        gaz_descente: 0.25,
        drag: 0.13,
        angles: [0.; 3],
        frequence: 68.,
        bande: None,
    })
    .unwrap();
    let start = Instant::now();
    for i in 0..1000000 {
        let t = i * 125;
        let m = Mesures {
            temps_us: t,
            imu_us: t,
            gyro: [(i % 2) as f32 * 0.001, 0., 0.],
            accel: [0., 0., 9.81],
            rpm: None,
            aide_demandee: true,
        };
        let r = Request {
            age_us: 0,
            enabled: true,
            axes: [0.; 3],
            throttle: 0.,
        };
        let a = if port {
            let c = frames[i as usize / 4]
                .octets()
                .chunks(BUDGET)
                .nth(i as usize % 4)
                .unwrap();
            p.pas(t, black_box(c));
            p.aide(t)
        } else {
            (i >= 3).then_some(Request { throttle: 0.5, ..r })
        };
        let s = v.pas(black_box(m), Some(r), black_box(a));
        assert!(i < 3 || s.assisted);
        black_box(s);
    }
    println!("ns/pas {}", start.elapsed().as_nanos() as f64 / 1e6);
}
