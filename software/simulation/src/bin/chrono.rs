use controle::{guard::*, *};
use std::hint::black_box;
fn mesure<R>(mut f: impl FnMut(u64) -> R) {
    let mut temps = [0; 11];
    for (j, t) in temps.iter_mut().enumerate() {
        let debut = std::time::Instant::now();
        for i in 0..200000 {
            black_box(f(i + j as u64 * 200000));
        }
        *t = debut.elapsed().as_nanos();
    }
    temps.sort();
    println!("{} ns", temps[5] as f64 / 200000.);
}
fn main() {
    print!("Banc de couple 1000 Hz ");
    let mut banc = Loop::default();
    mesure(|i| {
        banc.step(black_box(Frame {
            tick_ms: i,
            gyro_ms: i,
            radio_ms: i,
            target: [0.; 3],
            gyro: [(i % 2) as f32 * 0.01; 3],
            rpm: Some((i, 4200.)),
        }))
        .unwrap()
    });
    essai::<400>(None);
    essai::<1000>(Some([60., 90.]));
    essai::<8000>(Some([60., 90.]));
}
fn essai<const F: u32>(bande: Option<[f32; 2]>) {
    let mut v = Vol::<F>::initialiser(Profil {
        gaz_descente: 0.25,
        drag: 0.13,
        angles: [0.; 3],
        frequence: 45.,
        bande,
    })
    .unwrap();
    print!("{F} Hz ");
    mesure(|i| {
        let t = i * (1_000_000 / F as u64);
        let s = v.pas(
            black_box(Mesures {
                temps_us: t,
                imu_us: t,
                gyro: [(i % 2) as f32 * 0.01; 3],
                accel: [0.1, 0.2, 9.81],
                aide_demandee: false,
                rpm: bande.map(|_| (t, 4200.)),
            }),
            black_box(Some(Request {
                age_us: 0,
                enabled: true,
                axes: [0.; 3],
                throttle: if i == 0 { 0. } else { 0.4 },
            })),
            None,
        );
        assert_eq!(s.mode, Mode::Pilot);
        s
    });
}
