use controle::{
    guard::{Mode, Request},
    Mesures, Profil, Vol,
};
use port::*;
const DATA: [u8; 16] = [0, 0, 0, 62, 0, 0, 0, 190, 0, 0, 128, 63, 0, 0, 0, 63];
fn send(p: &mut Port, t: u64, b: &[u8]) {
    for c in b.chunks(BUDGET) {
        assert_eq!(p.pas(t, c), c.len())
    }
}
fn frame(k: u8, s: u32, d: &[u8]) -> Vec<u8> {
    trame(k, s, 100, d).unwrap().octets().to_vec()
}
#[test]
fn examples() {
    let mut p = Port::default();
    for k in 1..=3 {
        let b = frame(k, k.into(), if k == 1 { &DATA } else { &[] });
        let hex = b.iter().map(|x| format!("{x:02x}")).collect::<String>();
        assert!(include_str!("../README.md").contains(&hex));
        for x in b {
            p.pas(0, &[x]);
        }
        assert_eq!(p.aide(0).is_some(), k == 1);
    }
    assert_eq!(p.refus(), 0);
    assert_eq!(p.reponse().unwrap().octets(), frame(131, 3, &[16, 1, 2, 3]));
    assert!(p.reponse().is_none());
}
#[test]
fn damaged_frames() {
    let b = frame(1, 1, &DATA);
    for i in 0..b.len() {
        let mut p = Port::default();
        let mut bad = b.clone();
        bad[i] ^= 1;
        send(&mut p, 0, &bad);
        p.fin();
        assert!(p.aide(0).is_none());
        assert!(p.refus() > 0);
        send(&mut p, 1, &b);
        assert!(p.aide(1).is_some());
        let mut p = Port::default();
        send(&mut p, 0, &b[..i]);
        p.fin();
        assert_eq!(p.refus(), u32::from(i > 0));
        assert!(p.aide(0).is_none());
    }
}
#[test]
fn limits() {
    assert!(trame(1, 0, 1, &[0; 33]).is_none());
    for b in [
        frame(99, 1, &[0; 32]),
        frame(1, 1, &[0; 15]),
        frame(2, 1, &[1]),
        trame(1, 1, 0, &DATA).unwrap().octets().to_vec(),
    ] {
        let mut p = Port::default();
        send(&mut p, 0, &b);
        assert_eq!(p.refus(), 1);
        assert!(p.aide(0).is_none());
    }
    for i in 0..4 {
        for f in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let mut d = DATA;
            d[4 * i..4 * i + 4].copy_from_slice(&f.to_le_bytes());
            let mut p = Port::default();
            send(&mut p, 0, &frame(1, 0, &d));
            assert_eq!(p.refus(), 1);
            assert!(p.aide(0).is_none());
        }
    }
    let mut p = Port::default();
    for s in [u32::MAX, 0, 0, u32::MAX, 1 << 31] {
        send(&mut p, 0, &frame(1, s, &DATA))
    }
    assert_eq!(p.refus(), 3);
    assert_eq!(p.aide(100000).unwrap().age_us, 100000);
    assert!(p.aide(100001).is_none());
    let b = frame(1, 1, &DATA);
    send(&mut p, 110000, &b[..10]);
    send(&mut p, 210001, &b[10..]);
    assert!(p.aide(210001).is_none());
    assert!(p.refus() >= 4);
}
#[test]
fn noise() {
    let mut p = Port::default();
    let mut x = 42u32;
    for t in 0..125000 {
        let mut b = [0; 9];
        for v in &mut b[..8] {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            *v = x as u8;
        }
        assert_eq!(p.pas(t * 125, &b), 8);
        assert!(p.aide(t * 125).is_none());
        assert!(p.reponse().is_none());
    }
    assert_eq!(p.derniere(), None);
}
#[test]
fn flight() {
    let init = || {
        Vol::<8000>::initialiser(Profil {
            gaz_descente: 0.25,
            drag: 0.13,
            frequence: 68.,
            angles: [0.; 3],
            bande: None,
        })
        .unwrap()
    };
    let (mut a, mut b, mut p) = (init(), init(), Port::default());
    let mut flux = Vec::new();
    let mut direct = None;
    for i in 0..40000u32 {
        let t = i as u64 * 125;
        if i % 400 == 0 {
            flux = frame(1, i, &DATA);
        }
        let n = p.pas(t, &flux);
        flux.drain(..n);
        if i % 400 == 3 {
            direct = Some(Request {
                age_us: 0,
                enabled: true,
                axes: [0.125, -0.125, 1.],
                throttle: 0.5,
            });
        }
        let m = Mesures {
            temps_us: t,
            imu_us: t,
            gyro: [0., 0., (i % 2) as f32 * 0.001],
            accel: [0., 0., 9.81],
            rpm: None,
            aide_demandee: true,
        };
        let radio = (!(8000..=35000).contains(&i)).then_some(Request {
            age_us: 0,
            enabled: true,
            axes: [0.; 3],
            throttle: if i < 5 { 0. } else { 0.5 },
        });
        let x = a.pas(m, radio, direct);
        let y = b.pas(m, radio, p.aide(t));
        assert_eq!(
            (x.mode, x.assisted, x.angles, x.gyro, x.moteurs),
            (y.mode, y.assisted, y.angles, y.gyro, y.moteurs)
        );
        if i == 500 {
            assert!(y.assisted);
            let e = p.etat(&y).unwrap();
            assert_eq!(&e.octets()[10..15], &[28, 1, 2, 1, 0]);
        }
        if i == 8000 {
            assert_eq!(y.mode, Mode::Descent)
        }
        if i == 39999 {
            assert_eq!(y.mode, Mode::Cut)
        }
    }
}
#[test]
fn silence_and_recovery() {
    let mut p = Port::default();
    send(&mut p, 0, &[0, 170, 170]);
    send(&mut p, 1, trame(1, 1, 65535, &DATA).unwrap().octets());
    assert!(p.aide(200001).is_some());
    assert!(p.aide(200002).is_none());
    let n = p.refus();
    send(&mut p, 210000, &[170, 85, 16]);
    p.pas(410001, &[]);
    assert_eq!(p.refus(), n + 1);
    send(&mut p, 420000, &frame(1, 2, &DATA));
    assert!(p.aide(420000).is_some());
    send(&mut p, 420001, &frame(2, 3, &[]));
    assert!(p.aide(420001).is_none());
}
#[test]
fn ai_restart() {
    let mut p = Port::default();
    send(&mut p, 0, &frame(1, 5000, &DATA));
    // Old sequence numbers are still rejected. Rejections do not extend the wait.
    for t in [500_000, 999_999] {
        send(&mut p, t, &frame(1, 0, &DATA));
        assert!(p.aide(t).is_none());
    }
    send(&mut p, 1_000_000, &frame(1, 0, &DATA));
    assert!(p.aide(1_000_000).is_some());
    assert_eq!(p.derniere(), Some(0));
    // The port rejects an immediate replay of the same frame.
    let n = p.refus();
    send(&mut p, 1_000_001, &frame(1, 0, &DATA));
    assert_eq!(p.refus(), n + 1);
}
