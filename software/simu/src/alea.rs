//! Hasard à graine : xoshiro256++ initialisé par SplitMix64. Même suite sur toute machine.
use crate::V3;
use std::f64::consts::TAU;

#[derive(Clone, Copy)]
pub struct Alea([u64; 4]);

/// Mélange de 64 bits : donne aussi la graine du vol `i` d'une campagne.
pub fn melanger(x: u64) -> u64 {
    let z = x.wrapping_add(0x9e37_79b9_7f4a_7c15);
    let z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    let z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

impl Alea {
    pub fn new(graine: u64) -> Self {
        let mut x = graine;
        Self([(); 4].map(|_| {
            let v = melanger(x);
            x = x.wrapping_add(0x9e37_79b9_7f4a_7c15);
            v
        }))
    }
    pub fn entier(&mut self) -> u64 {
        let s = &mut self.0;
        let r = s[0].wrapping_add(s[3]).rotate_left(23).wrapping_add(s[0]);
        let t = s[1] << 17;
        s[2] ^= s[0];
        s[3] ^= s[1];
        s[1] ^= s[2];
        s[0] ^= s[3];
        s[2] ^= t;
        s[3] = s[3].rotate_left(45);
        r
    }
    /// Uniforme dans [0, 1).
    pub fn unite(&mut self) -> f64 {
        (self.entier() >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
    }
    pub fn entre(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.unite()
    }
    pub fn parmi(&mut self, n: usize) -> usize {
        (self.unite() * n as f64) as usize
    }
    /// Deux tirages gaussiens réduits et indépendants (Box-Muller).
    fn paire(&mut self) -> (f64, f64) {
        let r = (-2.0 * (1.0 - self.unite()).ln()).sqrt();
        let (s, c) = (TAU * self.unite()).sin_cos();
        (r * c, r * s)
    }
    /// Bruit réduit d'une mesure : trois axes de gyro puis trois d'accéléromètre.
    pub fn bruit(&mut self) -> [V3; 2] {
        let (a, b) = self.paire();
        let (c, d) = self.paire();
        let (e, f) = self.paire();
        [[a, b, c], [d, e, f]]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn suite_de_reference() {
        // SplitMix64 : première sortie connue pour la graine 0.
        assert_eq!(melanger(0), 0xe220_a839_7b1d_cdaf);
        let (mut a, mut b, mut c) = (Alea::new(7), Alea::new(7), Alea::new(8));
        let suite = [(); 8].map(|_| a.entier());
        assert_eq!(suite, [(); 8].map(|_| b.entier()));
        assert_ne!(suite, [(); 8].map(|_| c.entier()));
    }

    #[test]
    fn moments() {
        let mut a = Alea::new(1);
        let n = 200_000;
        let (mut m, mut v, mut q) = ([0.0; 6], [0.0; 6], 0.0);
        for _ in 0..n {
            let [g, h] = a.bruit();
            for (i, x) in g.into_iter().chain(h).enumerate() {
                m[i] += x / n as f64;
                v[i] += x * x / n as f64;
                q += x.powi(4) / (6 * n) as f64;
            }
        }
        // Écarts types attendus : 0,0022 (moyenne), 0,0032 (variance), 0,009 (ordre 4).
        assert!(m.iter().all(|x| x.abs() < 0.011), "{m:?}");
        assert!(v.iter().all(|x| (x - 1.0).abs() < 0.016), "{v:?}");
        assert!((q - 3.0).abs() < 0.045, "{q}");
    }
}
