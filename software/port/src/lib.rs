#![no_std]
#![forbid(unsafe_code)]
mod commandes;
pub mod transport;
use commandes::{Action, Lecture};
use controle::{
    guard::{Mode, Request},
    Sortie,
};
pub const BUDGET: usize = 8;
const VERSION: u8 = 16;
const MAX: usize = 32;
/// Longest queue kept: one longest message. Older bytes are dropped, unread.
const FILE: usize = 13 + MAX;
const LIMITE: u64 = 200_000;
pub(crate) const FRAME_TTL_LIMIT_US: u64 = LIMITE;
/// After this much silence (µs), the sequence may restart at zero because the AI may have restarted.
const SILENCE: u64 = 1_000_000;

fn crc(c: u16, b: u8) -> u16 {
    let x = (c >> 8) ^ u16::from(b);
    let x = x ^ (x >> 4);
    (c << 8) ^ (x << 12) ^ (x << 5) ^ x
}

/// Checks sync (`AA 55`), major version, payload length, and CRC-16 of a complete raw frame.
pub(crate) fn valid_frame_format(raw: &[u8]) -> bool {
    if raw.len() < 13 || raw.len() > FILE {
        return false;
    }
    if raw[0] != 170 || raw[1] != 85 || raw[2] >> 4 != VERSION >> 4 {
        return false;
    }
    let len = raw[10] as usize;
    if len > MAX || raw.len() != 13 + len {
        return false;
    }
    let c = raw[2..11 + len].iter().copied().fold(65535, crc);
    c == u16::from_le_bytes([raw[11 + len], raw[12 + len]])
}

pub struct Trame {
    b: [u8; 45],
    n: usize,
}
impl Trame {
    pub fn octets(&self) -> &[u8] {
        self.b.get(..self.n).unwrap_or_default()
    }
}
pub fn trame(k: u8, s: u32, ms: u16, d: &[u8]) -> Option<Trame> {
    if d.len() > MAX {
        return None;
    }
    let mut sortie = Trame {
        b: [0; 45],
        n: 13 + d.len(),
    };
    let b = &mut sortie.b;
    b[..4].copy_from_slice(&[170, 85, VERSION, k]);
    b[4..8].copy_from_slice(&s.to_le_bytes());
    b[8..10].copy_from_slice(&ms.to_le_bytes());
    b[10] = d.len() as u8;
    let end = 11 + d.len();
    let mut c = b[2..11].iter().copied().fold(65535, crc);
    for (out, &x) in b[11..end].iter_mut().zip(d) {
        *out = x;
        c = crc(c, x);
    }
    b[end..end + 2].copy_from_slice(&c.to_le_bytes());
    Some(sortie)
}

#[derive(Default)]
pub struct Port {
    b: [u8; 11],
    data: [u8; MAX],
    n: usize,
    c: u16,
    bas: u8,
    debut: u64,
    dernier: Option<u32>,
    recu: u64,
    type_accepte: u8,
    erreur: u8,
    total: u32,
    active: Option<(Request, u64, u64)>,
    version: Option<u32>,
}

impl Port {
    pub fn refus(&self) -> u32 {
        self.total
    }
    pub fn derniere(&self) -> Option<u32> {
        self.dernier
    }
    fn rejet(&mut self, code: u8) {
        self.n = 0;
        self.total = self.total.saturating_add(1);
        self.erreur = code;
    }
    /// Call when the stream breaks, including when the transport buffer overflows.
    pub fn fin(&mut self) {
        if self.n != 0 {
            self.rejet(2)
        }
    }
    /// Call once per tick, even with no bytes. Pass the whole queue as `flux` to get the right age.
    /// Returns the number of bytes to remove, including both bytes read and old bytes dropped.
    pub fn pas(&mut self, t: u64, flux: &[u8]) -> usize {
        if self.n != 0 && t.wrapping_sub(self.debut) > LIMITE {
            self.fin()
        }
        let jete = flux.len().saturating_sub(FILE);
        if jete != 0 {
            self.rejet(2)
        }
        let lus = (flux.len() - jete).min(BUDGET);
        for &x in flux.iter().skip(jete).take(lus) {
            self.octet(t, x)
        }
        jete + lus
    }
    fn octet(&mut self, t: u64, x: u8) {
        let i = self.n;
        if i < 2 {
            if i == 1 && x == 85 {
                self.n = 2;
                self.c = 65535;
                return;
            }
            if i == 1 || x != 170 {
                self.rejet(1)
            }
            if x == 170 {
                self.n = 1;
                self.debut = t
            }
            return;
        }
        self.n += 1;
        if i < 11 {
            if (i == 2 && x >> 4 != VERSION >> 4) || (i == 10 && x as usize > MAX) {
                self.rejet(3);
                return;
            }
            self.b[i] = x;
        } else {
            let j = i - 11;
            let len = self.b[10] as usize;
            if j == len {
                self.bas = x;
                return;
            }
            if j > len {
                self.n = 0;
                if self.c != u16::from_le_bytes([self.bas, x]) {
                    self.rejet(4)
                } else {
                    self.appliquer(t)
                }
                return;
            }
            if let Some(v) = self.data.get_mut(j) {
                *v = x
            }
        }
        self.c = crc(self.c, x)
    }
    fn appliquer(&mut self, t: u64) {
        let [_, _, _, k, a, b, c, d, e, f, n] = self.b;
        let s = u32::from_le_bytes([a, b, c, d]);
        let ttl = (u64::from(u16::from_le_bytes([e, f])) * 1000).min(LIMITE);
        if ttl == 0 || t.wrapping_sub(self.debut) > ttl {
            self.rejet(5);
            return;
        }
        let silence = t.wrapping_sub(self.recu) >= SILENCE;
        if !silence && self.dernier.is_some_and(|p| s.wrapping_sub(p) as i32 <= 0) {
            self.rejet(6);
            return;
        }
        let Some(action) = self
            .data
            .get(..n as usize)
            .and_then(|d| commandes::Catalogue::lire(k, d))
        else {
            self.rejet(7);
            return;
        };
        match action {
            Action::Aide(r) => self.active = Some((r, self.debut, ttl)),
            Action::Retrait => self.active = None,
            Action::Version => self.version = Some(s),
        }
        self.dernier = Some(s);
        self.recu = t;
        self.type_accepte = k;
        self.erreur = 0;
    }
    pub fn aide(&mut self, t: u64) -> Option<Request> {
        let (mut r, start, ttl) = self.active?;
        let age = t.wrapping_sub(start);
        if age > ttl {
            self.active = None;
            self.rejet_aide();
            return None;
        }
        r.age_us = age as i64;
        Some(r)
    }
    fn rejet_aide(&mut self) {
        self.total = self.total.saturating_add(1);
        self.erreur = 5
    }
    pub fn reponse(&mut self) -> Option<Trame> {
        trame(131, self.version.take()?, 100, commandes::CAPACITES)
    }
    pub fn etat(&self, s: &Sortie) -> Option<Trame> {
        let mut d = [0; 28];
        d[0] = match s.mode {
            Mode::Idle => 0,
            Mode::Pilot => 1,
            Mode::Descent => 2,
            Mode::Cut => 3,
            Mode::Stop => 4,
        };
        d[1] = match s.mode {
            Mode::Pilot => 1 + s.assisted as u8,
            Mode::Descent => 3,
            _ => 0,
        };
        d[2] = self.type_accepte;
        d[3] = self.erreur;
        for (b, v) in d[4..]
            .as_chunks_mut::<4>()
            .0
            .iter_mut()
            .zip(s.angles.into_iter().chain(s.gyro))
        {
            b.copy_from_slice(&v.to_le_bytes())
        }
        trame(128, self.dernier.unwrap_or_default(), 100, &d)
    }
}
