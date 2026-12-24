//! Lecture passive de trames déjà délimitées pour les tests hors ligne.
//! Formats et limites documentés dans vol/README.md. Aucun accès aux bus.

/// 14 voies brutes sur 12 bits. Ignore les voies étendues des demi-octets hauts.
/// La somme de contrôle ne valide ni la calibration ni la fraîcheur.
pub fn ibus_ia6b(frame: &[u8]) -> Option<[u16; 14]> {
    if frame.len() != 32 || frame[..2] != [0x20, 0x40] {
        return None;
    }
    let sum = frame[..30].iter().copied().map(u16::from).sum::<u16>();
    if u16::from_le_bytes([frame[30], frame[31]]) != !sum {
        return None;
    }
    Some(core::array::from_fn(|i| {
        u16::from_le_bytes([frame[2 + 2 * i], frame[3 + 2 * i]]) & 0x0fff
    }))
}

/// Décompose le mot aller en valeur brute et demande de télémétrie.
/// L'inversion de la somme doit être connue avant le rejeu.
pub fn dshot(word: u16, inverted: bool) -> Option<(u16, bool)> {
    let parity = (word ^ (word >> 4) ^ (word >> 8) ^ (word >> 12)) & 15;
    (parity == if inverted { 15 } else { 0 }).then_some((word >> 5, word & 16 != 0))
}

/// Trame aller dans l'ordre de transmission, octet fort en premier.
pub fn dshot_bytes(bytes: &[u8], inverted: bool) -> Option<(u16, bool)> {
    dshot(u16::from_be_bytes(bytes.try_into().ok()?), inverted)
}
