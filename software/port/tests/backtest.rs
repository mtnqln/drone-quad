//! Tests for findings F21 and F23 of build/holes.md (issue 304).
//! Every frame is built by hand here, with an independent CRC-16:
//! the crate's own crc is never called.

use port::{Port, BUDGET};

/// Independent bitwise CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF),
/// as named in the README. The crate uses a faster nibble form.
fn crc16(data: &[u8]) -> u16 {
    let mut crc = 0xFFFFu16;
    for &b in data {
        crc ^= u16::from(b) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// Builds a frame by hand: AA 55, version, type, sequence (4), validity (2),
/// length (1), content, then the CRC-16 of all bytes except AA 55 and the CRC.
fn frame(version: u8, k: u8, s: u32, ms: u16, d: &[u8]) -> Vec<u8> {
    let mut b = vec![0xAA, 0x55, version, k];
    b.extend_from_slice(&s.to_le_bytes());
    b.extend_from_slice(&ms.to_le_bytes());
    b.push(d.len() as u8);
    b.extend_from_slice(d);
    let c = crc16(&b[2..]);
    b.extend_from_slice(&c.to_le_bytes());
    b
}

fn send(p: &mut Port, t: u64, b: &[u8]) {
    for c in b.chunks(BUDGET) {
        assert_eq!(p.pas(t, c), c.len())
    }
}

/// The 4 floats of the README example: 0.125, -0.125, 1.0, 0.5.
const DATA: [u8; 16] = [0, 0, 0, 62, 0, 0, 0, 190, 0, 0, 128, 63, 0, 0, 0, 63];

#[test]
fn hand_built_frames_match_the_readme_and_are_accepted() {
    // The README gives two frames byte by byte. My independent CRC must
    // reproduce them and the port must accept them: this proves that the
    // CRC and the layout used by the other tests of this file are right.
    assert_eq!(
        frame(0x10, 3, 3, 100, &[]),
        [0xAA, 0x55, 0x10, 0x03, 0x03, 0, 0, 0, 0x64, 0, 0, 0xD0, 0x1C]
    );
    assert_eq!(
        frame(0x10, 1, 1, 100, &DATA),
        [
            0xAA, 0x55, 0x10, 0x01, 0x01, 0, 0, 0, 0x64, 0, 0x10, 0, 0, 0, 0x3E, 0, 0, 0, 0xBE, 0,
            0, 0x80, 0x3F, 0, 0, 0, 0x3F, 0x7C, 0xC5
        ]
    );
    let mut p = Port::default();
    send(&mut p, 0, &frame(0x10, 3, 3, 100, &[]));
    assert_eq!(p.refus(), 0);
    assert_eq!(p.derniere(), Some(3));
    assert!(p.reponse().is_some());
    let mut p = Port::default();
    send(&mut p, 0, &frame(0x10, 1, 1, 100, &DATA));
    assert_eq!(p.refus(), 0);
    let r = p.aide(0).expect("a valid assistance frame is accepted");
    assert_eq!(r.axes, [0.125, -0.125, 1.0]);
    assert_eq!(r.throttle, 0.5);
}

#[test]
fn f21_other_major_version_is_refused_even_with_a_valid_crc() {
    // Finding F21: the parser refuses the frame when the high nibble of the
    // version byte differs from VERSION >> 4 (error 3). The frame below has
    // a correct CRC and a valid command, so only this gate can refuse it.
    // Without the gate the frame would be accepted and this test would fail.
    let mut p = Port::default();
    send(&mut p, 0, &frame(0x20, 3, 7, 100, &[]));
    assert!(p.derniere().is_none());
    assert!(p.refus() > 0);
    assert!(p.reponse().is_none());
    assert!(p.aide(0).is_none());
}

#[test]
fn f21_minor_version_in_the_low_nibble_is_accepted_today() {
    // Finding F21 asked whether the low-nibble variants are intentional. The
    // README answers: "New type: minor version. Changed format or meaning:
    // major version." The gate compares the major (high nibble) only, so
    // 0x1F (major 1, minor 15) is accepted on purpose. This test pins that
    // behaviour: tightening the gate to the whole byte must be a decision,
    // not a side effect.
    let mut p = Port::default();
    send(&mut p, 0, &frame(0x1F, 3, 8, 100, &[]));
    assert_eq!(p.refus(), 0);
    assert_eq!(p.derniere(), Some(8));
}

#[test]
fn f23_test_only_command_250_is_refused_in_this_build() {
    // Finding F23: commandes.rs maps (250, []) to Action::Version only under
    // #[cfg(test)]. Integration tests build the crate without cfg(test), so
    // type 250 must be refused here (error 7). If the attribute is removed,
    // the frame is accepted and this test fails: the hook would become a
    // hidden command of a production build.
    let mut p = Port::default();
    send(&mut p, 0, &frame(0x10, 250, 9, 100, &[]));
    assert_eq!(p.refus(), 1);
    assert!(p.derniere().is_none());
    assert!(p.reponse().is_none());
    assert!(p.aide(0).is_none());
}
