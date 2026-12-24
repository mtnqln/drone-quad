use controle::frames::{dshot, ibus_ia6b};

#[test]
fn ibus_known_frame_and_bit_errors() {
    // 14 × 1500 (0x05dc), somme des 30 octets = 3246.
    let mut data = [
        0x20, 0x40, 220, 5, 220, 5, 220, 5, 220, 5, 220, 5, 220, 5, 220, 5, 220, 5, 220, 5, 220, 5,
        220, 5, 220, 5, 220, 5, 220, 5, 0x51, 0xf3,
    ];
    assert_eq!(ibus_ia6b(&data), Some([1500; 14]));
    for i in 0..32 {
        assert_eq!(ibus_ia6b(&data[..i]), None);
    }
    for bit in 0..256 {
        let mut broken = data;
        broken[bit / 8] ^= 1 << (bit % 8);
        assert_eq!(ibus_ia6b(&broken), None);
    }
    data[3] += 0x10;
    data[30] -= 0x10;
    assert_eq!(ibus_ia6b(&data), Some([1500; 14]));
    data[1] -= 1;
    data[30] += 1;
    assert_eq!(ibus_ia6b(&data), None);
}
#[test]
fn exhaust_dshot_words() {
    for word in 0..=u16::MAX {
        // Vérification indépendante par parité de chaque colonne.
        let valid = (0..4).all(|bit| ((word >> bit) & 0x1111).count_ones() % 2 == 0);
        for inverted in [false, true] {
            let frame = if inverted { word ^ 15 } else { word };
            assert_eq!(
                dshot(frame, inverted),
                valid.then_some((word >> 5, word & 16 != 0))
            );
        }
    }
}
