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

#[test]
fn distinct_channels_in_wire_order() {
    let mut data = [0u8; 33];
    data[..2].copy_from_slice(&[32, 64]);
    let channels = core::array::from_fn(|i| 315 * i as u16);
    for (bytes, value) in data[2..30].as_chunks_mut::<2>().0.iter_mut().zip(channels) {
        bytes.copy_from_slice(&value.to_le_bytes());
    }
    let sum = data[..30].iter().copied().map(u16::from).sum::<u16>();
    data[30..32].copy_from_slice(&(!sum).to_le_bytes());
    assert_eq!(ibus_ia6b(&data[..32]), Some(channels));
    assert_eq!(ibus_ia6b(&data), None);
}

#[test]
fn dshot_wire_length_and_single_bit_errors() {
    use controle::frames::dshot_bytes;
    for inverted in [false, true] {
        let word = if inverted { 0xfff0_u16 } else { 0xffff };
        let bytes = word.to_be_bytes();
        assert_eq!(dshot_bytes(&bytes, inverted), Some((2047, true)));
        for size in 0..2 {
            assert_eq!(dshot_bytes(&bytes[..size], inverted), None);
        }
        assert_eq!(dshot_bytes(&[0; 3], inverted), None);
        for bit in 0..16 {
            assert_eq!(
                dshot_bytes(&(word ^ (1 << bit)).to_be_bytes(), inverted),
                None
            );
        }
    }
}
