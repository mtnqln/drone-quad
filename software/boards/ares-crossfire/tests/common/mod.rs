pub fn frame(values: [u16; 6], flags: u8) -> [u8; 25] {
    let mut bytes = [0; 25];
    bytes[0] = 15;
    bytes[23] = flags;
    for (i, us) in values.into_iter().enumerate() {
        let raw = ((us - 880) * 8 + 2) / 5;
        for bit in 0..11 {
            let at = i * 11 + bit;
            bytes[1 + at / 8] |= ((raw >> bit & 1) as u8) << (at % 8);
        }
    }
    bytes
}
