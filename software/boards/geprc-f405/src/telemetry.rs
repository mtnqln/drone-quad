use crate::board::MOTOR_POLES;

/// At 3 MHz each 375 kbit/s bit covers eight samples.
pub fn rpm(samples: &[u16], mask: u16) -> Option<f32> {
    if !mask.is_power_of_two() {
        return None;
    }
    let starts = samples.len().checked_sub(21 * 8)?;
    let start = samples[..=starts].iter().position(|v| v & mask == 0)?;
    let bits = samples.get(start.checked_sub(1)?..start + 21 * 8)?;
    let mut previous = mask;
    let mut line = 0;
    for &[a, b, c, d, e, f, g, h] in bits.as_chunks::<8>().0 {
        // Allow one transition within ±1 sample of each boundary.
        let (x, y, z) = (previous ^ a, a ^ b, b ^ c);
        let extra = (x & y) | ((x | y) & z);
        let unstable = (c ^ d) | (e ^ f) | (g ^ h) | (d ^ e) | (f ^ g);
        if (extra | unstable) & mask != 0 {
            return None;
        }
        line = line << 1 | u32::from(c & mask != 0);
        previous = h;
    }
    drivers::dshot::decode(line).ok()?.rpm(MOTOR_POLES)
}
#[cfg(test)]
mod tests {
    use super::rpm;
    use crate::board::MOTOR_POLES;

    const PIN: u16 = 1 << 9;
    const START: usize = 70;
    // 0x3f47 before GCR. Electrical period = 500 << 1 microseconds.
    const RUNNING: u32 = 0xed525;

    fn capture(line: u32, jitter: bool) -> [u16; 288] {
        let mut samples = [PIN; 288];
        for i in 0..21 {
            let at = START + 8 * i;
            let at = if !jitter || i == 0 {
                at
            } else if i % 2 == 0 {
                at + 1
            } else {
                at - 1
            };
            samples[at..].fill(if line & (1 << (20 - i)) == 0 { 0 } else { PIN });
        }
        for (i, sample) in samples.iter_mut().enumerate() {
            *sample |= (i as u16).wrapping_mul(12345) & !PIN;
        }
        samples
    }

    #[test]
    fn port_samples_to_mechanical_speed() {
        for jitter in [false, true] {
            let samples = capture(RUNNING, jitter);
            let expected = 120_000. / f32::from(MOTOR_POLES);
            assert!((rpm(&samples, PIN).unwrap() - expected).abs() < 0.01);
            assert_eq!(rpm(&capture(0x52951, jitter), PIN), Some(0.));
        }
    }

    #[test]
    fn no_complete_answer() {
        let samples = capture(RUNNING, false);
        assert_eq!(rpm(&[], PIN), None);
        assert_eq!(rpm(&[PIN; 288], PIN), None);
        assert_eq!(rpm(&[0; 288], PIN), None);
        assert_eq!(rpm(&samples[START..], PIN), None);
        assert_eq!(rpm(&samples[..START + 167], PIN), None);
        assert_eq!(rpm(&samples, 0), None);
        assert_eq!(rpm(&samples, PIN | 1), None);
    }

    #[test]
    fn bad_data_and_damaged_edges() {
        // Extended telemetry, zero period, and 0x3f46 with a bad checksum.
        for line in [0xe45c9, 0x8ba35, RUNNING ^ 1] {
            assert_eq!(rpm(&capture(line, false), PIN), None);
        }
        for range in [
            40..41,
            85..86,
            109..111,
            78..238,
            98..99,
            102..110,
            82..90,
            110..114,
        ] {
            let mut samples = capture(RUNNING, false);
            for s in &mut samples[range.clone()] {
                *s ^= PIN;
            }
            assert_eq!(rpm(&samples, PIN), None, "{range:?}");
        }
    }
}
