use drivers::ibus::{Decoder, SILENCE_US};
mod common;
use common::{ibus_frame, Rng};

/// Sends bytes 87 µs apart (115200 baud) and collects the frames.
fn send(d: &mut Decoder, t: &mut u64, bytes: &[u8]) -> Vec<[u16; 14]> {
    let push = |b: &u8| {
        *t += 87;
        d.push(*b, *t)
    };
    bytes.iter().filter_map(push).collect()
}

#[test]
fn known_frame() {
    // 14 channels at 1500. The checksum is 0xffff - 3246 = 0xf351, low byte first.
    let mut wire = vec![0x20, 0x40];
    wire.extend([0xdc, 0x05].repeat(14));
    wire.extend([0x51, 0xf3]);
    assert_eq!(ibus_frame([1500; 14]).to_vec(), wire);
    let mut d = Decoder::default();
    for (i, b) in wire.iter().enumerate() {
        let got = d.push(*b, i as u64);
        assert_eq!(got, (i == 31).then_some([1500; 14]));
    }
    assert_eq!(d.rejected(), 0);
}

#[test]
fn every_single_bit_error_is_refused_and_the_next_frame_is_read() {
    let good = ibus_frame(std::array::from_fn(|i| 1000 + 70 * i as u16));
    for bit in 0..256 {
        let (mut d, mut t) = (Decoder::default(), 0);
        let mut bad = good;
        bad[bit / 8] ^= 1 << (bit % 8);
        assert!(send(&mut d, &mut t, &bad).is_empty(), "bit {bit}");
        assert_eq!(send(&mut d, &mut t, &good).len(), 1, "bit {bit}");
    }
}

#[test]
fn every_lost_or_added_byte_costs_one_frame_only() {
    let good = ibus_frame([1234; 14]);
    for i in 0..32 {
        let mut lost = good.to_vec();
        lost.remove(i);
        let mut added = good.to_vec();
        added.insert(i, 0x20);
        for bad in [lost, added] {
            let (mut d, mut t) = (Decoder::default(), 0);
            send(&mut d, &mut t, &bad);
            let got = send(&mut d, &mut t, &good);
            assert_eq!(got, [[1234; 14]], "byte {i}");
        }
    }
}

#[test]
fn header_inside_data() {
    // 0x4020 is the header, low byte first. The decoder starts in the middle of a frame.
    let tricky = ibus_frame([0x4020; 14]);
    for start in 0..32 {
        let (mut d, mut t) = (Decoder::default(), 0);
        send(&mut d, &mut t, &tricky[start..]);
        let mut count = 0;
        for _ in 0..20 {
            for f in send(&mut d, &mut t, &tricky) {
                assert_eq!(f, [0x020; 14]);
                count += 1;
            }
        }
        // Back to back frames with no silence: at worst one false start per header.
        assert!(count >= 5, "start {start}: {count}");
    }
    // The normal silence between two frames gives the start at once.
    let (mut d, mut t) = (Decoder::default(), 0);
    send(&mut d, &mut t, &tricky[2..]);
    t += SILENCE_US;
    assert_eq!(send(&mut d, &mut t, &tricky).len(), 1);
}

#[test]
fn only_full_frames_count_as_rejected() {
    let (mut d, mut t) = (Decoder::default(), 0);
    send(&mut d, &mut t, &[0x20, 0x55].repeat(40));
    assert_eq!(d.rejected(), 0, "no header");
    send(&mut d, &mut t, &ibus_frame([0; 14])[..31]);
    send(&mut d, &mut t, &[0]);
    assert_eq!(d.rejected(), 1);
}

#[test]
fn silence_drops_a_partial_frame() {
    let good = ibus_frame([1500; 14]);
    for (pause, read) in [(SILENCE_US - 88, 1), (SILENCE_US - 87, 0)] {
        let (mut d, mut t) = (Decoder::default(), 0);
        send(&mut d, &mut t, &good[..31]);
        t += pause;
        assert_eq!(send(&mut d, &mut t, &good[31..]).len(), read);
    }
}

#[test]
fn noise_never_makes_a_wrong_frame() {
    let mut r = Rng(0x1234_5678);
    let (mut d, mut t) = (Decoder::default(), 0);
    let (mut good, mut sent) = (0, 0);
    for _ in 0..20_000 {
        let noise: Vec<u8> = (0..r.below(40)).map(|_| r.next() as u8).collect();
        assert!(send(&mut d, &mut t, &noise).is_empty());
        let channels = std::array::from_fn(|_| 1000 + r.below(1001) as u16);
        // The noise may hide the start of one frame, never of the next one.
        t += 4000;
        for f in send(&mut d, &mut t, &ibus_frame(channels)) {
            assert_eq!(f, channels);
            good += 1;
        }
        sent += 1;
    }
    assert!(good * 100 >= sent * 95, "{good} of {sent}");
    assert!(d.rejected() > 0);
}
