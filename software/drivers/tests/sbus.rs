//! S-BUS: the same tests as i-BUS, plus what a frame without a checksum needs.
use drivers::radio::{Link, Mapping, Protocol, Radio, Received};
use drivers::sbus::{Decoder, Frame, QUIET_US};
mod common;
use common::{ibus_frame, sbus_frame, Rng};

const BYTE_US: u64 = 120;
const LOST: u8 = 4;
const FAILSAFE: u8 = 8;
const MID: [u16; 14] = [1500; 14];

/// Sends bytes in a row, then a pause. The board asks every 125 µs.
fn send(d: &mut Decoder, t: &mut u64, bytes: &[u8], pause: u64) -> Vec<Frame> {
    let mut got = Vec::new();
    for b in bytes {
        *t += BYTE_US;
        got.extend(d.quiet(*t).map(|f| f.0));
        d.push(*b, false, *t);
    }
    let end = *t + pause;
    while *t < end {
        *t += 125;
        got.extend(d.quiet(*t).map(|f| f.0));
    }
    got
}

fn with(changes: &[(usize, u16)]) -> [u16; 14] {
    let mut c = MID;
    changes.iter().for_each(|(i, v)| c[*i] = *v);
    c
}

fn good(channels: [u16; 14]) -> Frame {
    Frame {
        channels,
        lost: false,
        failsafe: false,
    }
}

struct Line {
    radio: Radio,
    now: u64,
}
impl Line {
    fn new() -> Self {
        let mapping = Mapping {
            protocol: Protocol::Sbus,
            ..Mapping::ASSUMED
        };
        Self {
            radio: Radio::new(mapping).unwrap(),
            now: 10_000,
        }
    }
    /// One frame, then the pause up to the next one, 7 ms after its start.
    fn send(&mut self, channels: [u16; 14], flags: u8) -> &mut Self {
        self.bytes(&sbus_frame(channels, flags), None)
    }
    fn bytes(&mut self, bytes: &[u8], damaged: Option<usize>) -> &mut Self {
        let end = self.now + 7000;
        for (i, &byte) in bytes.iter().enumerate() {
            self.now += BYTE_US;
            self.radio.quiet(self.now);
            let damaged = damaged == Some(i);
            self.radio.push(Received { byte, damaged }, self.now);
        }
        while self.now < end {
            self.now += 125;
            self.radio.quiet(self.now);
        }
        self
    }
    fn twice(&mut self, channels: [u16; 14]) -> &mut Self {
        self.send(channels, 0).send(channels, 0)
    }
    /// Enabled, throttle, age.
    fn request(&self) -> Option<(bool, f32, i64)> {
        self.radio
            .request(self.now)
            .map(|r| (r.enabled, r.throttle, r.age_us))
    }
}

#[test]
fn known_frame() {
    // 16 channels at 992, packed with Python: sum(992 << 11 * i for i in range(16)).
    let mut wire = vec![0x0f];
    wire.extend(
        [
            0xe0, 0x03, 0x1f, 0xf8, 0xc0, 0x07, 0x3e, 0xf0, 0x81, 0x0f, 0x7c,
        ]
        .repeat(2),
    );
    wire.extend([0, 0]);
    assert_eq!(sbus_frame(MID, 0).to_vec(), wire);
    let (mut d, mut t) = (Decoder::default(), 0);
    assert!(
        send(&mut d, &mut t, &wire, 0).is_empty(),
        "not finished yet"
    );
    let end = t;
    assert_eq!(d.quiet(end + QUIET_US - 1), None);
    assert_eq!(d.quiet(end + QUIET_US), Some((good(MID), end)));
    assert_eq!(d.quiet(end + 2 * QUIET_US), None, "once only");
    assert_eq!(d.rejected(), 0);
}

#[test]
fn channels_use_the_ibus_scale() {
    for us in 880..=2159 {
        let channels = std::array::from_fn(|i| if i % 2 == 0 { us } else { 3039 - us });
        let (mut d, mut t) = (Decoder::default(), 0);
        let got = send(&mut d, &mut t, &sbus_frame(channels, 0), 2000);
        assert_eq!(got, [good(channels)]);
    }
}

#[test]
fn flags_are_read() {
    for flags in 0..=255u8 {
        let (mut d, mut t) = (Decoder::default(), 0);
        let got = send(&mut d, &mut t, &sbus_frame(MID, flags), 2000);
        let expected = Frame {
            channels: MID,
            lost: flags & LOST != 0,
            failsafe: flags & FAILSAFE != 0,
        };
        // The high bits are always 0. The two low ones are switches 17 and 18.
        assert_eq!(got, vec![expected; usize::from(flags < 16)], "{flags}");
    }
}

/// A single wrong bit breaks the parity, so the serial port marks the byte.
#[test]
fn every_marked_byte_costs_its_frame_only() {
    for i in 0..25 {
        let (mut d, mut t) = (Decoder::default(), 0);
        for (k, b) in sbus_frame(MID, 0).into_iter().enumerate() {
            t += BYTE_US;
            d.push(b, k == i, t);
        }
        assert_eq!(d.quiet(t + QUIET_US), None, "byte {i}");
        assert_eq!(d.rejected(), 1);
        t += 4000;
        let next = send(&mut d, &mut t, &sbus_frame(MID, 0), 4000);
        assert_eq!(next, [good(MID)], "byte {i}");
    }
}

#[test]
fn every_lost_added_or_cut_byte_costs_one_frame_only() {
    // Bytes that look like a header, a footer or good flags, everywhere.
    for channels in [MID, [880; 14], with(&[(0, 889), (13, 2159)])] {
        let frame = sbus_frame(channels, 0);
        for i in 0..=25 {
            let mut all = vec![frame[..i].to_vec(), frame[i..].to_vec()];
            for extra in [0x00, 0x0f, 0x55, 0xff] {
                let mut added = frame.to_vec();
                added.insert(i, extra);
                all.push(added);
            }
            if i < 25 {
                let mut lost = frame.to_vec();
                lost.remove(i);
                all.push(lost);
            }
            for bad in all.into_iter().filter(|b| b.len() != 25) {
                let (mut d, mut t) = (Decoder::default(), 0);
                assert_eq!(send(&mut d, &mut t, &bad, 4000), [], "byte {i}");
                let next = send(&mut d, &mut t, &frame, 4000);
                assert_eq!(next, [good(channels)], "byte {i}");
            }
        }
    }
}

#[test]
fn a_shifted_stream_without_silence_gives_nothing() {
    for start in 0..25 {
        let stream = sbus_frame(MID, 0).repeat(20);
        let (mut d, mut t) = (Decoder::default(), 0);
        assert_eq!(send(&mut d, &mut t, &stream[start..], 4000), []);
        let next = send(&mut d, &mut t, &sbus_frame(MID, 0), 4000);
        assert_eq!(next, [good(MID)]);
    }
}

/// The board read nothing for a while: the pause may hide other bytes.
#[test]
fn a_late_board_drops_the_frame() {
    for stop in 1..=25 {
        let frame = sbus_frame(MID, 0);
        let (mut d, mut t) = (Decoder::default(), 5000);
        frame[..stop].iter().for_each(|b| d.push(*b, false, t));
        t += 3000;
        frame.iter().for_each(|b| d.push(*b, false, t));
        let got = d.quiet(t + QUIET_US);
        assert_eq!(got, Some((good(MID), t)), "the last frame is whole");
        assert_eq!(d.rejected(), 1);
    }
    // Two frames read at once.
    let mut d = Decoder::default();
    let two = sbus_frame(MID, 0).repeat(2);
    two.iter().for_each(|b| d.push(*b, false, 5000));
    assert_eq!(d.quiet(9000), None);
}

/// Keeps what came since the last silence, and checks each accepted frame against it.
#[test]
fn random_bytes_never_make_a_bad_frame() {
    let mut rng = Rng(0x9e37_79b9);
    let (mut d, mut now) = (Decoder::default(), 0u64);
    let mut feed: Vec<(u8, bool)> = Vec::new();
    let (mut clean, mut accepted, mut noise) = (0, 0, 0);
    for i in 0..300_000u32 {
        let real = i % 8 == 0;
        let channels = std::array::from_fn(|_| 1000 + rng.below(1001) as u16);
        let bytes: Vec<(u8, bool)> = if real {
            clean += 1;
            sbus_frame(channels, 0).map(|b| (b, false)).to_vec()
        } else {
            // Often the right length, header and footer, to come close to a frame.
            let length = [25, 25, 24, 26, rng.below(60) as usize][rng.below(5) as usize];
            let mut b: Vec<_> = (0..length)
                .map(|_| (rng.next() as u8, rng.below(100) == 0))
                .collect();
            if let (Some(first), 0) = (b.first_mut(), rng.below(2)) {
                first.0 = 0x0f;
            }
            if let (Some(last), 0) = (b.last_mut(), rng.below(2)) {
                last.0 = 0;
            }
            b
        };
        for &(b, damaged) in &bytes {
            now += 1 + u64::from(rng.below(199));
            assert_eq!(d.quiet(now), None);
            d.push(b, damaged, now);
            feed.push((b, damaged));
        }
        let end = now;
        now += QUIET_US + u64::from(rng.below(500));
        let got = d.quiet(now);
        if real {
            assert_eq!(got, Some((good(channels), end)));
        }
        if let Some((frame, date)) = got {
            assert_eq!(date, end);
            assert_eq!(feed.len(), 25);
            assert!(feed.iter().all(|(_, damaged)| !damaged));
            assert_eq!((feed[0].0, feed[24].0, feed[23].0 >> 4), (0x0f, 0, 0));
            let bit = |n: usize| u32::from(feed[1 + n / 8].0 >> (n % 8) & 1);
            for (c, us) in frame.channels.into_iter().enumerate() {
                let raw: u32 = (0..11).map(|b| bit(11 * c + b) << b).sum();
                let exact = (f64::from(raw) - 192.) / 1.6 + 1000.;
                assert!((f64::from(us) - exact).abs() <= 0.5);
            }
            accepted += 1;
            noise += u32::from(!real);
        }
        feed.clear();
    }
    assert_eq!(accepted - noise, clean);
    // This is the weakness of S-BUS: noise with the right shape passes the decoder.
    assert!(noise > 0);
}

/// Real frames on a noisy line, with the marks that a parity bit gives: only real channels go through.
#[test]
fn wrong_bits_seen_by_the_parity_never_reach_the_pilot_request() {
    let mut rng = Rng(0x51f1_5e0d);
    let mut line = Line::new();
    let steady = with(&[(2, 1400), (4, 2000)]);
    line.twice(steady);
    let (mut refused, mut fresh) = (0, 0);
    for _ in 0..20_000 {
        let mut bytes = sbus_frame(steady, 0);
        let i = rng.below(25) as usize;
        let hit = rng.below(3) == 0;
        if hit {
            // One or three wrong bits.
            for _ in 0..1 + 2 * rng.below(2) {
                bytes[i] ^= 1 << rng.below(8);
            }
        }
        // Three hits on bits can cancel each other: then the byte still has one wrong bit.
        line.bytes(&bytes, hit.then_some(i));
        let (enabled, throttle, age) = line.request().unwrap();
        assert_eq!((enabled, throttle), (true, 0.4));
        assert_eq!(age > 7000, hit);
        refused += u32::from(hit);
        fresh += u32::from(!hit);
    }
    assert!(refused > 5000 && fresh > 10_000);
}

/// The parity misses two wrong bits in one byte. One such frame must not arm, disarm or jump.
#[test]
fn one_wrong_frame_never_moves_a_switch_or_makes_a_large_jump() {
    for (from, wrong) in [
        (with(&[(2, 1000), (4, 1000)]), with(&[(2, 1000), (4, 2000)])),
        (with(&[(2, 1400), (4, 2000)]), with(&[(2, 1400), (4, 1000)])),
        (with(&[(2, 1400), (4, 2000)]), with(&[(2, 1800), (4, 2000)])),
        (
            with(&[(2, 1400), (4, 2000)]),
            with(&[(2, 1400), (0, 1900), (4, 2000)]),
        ),
        (
            with(&[(2, 1400), (4, 2000)]),
            with(&[(2, 1400), (4, 2000), (5, 2000)]),
        ),
        (with(&[(2, 1400), (4, 2000)]), with(&[(2, 2150), (4, 1000)])),
    ] {
        let mut line = Line::new();
        line.twice(from);
        let before = line.radio.request(line.now).unwrap();
        let assist = line.radio.assist_requested();
        line.send(wrong, 0).send(from, 0);
        let after = line.radio.request(line.now).unwrap();
        assert_eq!(
            (after.enabled, after.throttle),
            (before.enabled, before.throttle)
        );
        assert_eq!(after.axes, before.axes);
        assert_eq!(line.radio.assist_requested(), assist);
        assert_eq!(after.age_us, before.age_us + 14_000, "not fresh");
        line.send(from, 0);
        assert_eq!(line.request().unwrap().2, before.age_us);
    }
    // Every pair of wrong bits in one byte of a safe frame: the switch stays off.
    let safe = with(&[(2, 1000), (4, 1000)]);
    for byte in 0..25 {
        for (a, b) in (0..8).flat_map(|a| (0..a).map(move |b| (a, b))) {
            let mut line = Line::new();
            let mut bad = sbus_frame(safe, 0);
            bad[byte] ^= 1 << a | 1 << b;
            line.twice(safe).bytes(&bad, None);
            assert!(!line.request().is_some_and(|r| r.0), "{byte} {a} {b}");
            line.twice(safe);
            assert_eq!(line.radio.link(), Link::Good);
        }
    }
}

#[test]
fn a_real_change_needs_two_frames_and_a_stick_move_only_one() {
    let mut line = Line::new();
    assert_eq!(line.radio.link(), Link::Waiting);
    line.send(with(&[(2, 1000)]), 0);
    assert_eq!((line.radio.link(), line.request()), (Link::Waiting, None));
    line.send(with(&[(2, 1000)]), 0);
    let (enabled, throttle, age) = line.request().unwrap();
    assert_eq!((enabled, throttle), (false, 0.));
    // The age starts at the last byte: 7 ms less 3 ms.
    assert!((3900..=4200).contains(&age), "{age}");
    line.send(with(&[(2, 1300)]), 0);
    assert_eq!(line.request().unwrap().1, 0.3);
    let on = with(&[(2, 1300), (4, 2000)]);
    assert!(!line.send(on, 0).request().unwrap().0);
    assert!(line.send(on, 0).request().unwrap().0);
    let off = with(&[(2, 1300), (4, 1000)]);
    assert!(line.send(off, 0).request().unwrap().0);
    assert!(!line.send(off, 0).request().unwrap().0);
    // Unused channels are free.
    line.send(with(&[(2, 1300), (4, 1000), (9, 2150)]), 0);
    assert!(line.request().unwrap().2 < 5000);
}

#[test]
fn the_failsafe_flag_or_value_removes_the_request_at_once() {
    let on = with(&[(2, 1400), (4, 2000), (5, 2000)]);
    let low = with(&[(2, 900), (4, 2000), (5, 2000)]);
    // The channels are held: only the flag shows the loss.
    for (channels, flags) in [(on, FAILSAFE), (on, FAILSAFE | LOST), (low, 0), (low, LOST)] {
        let mut line = Line::new();
        assert!(line.twice(on).request().unwrap().0);
        line.send(channels, flags);
        assert_eq!((line.radio.link(), line.request()), (Link::Failsafe, None));
        assert!(!line.radio.assist_requested());
        assert_eq!(
            line.radio.request_for_gate(line.now).map(|r| r.enabled),
            None
        );
        // Back after two good frames.
        assert_eq!(line.send(on, 0).request(), None);
        assert!(line.send(on, 0).request().is_some());
        assert_eq!(line.radio.link(), Link::Good);
    }
}

#[test]
fn lost_frames_age_like_a_silence() {
    let mut line = Line::new();
    line.twice(with(&[(2, 1400), (4, 2000)]));
    let age = line.request().unwrap().2;
    for i in 1..=100 {
        // Held or wrong channels, both ignored.
        line.send(with(&[(2, 1400 + i), (4, 2000)]), LOST);
        let expected = (true, 0.4, age + 7000 * i64::from(i));
        assert_eq!(line.request(), Some(expected));
    }
    assert!(line.request().unwrap().2 > 500_000, "a loss for the kernel");
}

#[test]
fn a_used_channel_out_of_range_does_not_refresh_the_request() {
    for (channel, value) in [(0, 940), (3, 2060), (2, 2100), (2, 945)] {
        let mut line = Line::new();
        line.twice(MID);
        let age = line.request().unwrap().2;
        line.twice(with(&[(channel, value)]));
        assert_eq!(line.radio.link(), Link::OutOfRange);
        assert_eq!(line.request().unwrap().2, age + 14_000);
    }
    // Switch off still works with a broken stick.
    let mut line = Line::new();
    line.twice(with(&[(4, 2000)]));
    line.twice(with(&[(3, 900), (4, 1000)]));
    assert_eq!(line.radio.link(), Link::OutOfRange);
    assert!(!line.request().unwrap().0);
}

#[test]
fn the_wrong_protocol_never_gives_a_request() {
    let mut line = Line::new();
    let mut ibus = Radio::new(Mapping::ASSUMED).unwrap();
    for _ in 0..200 {
        line.bytes(&ibus_frame(with(&[(4, 2000)])), None);
        for b in sbus_frame(with(&[(4, 2000)]), 0) {
            line.now += BYTE_US;
            ibus.push(b, line.now);
            ibus.quiet(line.now);
        }
    }
    assert_eq!((line.radio.link(), line.request()), (Link::Waiting, None));
    assert!(ibus.link() == Link::Waiting && ibus.request(line.now).is_none());
}

/// Silence, all zeros (failsafe value) and all ones (a line that is not inverted).
#[test]
fn a_dead_line_is_never_good() {
    for byte in [0, 0xff] {
        let mut line = Line::new();
        for _ in 0..50 {
            line.bytes(&[byte; 25], None);
        }
        assert_eq!((line.radio.link(), line.request()), (Link::Waiting, None));
    }
    let mut line = Line::new();
    let mut zeros = [0; 25];
    zeros[0] = 0x0f;
    line.bytes(&zeros, None).bytes(&zeros, None);
    assert_eq!((line.radio.link(), line.request()), (Link::Failsafe, None));
}

#[test]
fn requests_stay_bounded_with_random_frames_and_dates() {
    let mut rng = Rng(0x2bad_4e1d);
    let mut line = Line::new();
    let mut checked = 0;
    let mut channels = MID;
    for _ in 0..20_000 {
        // Often the same channels again, or nothing would be accepted.
        if rng.below(3) == 0 {
            channels = std::array::from_fn(|_| 880 + rng.below(1280) as u16);
        }
        let now = match rng.below(6) {
            0 => 0,
            1 => u64::MAX,
            2 => u64::from(rng.next()),
            _ => line.now.saturating_add(u64::from(rng.below(9000))),
        };
        for b in sbus_frame(channels, rng.below(3) as u8) {
            line.radio.push(b, now);
        }
        line.now = now.saturating_add(QUIET_US);
        line.radio.quiet(line.now);
        for t in [line.now, 0, u64::MAX, u64::from(rng.next())] {
            if let Some(q) = line.radio.request(t) {
                checked += 1;
                assert!(q.age_us >= 0 && (0.0..=1.0).contains(&q.throttle));
                assert!(q.axes[0].abs() <= 0.5 && q.axes[1].abs() <= 0.5 && q.axes[2].abs() <= 2.);
            }
        }
    }
    assert!(checked > 1000, "{checked}");
}
