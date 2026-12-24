//! A waiting queue must not make an old command look young (issue 123).
use port::{trame, Port, BUDGET};
use std::collections::VecDeque;

/// The longest message: a queue up to this size is kept.
const ONE: usize = 45;

/// A type 1 command; `roll` is free to mark it.
fn command(sequence: u32, roll: f32) -> Vec<u8> {
    let data: Vec<u8> = [roll, 0., 0., 0.5].map(f32::to_le_bytes).concat();
    trame(1, sequence, 200, &data).unwrap().octets().to_vec()
}

/// Gives the whole queue to the port, as the drone does, until it is empty.
fn drain(p: &mut Port, t: u64, mut queue: &[u8]) -> usize {
    let mut steps = 0;
    while !queue.is_empty() {
        let used = p.pas(t, queue);
        assert!(used > 0 && used <= queue.len());
        queue = &queue[used..];
        steps += 1;
    }
    steps
}

/// `count` messages every `every` steps. Returns (accepted commands, drops seen).
fn line(hz: u64, count: u32, every: u64) -> (u32, u32) {
    let period = 1_000_000 / hz;
    // Time to read one longest message.
    let slack = (ONE.div_ceil(BUDGET) as u64 * period) as i64;
    let (mut p, mut queue) = (Port::default(), VecDeque::new());
    let (mut sequence, mut accepted, mut drops, mut last) = (0, 0, 0, None);
    for step in 0..hz * 2 {
        let now = step * period;
        if step % every == 0 {
            for _ in 0..count {
                sequence += 1;
                // The roll carries the sending date in µs, exact in f32 below 16 s.
                queue.extend(command(sequence, now as f32));
            }
        }
        let used = p.pas(now, queue.make_contiguous());
        drops += u32::from(used > BUDGET);
        queue.drain(..used);
        assert!(queue.len() <= ONE);
        if let Some(r) = p.aide(now) {
            let real = now as i64 - r.axes[0] as i64;
            assert!(real - r.age_us <= slack, "{real} µs old, said {}", r.age_us);
        }
        if p.derniere() != last {
            last = p.derniere();
            accepted += 1;
        }
    }
    (accepted, drops)
}

#[test]
fn overload_never_hides_the_age() {
    for hz in [400, 8000] {
        for (count, every) in [(1, 2), (1, 3), (2, 7), (10, 100)] {
            let (accepted, drops) = line(hz, count, every);
            assert!(accepted > 0, "{hz} Hz, {count} every {every}");
            assert!(drops > 0, "{hz} Hz, {count} every {every}");
        }
        // Faster than the line: there may be no command, but never an old one.
        assert!(line(hz, 3, 1).1 > 0);
    }
}

#[test]
fn slow_sender_loses_nothing() {
    for hz in [400, 8000] {
        // 29 bytes every 4 steps fit in 8 bytes per step.
        for every in [4, 40] {
            let (accepted, drops) = line(hz, 1, every);
            assert_eq!(drops, 0);
            assert!(u64::from(accepted) >= hz * 2 / every - 1);
        }
    }
}

#[test]
fn burst_keeps_only_the_newest() {
    let mut p = Port::default();
    let queue: Vec<u8> = (1..=10).flat_map(|s| command(s, 0.)).collect();
    assert_eq!(p.pas(0, &queue), queue.len() - ONE + BUDGET);
    drain(&mut p, 0, &queue[queue.len() - ONE + BUDGET..]);
    assert_eq!(p.derniere(), Some(10));
    assert!(p.aide(0).is_some());
    assert!(p.refus() > 0);
}

#[test]
fn exactly_one_message_is_kept() {
    let long = trame(99, 1, 100, &[0; 32]).unwrap().octets().to_vec();
    assert_eq!(long.len(), ONE);
    let mut p = Port::default();
    assert_eq!(p.pas(0, &long), BUDGET);
    drain(&mut p, 0, &long[BUDGET..]);
    // Only the unknown type is refused: nothing was dropped.
    assert_eq!((p.refus(), p.derniere()), (1, None));
    let one = command(1, 0.);
    let mut p = Port::default();
    assert_eq!(drain(&mut p, 0, &one), 4);
    assert_eq!((p.refus(), p.derniere()), (0, Some(1)));
    // One byte more than the longest message drops the oldest byte.
    let mut over = long;
    over.push(0);
    assert_eq!(Port::default().pas(0, &over), 1 + BUDGET);
}

#[test]
fn dropped_commands_are_never_valid() {
    let mut queue = command(1, 0.);
    queue.resize(200, 0);
    let mut p = Port::default();
    drain(&mut p, 0, &queue);
    assert!(p.aide(0).is_none() && p.derniere().is_none());
    // A command already accepted is neither refreshed nor removed.
    drain(&mut p, 0, &command(1, 0.));
    drain(&mut p, 50_000, &queue);
    assert_eq!(p.aide(50_000).unwrap().age_us, 50_000);
    assert_eq!(p.derniere(), Some(1));
    assert!(p.aide(200_001).is_none());
}

#[test]
fn broken_bytes_then_a_good_message() {
    let good = command(7, 0.);
    for junk in [1, 16, 100, 4000] {
        let mut queue: Vec<u8> = [0xAA, 0x55, 0x10, 0xAA]
            .into_iter()
            .cycle()
            .take(junk)
            .collect();
        queue.resize(junk + ONE, 0);
        queue.extend(&good);
        let mut p = Port::default();
        drain(&mut p, 0, &queue);
        assert_eq!(p.derniere(), Some(7), "{junk}");
        assert!(p.refus() > 0);
    }
    // The queue overflows while a message is half read: it starts again cleanly.
    let mut p = Port::default();
    assert_eq!(p.pas(0, &good[..BUDGET]), BUDGET);
    let mut queue = vec![0; 100];
    queue.extend(command(8, 0.));
    drain(&mut p, 2500, &queue);
    assert_eq!(p.derniere(), Some(8));
    assert_eq!(p.aide(2500).unwrap().age_us, 0);
}
