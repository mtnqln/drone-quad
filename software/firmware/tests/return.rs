#![cfg(feature = "motors")]
use firmware::{board::*, link::*};
#[test]
fn routes() {
    assert_eq!((RX_TIMER, RX_STREAM, RX_CHANNEL), (1, 4, 6));
    assert!(resources_ok());
    assert_eq!(SAMPLES, 288);
    assert_eq!(TICKS, 56);
}
#[test]
fn inverted() {
    assert_eq!(command(None), 15);
    assert_eq!(command(Some(0.)), 0x609);
    assert_eq!(command(Some(1.)), 0xffe1);
    assert_eq!(command(Some(f32::NAN)), 15);
    assert_eq!(outputs(&BANKS[0]), 0x333);
    assert_eq!(outputs(&BANKS[1]), 0x300);
}
#[test]
fn schedule() {
    let mut link = Link::default();
    for i in 0..10 {
        let t = 125 + i * 250;
        assert!(link.due(t));
        assert_eq!(link.sent(t), i as usize % 4);
        assert!(!link.due(t + 125));
        assert_eq!(link.pending(t + 125), Some(i as usize % 4));
        assert_eq!(link.pending(t + 250), None);
    }
    assert!(link.due(5000));
}
#[test]
fn stale() {
    let mut speeds = Speeds::default();
    for i in 0..4 {
        speeds.record(i, 250 * i as u64, Some(3000. + i as f32));
    }
    assert_eq!(speeds.mean(1000), Some((1000, 3001.5)));
    assert_eq!(speeds.mean(1001), None);
    assert_eq!(speeds.mean(749), None);
    speeds.record(0, 1000, None);
    assert_eq!(speeds.mean(1000), None);
    for bad in [0., -1., f32::INFINITY, f32::NAN] {
        speeds.record(0, 1000, Some(bad));
        assert_eq!(speeds.mean(1000), None);
    }
}
#[test]
fn dma_and_pin_faults() {
    assert!(received(0x30, 0, 0));
    for flags in [0, 0x21, 0x24, 0x28] {
        assert!(!received(flags, 0, 0))
    }
    assert!(!received(0x20, 1, 0));
    assert!(!received(0x20, 0, 1));
    for pin in &PINS[..4] {
        assert!(restored(2 << (2 * pin.1), *pin));
        for mode in [0, 1, 3] {
            assert!(!restored(mode << (2 * pin.1), *pin));
        }
    }
    assert!(decode_time(80));
    assert!(!decode_time(81));
}

#[test]
fn loss_does_not_change_the_schedule_or_command() {
    let mut link = Link::default();
    let mut speeds = Speeds::default();
    for frame in 0..12 {
        let t = frame * 250;
        assert!(link.due(t));
        let id = link.sent(t);
        speeds.record(id, t, None);
        assert_eq!(speeds.mean(t + 125), None);
        if frame != 4 {
            speeds.record(id, t, Some(3000.));
        }
        assert_eq!(speeds.mean(t + 250).is_some(), matches!(frame, 3 | 8..=11));
        assert_eq!(command(Some(1.)), 0xffe1);
    }
}

#[test]
fn only_real_frames_refresh_the_deadline() {
    assert!(Frame::Sent.sent());
    assert!(!Frame::Receiving.sent());
    assert!(!Frame::Late.sent());
    assert!(Frame::Sent.on_schedule());
    assert!(Frame::Receiving.on_schedule());
    assert!(!Frame::Late.on_schedule());
}

#[test]
fn logged_speeds_are_independent_and_fresh() {
    let mut speeds = Speeds::default();
    speeds.record(0, 0, Some(9000.6));
    speeds.record(1, 1001, Some(12000.));
    speeds.record(2, 500, Some(70000.));
    speeds.record(3, 500, Some(24000.));
    assert_eq!(speeds.logged(1000), [9001, 0, 0, 24000]);
    assert_eq!(speeds.logged(1001), [0, 12000, 0, 24000]);
}
