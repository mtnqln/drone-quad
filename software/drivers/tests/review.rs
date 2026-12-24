//! Independent review (issue 66). Each test proved a defect that is now fixed.
use drivers::radio::{Link, Mapping, Radio};
mod common;
use common::ibus_frame;

#[test]
fn switch_off_is_seen_with_a_broken_stick() {
    let mut radio = Radio::new(Mapping::ASSUMED).unwrap();
    let mut channels = [1500; 14];
    channels[4] = 2000;
    for b in ibus_frame(channels) {
        radio.push(b, 1000);
    }
    assert!(radio.request(1000).unwrap().enabled);
    // The yaw stick breaks, then the pilot turns the switch off.
    channels[3] = 900;
    channels[4] = 1000;
    for b in ibus_frame(channels) {
        radio.push(b, 8000);
    }
    assert_eq!(radio.link(), Link::OutOfRange);
    assert!(radio.request(8000).is_some_and(|r| !r.enabled));
}

#[test]
fn only_a_valid_switch_off_disarms_in_a_bad_frame() {
    let send = |radio: &mut Radio, channels, t| {
        for b in ibus_frame(channels) {
            radio.push(b, t);
        }
    };
    for (arm, enabled) in [
        (949, true),
        (950, false),
        (1699, false),
        (1700, true),
        (2051, true),
    ] {
        let mut radio = Radio::new(Mapping::ASSUMED).unwrap();
        let mut channels = [1500; 14];
        channels[4] = 2000;
        send(&mut radio, channels, 1000);
        channels[0] = 3000;
        channels[4] = arm;
        send(&mut radio, channels, 8000);
        let r = radio.request(8000).unwrap();
        assert_eq!((r.enabled, r.age_us), (enabled, 7000), "{arm}");
        // A bad frame can never arm.
        channels[4] = 2000;
        send(&mut radio, channels, 9000);
        assert_eq!(radio.request(9000).unwrap().enabled, enabled);
        channels[0] = 1500;
        send(&mut radio, channels, 10_000);
        assert!(radio.request(10_000).unwrap().enabled);
    }
}
