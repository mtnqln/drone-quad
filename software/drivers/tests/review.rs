//! Independent review (issue 66). An ignored test proves an open defect: it must pass after the fix.
use drivers::radio::{Link, Mapping, Radio};
mod common;
use common::ibus_frame;

#[test]
#[ignore = "defect: switch off is ignored when another used channel is out of range"]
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
