use board_f103::sbus_in::SbusInput;
use drivers::radio::{Link, Mapping, Protocol, Radio};

mod common;
use common::frame;

#[test]
fn integer_sticks_match_the_driver_across_the_whole_valid_range() {
    let mut input = SbusInput::new().unwrap();
    let mut radio = Radio::new(Mapping {
        protocol: Protocol::Sbus,
        ..Mapping::ASSUMED
    })
    .unwrap();
    let mut now = 0;
    for value in 950..=2050 {
        for _ in 0..2 {
            for byte in frame([value, 3000 - value, value, value, value, 1500], 0) {
                now += 120;
                input.push(byte, false, now);
                radio.push(byte, now);
            }
            now += 4000;
            input.quiet(now);
            radio.quiet(now);
        }
        let cmd = input.command(now).unwrap();
        let wanted = radio.request(now).unwrap();
        assert_eq!(cmd.age_us, 4000);
        assert_eq!(cmd.enabled, wanted.enabled);
        assert_eq!(cmd.throttle, (wanted.throttle * 2000.).round() as u16);
        for (axis, expected) in cmd.axes.into_iter().zip(wanted.axes) {
            assert!(
                (f32::from(axis) - 1000. * expected).abs() <= 0.501,
                "{value}"
            );
        }
    }
}

#[test]
fn loss_damage_held_age_and_disarm_follow_the_same_link_rules() {
    let mut input = SbusInput::new().unwrap();
    let mut now = 0;
    let mut send = |input: &mut SbusInput, values, flags, damaged| {
        for byte in frame(values, flags) {
            now += 120;
            input.push(byte, damaged, now);
        }
        now += 4000;
        input.quiet(now);
        now
    };
    let mut channels = [1500, 1500, 1500, 1500, 1800, 1500];
    let t = send(&mut input, channels, 0, false);
    assert!(input.command(t).is_none());
    let t = send(&mut input, channels, 0, false);
    assert_eq!(input.link(), Link::Good);
    let c = input.command(t).unwrap();
    assert_eq!((c.axes, c.throttle, c.enabled), ([0; 3], 1000, true));
    assert!(input.command(t - 4001).is_none());
    assert_eq!(input.command(t + 500001).unwrap().age_us, 504001);
    send(&mut input, channels, 0, true);
    assert_eq!(input.rejected(), 1);
    let t = send(&mut input, channels, 4, false);
    assert_eq!(input.command(t).unwrap().age_us, 18000);
    channels[5] = 2100;
    channels[4] = 1000;
    send(&mut input, channels, 0, false);
    let t = send(&mut input, channels, 0, false);
    assert_eq!(input.link(), Link::OutOfRange);
    assert!(!input.command(t).unwrap().enabled);
    // The date of the switch-off, not of the old sticks: too old, the kernel would ignore it.
    assert_eq!(input.command(t).unwrap().age_us, 4000);
    for (throttle, flags) in [(1500, 8), (940, 0)] {
        channels = [1500, 1500, 1500, 1500, 1800, 1500];
        send(&mut input, channels, 0, false);
        let t = send(&mut input, channels, 0, false);
        assert!(input.command(t).unwrap().enabled);
        channels[2] = throttle;
        let t = send(&mut input, channels, flags, false);
        assert_eq!(input.link(), Link::Failsafe);
        assert!(input.command(t).is_none());
    }
}
