mod common;
use common::*;
use settings::{Error, Settings, Start, Values, RECORD, VERSION};

fn defaults() -> [u16; 14] {
    Values::default().raw()
}

#[test]
fn first_start_uses_the_defaults_and_forbids_arming() {
    let s = Settings::load(&mut SimFlash::default());
    assert_eq!(s.start(), Start::Empty);
    assert_eq!(*s.values(), Values::default());
    assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed));
}

#[test]
fn a_save_is_found_after_a_restart() {
    let mut flash = SimFlash::default();
    for t in [20, 30, 40, 45, 60] {
        save_tilt(&mut flash, t);
        let s = Settings::load(&mut flash);
        assert_eq!((tilt(&s), s.start()), (t, Start::Saved));
        assert_eq!(s.arming_allowed(), Ok(()));
    }
}

/// If this fails, the table or the record changed: give it a new `VERSION`.
/// The CRC was computed with Python zlib.
#[test]
fn the_format_of_version_1_is_frozen() {
    let mut flash = SimFlash::default();
    let mut s = Settings::load(&mut flash);
    send(&mut s, &mut flash, "confirm").unwrap();
    send(&mut s, &mut flash, "save").unwrap();
    assert_eq!(VERSION, 1);
    assert_eq!(flash.slots[0][..RECORD], record(1, 28, 0, &defaults()));
    assert_eq!(
        flash.slots[0][RECORD - 4..RECORD],
        0x45b8_7665u32.to_le_bytes()
    );
}

#[test]
fn a_power_cut_at_any_byte_keeps_the_previous_settings() {
    // One save uses one slot, two saves use both.
    for saves in [&[20][..], &[20, 30], &[20, 30, 40]] {
        let mut before = SimFlash::default();
        saves.iter().for_each(|t| save_tilt(&mut before, *t));
        let previous = *saves.last().unwrap();
        for power in 0..=SECTOR + RECORD {
            let mut flash = before.clone();
            let mut s = Settings::load(&mut flash);
            send(&mut s, &mut flash, "write max_tilt 55").unwrap();
            send(&mut s, &mut flash, "confirm").unwrap();
            flash.power = power;
            let result = send(&mut s, &mut flash, "save");
            flash.power = usize::MAX;
            let mut after = Settings::load(&mut flash);
            if power == SECTOR + RECORD {
                assert!(result.is_ok());
                assert_eq!((tilt(&after), after.start()), (55, Start::Saved));
                continue;
            }
            assert_eq!(result, Err(Error::Memory));
            assert_eq!(s.arming_allowed(), Err(Error::NotSaved));
            assert_eq!(tilt(&after), previous, "cut after {power} bytes");
            // Either nothing shows the cut, or the user must check.
            assert_eq!(
                after.start() == Start::Saved,
                after.arming_allowed().is_ok()
            );
            if after.start() != Start::Saved {
                assert_eq!(after.start(), Start::Older);
                send(&mut after, &mut flash, "confirm").unwrap();
                assert_eq!(after.arming_allowed(), Err(Error::NotSaved));
                send(&mut after, &mut flash, "save").unwrap();
                assert_eq!(after.arming_allowed(), Ok(()));
                let again = Settings::load(&mut flash);
                assert_eq!((tilt(&again), again.start()), (previous, Start::Saved));
            }
        }
    }
}

#[test]
fn a_cut_during_the_first_save_gives_the_defaults() {
    for power in 0..SECTOR + RECORD {
        let mut flash = SimFlash::default();
        let mut s = Settings::load(&mut flash);
        send(&mut s, &mut flash, "write max_tilt 55").unwrap();
        send(&mut s, &mut flash, "confirm").unwrap();
        flash.power = power;
        assert!(send(&mut s, &mut flash, "save").is_err());
        let s = Settings::load(&mut flash);
        assert_eq!(*s.values(), Values::default());
        assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed));
    }
}

#[test]
fn any_flipped_bit_is_seen() {
    let mut good = SimFlash::default();
    save_tilt(&mut good, 20);
    let one = good.clone();
    save_tilt(&mut good, 30);
    for bit in 0..RECORD * 8 {
        let flip = |flash: &SimFlash, slot: usize| {
            let mut flash = flash.clone();
            flash.slots[slot][bit / 8] ^= 1 << (bit % 8);
            Settings::load(&mut flash)
        };
        for (s, expected, start) in [
            (flip(&good, 0), 30, Start::Older),
            (flip(&good, 1), 20, Start::Older),
            (flip(&one, 0), 50, Start::Damaged),
        ] {
            assert_eq!((tilt(&s), s.start()), (expected, start), "bit {bit}");
            assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed));
        }
    }
}

#[test]
fn two_damaged_slots_give_the_defaults_and_can_be_repaired() {
    let mut rng = Rng(7);
    for _ in 0..2000 {
        let mut flash = SimFlash::default();
        for slot in &mut flash.slots {
            slot.iter_mut().for_each(|b| *b = rng.below(256) as u8);
        }
        let s = Settings::load(&mut flash);
        assert_eq!(*s.values(), Values::default());
        assert_eq!(s.start(), Start::Damaged);
        assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed));
        save_tilt(&mut flash, 33);
        assert_eq!(tilt(&Settings::load(&mut flash)), 33);
    }
}

#[test]
fn unknown_version_length_or_values_are_refused() {
    let mut bad = defaults();
    bad[9] = 66;
    for bytes in [
        record(VERSION + 1, 28, 0, &defaults()),
        record(0, 28, 0, &defaults()),
        record(VERSION, 26, 0, &defaults()),
        record(VERSION, 28, 0, &bad),
    ] {
        let mut flash = SimFlash::default();
        put(&mut flash, 0, bytes);
        let s = Settings::load(&mut flash);
        assert_eq!(s.start(), Start::Damaged);
        assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed));
    }
}

#[test]
fn the_counter_wraps() {
    let mut flash = SimFlash::default();
    let mut old = defaults();
    old[9] = 20;
    put(&mut flash, 0, record(VERSION, 28, u32::MAX - 1, &old));
    for (t, slot, counter) in [(30, 1, u32::MAX), (40, 0, 0), (45, 1, 1)] {
        save_tilt(&mut flash, t);
        assert_eq!(flash.slots[slot][4..8], counter.to_le_bytes());
        let s = Settings::load(&mut flash);
        assert_eq!((tilt(&s), s.start()), (t, Start::Saved));
    }
}

#[test]
fn counters_that_do_not_follow_are_not_trusted() {
    for (a, b) in [(5, 5), (5, 7), (0, u32::MAX - 1)] {
        let mut flash = SimFlash::default();
        put(&mut flash, 0, record(VERSION, 28, a, &defaults()));
        put(&mut flash, 1, record(VERSION, 28, b, &defaults()));
        assert_eq!(Settings::load(&mut flash).start(), Start::Damaged);
        save_tilt(&mut flash, 44);
        let s = Settings::load(&mut flash);
        assert_eq!((tilt(&s), s.start()), (44, Start::Saved));
    }
}

#[test]
fn a_slot_that_does_not_answer_is_never_erased() {
    let mut flash = SimFlash::default();
    save_tilt(&mut flash, 20);
    save_tilt(&mut flash, 30);
    for slot in [0, 1] {
        let mut flash = flash.clone();
        flash.broken_read = Some(slot);
        let before = flash.slots;
        let mut s = Settings::load(&mut flash);
        assert_eq!(s.start(), Start::Older);
        send(&mut s, &mut flash, "confirm").unwrap();
        assert_eq!(send(&mut s, &mut flash, "save"), Err(Error::Memory));
        assert_eq!(s.arming_allowed(), Err(Error::NotSaved));
        assert_eq!(flash.slots, before);
    }
}
