mod common;
use common::*;
use drivers::radio::Protocol;
use settings::{Board, Error, Settings, Start, Values, COUNT, RECORD, TABLE, VERSION};

const LENGTH: u16 = (2 * COUNT) as u16;

fn defaults() -> [u16; COUNT] {
    Values::default().raw()
}

/// The v3 frozen test used the v3 board default sensor rotation (`0x892`).
fn v3_defaults() -> Values {
    Values::defaults_for(Board {
        sensor: 0x892,
        ..Board::GENERIC
    })
    .unwrap()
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
fn the_format_of_version_3_is_frozen() {
    let mut flash = SimFlash::default();
    let mut s = Settings::load_with(&mut flash, v3_defaults());
    send(&mut s, &mut flash, "confirm").unwrap();
    send(&mut s, &mut flash, "save").unwrap();
    assert_eq!((VERSION, LENGTH, RECORD), (3, 32, 44));
    assert!(RECORD.is_multiple_of(4));
    assert_eq!(
        flash.slots[0][..RECORD],
        record(3, 32, 0, &v3_defaults().raw())
    );
    assert_eq!(
        flash.slots[0][RECORD - 4..RECORD],
        0x3be5_6b84u32.to_le_bytes()
    );
}

#[test]
fn generic_defaults_save_and_load_cleanly() {
    let mut flash = SimFlash::default();
    let mut s = Settings::load(&mut flash);
    send(&mut s, &mut flash, "confirm").unwrap();
    send(&mut s, &mut flash, "save").unwrap();
    let loaded = Settings::load(&mut flash);
    assert_eq!(
        (loaded.start(), *loaded.values()),
        (Start::Saved, Values::default())
    );
    assert_eq!(loaded.arming_allowed(), Ok(()));
}

/// Same bytes as the version 2 firmware wrote, with the CRC of its own frozen test.
#[test]
fn version_2_settings_load_with_ibus() {
    let mut old = v3_defaults().raw();
    let radio = COUNT - 1;
    assert_eq!(TABLE[radio].name, "radio");
    let two = record(2, 30, 0, &v3_defaults().raw()[..radio]);
    assert_eq!(two[RECORD - 4..], 0xbdb6_106du32.to_le_bytes());
    (old[0], old[9], old[14]) = (7, 33, 2);
    let mut flash = SimFlash::default();
    put(&mut flash, 0, record(2, 30, 8, &old[..radio]));
    put(&mut flash, 1, two);
    // Counter 0 does not follow 8: not trusted, as before.
    assert_eq!(Settings::load(&mut flash).start(), Start::Damaged);
    put(
        &mut flash,
        1,
        record(2, 30, 7, &v3_defaults().raw()[..radio]),
    );
    let mut s = Settings::load(&mut flash);
    assert_eq!((s.start(), s.values().raw()), (Start::Saved, old));
    assert_eq!(s.values().mapping().protocol, Protocol::Ibus);
    assert_eq!(s.arming_allowed(), Ok(()));

    // S-BUS asks for a new check, then both versions live side by side.
    send(&mut s, &mut flash, "write radio sbus").unwrap();
    assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed));
    send(&mut s, &mut flash, "confirm").unwrap();
    send(&mut s, &mut flash, "save").unwrap();
    let s = Settings::load(&mut flash);
    assert_eq!(s.start(), Start::Saved);
    assert_eq!(s.values().mapping().protocol, Protocol::Sbus);
    assert_eq!(tilt(&s), 33);

    // Not what version 2 wrote.
    let mut sbus = defaults();
    sbus[radio] = 1;
    for bytes in [
        record(2, 30, 0, &sbus),
        record(2, 32, 0, &defaults()),
        record(3, 30, 0, &defaults()[..radio]),
        record(1, 30, 0, &defaults()[..radio]),
    ] {
        let mut flash = SimFlash::default();
        put(&mut flash, 0, bytes);
        let s = Settings::load(&mut flash);
        assert_eq!(
            (s.start(), *s.values()),
            (Start::Damaged, Values::default())
        );
        assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed));
    }
}

#[test]
fn older_version_1_settings_are_refused_safely() {
    let old = [1, 2, 0x104, 3, 5, 6, 3, 0, 940, 40, 200, 0x892, 0x1234, 0];
    assert_eq!(old_record(0, &old)[36..40], 0x7534_6744u32.to_le_bytes());
    let mut flash = SimFlash::default();
    put(&mut flash, 0, old_record(0, &old));
    put(&mut flash, 1, old_record(1, &old));
    let mut s = Settings::load(&mut flash);
    assert_eq!(s.start(), Start::Damaged);
    assert_eq!(*s.values(), Values::default());
    assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed));
    let mut out = String::new();
    s.run(
        b"list",
        drivers::arming::State::Disarmed,
        &mut flash,
        &mut out,
    )
    .unwrap();
    assert!(out.contains("damaged, from an older version"));
    assert!(out.contains("must be checked"));

    // One current record and one older record keeps the current values, with a new check.
    let mut flash = SimFlash::default();
    put(&mut flash, 0, record(VERSION, LENGTH, 1, &defaults()));
    put(&mut flash, 1, old_record(0, &old));
    let mut s = Settings::load(&mut flash);
    assert_eq!((s.start(), *s.values()), (Start::Older, Values::default()));
    assert_eq!(s.arming_allowed(), Err(Error::NotConfirmed));
    send(&mut s, &mut flash, "confirm").unwrap();
    send(&mut s, &mut flash, "save").unwrap();
    assert_eq!(Settings::load(&mut flash).start(), Start::Saved);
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
        record(VERSION + 1, LENGTH, 0, &defaults()),
        record(0, LENGTH, 0, &defaults()),
        record(VERSION, LENGTH - 2, 0, &defaults()),
        record(VERSION, LENGTH, 0, &bad),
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
    put(&mut flash, 0, record(VERSION, LENGTH, u32::MAX - 1, &old));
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
        put(&mut flash, 0, record(VERSION, LENGTH, a, &defaults()));
        put(&mut flash, 1, record(VERSION, LENGTH, b, &defaults()));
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
