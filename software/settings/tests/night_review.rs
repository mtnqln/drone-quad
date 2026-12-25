//! Adversarial night review tests for settings::store recovery from [Bad, Bad] and [Blank, Bad].
mod common;
use common::*;
use settings::{Error, Settings, Start, Values, RECORD};

/// Defect 4: recovering from two bad slots (e.g. older image or other drone) or [Blank, Bad]
/// must succeed in ONE save so reload returns Start::Saved and arming_allowed() == Ok(()).
#[test]
fn bad_slots_recover_to_saved_in_one_save() {
    for (label, bad_slots) in [
        ("both bad", [true, true]),
        ("blank then bad", [false, true]),
        ("bad then blank", [true, false]),
    ] {
        let mut flash = SimFlash::default();
        for (slot, bad) in bad_slots.into_iter().enumerate() {
            if bad {
                flash.slots[slot].fill(0x5a);
            }
        }
        let before = Settings::load(&mut flash);
        assert_eq!(before.start(), Start::Damaged, "{label}");
        assert_eq!(before.arming_allowed(), Err(Error::NotConfirmed), "{label}");

        save_tilt(&mut flash, 33);

        let after = Settings::load(&mut flash);
        assert_eq!(tilt(&after), 33, "{label}");
        assert_eq!(
            after.start(),
            Start::Saved,
            "{label}: reload returned {:?} instead of Saved after a clean save",
            after.start()
        );
        assert_eq!(
            after.arming_allowed(),
            Ok(()),
            "{label}: arming still refused after a clean save"
        );
    }
}

/// Power cut at every byte while recovering from [Bad, Bad] must never allow arming on
/// incomplete settings, and a clean retry always recovers to Start::Saved.
#[test]
fn power_cut_during_two_bad_slot_recovery_stays_safe() {
    let mut base = SimFlash::default();
    base.slots[0].fill(0x5a);
    base.slots[1].fill(0xa5);

    for power in 0..=(2 * SECTOR + RECORD) {
        let mut flash = base.clone();
        let mut s = Settings::load(&mut flash);
        send(&mut s, &mut flash, "write max_tilt 42").unwrap();
        send(&mut s, &mut flash, "confirm").unwrap();
        flash.power = power;
        let res = send(&mut s, &mut flash, "save");
        flash.power = usize::MAX;
        let after = Settings::load(&mut flash);
        if res.is_ok() {
            assert_eq!((tilt(&after), after.start()), (42, Start::Saved));
            assert_eq!(after.arming_allowed(), Ok(()));
            break;
        }
        assert_eq!(res, Err(Error::Memory), "cut at {power}");
        if after.arming_allowed().is_ok() {
            // Only allowed once slot 0 is already verified with the complete new record (42)
            // and slot 1's record bytes are erased.
            assert_eq!(
                (tilt(&after), after.start()),
                (42, Start::Saved),
                "cut at {power}"
            );
        } else {
            assert_eq!(after.arming_allowed(), Err(Error::NotConfirmed));
            assert!(
                after.values() == &Values::default() || tilt(&after) == 42,
                "unexpected values at cut {power}"
            );
        }
        // Clean retry always recovers to Saved in one save.
        save_tilt(&mut flash, 35);
        let recovered = Settings::load(&mut flash);
        assert_eq!((tilt(&recovered), recovered.start()), (35, Start::Saved));
        assert_eq!(recovered.arming_allowed(), Ok(()));
    }
}
