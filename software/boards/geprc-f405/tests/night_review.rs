//! Adversarial night review tests in firmware: older untagged image recovery, power cut
//! between record and DRONE_TAG, and battery unplug + USB console interaction.
mod common;
use common::*;
use firmware::{console::Console, sectors::DRONE_TAG};
#[cfg(not(feature = "motor-test"))]
use firmware::{sectors::Sectors, Supervisor, PERIOD};
use settings::{Flash, RECORD};

struct RawSlot {
    memory: Memory,
    tag: [u8; 4],
}

impl Flash for RawSlot {
    fn read(&mut self, slot: usize, out: &mut [u8]) -> Option<()> {
        out.copy_from_slice(&self.memory.borrow()[slot][..out.len()]);
        Some(())
    }
    fn erase(&mut self, slot: usize) -> Option<()> {
        self.memory.borrow_mut()[slot].fill(0xff);
        Some(())
    }
    fn program(&mut self, slot: usize, bytes: &[u8]) -> Option<()> {
        let mut mem = self.memory.borrow_mut();
        mem[slot][..bytes.len()].copy_from_slice(bytes);
        mem[slot][RECORD..RECORD + 4].copy_from_slice(&self.tag);
        Some(())
    }
}

fn save_raw(memory: &Memory, tag: [u8; 4], tilt: u16) {
    let mut raw = RawSlot {
        memory: memory.clone(),
        tag,
    };
    let mut console = Console::load(&mut raw);
    for line in [
        format!("write max_tilt {tilt}"),
        "confirm".into(),
        "save".into(),
    ] {
        let ans = console.line(line.as_bytes(), false, &mut raw);
        assert!(!ans.starts_with("Error"), "{line}: {ans}");
    }
}

/// Defect 4 in firmware: settings saved 2+ times by an older untagged image (or by the other
/// drone) must recover to Confirmed and saved (arming Ok(())) in ONE save, not two.
#[test]
fn older_untagged_or_other_drone_two_saves_recovers_in_one_save() {
    let mut other_tag = (firmware::profile::DRONE_TAG ^ 0x0101_0101).to_le_bytes();
    if other_tag == [0xff; 4] {
        other_tag[0] ^= 0x02;
    }
    for (label, tag) in [
        ("older untagged image (2 saves)", [0xff; 4]),
        ("other drone (2 saves)", other_tag),
    ] {
        let memory = blank();
        save_raw(&memory, tag, 25);
        save_raw(&memory, tag, 35);

        assert!(
            loaded(&memory).arming.is_err(),
            "{label}: must refuse arming"
        );

        let ans = session(&memory, &["write max_tilt 40", "confirm", "save"]);
        assert_eq!(ans.last().unwrap(), "Saved.\n", "{label}: {ans:?}");

        let after = loaded(&memory);
        assert_eq!(
            after.arming,
            Ok(()),
            "{label}: arming still refused after one clean save"
        );
        assert!((after.mapping.max_tilt - 0.40).abs() < 1e-6);

        let list = &session(&memory, &["list"])[0];
        assert!(
            list.ends_with("Confirmed and saved.\n"),
            "{label}: list after restart was:\n{list}"
        );
        assert!(
            !list.contains("cut or damaged"),
            "{label}: false damage message after clean save:\n{list}"
        );
    }
}

/// Held-up attack check: power cut right after the last word of RECORD and BEFORE DRONE_TAG
/// leaves a valid CRC32 record with tag = 0xFFFF_FFFF, which Sectors::read must reject as Bad.
#[test]
fn power_cut_between_record_and_drone_tag_refuses_arming() {
    for prior_saves in 0..=2usize {
        let memory = blank();
        for i in 0..prior_saves {
            session(
                &memory,
                &[&format!("write max_tilt {}", 20 + i * 5), "confirm", "save"],
            );
        }
        let expected_tilt = if prior_saves == 0 {
            0.50
        } else {
            (20 + (prior_saves - 1) * 5) as f32 / 100.0
        };

        // Simulate a complete valid record in the target slot with NO DRONE_TAG written yet.
        let target_slot = prior_saves % 2;
        let scratch = blank();
        for i in 0..=prior_saves {
            session(
                &scratch,
                &[
                    &format!(
                        "write max_tilt {}",
                        if i == prior_saves { 55 } else { 20 + i * 5 }
                    ),
                    "confirm",
                    "save",
                ],
            );
        }
        {
            let src = scratch.borrow();
            assert_eq!(
                &src[target_slot][RECORD..RECORD + 4],
                &DRONE_TAG.to_le_bytes()
            );
            let mut dst = memory.borrow_mut();
            dst[target_slot][..RECORD].copy_from_slice(&src[target_slot][..RECORD]);
            dst[target_slot][RECORD..RECORD + 4].fill(0xff);
        }

        let after = loaded(&memory);
        assert!(
            after.arming.is_err(),
            "prior={prior_saves}: armed on untagged record from cut before DRONE_TAG"
        );
        assert!(
            (after.mapping.max_tilt - expected_tilt).abs() < 1e-6,
            "prior={prior_saves}: loaded {} instead of {expected_tilt}",
            after.mapping.max_tilt
        );

        // One clean save recovers cleanly.
        let ans = session(&memory, &["write max_tilt 33", "confirm", "save"]);
        assert_eq!(ans.last().unwrap(), "Saved.\n");
        let fixed = loaded(&memory);
        assert_eq!(fixed.arming, Ok(()));
        assert!((fixed.mapping.max_tilt - 0.33).abs() < 1e-6);
    }
}

/// Sectors::program must refuse writing to a slot that was not the one just erased.
#[test]
fn sectors_program_requires_matching_erased_slot() {
    let memory = blank();
    let mut flash = firmware::sectors::Sectors::new(Fake::new(&memory));
    assert_eq!(flash.erase(0), Some(()));
    assert_eq!(flash.program(1, &[0; RECORD]), None);
    assert_eq!(flash.program(0, &[0; RECORD]), Some(()));
    assert_eq!(flash.program(0, &[0; RECORD]), None);
}

/// Defect 2b end-to-end in firmware: unplugging a healthy 12.4 V pack on USB (raw = 0) for
/// more than 500 ms clears the stale voltage in Console::line("battery") and refuses a weak 10.0 V
/// pack immediately on the first arming attempt.
#[cfg(not(feature = "motor-test"))]
#[test]
fn battery_unplug_on_usb_clears_stale_voltage_and_refuses_weak_pack() {
    use drivers::icm42688::Sample;
    use firmware::board::{ADC_MAX, ADC_VREF_V, VBAT_DIVIDER};

    let raw_for = |v: f32| ((v / (ADC_VREF_V * VBAT_DIVIDER)) * f32::from(ADC_MAX)).round() as u16;
    let ibus = |armed: bool| {
        let mut f = [0u8; 32];
        f[..2].copy_from_slice(&[32, 64]);
        for (i, pair) in f[2..30].as_chunks_mut::<2>().0.iter_mut().enumerate() {
            let value: u16 = match i {
                2 => 1000,
                4 if armed => 2000,
                _ => 1500,
            };
            pair.copy_from_slice(&value.to_le_bytes());
        }
        let sum = f[..30].iter().fold(65535u16, |n, b| n - u16::from(*b));
        f[30..].copy_from_slice(&sum.to_le_bytes());
        f
    };

    let mut fc = Supervisor::new(ready());
    let mut now = 0u64;
    let mut step = 0u64;
    let mut tick = |fc: &mut Supervisor, armed: bool, raw: u16| {
        now += PERIOD;
        step += 1;
        if step.is_multiple_of(56) {
            let mut bytes = ibus(armed).into_iter();
            fc.read_radio(now, || bytes.next());
        }
        let s = Some(Sample {
            date_us: now - PERIOD,
            gyro: [(step % 7) as f32 * 0.0005; 3],
            accel: [0.0, 0.0, 9.81],
        });
        fc.tick_with_sensors(now, s, false, None, raw).motors
    };

    // Settle on healthy 12.4 V pack.
    let full = raw_for(12.4);
    for i in 0..9000 {
        tick(&mut fc, false, full + u16::from(i % 2 == 0));
    }
    assert!(!fc.battery().arm_refused);

    // Unplug pack (USB power only -> raw 0) for 600 ms (4800 ticks at 8 kHz).
    for _ in 0..4800 {
        tick(&mut fc, false, 0);
    }
    let memory = blank();
    let mut flash = Sectors::new(Fake::new(&memory));
    let mut console = Console::load(&mut flash);
    console.set_battery(0, fc.battery());
    let text = console.line(b"battery", false, &mut flash);
    assert!(
        !text.contains("12."),
        "stale 12.4 V still printed while unplugged (raw 0): {text}"
    );

    // Plug in a dead 10.0 V pack and immediately try to arm: must be refused on tick 1.
    let weak = raw_for(10.0);
    for _ in 0..100 {
        assert!(
            tick(&mut fc, true, weak).is_none(),
            "armed on weak 10.0 V pack immediately after unplugging full pack"
        );
    }
    assert!(fc.battery().arm_refused);
}
