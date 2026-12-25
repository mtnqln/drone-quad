//! The same functions on the PC and in the interpreter give the same bits.
#![allow(clippy::precedence)]
mod common;
#[path = "../probe/proof.rs"]
mod proof;

use m3::Machine;

/// Without optimisation, the interpreter is about 30 times slower.
const ROUNDS: u32 = if cfg!(debug_assertions) { 500 } else { 5000 };
const TICKS: u32 = if cfg!(debug_assertions) { 1000 } else { 8000 };

fn check(file: &[u8], rounds: u32) -> Machine {
    let mut machine = Machine::load(file, 4096).unwrap();
    let mut seed = 0x2130_2130u32;
    let mut draw = || {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        seed
    };
    let special = [
        0,
        1,
        2,
        0x7fff_ffff,
        0x8000_0000,
        0xffff_ffff,
        0xffff,
        0x1_0000,
        0x3f80_0000,
        0xbf80_0000,
        0x7f80_0000,
        0xff80_0000,
        0x7f7f_ffff,
        0x0080_0000,
        0x007f_ffff,
        0x4f00_0000,
    ];
    for &(name, native) in proof::ALL {
        for _ in 0..rounds {
            let [a, b, c, d] = [(); 4].map(|()| {
                let x = draw();
                match draw() % 8 {
                    0 | 1 => special[(x % 16) as usize],
                    2 => x >> (draw() % 32),
                    3 => (x as i32 >> (draw() % 32)) as u32,
                    // Ordinary floats, close to one.
                    4 => 0x3f00_0000 + (x >> 7) | x << 31,
                    _ => x,
                }
            });
            let run = machine.call(name, &[a, b, c, d]).unwrap();
            let [low, high, ..] = run.registers;
            let got = u64::from(high) << 32 | u64::from(low);
            assert_eq!(
                got,
                native(a, b, c, d),
                "{name}({a:#x}, {b:#x}, {c:#x}, {d:#x})"
            );
            assert!(run.cycles.low <= run.cycles.high, "{name}");
        }
    }
    machine
}

#[test]
fn both_optimisations_give_the_same_bits() {
    for file in common::PROOFS {
        check(file, ROUNDS);
    }
}

#[test]
fn the_saved_programs_match_their_source() {
    let Some(folder) = common::build() else {
        return;
    };
    for (name, saved) in ["proof-3", "proof-s"].into_iter().zip(common::PROOFS) {
        let fresh = std::fs::read(folder.join(name)).unwrap();
        assert!(
            fresh == saved,
            "copy {name} from {} to tests/",
            folder.display()
        );
    }
}

/// Bit for bit equal to the kernel of the PC, and no instruction outside the proof.
#[test]
fn the_present_tick_gives_the_same_bits() {
    let Some(folder) = common::build() else {
        return;
    };
    let mut proved = std::collections::BTreeSet::new();
    for file in common::PROOFS {
        proved.extend(check(file, 200).kinds().iter().copied());
    }
    let file = std::fs::read(folder.join("tick")).unwrap();
    let mut left = std::collections::BTreeSet::new();
    for (small, seed) in [(false, 1), (true, 1), (false, 2), (true, 3)] {
        let inputs = common::flight::inputs(small, seed, TICKS);
        let mut machine = Machine::load(&file, 20480).unwrap();
        let mut native = common::Native::new(&inputs.setup);
        let at = machine.reserve(64).unwrap();
        machine.write(at, &inputs.setup).unwrap();
        assert_eq!(machine.call("setup", &[at, 6]).unwrap().registers[0], 1);
        machine.watch("tick").unwrap();
        let mut flown = 0;
        for (i, tick) in inputs.ticks.iter().enumerate() {
            machine.write(at, tick).unwrap();
            let run = machine.call("step", &[at, 13]).unwrap();
            assert!(run.watched.low > 0 && run.watched.high < run.cycles.high);
            let expected = native.step(tick);
            assert_eq!(
                machine.read(run.registers[0], 13).unwrap(),
                expected,
                "tick {i}"
            );
            // Pilot or descent: the whole kernel works.
            flown += u32::from(matches!(expected[10], 1 | 2));
        }
        assert!(flown > TICKS - 100, "the motors must be on: {flown}");
        left.extend(machine.kinds().difference(&proved).copied());
    }
    assert!(left.is_empty(), "not in the proof: {left:?}");
}
