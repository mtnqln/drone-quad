#![allow(dead_code)]
use virtual_board::{chip::PADS, pins::Drive, *};

pub const QUIET: &str = "ares-crossfire";
pub const MOTORS: &str = "ares-crossfire-motors";

/// `VIRTUAL_REQUIRED`: a missing image is a failure, for `./software/drone crossfire`.
pub fn file(name: &str) -> Option<Vec<u8>> {
    let file = image(name);
    if file.is_none() {
        assert!(std::env::var_os("VIRTUAL_REQUIRED").is_none(), "no {name}");
        eprintln!("SKIPPED: no image {name}, build it with ./software/drone firmware");
    }
    file
}

pub fn run(file: &[u8], config: Config, ms: u64) -> Board {
    let mut b = Board::new(file, config).unwrap();
    b.run(ms * MS, |_| false).unwrap();
    b
}

/// Smallest and largest durations. The image must run at both.
pub const BOUNDS: [f64; 2] = [0., 1.];

pub fn clean(b: &Board) {
    let notes: Vec<_> = b.notes.iter().map(Note::text).collect();
    assert!(notes.is_empty(), "{notes:#?}");
}

/// Floating only just after a reset, then low for ever.
pub fn pads_low(b: &Board) {
    let mut float = [None; PADS.len()];
    for &(at, pad, drive) in &b.chip().pads {
        match drive {
            Drive::Float => float[pad] = Some(at),
            Drive::Low => {
                let since = float[pad].take().expect("two times low");
                assert!(
                    at - since < 50 * US,
                    "{} floats {} ps",
                    PADS[pad].0,
                    at - since
                );
            }
            _ => panic!("{} is {drive:?} at {at} ps", PADS[pad].0),
        }
    }
    let resets = b.now() - b.resets.last().map_or(0, |r| *r);
    assert!(resets < 50 * US || float == [None; PADS.len()]);
}
