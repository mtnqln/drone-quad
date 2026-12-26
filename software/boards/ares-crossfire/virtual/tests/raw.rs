//! Which image `./software/drone crossfire` accepts.
mod common;
use common::*;
use virtual_board::{raw::raw, *};

fn replace(file: &[u8], from: &[u8], to: &[u8]) -> Vec<u8> {
    let at = file.windows(from.len()).position(|w| w == from).unwrap();
    let mut new = file.to_vec();
    new[at..at + to.len()].copy_from_slice(to);
    new
}

#[test]
fn the_bytes_to_write_are_the_bytes_that_ran() {
    let Some(file) = file(QUIET) else { return };
    let raw = raw(&file).unwrap();
    let board = Board::new(&file, Config::default()).unwrap();
    let flash = board.flash();
    assert!(raw.len() > 40_000);
    assert_eq!(raw, flash[..raw.len()]);
    assert!(flash[raw.len()..].iter().all(|&b| b == 0xff));
}

#[test]
fn everything_else_is_refused() {
    let Some(file) = file(QUIET) else { return };
    let no = |file: &[u8], why: &str| {
        let error = raw(file).unwrap_err();
        assert!(error.contains(why), "{error}");
    };
    let mark = b"DRONEQUAD:ares-crossfire:no-motors\0";
    no(
        &replace(&file, mark, b"DRONEQUAD:ares-crossfire:motors\0"),
        "marker",
    );
    no(&replace(&file, mark, b"dronequad"), "marker");
    // A second marker, in the text of the reasons.
    no(&replace(&file, b"software", b"DRONEQUAD:"), "marker");
    no(&replace(&file, b"sensor-silent", b"6motors4send"), "motors");
    no(&file[..file.len() / 2], "damaged");
    no(b"", "ELF");
    if std::env::var_os("VIRTUAL_REQUIRED").is_none() {
        if let Some(motors) = common::file(MOTORS) {
            no(&motors, "motors");
        }
    }
}
