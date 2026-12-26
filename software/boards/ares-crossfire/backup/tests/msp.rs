//! Settings through the real serial code, on a pseudo terminal. Linux only.
#![cfg(target_os = "linux")]
mod fake;
use backup::{
    files,
    serial::{Mode, SerialPort},
    Error,
};
use std::{
    fs,
    io::{BufRead, BufReader},
    process::{Child, Command, Stdio},
};

struct Board(Child, String);

impl Board {
    fn new(mode: &str) -> Self {
        let script = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/board.py");
        let mut child = Command::new("python3")
            .args(["-B", script, mode])
            .stdout(Stdio::piped())
            .spawn()
            .expect("python3");
        let mut path = String::new();
        BufReader::new(child.stdout.take().unwrap())
            .read_line(&mut path)
            .unwrap();
        let path = path.trim().to_string();
        assert!(path.starts_with("/dev/pts/"), "{path}");
        Self(child, path)
    }
}

impl Drop for Board {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn settings(mode: &str) -> Result<String, Error> {
    let board = Board::new(mode);
    let folder = fake::folder(&format!("settings-{mode}"));
    let mut link = SerialPort::open(&board.1, Mode::Msp)?;
    let saved = files::save_settings(&mut link, &folder, "original");
    let Ok(path) = saved else {
        assert_eq!(fake::files(&folder), 0);
        return Err(saved.unwrap_err());
    };
    let again = files::save_settings(&mut link, &folder, "original").unwrap_err();
    assert!(again.to_string().contains("already exists"));
    Ok(fs::read_to_string(path).unwrap())
}

#[test]
fn settings_are_saved() {
    for mode in ["ok", "noise", "lost"] {
        let text = settings(mode).unwrap();
        assert!(
            text.contains(
                "\n2 firmware 43 4c 46 4c\n3 version 01 0e 01\n4 board 41 46 4e 41 01 00 00\n"
            ),
            "{text}"
        );
        assert!(text.contains(&format!("\n34 mode_ranges{}\n", " 00".repeat(80))));
        assert!(text.contains("\n112 pid not supported\n"));
        assert_eq!(text.lines().count(), 1 + backup::frame::READS.len());
    }
}

#[test]
fn another_firmware_is_refused() {
    assert!(settings("other")
        .unwrap_err()
        .to_string()
        .contains("does not run Cleanflight 1.14"));
}

#[test]
fn a_cable_pulled_out_leaves_no_file() {
    assert_eq!(settings("unplug"), Err(Error::Unplugged));
}

/// A pseudo terminal has no parity: the tool must refuse instead of reading without it.
#[test]
fn boot_mode_needs_even_parity() {
    let board = Board::new("ok");
    let error = SerialPort::open(&board.1, Mode::Rom)
        .err()
        .unwrap()
        .to_string();
    assert!(error.contains("Cannot set up"), "{error}");
}

#[test]
fn the_program_explains_bad_calls() {
    let run = |args: &[&str]| {
        let out = Command::new(env!("CARGO_BIN_EXE_backup"))
            .args(args)
            .output()
            .unwrap();
        (out.status.code(), String::from_utf8(out.stderr).unwrap())
    };
    for args in [
        &[][..],
        &["save"],
        &["erase", "/no/port"],
        &["save", "/no/port", "a", "b"],
    ] {
        let (code, text) = run(args);
        assert!(
            code == Some(2) && text.contains("It cannot write"),
            "{args:?} {text}"
        );
    }
    let (code, text) = run(&["identify", "/no/port"]);
    assert!(code == Some(2) && text.contains("was not found"), "{text}");
}

/// Two programs on one port mix their messages: the length `FF 00` of a reading after the erase command
/// of the flash tool is the erase of everything.
#[test]
fn two_programs_never_share_the_port() {
    let board = Board::new("ok");
    let first = SerialPort::open(&board.1, Mode::Msp).unwrap();
    let error = SerialPort::open(&board.1, Mode::Msp).err().unwrap();
    assert!(error.to_string().contains("Another program"), "{error}");
    drop(first);
    assert!(SerialPort::open(&board.1, Mode::Msp).is_ok());
}
