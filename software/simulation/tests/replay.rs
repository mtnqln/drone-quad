use std::io::Write;
use std::process::{Command, Output, Stdio};
fn replay(hz: &str, data: &str) -> Output {
    let mut child = Command::new(env!("CARGO_BIN_EXE_replay"))
        .args([hz, "0", "0", "0"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    if !data.is_empty() {
        child
            .stdin
            .take()
            .unwrap()
            .write_all(data.as_bytes())
            .unwrap();
    }
    child.wait_with_output().unwrap()
}
const FIRST: &str = "0 0 1 1 0.02 0 0 0 100 0 1 0 0 0 0 0 9.81 0\n";

#[test]
fn invalid_transport() {
    for hz in ["NaN", "-1", "0", "200", "400"] {
        assert!(!replay(hz, "").status.success());
    }
    for bad in [
        "0 1\n",
        "something\n",
        &FIRST.replace("0 0 1", "0 0 2"),
        &FIRST.repeat(2),
    ] {
        assert!(!replay("68", bad).status.success());
    }
}
#[test]
fn stale_imu() {
    let out = replay(
        "68",
        &format!("{FIRST}0.0025 0 1 1 0.4 0 0 0 100 0 1 0 0 0 0 0 9.81 0\n"),
    );
    assert!(out.status.success());
    assert!(String::from_utf8(out.stdout)
        .unwrap()
        .lines()
        .nth(1)
        .unwrap()
        .starts_with("arret_urgence 0 0 0 0 "));
}
#[test]
fn optional_assistance() {
    let out = replay(
        "68",
        &format!(
            "{FIRST}0.0025 0.0025 1 1 0.4 0 0 0 100 0.0025 1 0 0 0 0 0 9.81 1 0 1 0 0 0 0.5\n"
        ),
    );
    assert!(out.status.success());
    assert!(String::from_utf8(out.stdout)
        .unwrap()
        .contains("arme 0.5 0.5 0.5 0.5 "));
}

#[test]
fn rejects_future_radio_and_nonfinite_assist_age() {
    let second = "0.0025 0 1 1 0.4 0 0 0 100 0.0025 1 0 0 0 0 0 9.81 1 NaN 1 0 0 0 0.5\n";
    for (stamp, source) in [("0.0025", "RADIO"), ("0.002501", "FAILSAFE")] {
        let data = second.replacen("0.0025 0 ", &format!("0.0025 {stamp} "), 1);
        let out = replay("45", &format!("{FIRST}{data}"));
        assert!(out.status.success());
        assert!(String::from_utf8(out.stdout)
            .unwrap()
            .lines()
            .nth(1)
            .unwrap()
            .contains(source));
    }
}
