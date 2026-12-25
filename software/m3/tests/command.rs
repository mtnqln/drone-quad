//! The command line on the saved proof program.
use std::process::Command;

fn m3(name: &str, inputs: &str, options: &[&str]) -> (bool, String) {
    let file = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::write(&file, inputs).unwrap();
    let program = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/proof-3");
    let mut command = Command::new(env!("CARGO_BIN_EXE_m3"));
    let out = command
        .arg(program)
        .arg(file)
        .args(options)
        .output()
        .unwrap();
    let text = [out.stdout, out.stderr].concat();
    (out.status.success(), String::from_utf8(text).unwrap())
}

#[test]
fn measures_and_refuses() {
    let (done, text) = m3(
        "good.txt",
        "# two calls\n1 0x2\n3\n",
        &["--call", "p_multiply"],
    );
    assert!(done, "{text}");
    assert!(text.starts_with("2 calls of p_multiply"), "{text}");
    for part in [
        "median",
        "99 %",
        "worst seen",
        "at 2000 Hz",
        "100.0 %  entered    1.0 times  p_mu",
    ] {
        assert!(text.contains(part), "{part}: {text}");
    }
    // One label for all, or only the unlabelled rest.
    let program = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/proof-3");
    for (labels, name) in [("0x0 nowhere\n", "other"), ("bad\n", "bad line")] {
        let file = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("labels.txt");
        std::fs::write(&file, labels).unwrap();
        let options = ["--call", "p_multiply", "--labels", file.to_str().unwrap()];
        let (_, text) = m3("label.txt", "1 2\n", &options);
        assert!(text.contains(name), "{program}: {text}");
    }
    for (inputs, options, error) in [
        ("", &[][..], "no input"),
        ("1 x\n", &[], "not a 32-bit word: x"),
        ("0x100000000\n", &[], "not a 32-bit word"),
        ("1\n", &[], "no function step"),
        ("1\n", &["--call"], "Usage"),
        ("1\n", &["--hz", "0"], "Usage"),
        (
            "1 2 3\n",
            &["--call", "p_multiply", "--ram", "8"],
            "not enough RAM",
        ),
        (
            "1\n",
            &["--call", "p_mix", "--watch", "p_sort"],
            "did not run",
        ),
    ] {
        let (done, text) = m3("bad.txt", inputs, options);
        assert!(
            !done && text.contains(error),
            "{inputs:?} {options:?}: {text}"
        );
    }
}
