//! Copies of both flight kernels with one more ability: note a stop, then ignore it.
//! Only with the feature `shadow`. The flight code itself has no study code.
//! `KERNELS`: folder that holds `vol` and `fixed`, to compare two versions.
use std::{env, fs, path::Path};

fn main() {
    println!("cargo:rerun-if-env-changed=KERNELS");
    println!("cargo:rerun-if-changed=build.rs");
    if env::var_os("CARGO_FEATURE_SHADOW").is_none() {
        return;
    }
    let from = env::var("KERNELS").unwrap_or("..".into());
    let to = env::var("OUT_DIR").unwrap();
    for (name, inside, state) in [
        ("vol", "Vol<F>", "(self.takeoff_confirmed, self.healthy_us)"),
        ("fixed", "Kernel", "(self.confirmed, self.healthy)"),
    ] {
        let (src, out) = (format!("{from}/{name}/src"), format!("{to}/{name}"));
        println!("cargo:rerun-if-changed={src}");
        fs::create_dir_all(&out).unwrap();
        for file in fs::read_dir(&src).unwrap() {
            let path = file.unwrap().path();
            let file = path.file_name().unwrap().to_str().unwrap();
            let mut text: String = fs::read_to_string(&path)
                .unwrap()
                .lines()
                .filter(|l| !l.starts_with("//!") && !l.starts_with("#!["))
                .flat_map(|l| [l, "\n"])
                .collect();
            text = text.replace("crate::", &format!("crate::shadow::{name}::"));
            if file == "safety.rs" {
                text = hook(&text, name);
                text += &format!(
                    "impl Safety {{ pub(crate) fn study(&self) -> (bool, u32) {{ {state} }} }}\n"
                );
            }
            if file == ["vol.rs", "lib.rs"][usize::from(name == "fixed")] {
                let rate = if name == "vol" { "<const F: u32>" } else { "" };
                text += &format!("impl{rate} {inside} {{ pub fn study(&self) -> (bool, u32) {{ self.safety.study() }} }}\n");
            }
            fs::write(Path::new(&out).join(file), text).unwrap();
        }
    }
}

fn hook(text: &str, name: &str) -> String {
    let ask = |r: &str| format!("crate::shadow::stop(CutReason::{r} as u8)");
    if name == "vol" {
        let head = "fn trip(&mut self, reason: CutReason) -> Option<CutReason> {";
        assert_eq!(text.matches(head).count(), 1);
        let more = "\n        if !crate::shadow::stop(reason as u8) { return None; }";
        return text.replace(head, &format!("{head}{more}"));
    }
    let mut text = text.to_string();
    // Fail the study build if a cut site changes without a review of its hook.
    for (r, count) in [
        ("WildTakeoff", 4),
        ("Blocked", 2),
        ("UpsideDown", 1),
        ("Crash", 4),
    ] {
        let cut = format!("return Some({r});");
        assert_eq!(text.matches(&cut).count(), count, "{r}");
        text = text.replace(&cut, &format!("return {}.then_some({r});", ask(r)));
    }
    let end = ".then_some(Blocked)\n    }";
    assert_eq!(text.matches(end).count(), 1);
    text.replace(
        end,
        &format!(".then_some(Blocked).filter(|_| {})\n    }}", ask("Blocked")),
    )
}
