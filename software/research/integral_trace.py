"""Build the real kernels with host-only logging under target/. Run from software/."""
import os
from pathlib import Path
import re
import subprocess
import sys

# Track the values actually sent to the mixer, including saturated ticks.
# For Quad-X the largest absolute signed combination equals the L1 norm.
TRACE = """
        {
            extern crate std;
            std::thread_local! {
                static TRACE: core::cell::Cell<([f64;3],f64)> = const {core::cell::Cell::new(([0.;3],0.))};
            }
            let now: [f64;3] = VALUES;
            TRACE.with(|trace| {
                let (prev, peak) = trace.get();
                let prev = if self.previous.is_none() {[0.;3]} else {prev};
                let jump = (now[0]-prev[0]).abs()+(now[1]-prev[1]).abs()+(now[2]-prev[2]).abs();
                if jump > peak {
                    std::eprintln!("jump KERNEL {jump:.9}");
                }
                trace.set((now,peak.max(jump)));
            });
        }
"""


def cause(path, fixed):
    """Report the exact exit and gate inputs. Use only with the loss subcommand."""
    text = path.read_text()
    if fixed:
        site = "        if self.confirmed {"
        fields = "self.flip, self.spin, yaw, mag[0]+mag[1], z, tilt"
        exit_site = r"return Some\((Blocked|Crash|WildTakeoff)\);"
    else:
        site = "        if self.takeoff_confirmed {"
        fields = ("self.flip_us, self.spin_us, gyro[2].abs()*1e6, "
                  "(dx.abs()+dy.abs())*1e6, accel[2]*200., max_tilt*1e6")
        exit_site = r"return self.trip\(CutReason::(Blocked|Crash|WildTakeoff)\);"
    tag = "fixed" if fixed else "vol"
    trace = ('        extern crate std; std::println!("' + tag +
             ' {} {} {} {} {} {}", ' + fields + ');\n')
    text = text.replace(site, trace + site, 1)
    text = re.sub(exit_site, lambda m: 'std::println!("' + tag + ' ' + m[1] +
                  ' line {}",line!());' + m[0], text)
    path.write_text(text)


def build(label, diagnostic):
    folder = Path("target", "integral-" + label + ("-cause" if diagnostic else "")).resolve()
    for part in ("vol", "fixed"):
        dest = folder / part
        dest.mkdir(exist_ok=True, parents=True)
        for src in [Path(part, "Cargo.toml"), *Path(part, "src").glob("*.rs")]:
            path = folder / src
            path.parent.mkdir(exist_ok=True)
            data = subprocess.check_output(["git", "show", f"0a5f72f:software/{src}"])
            path.write_bytes(data)
        if diagnostic:
            cause(dest / "src/safety.rs", part == "fixed")
    if label != "old":
        suffix = "-round2" if label == "new" else ""
        patch = Path(f"research/rejected-integral-313{suffix}.patch").read_bytes()
        chunks = patch.split(b"diff --git ")
        selected = [x for x in chunks if x.startswith((b"a/software/vol/src/",
                                                        b"a/software/fixed/src/"))]
        assert len(selected) == 2
        directory = folder.relative_to(Path.cwd().parent)
        subprocess.run(["git", "apply", "-p2", "--directory", str(directory)],
                       cwd="..", input=b"".join(b"diff --git " + x for x in selected),
                       check=True)
    for part in ("vol", "fixed"):
        dest = folder / part
        path = dest / "src" / ("cascade.rs" if part == "vol" else "control.rs")
        if part == "fixed":
            # Keep the existing dev dependency at its original path.
            manifest = dest / "Cargo.toml"
            manifest.write_text(manifest.read_text().replace("../vol", str(Path("vol").resolve())))
        text = path.read_text()
        if part == "vol" and label == "first":
            continue  # First patch stores roll and pitch in different units.
        if part == "vol":
            site = "        let (result, saturated) = mix_limited(throttle, effort)?;"
            values = "[g.ki*next_i[0],g.ki*next_i[1],g.yaw_ki*next_i[2]].map(f64::from)"
        else:
            site = "        self.previous = Some(gyro);"
            values = "[next[0]/25,next[1]/25,next[2]/20].map(|x|f64::from(x)*1e-6)"
        assert text.count(site) == 1
        hook = TRACE.replace("VALUES", values).replace("KERNEL", part)
        if diagnostic:
            hook = hook.replace("TRACE.with", 'std::println!("I ' + part + ' {:?}", now); TRACE.with')
        path.write_text(text.replace(site, hook + site))
    paths = f'paths=["{folder}/vol","{folder}/fixed"]'
    subprocess.run(["rustup", "run", "1.98.1", "cargo", "build", "--release", "--offline",
                    "--locked", "-j2", "-p", "research", "--bin", "integral", "--config", paths],
                   env=dict(os.environ, CARGO_TARGET_DIR=str(folder)), check=True)


if __name__ == "__main__":
    assert sys.argv[1] in ("old", "first", "new")
    build(sys.argv[1], "--cause" in sys.argv)
