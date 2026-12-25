#![allow(dead_code)]
use controle::{guard::Request, Mesures, Profil, Vol};
use std::{path::PathBuf, process::Command, sync::OnceLock};

#[path = "../../examples/flight.rs"]
pub mod flight;

/// `probe/proof.rs` for the Cortex-M3, saved so that a PC without this target can run the proof.
pub const PROOFS: [&[u8]; 2] = [include_bytes!("../proof-3"), include_bytes!("../proof-s")];

/// Build the probes. None, with a message, where the Cortex-M3 target is not installed.
pub fn build() -> Option<&'static PathBuf> {
    static FOLDER: OnceLock<Option<PathBuf>> = OnceLock::new();
    FOLDER
        .get_or_init(|| {
            let query = Command::new("rustup")
                .args(
                    "run 1.98.1 rustc --print target-libdir --target thumbv7m-none-eabi".split(' '),
                )
                .output();
            let library = query.map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string());
            if !library.is_ok_and(|l| !l.is_empty() && PathBuf::from(l).exists()) {
                eprintln!("SKIPPED: rust target thumbv7m-none-eabi is not installed");
                return None;
            }
            let folder = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("m3");
            let script = concat!(env!("CARGO_MANIFEST_DIR"), "/build.sh");
            let done = Command::new("sh")
                .arg(script)
                .arg(&folder)
                .output()
                .unwrap();
            let errors = String::from_utf8_lossy(&done.stderr);
            assert!(done.status.success(), "{errors}");
            Some(folder)
        })
        .as_ref()
}

/// The kernel of `probe/tick.rs` on the PC.
pub struct Native(Vol<8000>);
impl Native {
    pub fn new(words: &[u32; 6]) -> Self {
        let f = words.map(f32::from_bits);
        let profile = Profil {
            gaz_descente: f[0],
            drag: f[1],
            frequence: f[2],
            angles: [f[3], f[4], f[5]],
            bande: None,
        };
        Self(Vol::initialiser(profile).unwrap())
    }
    pub fn step(&mut self, words: &[u32; 13]) -> Vec<u32> {
        let f = words.map(f32::from_bits);
        let sample = Mesures {
            temps_us: words[0].into(),
            imu_us: words[0].into(),
            gyro: [f[1], f[2], f[3]],
            accel: [f[4], f[5], f[6]],
            rpm: None,
            aide_demandee: false,
        };
        let radio = (words[7] != 0).then_some(Request {
            age_us: 0,
            enabled: words[8] != 0,
            throttle: f[9],
            axes: [f[10], f[11], f[12]],
        });
        let s = self.0.pas(sample, radio, None);
        let floats = s.moteurs.iter().chain(&s.angles).chain(&s.gyro);
        let flags = [s.mode as u32, s.assisted.into(), s.regime_suivi.into()];
        floats.map(|x| x.to_bits()).chain(flags).collect()
    }
}
