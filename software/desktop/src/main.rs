#![forbid(unsafe_code)]

use simu::{
    params::ParamsDrone,
    params_generes::{GRAND_DRONE, PETIT_DRONE},
};
use std::{path::PathBuf, process::ExitCode, time::Instant};
use ui::demo::DemoSource;

const USAGE: &str = "Usage: desktop [grand-drone|petit-drone] [--shot FOLDER]
  grand-drone    440 mm drone, simulated flight (default)
  petit-drone    260 mm indoor drone, simulated flight
  --shot FOLDER  Save pictures of the window (.ppm) in FOLDER, then close
Read-only: this window never opens a port and never sends anything.";

type Choice = (&'static ParamsDrone, Option<PathBuf>);

/// `None` when the person asks for help.
fn parse(args: impl IntoIterator<Item = String>) -> Result<Option<Choice>, String> {
    let (mut drone, mut shot) = (&GRAND_DRONE, None);
    let mut args = args.into_iter();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "grand-drone" => drone = &GRAND_DRONE,
            "petit-drone" => drone = &PETIT_DRONE,
            "--shot" => match args.next().filter(|f| !f.is_empty()) {
                Some(folder) => shot = Some(folder.into()),
                None => return Err("Missing folder after --shot".into()),
            },
            "-h" | "--help" => return Ok(None),
            other => return Err(format!("Unknown argument: {other}")),
        }
    }
    Ok(Some((drone, shot)))
}

fn main() -> ExitCode {
    let started = Instant::now();
    let (drone, shot) = match parse(std::env::args().skip(1)) {
        Ok(Some(choice)) => choice,
        Ok(None) => {
            println!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        Err(e) => {
            eprintln!("{e}\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    let result = match shot {
        None => desktop::run(DemoSource::new(drone)),
        Some(folder) => match desktop::shots::Shots::new(folder, drone) {
            Ok(shots) => desktop::run_shots(shots, started),
            Err(e) => {
                eprintln!("Could not use this folder: {e}");
                return ExitCode::FAILURE;
            }
        },
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("Could not open the window: {e}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read(args: &[&str]) -> Result<Option<Choice>, String> {
        parse(args.iter().map(ToString::to_string))
    }

    #[test]
    fn arguments() {
        let (drone, shot) = read(&[]).unwrap().unwrap();
        assert_eq!((drone.nom, shot), ("grand-drone", None));
        let (drone, shot) = read(&["petit-drone", "--shot", "x"]).unwrap().unwrap();
        assert_eq!((drone.nom, shot), ("petit-drone", Some("x".into())));
        assert!(read(&["--help"]).unwrap().is_none());
        for bad in [
            &["--port"][..],
            &["--shot"],
            &["--shot", ""],
            &["/dev/ttyUSB0"],
        ] {
            assert!(read(bad).is_err(), "{bad:?}");
        }
    }
}
