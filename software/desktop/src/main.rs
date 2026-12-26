#![forbid(unsafe_code)]

use desktop::shots::Shots;
use simu::{
    params::ParamsDrone,
    params_generes::{GRAND_DRONE, PETIT_DRONE},
};
use std::{path::PathBuf, process::ExitCode, time::Instant};
use ui::demo::DemoSource;

const USAGE: &str = "Usage: desktop [grand-drone|petit-drone] [--settings] [--shot FOLDER]
  grand-drone    440 mm drone, simulated flight (default)
  petit-drone    260 mm indoor drone, simulated flight
  --settings     Change the settings of a SIMULATED board, the same for both drones
  --shot FOLDER  Save pictures of the window (.ppm) in FOLDER, then close
This window never opens a port and never sends anything to a real board.";

struct Choice {
    drone: &'static ParamsDrone,
    settings: bool,
    shot: Option<PathBuf>,
}

/// `None` when the person asks for help.
fn parse(args: impl IntoIterator<Item = String>) -> Result<Option<Choice>, String> {
    let mut choice = Choice {
        drone: &GRAND_DRONE,
        settings: false,
        shot: None,
    };
    let mut args = args.into_iter();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "grand-drone" => choice.drone = &GRAND_DRONE,
            "petit-drone" => choice.drone = &PETIT_DRONE,
            "--settings" => choice.settings = true,
            "--shot" => match args.next().filter(|f| !f.is_empty()) {
                Some(folder) => choice.shot = Some(folder.into()),
                None => return Err("Missing folder after --shot".into()),
            },
            "-h" | "--help" => return Ok(None),
            other => return Err(format!("Unknown argument: {other}")),
        }
    }
    Ok(Some(choice))
}

fn main() -> ExitCode {
    let started = Instant::now();
    let choice = match parse(std::env::args().skip(1)) {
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
    let drone = choice.drone;
    let result = match choice.shot {
        None if choice.settings => desktop::run_settings(),
        None => desktop::run(DemoSource::new(drone)),
        Some(folder) => match Shots::new(folder, drone, choice.settings) {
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
        let all = |args: &[&str]| {
            let choice = read(args).unwrap().unwrap();
            (choice.drone.nom, choice.settings, choice.shot)
        };
        assert_eq!(all(&[]), ("grand-drone", false, None));
        let shot = Some("x".into());
        let args = ["petit-drone", "--shot", "x"];
        assert_eq!(all(&args), ("petit-drone", false, shot.clone()));
        assert_eq!(all(&["--settings"]), ("grand-drone", true, None));
        let args = ["--shot", "x", "--settings"];
        assert_eq!(all(&args), ("grand-drone", true, shot));
        assert!(read(&["--help"]).unwrap().is_none());
        for bad in [
            &["--port"][..],
            &["--shot"],
            &["--shot", ""],
            &["/dev/ttyUSB0"],
            // No real board from this window, under any name.
            &["--settings-port", "/dev/ttyUSB0"],
            &["--settings", "/dev/ttyUSB0"],
        ] {
            assert!(read(bad).is_err(), "{bad:?}");
        }
    }
}
