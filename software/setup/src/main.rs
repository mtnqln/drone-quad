#![forbid(unsafe_code)]

use setup::{cli, engine::Session, serial::SerialBoard, sim::SimBoard};
use std::{env, io, process::ExitCode};

fn usage() {
    eprintln!("Usage: setup [--sim | --sim-fail-save | --port PATH]");
    eprintln!("  --sim            Run with the simulated board (default, no hardware needed)");
    eprintln!("  --sim-fail-save  Simulated board whose first flash save fails (for practice)");
    eprintln!("  --port PATH      Connect to a USB serial port, e.g. /dev/ttyACM0 (not verified on hardware)");
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let stdin = io::stdin();
    let mut stdout = io::stdout();

    let result = match args.as_slice() {
        [] => {
            println!(
                "[SIMULATED BOARD — no real hardware connected. Use --port PATH for a real board.]"
            );
            let mut session = Session::new(SimBoard::new());
            cli::run(&mut session, stdin.lock(), &mut stdout)
        }
        [a] if a == "--sim" => {
            let mut session = Session::new(SimBoard::new());
            cli::run(&mut session, stdin.lock(), &mut stdout)
        }
        [a] if a == "--sim-fail-save" => {
            let mut session = Session::new(SimBoard::with_fail_saves(1));
            cli::run(&mut session, stdin.lock(), &mut stdout)
        }
        [a, path] if a == "--port" => {
            let mut session = Session::new(SerialBoard::new(path.clone()));
            cli::run(&mut session, stdin.lock(), &mut stdout)
        }
        [a] if a == "-h" || a == "--help" => {
            usage();
            return ExitCode::SUCCESS;
        }
        _ => {
            usage();
            return ExitCode::from(2);
        }
    };

    match result {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(e) => {
            eprintln!("I/O error: {e}");
            ExitCode::FAILURE
        }
    }
}
