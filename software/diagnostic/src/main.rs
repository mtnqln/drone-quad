//! PC tool: find vibration peaks in a flight log. Usage: diagnostic LOG.bin
#![forbid(unsafe_code)]

use diagnostic::{analyze_log, render};
use std::env;
use std::fs;
use std::path::Path;
use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<_> = env::args_os().collect();
    if args.len() == 2 && (args[1] == "-h" || args[1] == "--help") {
        println!("Usage: diagnostic <LOG.bin>");
        println!("Reads a flight log and prints a short gyro vibration report.");
        return ExitCode::SUCCESS;
    }
    if args.len() != 2 {
        eprintln!("Usage: diagnostic <LOG.bin>");
        return ExitCode::from(2);
    }
    let path = Path::new(&args[1]);
    let data = match fs::read(path) {
        Ok(data) => data,
        Err(error) => {
            eprintln!("Error: cannot read '{}': {error}", path.display());
            return ExitCode::FAILURE;
        }
    };
    let report = analyze_log(&data);
    println!("Log: {}", path.display());
    print!("{}", render(&report));
    ExitCode::SUCCESS
}
