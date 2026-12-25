#![forbid(unsafe_code)]

use setup::{board::Description, cli, sim::SimBoard};
use std::process::ExitCode;

fn main() -> ExitCode {
    cli::run_main(Description::GENERIC, SimBoard::with_fail_saves)
}
