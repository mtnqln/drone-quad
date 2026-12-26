#![forbid(unsafe_code)]
mod job;
#[cfg(test)]
mod rom_states;
#[cfg(test)]
mod tests;
mod wire;

use backup::{stop, Error};
use job::Job;
use std::{
    env,
    io::{self, IsTerminal, Write},
    path::Path,
    process::ExitCode,
};

const HELP: &str =
    "Human use only. Remove propellers and disconnect the battery. Read flash/README.md first.
  flash write PORT ORIGINAL.bin IMAGE.bin [--allow-motors]
  flash restore PORT ORIGINAL.bin
Each binary needs its .sha256 file. Enter BOOT mode with USB power only.";

fn parse<'a>(args: &[&'a str]) -> Result<(&'a str, Job), Error> {
    match args {
        ["restore", port, backup] => Ok((port, Job::load(Path::new(backup), None, false)?)),
        ["write", port, backup, image, flags @ ..] if matches!(flags, [] | ["--allow-motors"]) => {
            Ok((
                port,
                Job::load(Path::new(backup), Some(Path::new(image)), !flags.is_empty())?,
            ))
        }
        _ => stop(HELP),
    }
}

fn approved(terminal: bool, action: &str, line: &str) -> bool {
    terminal && line.strip_suffix('\n') == Some(action)
}

fn run(args: &[&str]) -> Result<(), Error> {
    if matches!(args, ["--help"] | ["-h"]) {
        println!("{HELP}");
        return Ok(());
    }
    let (port, job) = parse(args)?;
    let terminal = io::stdin().is_terminal() && io::stdout().is_terminal();
    if !terminal {
        return stop("A human must confirm in a terminal. Run without pipes or redirects.");
    }
    println!("Reading all flash on {port}. Keep the USB cable connected.");
    let mut cable = wire::Port::open(port)?;
    job.run(&mut cable, |plan| {
        println!("{plan}\nCheck that the battery is disconnected, propellers are off and a second backup is on another disk.");
        print!(
            "If all are true, type {} and press Enter to proceed. Anything else cancels. ",
            job.action
        );
        let mut line = String::new();
        io::stdout()
            .flush()
            .and_then(|_| io::stdin().read_line(&mut line))
            .map_err(|_| {
                Error::Stop("Cannot read confirmation. Start again in a terminal.".into())
            })?;
        let yes = approved(terminal, job.action, &line);
        if yes {
            println!("Checking again, then programming and reading back. Keep USB connected.");
        }
        Ok(yes)
    })?;
    println!(
        "Verified all 131072 bytes. No start command sent. Unplug USB before leaving BOOT mode."
    );
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<_> = env::args().skip(1).collect();
    match run(&args.iter().map(String::as_str).collect::<Vec<_>>()) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}\nDid it stop after you typed the exact words? Then do not boot normally. Keep the whole backup folder. Power off, enter BOOT mode again, then repeat or restore.");
            ExitCode::FAILURE
        }
    }
}
