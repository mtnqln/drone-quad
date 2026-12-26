#![forbid(unsafe_code)]

use backup::{
    files::{self, Check},
    rom,
    serial::{Mode, SerialPort},
    Error,
};
use std::{env, io::Write, path::Path, process::ExitCode, thread, time::Duration};

const FOLDER: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/saved");
const USAGE: &str = "Read-only backup of the original firmware. It cannot write to the board.

  backup settings PORT [NAME]   save the Cleanflight settings (normal mode)
  backup identify PORT          show the chip (BOOT mode)
  backup save     PORT [NAME]   save the whole flash (BOOT mode)
  backup check    PORT FILE     compare a saved file with the board (BOOT mode)

PORT is for example /dev/ttyUSB0. NAME is 'original' if you give none.
Battery unplugged, propellers off. Read README.md first.";

fn progress(percent: usize) {
    eprint!("\rReading, {percent} %");
    let _ = std::io::stderr().flush();
    if percent == 100 {
        eprintln!();
    }
}

fn show(chip: &rom::Chip) {
    println!("Chip: {} (0x{:03X})", chip.name(), chip.id);
    println!(
        "Bootloader: {}.{}",
        chip.bootloader >> 4,
        chip.bootloader & 15
    );
    println!("Flash: {} KB", chip.kbytes);
    println!("Read protection: off");
    if chip.id == 0x410 && chip.kbytes == 64 {
        println!("WARNING: 64 KB is strange for a Naze32, 128 KB is expected. The copy may miss the settings.");
    }
}

fn run(args: &[&str]) -> Result<bool, Error> {
    let folder = Path::new(FOLDER);
    match args {
        ["identify", port] => {
            let mut link = SerialPort::open(port, Mode::Rom)?;
            rom::start(&mut link)?;
            show(&rom::identify(&mut link)?);
            println!("Chip revision: not readable here, look at the letter printed on the chip.");
        }
        ["save", port, rest @ ..] if rest.len() < 2 => {
            files::lasting(folder)?;
            let mut link = SerialPort::open(port, Mode::Rom)?;
            let name = rest.first().unwrap_or(&"original");
            let saved = files::save(&mut link, folder, name, &mut progress)?;
            show(&saved.chip);
            println!("SHA-256: {}", saved.sha256);
            println!("SAVED: {}", saved.path.display());
            println!(
                "Two readings were identical. Now copy the file and its .sha256 to another disk."
            );
        }
        ["check", port, file] => {
            let mut link = SerialPort::open(port, Mode::Rom)?;
            match files::check(&mut link, Path::new(file), &mut progress)? {
                Check::Same => println!("SAME: the board holds exactly this file."),
                Check::Different { bytes, first } => {
                    println!(
                        "DIFFERENT: {bytes} bytes, the first at 0x{:08X}.",
                        0x0800_0000 + first
                    );
                    println!("A changed setting is enough. Keep the old file and save again with a new name.");
                    return Ok(false);
                }
            }
        }
        ["settings", port, rest @ ..] if rest.len() < 2 => {
            files::lasting(folder)?;
            let mut link = SerialPort::open(port, Mode::Msp)?;
            // Time for the board to start, as in the exchange that worked with this board.
            thread::sleep(Duration::from_secs(2));
            let path =
                files::save_settings(&mut link, folder, rest.first().unwrap_or(&"original"))?;
            println!("SAVED: {}", path.display());
        }
        ["-h" | "--help"] => println!("{USAGE}"),
        _ => return backup::stop(USAGE),
    }
    Ok(true)
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    match run(&args.iter().map(String::as_str).collect::<Vec<_>>()) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(e) => {
            eprintln!("\n{e}");
            ExitCode::from(2)
        }
    }
}
