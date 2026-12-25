use backup::{
    serial::{Mode, SerialPort},
    Error,
};
use std::{process::ExitCode, time::Instant};

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [path] = args.as_slice() else {
        eprintln!("Usage: show PORT, for example: show /dev/ttyUSB0");
        return ExitCode::from(2);
    };
    match run(path) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}

fn run(path: &str) -> Result<(), Error> {
    // Same speed as the settings mode of the backup tool: 115200, 8 bits, no parity.
    let mut port = SerialPort::open(path, Mode::Msp)?;
    let start = Instant::now();
    let now = || start.elapsed().as_millis() as u64;
    show::watch(&mut port, now, &mut std::io::stdout())
}
