use backup::{
    serial::{Mode, SerialPort},
    Error,
};
use show::page::{parse_args, BoardSource, CliMode};
use std::{
    net::SocketAddr,
    process::{Command, ExitCode},
    sync::atomic::AtomicBool,
    time::Instant,
};
use ui::server::{run_blocking, STREAM_INTERVAL};

fn usage() {
    eprintln!("Usage: show [--page [--port N] [--no-open]] PORT");
    eprintln!("  show /dev/ttyUSB0           text screen in this terminal");
    eprintln!("  show --page /dev/ttyUSB0    read-only local web page (127.0.0.1 only)");
}

fn try_open_browser(url: &str) {
    let opener = if cfg!(target_os = "macos") {
        "open"
    } else {
        "xdg-open"
    };
    let _ = Command::new(opener).arg(url).spawn();
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.iter().any(|a| a == "-h" || a == "--help") {
        usage();
        return ExitCode::SUCCESS;
    }
    let mode = match parse_args(&args) {
        Ok(m) => m,
        Err(msg) => {
            eprintln!("{msg}");
            usage();
            return ExitCode::from(2);
        }
    };
    let result = match mode {
        CliMode::Text { path } => run_text(&path),
        CliMode::Page {
            path,
            port,
            open_browser,
        } => run_page(&path, port, open_browser),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}

fn run_text(path: &str) -> Result<(), Error> {
    // Same speed as the settings mode of the backup tool: 115200, 8 bits, no parity.
    let mut port = SerialPort::open(path, Mode::Msp)?;
    let start = Instant::now();
    let now = || start.elapsed().as_millis() as u64;
    show::watch(&mut port, now, &mut std::io::stdout())
}

fn run_page(path: &str, http_port: u16, open_browser: bool) -> Result<(), Error> {
    let serial = SerialPort::open(path, Mode::Msp)?;
    let start = Instant::now();
    let now = move || start.elapsed().as_millis() as u64;
    let source = BoardSource::spawn(format!("Ares Crossfire ({path})"), serial, now)
        .map_err(|e| Error::Stop(format!("Cannot start reader thread: {e}")))?;
    let stop = AtomicBool::new(false);
    let on_ready = |addr: SocketAddr| {
        let url = format!("http://{addr}/");
        println!("Ares Crossfire live page listening on {url}");
        println!("Read-only local server (127.0.0.1 only). Press Ctrl-C to stop.");
        if open_browser {
            try_open_browser(&url);
        }
    };
    run_blocking(http_port, source, STREAM_INTERVAL, &stop, on_ready)
        .map_err(|e| Error::Stop(format!("Server error: {e}")))
}
