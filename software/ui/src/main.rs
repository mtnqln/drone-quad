#![forbid(unsafe_code)]

use simu::params_generes::{GRAND_DRONE, PETIT_DRONE};
use std::{
    env,
    net::SocketAddr,
    process::{Command, ExitCode},
    sync::atomic::AtomicBool,
};
use ui::{
    demo::DemoSource,
    server::{run_blocking, STREAM_INTERVAL},
};

const DEFAULT_PORT: u16 = 8765;

fn usage() {
    eprintln!("Usage: ui [grand-drone|petit-drone] [--port N] [--no-open]");
    eprintln!("  grand-drone  440 mm drone demo (default)");
    eprintln!("  petit-drone  260 mm indoor drone demo");
    eprintln!("  --port N     Local port on 127.0.0.1 (default: {DEFAULT_PORT}, 0 for automatic)");
    eprintln!("  --no-open    Do not try to open the system browser");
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
    let mut drone = &GRAND_DRONE;
    let mut port = DEFAULT_PORT;
    let mut open_browser = true;

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "grand-drone" => drone = &GRAND_DRONE,
            "petit-drone" => drone = &PETIT_DRONE,
            "--no-open" => open_browser = false,
            "--port" => {
                let Some(raw) = args.next() else {
                    eprintln!("Missing port number after --port");
                    usage();
                    return ExitCode::from(2);
                };
                match raw.parse::<u16>() {
                    Ok(p) => port = p,
                    Err(_) => {
                        eprintln!("Invalid port number: {raw}");
                        return ExitCode::from(2);
                    }
                }
            }
            "-h" | "--help" => {
                usage();
                return ExitCode::SUCCESS;
            }
            other => {
                eprintln!("Unknown argument: {other}");
                usage();
                return ExitCode::from(2);
            }
        }
    }

    let source = DemoSource::new(drone);
    let stop = AtomicBool::new(false);
    let on_ready = |addr: SocketAddr| {
        let url = format!("http://{addr}/");
        println!("Flight UI (DEMO — {}) listening on {url}", drone.nom);
        println!("Read-only local server (127.0.0.1 only). Press Ctrl-C to stop.");
        if open_browser {
            try_open_browser(&url);
        }
    };

    // If the default port is busy, fall back to an ephemeral loopback port.
    let result = match run_blocking(port, source, STREAM_INTERVAL, &stop, on_ready) {
        Err(e) if port == DEFAULT_PORT && e.kind() == std::io::ErrorKind::AddrInUse => {
            let fallback_source = DemoSource::new(drone);
            run_blocking(0, fallback_source, STREAM_INTERVAL, &stop, on_ready)
        }
        other => other,
    };

    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("Server error: {e}");
            ExitCode::FAILURE
        }
    }
}
