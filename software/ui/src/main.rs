#![forbid(unsafe_code)]

use simu::{params::ParamsDrone, params_generes::TOUS};
use std::{
    env,
    net::SocketAddr,
    process::{Command, ExitCode},
    sync::atomic::AtomicBool,
};
use ui::{
    demo::DemoSource,
    server::{run_blocking, run_blocking_with_settings, STREAM_INTERVAL},
    settings::{BoardKind, SettingsLimits, SettingsService},
};

const DEFAULT_PORT: u16 = 8765;

fn usage() {
    let names = TOUS.iter().map(|d| d.nom).collect::<Vec<_>>().join("|");
    eprintln!("Usage: ui [{names}] [--port N] [--no-open] [--settings | --settings-port PATH]");
    eprintln!(
        "  <drone>              Drone demo ({names}; default: {})",
        TOUS[0].nom
    );
    eprintln!(
        "  --port N             Local port on 127.0.0.1 (default: {DEFAULT_PORT}, 0 for automatic)"
    );
    eprintln!("  --no-open            Do not try to open the system browser");
    eprintln!("  --settings           Open the settings editor on a SIMULATED board");
    eprintln!("  --settings-port P    Open the settings editor on a real serial port (not verified on hardware)");
}

enum SettingsChoice {
    Simulated,
    Serial(String),
}

fn build_service(choice: &SettingsChoice) -> std::io::Result<SettingsService> {
    match choice {
        SettingsChoice::Simulated => {
            let board = setup::sim::SimBoard::with_saved_defaults();
            SettingsService::spawn(
                Box::new(board),
                BoardKind::Simulated,
                SettingsLimits::default(),
            )
        }
        SettingsChoice::Serial(path) => {
            let board = setup::serial::SerialBoard::new(path.clone());
            SettingsService::spawn(
                Box::new(board),
                BoardKind::SerialUnverified,
                SettingsLimits::default(),
            )
        }
    }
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
    let mut drone = TOUS[0];
    let mut port = DEFAULT_PORT;
    let mut open_browser = true;
    let mut settings_sim = false;
    let mut settings_port: Option<String> = None;

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        if let Some(found) = ParamsDrone::par_nom(arg.as_str()) {
            drone = found;
            continue;
        }
        match arg.as_str() {
            "--no-open" => open_browser = false,
            "--settings" => settings_sim = true,
            "--settings-port" => {
                let Some(path) = args.next() else {
                    eprintln!("Missing serial port after --settings-port");
                    usage();
                    return ExitCode::from(2);
                };
                if path.trim().is_empty() {
                    eprintln!("The serial port path must not be empty");
                    usage();
                    return ExitCode::from(2);
                }
                settings_port = Some(path);
            }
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

    if settings_sim && settings_port.is_some() {
        eprintln!("Use either --settings (simulated board) or --settings-port PATH (serial board), not both");
        usage();
        return ExitCode::from(2);
    }
    let settings_choice = if settings_sim {
        Some(SettingsChoice::Simulated)
    } else {
        settings_port.map(SettingsChoice::Serial)
    };

    let source = DemoSource::new(drone);
    let stop = AtomicBool::new(false);
    let on_ready = |addr: SocketAddr| {
        let url = format!("http://{addr}/");
        println!("Flight UI (DEMO — {}) listening on {url}", drone.nom);
        match &settings_choice {
            None => println!("Read-only local server (127.0.0.1 only). Press Ctrl-C to stop."),
            Some(SettingsChoice::Simulated) => {
                println!("Settings editor enabled on a SIMULATED board (not hardware).");
                println!("Local server on 127.0.0.1 only; settings editing uses one guarded route. Press Ctrl-C to stop.");
            }
            Some(SettingsChoice::Serial(path)) => {
                println!(
                    "Settings editor enabled on serial port {path} (NOT VERIFIED on hardware)."
                );
                println!("Local server on 127.0.0.1 only; settings editing uses one guarded route. Press Ctrl-C to stop.");
            }
        }
        if open_browser {
            try_open_browser(&url);
        }
    };

    // If the default port is busy, fall back to an ephemeral loopback port.
    let result = if let Some(choice) = settings_choice.as_ref() {
        let service = match build_service(choice) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("Could not start the settings worker: {e}");
                return ExitCode::FAILURE;
            }
        };
        match run_blocking_with_settings(port, source, STREAM_INTERVAL, &stop, on_ready, service) {
            Err(e) if port == DEFAULT_PORT && e.kind() == std::io::ErrorKind::AddrInUse => {
                let fallback_source = DemoSource::new(drone);
                let fallback_service = match build_service(choice) {
                    Ok(s) => s,
                    Err(e) => {
                        eprintln!("Could not start the settings worker: {e}");
                        return ExitCode::FAILURE;
                    }
                };
                run_blocking_with_settings(
                    0,
                    fallback_source,
                    STREAM_INTERVAL,
                    &stop,
                    on_ready,
                    fallback_service,
                )
            }
            other => other,
        }
    } else {
        match run_blocking(port, source, STREAM_INTERVAL, &stop, on_ready) {
            Err(e) if port == DEFAULT_PORT && e.kind() == std::io::ErrorKind::AddrInUse => {
                let fallback_source = DemoSource::new(drone);
                run_blocking(0, fallback_source, STREAM_INTERVAL, &stop, on_ready)
            }
            other => other,
        }
    };

    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("Server error: {e}");
            ExitCode::FAILURE
        }
    }
}
