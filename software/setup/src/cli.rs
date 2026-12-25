use crate::{
    board::{Board, Description},
    engine::{Screen, Session},
    serial::SerialBoard,
};
use std::{
    env,
    io::{self, BufRead, Write},
    process::ExitCode,
};

pub fn format_screen(screen: &Screen) -> String {
    let mut out = String::new();
    out.push_str(&format!(
        "\n=== Step {} of {}: {} ===\n",
        screen.step_number, screen.total_steps, screen.title
    ));
    for line in &screen.body {
        out.push_str(line);
        out.push('\n');
    }
    if let Some(warning) = &screen.warning {
        out.push_str(&format!("\n! {warning}\n"));
    }
    if let Some(question) = &screen.question {
        out.push('\n');
        out.push_str(question);
        if !screen.choices.is_empty() {
            out.push_str(&format!(" [{}]", screen.choices.join(" / ")));
        }
        out.push_str("\n> ");
    }
    out
}

pub fn run<B: Board, R: BufRead, W: Write>(
    session: &mut Session<B>,
    mut input: R,
    output: &mut W,
) -> io::Result<bool> {
    let mut line = String::new();
    loop {
        let screen = session.view();
        output.write_all(format_screen(&screen).as_bytes())?;
        output.flush()?;
        if screen.finished {
            return Ok(screen.ok);
        }
        line.clear();
        let n = input.read_line(&mut line)?;
        if n == 0 {
            writeln!(output, "\nInput ended. Stopping without saving.")?;
            return Ok(false);
        }
        session.submit(&line);
    }
}

fn usage() {
    eprintln!("Usage: setup [--sim | --sim-fail-save | --port PATH]");
    eprintln!("  --sim            Run with the simulated board (default, no hardware needed)");
    eprintln!("  --sim-fail-save  Simulated board whose first flash save fails (for practice)");
    eprintln!("  --port PATH      Connect to a USB serial port, e.g. /dev/ttyACM0 (not verified on hardware)");
}

pub fn run_main<B: Board>(desc: Description, make_sim: impl FnOnce(usize) -> B) -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let stdin = io::stdin();
    let mut stdout = io::stdout();

    let result = match args.as_slice() {
        [] => {
            println!(
                "[SIMULATED BOARD — no real hardware connected. Use --port PATH for a real board.]"
            );
            let mut session = Session::with_description(make_sim(0), desc);
            run(&mut session, stdin.lock(), &mut stdout)
        }
        [a] if a == "--sim" => {
            let mut session = Session::with_description(make_sim(0), desc);
            run(&mut session, stdin.lock(), &mut stdout)
        }
        [a] if a == "--sim-fail-save" => {
            let mut session = Session::with_description(make_sim(1), desc);
            run(&mut session, stdin.lock(), &mut stdout)
        }
        [a, path] if a == "--port" => {
            let mut session = Session::with_description(SerialBoard::new(path.clone()), desc);
            run(&mut session, stdin.lock(), &mut stdout)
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
