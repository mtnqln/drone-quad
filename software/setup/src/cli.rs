use crate::{
    board::Board,
    engine::{Screen, Session},
};
use std::io::{self, BufRead, Write};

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
