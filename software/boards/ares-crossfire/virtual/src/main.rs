//! One page about the start of the image: `cargo run --release -p virtual [-- motors] [fast]`.
use virtual_board::{chip::PADS, pins::Drive, *};

const USAGE: &str = "Usage: virtual [motors] [fast]
       virtual save ELF BIN
  motors  the image with motors, else the one without
  fast    smallest count of cycles for each instruction, else the largest
  save    writes the bytes for the flash tool, only from an image without motors";

fn main() {
    let arguments: Vec<_> = std::env::args().skip(1).collect();
    if let [what, from, to] = &arguments[..] {
        if what == "save" {
            let done = std::fs::read(from)
                .map_err(|e| e.to_string())
                .and_then(|file| virtual_board::raw::raw(&file))
                .and_then(|raw| std::fs::write(to, raw).map_err(|e| e.to_string()));
            if let Err(e) = done {
                eprintln!("Refused, {from}: {e}");
                std::process::exit(1);
            }
            return;
        }
    }
    if arguments.iter().any(|a| a != "motors" && a != "fast") {
        eprintln!("{USAGE}");
        std::process::exit(2);
    }
    let has = |name: &str| arguments.iter().any(|a| a == name);
    let name = if has("motors") {
        "ares-crossfire-motors"
    } else {
        "ares-crossfire"
    };
    let Some(file) = image(name) else {
        eprintln!("No image {name}. Build it first: ./software/drone firmware");
        std::process::exit(2);
    };
    let config = Config {
        pace: if has("fast") { 0. } else { 1. },
        ..Config::default()
    };
    let result = Board::new(&file, config).map(|mut b| {
        let end = b.run(1000 * MS, |_| false).err();
        (b, end)
    });
    match result {
        Ok((b, end)) => print(name, &b, end),
        Err(e) => {
            eprintln!("The image cannot start: {e}");
            std::process::exit(1);
        }
    }
}

fn print(name: &str, b: &Board, end: Option<String>) {
    let ms = |at: Ps| at as f64 / 1e9;
    println!(
        "{name} on a virtual STM32F103, 8 MHz crystal, MPU-6050, nothing measured on a board\n"
    );
    let mut steps = b.chip().clocks.log.clone();
    for (at, ..) in b
        .chip()
        .pads
        .iter()
        .filter(|p| p.1 == PADS.len() - 1 && p.2 == Drive::Low)
        .take(1)
    {
        steps.push((
            *at,
            "the six motor pads are low, they floated until now".into(),
        ));
    }
    let mut stage = String::new();
    for line in b.lines() {
        let now = match &line.message {
            Some(show::Message::Status(s)) => format!("report, stage {}", s.stage),
            Some(show::Message::Stop { why, .. }) => format!("STOP, {why}"),
            None => "line that cannot be read".into(),
        };
        if now != stage {
            steps.push((line.at, format!("{now}: {}", line.text)));
            stage = now;
        }
    }
    steps.sort_by_key(|s| s.0);
    let more = steps.len().saturating_sub(24);
    for (at, text) in steps.iter().take(24) {
        println!("{:10.3} ms  {text}", ms(*at));
    }
    if more > 0 {
        println!("               and {more} more");
    }
    println!("\nPads");
    for (i, (pad, ..)) in PADS.iter().enumerate() {
        let count = |d: Drive| {
            b.chip()
                .pads
                .iter()
                .filter(|p| p.1 == i && p.2 == d)
                .count()
        };
        let (float, low, high) = (count(Drive::Float), count(Drive::Low), count(Drive::High));
        println!("  {pad:5} floats {float} time, then low {low} times, high {high} times");
    }
    println!("\nCycles, with this bound");
    for (n, s) in &b.spans {
        let name = match n {
            31 => "end of a reading, with the fast part",
            44 => "clock",
            45 => "timer of the loop",
            49 => "I2C",
            54 => "radio byte",
            _ => "other",
        };
        println!(
            "  {name:38} {:6} times, mean {:5}, worst {:5}",
            s.count,
            s.sum / s.count,
            s.worst
        );
    }
    let l = b.load;
    println!(
        "  processor busy, per loop of 36000      {:6} times, mean {:5}, worst {:5}",
        l.windows,
        l.sum / l.windows.max(1),
        l.worst
    );
    println!("  free bytes under the stack: {}", b.free_stack());
    println!("\nRules of the manual that were broken: {}", b.notes.len());
    for note in &b.notes {
        println!("  {}", note.text());
    }
    let good = end.is_none() && b.resets.is_empty() && b.status().is_some_and(|s| s.stage == "run");
    if let Some(e) = end {
        println!("\nThe run ended: {e}");
    }
    println!(
        "\nResult: {}",
        if good {
            "the loop runs"
        } else {
            "THE START FAILED"
        }
    );
    if !good {
        std::process::exit(1);
    }
}
