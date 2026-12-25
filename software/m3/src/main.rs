//! Command line, see README.md.
use m3::{Bounds, Machine, CPU_HZ};
use std::process::ExitCode;

const USAGE: &str =
    "Usage: m3 PROGRAM INPUTS [--call NAME] [--setup NAME] [--watch NAME] [--labels FILE] [--ram BYTES] [--hz RATE]
  PROGRAM  linked ELF for thumbv7m-none-eabi, with its symbols
  INPUTS   text, one call per line: 32-bit words, decimal or 0x..., # for a comment
  --call   function to measure, called as f(words, count) (default: step)
  --setup  function called once with the first line, not measured, 0 means refused
  --watch  measure only this function, called at most once per line
  --labels split the cycles, one line per address: 0x..., space, name (see tools/labels.py)
  --ram    memory for the inputs and the stack (default: 20480)
  --hz     loop rate, to print the share of the available cycles (default: 2000)";

fn word(text: &str) -> Result<u32, String> {
    let parsed = match text.strip_prefix("0x") {
        Some(hex) => u32::from_str_radix(hex, 16),
        None => text.parse(),
    };
    parsed.map_err(|_| format!("not a 32-bit word: {text}"))
}

/// Nearest rank.
fn rank(sorted: &[u64], percent: usize) -> u64 {
    sorted[(sorted.len() * percent).div_ceil(100).max(1) - 1]
}

fn run(arguments: &[String]) -> Result<(), String> {
    let mut files = vec![];
    let (mut call, mut setup, mut watch, mut labels) = ("step", None, None, None);
    let (mut ram, mut hz) = (20480, 2000);
    let mut arguments = arguments.iter();
    while let Some(argument) = arguments.next() {
        if !argument.starts_with("--") {
            files.push(argument);
            continue;
        }
        let value = arguments.next().ok_or(USAGE)?.as_str();
        match argument.as_str() {
            "--call" => call = value,
            "--setup" => setup = Some(value),
            "--watch" => watch = Some(value),
            "--labels" => labels = Some(value),
            "--ram" => ram = word(value)?,
            "--hz" => hz = u64::from(word(value)?),
            _ => return Err(USAGE.into()),
        }
    }
    let [program, inputs] = files[..] else {
        return Err(USAGE.into());
    };
    if hz == 0 {
        return Err(USAGE.into());
    }
    let program = std::fs::read(program).map_err(|e| format!("{program}: {e}"))?;
    let inputs = std::fs::read_to_string(inputs).map_err(|e| format!("{inputs}: {e}"))?;
    let lines = inputs.lines().map(|l| l.split('#').next().unwrap_or(""));
    let lines = lines.filter(|l| !l.trim().is_empty());
    let lines = lines.map(|l| {
        l.split_whitespace()
            .map(word)
            .collect::<Result<Vec<_>, _>>()
    });
    let mut lines = lines.collect::<Result<Vec<_>, _>>()?.into_iter();

    let mut machine = Machine::load(&program, ram)?;
    if let Some(name) = setup {
        let words = lines.next().ok_or("no input")?;
        let at = machine.reserve(4 * words.len() as u32)?;
        machine.write(at, &words)?;
        if machine.call(name, &[at, words.len() as u32])?.registers[0] == 0 {
            return Err(format!("{name} refused its input"));
        }
        machine.clear_parts();
    }
    if let Some(name) = watch {
        machine.watch(name)?;
    }
    let mut names: Vec<String> = vec![];
    if let Some(file) = labels {
        let text = std::fs::read_to_string(file).map_err(|e| format!("{file}: {e}"))?;
        let mut all = std::collections::HashMap::new();
        for line in text.lines() {
            let (at, name) = line.split_once(' ').ok_or("bad line in the labels")?;
            let known = names.iter().position(|n| n == name);
            let i = known.unwrap_or_else(|| {
                names.push(name.into());
                names.len() - 1
            });
            all.insert(word(at)?, i);
        }
        machine.label(all);
        names.push("other".into());
    }
    let mut split: Vec<Vec<Bounds>> = vec![vec![]; names.len()];
    let lines: Vec<_> = lines.collect();
    let longest = lines.iter().map(Vec::len).max().ok_or("no input")?;
    let at = machine.reserve(4 * longest as u32)?;
    let (mut low, mut high) = (vec![], vec![]);
    let (mut stack, mut worst, mut total) = (0, (0, 0), Bounds::default());
    for (i, words) in lines.iter().enumerate() {
        machine.write(at, words)?;
        let run = machine
            .call(call, &[at, words.len() as u32])
            .map_err(|e| format!("input {}: {e}", i + 1))?;
        let cycles = if watch.is_some() {
            run.watched
        } else {
            run.cycles
        };
        if cycles.high == 0 {
            return Err(format!("input {}: the watched function did not run", i + 1));
        }
        if cycles.high > worst.0 {
            worst = (cycles.high, i + 1);
        }
        total += run.cycles;
        for (all, one) in split.iter_mut().zip(&run.labels) {
            all.push(*one);
        }
        low.push(cycles.low);
        high.push(cycles.high);
        stack = stack.max(run.stack);
    }
    low.sort_unstable();
    high.sort_unstable();
    println!(
        "{} calls of {}, cycles between two bounds",
        low.len(),
        watch.unwrap_or(call)
    );
    let show = |name: &str, low: u64, high: u64| {
        let us = |x: u64| x as f64 * 1e6 / CPU_HZ as f64;
        let share = |x: u64| 100. * (x * hz) as f64 / CPU_HZ as f64;
        println!(
            "{name:<11} {low:>7} to {high:>7}   {:6.1} to {:6.1} us   {:5.1} to {:5.1} % at {hz} Hz",
            us(low), us(high), share(low), share(high)
        );
    };
    show("median", rank(&low, 50), rank(&high, 50));
    show("99 %", rank(&low, 99), rank(&high, 99));
    show("worst seen", rank(&low, 100), rank(&high, 100));
    println!("worst at input {}, stack at most {stack} bytes", worst.1);
    if !names.is_empty() {
        println!("\nBy label, with the unlabelled functions called: mean, 99 %, worst, at the worst input");
        let mut rows = vec![];
        for (name, all) in names.iter().zip(&split) {
            let side = |f: fn(&Bounds) -> u64| {
                let mut one: Vec<_> = all.iter().map(f).collect();
                let at = one[worst.1 - 1];
                one.sort_unstable();
                let mean = one.iter().sum::<u64>() / one.len() as u64;
                [mean, rank(&one, 99), rank(&one, 100), at]
            };
            rows.push((side(|b| b.low), side(|b| b.high), name));
        }
        rows.sort_by_key(|r| std::cmp::Reverse(r.1[0]));
        for (low, high, name) in rows.iter().filter(|r| r.1[2] > 0) {
            for (low, high) in low.iter().zip(high) {
                print!("{low:>6} to {high:>6}  ");
            }
            println!("{name}");
        }
    }
    println!("\nOwn cycles per call of {call}, without the functions called:");
    let calls = low.len() as f64;
    let mut parts: Vec<_> = machine.parts().iter().filter(|p| p.own.high > 0).collect();
    parts.sort_by_key(|p| std::cmp::Reverse(p.own.high));
    for p in parts.iter().take(20) {
        println!(
            "{:7.0} to {:7.0}  {:4.1} %  entered {:6.1} times  {}",
            p.own.low as f64 / calls,
            p.own.high as f64 / calls,
            100. * p.own.high as f64 / total.high as f64,
            p.calls as f64 / calls,
            p.name
        );
    }
    Ok(())
}

fn main() -> ExitCode {
    let arguments: Vec<_> = std::env::args().skip(1).collect();
    match run(&arguments) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}
