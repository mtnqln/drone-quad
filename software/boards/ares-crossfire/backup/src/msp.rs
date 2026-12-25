//! Reads the settings of Cleanflight 1.14 with MSP read requests. No command line, no restart.
use crate::{
    frame::{Frame, Read, FIRMWARE, READS, VERSION},
    quiet, stop, Error, Link,
};
use std::{
    fmt::Write,
    time::{Duration, Instant},
};

const TRIES: usize = 3;

/// `None`: the board answered that it does not know this request.
fn answer(link: &mut dyn Link, number: u8) -> Result<Option<Vec<u8>>, Error> {
    let end = Instant::now() + Duration::from_secs(1);
    let mut seen = Vec::new();
    while let Some(wait) = end.checked_duration_since(Instant::now()) {
        seen.push(link.byte(wait)?);
        for at in 0..seen.len() {
            let [b'$', b'M', kind @ (b'>' | b'!'), n, command, rest @ ..] = &seen[at..] else {
                continue;
            };
            let n = usize::from(*n);
            if rest.len() <= n || *command != number {
                continue;
            }
            if rest[..n].iter().fold(n as u8 ^ command, |x, b| x ^ b) == rest[n] {
                return Ok((*kind == b'>').then(|| rest[..n].to_vec()));
            }
        }
    }
    Err(Error::Silent)
}

fn ask(link: &mut dyn Link, read: &Read) -> Result<Option<Vec<u8>>, Error> {
    for _ in 0..TRIES {
        quiet(link)?;
        link.send(&Frame::msp(read))?;
        match answer(link, read.number()) {
            Err(Error::Silent) => {}
            other => return other,
        }
    }
    stop(format!(
        "No answer to '{}'. Is the board in normal mode, without the BOOT step? Unplug it, wait 5 seconds, start again.",
        read.name()
    ))
}

/// The settings as text: number, name, raw bytes.
pub fn settings(link: &mut dyn Link) -> Result<String, Error> {
    let firmware = ask(link, &FIRMWARE)?.unwrap_or_default();
    let version = ask(link, &VERSION)?.unwrap_or_default();
    // The numbers were only checked for this version. Another firmware could use them to write.
    if firmware != b"CLFL" || version.get(..2) != Some(&[1, 14]) {
        return stop("This board does not run Cleanflight 1.14. The requests were not checked for it, stopping.");
    }
    let mut text =
        String::from("# Settings read with MSP. Columns: request number, name, raw bytes.\n");
    for read in &READS {
        let _ = write!(text, "{} {}", read.number(), read.name());
        match ask(link, read)? {
            Some(data) => data.iter().for_each(|b| {
                let _ = write!(text, " {b:02x}");
            }),
            None => text.push_str(" not supported"),
        }
        text.push('\n');
    }
    Ok(text)
}
