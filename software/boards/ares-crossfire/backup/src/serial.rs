//! USB serial port, set up with `stty`. Not verified on the real board.
use crate::{frame::Frame, stop, Error, Link};
use std::{
    collections::VecDeque,
    fs::{File, OpenOptions},
    io::{ErrorKind, Read, Write},
    process::Command,
    time::{Duration, Instant},
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// AN2606 Rev 71, table 46: 8 bits, even parity, one stop bit.
    Rom,
    /// Cleanflight: 8 bits, no parity.
    Msp,
}

/// Checks the answer of `stty -a`.
fn applied(settings: &str, mode: Mode) -> bool {
    let words: Vec<&str> = settings
        .split(|c: char| c.is_whitespace() || c == ';')
        .collect();
    let parity = match mode {
        Mode::Rom => ["parenb", "-parodd"].iter().all(|w| words.contains(w)),
        Mode::Msp => words.contains(&"-parenb"),
    };
    parity
        && ["115200", "cs8", "-cstopb"]
            .iter()
            .all(|w| words.contains(w))
}

pub struct SerialPort {
    port: File,
    seen: VecDeque<u8>,
}

impl SerialPort {
    pub fn open(path: &str, mode: Mode) -> Result<Self, Error> {
        let port = OpenOptions::new().read(true).write(true).open(path).map_err(|e| {
            Error::Stop(match e.kind() {
                ErrorKind::NotFound => format!("{path} was not found. Is the USB cable plugged in, and does it carry data?"),
                ErrorKind::PermissionDenied => format!("No permission to open {path}. See 'Permission' in the README."),
                _ => format!("Cannot open {path}: {e}"),
            })
        })?;
        // Before `stty`, which would change the port under the other program.
        if port.try_lock().is_err() {
            return stop(format!(
                "Another program of this project uses {path}. Close it, then start again."
            ));
        }
        Self::from_file(port, path, mode)
    }

    pub fn from_file(port: File, path: &str, mode: Mode) -> Result<Self, Error> {
        let flag = if cfg!(target_os = "macos") {
            "-f"
        } else {
            "-F"
        };
        let parity: &[&str] = match mode {
            Mode::Rom => &["parenb", "-parodd", "inpck"],
            Mode::Msp => &["-parenb", "-inpck"],
        };
        let out = Command::new("stty")
            .args([
                flag, path, "115200", "raw", "-echo", "cs8", "-cstopb", "-crtscts", "clocal",
                "cread",
            ])
            .args(["-hupcl", "min", "0", "time", "1"])
            .args(parity)
            .output();
        match out {
            Ok(out) if out.status.success() => {
                // Some versions of stty accept a setting that the port refuses: read it back.
                let now = Command::new("stty").args([flag, path, "-a"]).output();
                let now = now.map_or(String::new(), |o| String::from_utf8_lossy(&o.stdout).into());
                if !applied(&now, mode) {
                    return stop(format!(
                        "Cannot set up {path}: the port refused the speed or the parity."
                    ));
                }
                Ok(Self {
                    port,
                    seen: VecDeque::new(),
                })
            }
            Ok(out) => stop(format!(
                "Cannot set up {path}: {}",
                String::from_utf8_lossy(&out.stderr).trim()
            )),
            Err(e) => stop(format!("Cannot run stty: {e}")),
        }
    }
}

impl Link for SerialPort {
    fn send(&mut self, frame: &Frame) -> Result<(), Error> {
        self.port
            .write_all(frame.bytes())
            .and_then(|()| self.port.flush())
            .map_err(|_| Error::Unplugged)
    }

    fn byte(&mut self, wait: Duration) -> Result<u8, Error> {
        let end = Instant::now() + wait;
        let mut instant = 0;
        loop {
            if let Some(byte) = self.seen.pop_front() {
                return Ok(byte);
            }
            let before = Instant::now();
            let mut chunk = [0; 512];
            match self.port.read(&mut chunk) {
                // A live port waits 0.1 s before it gives nothing. A removed one gives nothing at once.
                Ok(0) if before.elapsed() < Duration::from_millis(20) => {
                    instant += 1;
                    if instant >= 5 {
                        return Err(Error::Unplugged);
                    }
                }
                Ok(n) => self.seen.extend(&chunk[..n]),
                Err(e) if e.kind() == ErrorKind::Interrupted => {}
                Err(_) => return Err(Error::Unplugged),
            }
            if self.seen.is_empty() && Instant::now() >= end {
                return Err(Error::Silent);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_setting_refused_in_silence_is_seen() {
        let good = "speed 115200 baud; rows 0;\nparenb -parodd cs8 -hupcl -cstopb cread";
        assert!(applied(good, Mode::Rom));
        assert!(applied(&good.replace("parenb", "-parenb"), Mode::Msp));
        assert!(!applied(good, Mode::Msp));
        for (from, to) in [
            ("parenb", "-parenb"),
            ("-parodd", "parodd"),
            ("115200", "9600"),
            ("cs8", "cs7"),
            ("-cstopb", "cstopb"),
        ] {
            assert!(!applied(&good.replacen(from, to, 1), Mode::Rom), "{to}");
        }
        assert!(!applied("", Mode::Rom) && !applied("", Mode::Msp));
    }
}
