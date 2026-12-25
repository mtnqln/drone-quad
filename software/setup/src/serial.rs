//! Real USB CDC-ACM serial link with zero external dependencies and no unsafe code.
//! Not verified on a physical board.
use crate::board::{is_allowed_command, Board, LinkError};
use std::{
    fs::{File, OpenOptions},
    io::{ErrorKind, Read, Write},
    path::Path,
    process::Command,
    thread,
    time::{Duration, Instant},
};

/// Upper bound on a single board reply (twice the 1024-byte console answer plus restart line).
const MAX_REPLY: usize = 2218;

pub struct SerialBoard {
    path: String,
    port: Option<File>,
}

impl SerialBoard {
    pub fn new(path: impl Into<String>) -> Self {
        Self {
            path: path.into(),
            port: None,
        }
    }

    fn configure_tty(&self) -> Result<(), LinkError> {
        #[cfg(target_os = "macos")]
        let flag = "-f";
        #[cfg(not(target_os = "macos"))]
        let flag = "-F";

        let status = Command::new("stty")
            .args([
                flag, &self.path, "raw", "-echo", "-icrnl", "-onlcr", "hupcl", "min", "0", "time",
                "2",
            ])
            .status()
            .map_err(|e| LinkError::Protocol(format!("failed to run stty: {e}")))?;

        if !status.success() {
            return Err(LinkError::Protocol(format!(
                "stty could not configure {} (exit {})",
                self.path, status
            )));
        }
        Ok(())
    }
}

impl Board for SerialBoard {
    fn label(&self) -> String {
        format!("Serial port {} (not verified on hardware)", self.path)
    }

    fn connect(&mut self) -> Result<(), LinkError> {
        self.port = None;
        if !Path::new(&self.path).exists() {
            return Err(LinkError::NotFound(format!(
                "port {} was not found",
                self.path
            )));
        }
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .open(&self.path)
            .map_err(|e| match e.kind() {
                ErrorKind::PermissionDenied => LinkError::NotFound(format!(
                    "permission denied opening {} (on Linux, add your user to dialout or uucp and log in again)",
                    self.path
                )),
                ErrorKind::NotFound => LinkError::NotFound(format!("port {} was not found", self.path)),
                _ => LinkError::Disconnected(format!("could not open {}: {e}", self.path)),
            })?;
        self.configure_tty()?;
        self.port = Some(file);
        Ok(())
    }

    fn send(&mut self, line: &str) -> Result<String, LinkError> {
        if !is_allowed_command(line) {
            return Err(LinkError::Protocol(format!(
                "refused disallowed or too-long command ({} bytes)",
                line.len()
            )));
        }
        let Some(port) = self.port.as_mut() else {
            return Err(LinkError::Disconnected("port is not open".to_string()));
        };

        let payload = format!("{line}\n");
        if let Err(e) = port
            .write_all(payload.as_bytes())
            .and_then(|()| port.flush())
        {
            self.port = None;
            return Err(LinkError::Disconnected(format!(
                "failed to write to {}: {e}",
                self.path
            )));
        }

        let is_save = line.trim() == "save";
        let total_limit = Duration::from_millis(if is_save { 5000 } else { 2500 });
        let quiet_done = Duration::from_millis(250);
        let start = Instant::now();
        let mut last_byte: Option<Instant> = None;
        let mut fast_eofs = 0u32;
        let mut buf = Vec::new();
        let mut chunk = [0u8; 256];

        while start.elapsed() < total_limit {
            let before = Instant::now();
            match port.read(&mut chunk) {
                Ok(0) => {
                    if let Some(t) = last_byte {
                        if buf.contains(&b'\n') && t.elapsed() >= quiet_done {
                            break;
                        }
                        if before.elapsed() < Duration::from_millis(20) {
                            // USB CDC port closed after sending a reply (for example board restart).
                            if buf.contains(&b'\n') {
                                break;
                            }
                            fast_eofs += 1;
                            if fast_eofs >= 5 {
                                self.port = None;
                                return Err(LinkError::Disconnected(format!(
                                    "port {} closed before answering",
                                    self.path
                                )));
                            }
                        }
                    } else if before.elapsed() < Duration::from_millis(20) {
                        fast_eofs += 1;
                        if fast_eofs >= 5 {
                            self.port = None;
                            return Err(LinkError::Disconnected(format!(
                                "port {} closed (cable removed or board armed)",
                                self.path
                            )));
                        }
                    }
                }
                Ok(n) => {
                    fast_eofs = 0;
                    buf.extend_from_slice(&chunk[..n]);
                    last_byte = Some(Instant::now());
                    if buf.len() > MAX_REPLY {
                        return Err(LinkError::Protocol("board answer was too long".to_string()));
                    }
                }
                Err(e)
                    if e.kind() == ErrorKind::Interrupted || e.kind() == ErrorKind::WouldBlock =>
                {
                    continue;
                }
                Err(e) => {
                    self.port = None;
                    return Err(LinkError::Disconnected(format!(
                        "lost connection on {}: {e}",
                        self.path
                    )));
                }
            }
        }

        if buf.is_empty() {
            return Err(LinkError::Timeout);
        }
        String::from_utf8(buf)
            .map_err(|_| LinkError::Protocol("board sent non-UTF-8 bytes".to_string()))
    }

    fn reconnect_after_restart(&mut self) -> Result<(), LinkError> {
        self.port = None;
        let deadline = Instant::now() + Duration::from_secs(5);
        while Instant::now() < deadline {
            thread::sleep(Duration::from_millis(250));
            if self.connect().is_ok() {
                return Ok(());
            }
        }
        Err(LinkError::Disconnected(format!(
            "board did not reappear on {} after restart",
            self.path
        )))
    }
}
