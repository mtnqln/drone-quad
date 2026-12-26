//! Minimal loopback TCP client for the Betaflight SITL CLI (`127.0.0.1:5761`).

use std::io::{self, Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::time::{Duration, Instant};

/// Loopback CLI session to an already-running SITL instance.
pub struct CliClient {
    stream: TcpStream,
}

impl CliClient {
    /// Connect to `127.0.0.1:<port>` and enter CLI mode by sending `#`.
    pub fn connect(port: u16, timeout: Duration) -> io::Result<Self> {
        let addr = SocketAddr::from(([127, 0, 0, 1], port));
        let stream = TcpStream::connect_timeout(&addr, timeout)?;
        stream.set_read_timeout(Some(Duration::from_millis(80)))?;
        stream.set_write_timeout(Some(timeout))?;
        let mut client = Self { stream };
        client.stream.write_all(b"#\n")?;
        client.stream.flush()?;
        let _ = client.drain_until_prompt(Duration::from_millis(600));
        Ok(client)
    }

    /// Send a single CLI command and collect the output until the `# ` prompt or timeout.
    pub fn command(&mut self, line: &str, timeout: Duration) -> io::Result<String> {
        self.stream.write_all(line.as_bytes())?;
        self.stream.write_all(b"\n")?;
        self.stream.flush()?;
        self.drain_until_prompt(timeout)
    }

    fn drain_until_prompt(&mut self, timeout: Duration) -> io::Result<String> {
        let deadline = Instant::now() + timeout;
        let mut out = Vec::new();
        let mut buf = [0u8; 4096];
        loop {
            match self.stream.read(&mut buf) {
                Ok(0) => break,
                Ok(n) => {
                    out.extend_from_slice(&buf[..n]);
                    if out.ends_with(b"\n# ") || out.ends_with(b"\r\n# ") || out == b"# " {
                        break;
                    }
                }
                Err(e)
                    if e.kind() == io::ErrorKind::WouldBlock
                        || e.kind() == io::ErrorKind::TimedOut =>
                {
                    if Instant::now() >= deadline {
                        break;
                    }
                }
                Err(e) => return Err(e),
            }
        }
        Ok(String::from_utf8_lossy(&out).into_owned())
    }
}
