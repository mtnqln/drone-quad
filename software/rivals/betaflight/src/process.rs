//! RAII process launcher for the external Betaflight SITL executable.

use std::fs;
use std::io;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

use crate::cli::CliClient;
use crate::protocol::PORT_CLI_TCP;

static NEXT_DIR_ID: AtomicU64 = AtomicU64::new(1);

/// Default path to the compiled SITL binary relative to the repository root.
///
/// Prefers the unchanged `gyropid_sync` build (`EXTRA_FLAGS=-DENABLE_SIMULATOR_GYROPID_SYNC=1`)
/// verified in Step 2, falling back to `obj/main/betaflight_SITL.elf`.
pub fn default_sitl_binary() -> PathBuf {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let ext = manifest_dir
        .join("..")
        .join("..")
        .join("..")
        .join("build")
        .join("external");
    let sync_bin = ext.join("betaflight_SITL_gyropid_sync.elf");
    if sync_bin.is_file() {
        sync_bin
    } else {
        ext.join("betaflight")
            .join("obj")
            .join("main")
            .join("betaflight_SITL.elf")
    }
}

/// Resolve the SITL binary path from `BETAFLIGHT_SITL_BIN` or the default location.
pub fn sitl_binary_path() -> Option<PathBuf> {
    let path = match std::env::var_os("BETAFLIGHT_SITL_BIN") {
        Some(v) => PathBuf::from(v),
        None => default_sitl_binary(),
    };
    path.is_file().then_some(path)
}

/// Configuration for launching one external SITL instance.
#[derive(Clone, Debug)]
pub struct SitlConfig {
    pub binary: PathBuf,
    pub work_dir: PathBuf,
    pub remove_work_dir_on_drop: bool,
    pub config_file: Option<PathBuf>,
}

impl SitlConfig {
    /// Create a config with a fresh isolated working directory under `build/external/runs/`.
    pub fn isolated(binary: PathBuf, label: &str) -> io::Result<Self> {
        let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let base = manifest_dir
            .join("..")
            .join("..")
            .join("..")
            .join("build")
            .join("external")
            .join("runs");
        let id = NEXT_DIR_ID.fetch_add(1, Ordering::Relaxed);
        let pid = std::process::id();
        let work_dir = base.join(format!("{label}-{pid}-{id}"));
        fs::create_dir_all(&work_dir)?;
        Ok(Self {
            binary,
            work_dir,
            remove_work_dir_on_drop: true,
            config_file: None,
        })
    }
}

/// Handle to a running Betaflight SITL child process. Terminates only its own PID on drop.
pub struct SitlProcess {
    child: Option<Child>,
    work_dir: PathBuf,
    remove_work_dir_on_drop: bool,
}

impl SitlProcess {
    /// Apply a CLI configuration file using SITL's `--config <file>` flag (writes `eeprom.bin` and exits).
    pub fn apply_cli_config(binary: &Path, work_dir: &Path, cli_lines: &str) -> io::Result<()> {
        fs::create_dir_all(work_dir)?;
        let cfg_path = work_dir.join("init.cli");
        fs::write(&cfg_path, cli_lines)?;

        let status = Command::new(binary)
            .current_dir(work_dir)
            .arg("--ip")
            .arg("127.0.0.1")
            .arg("--config")
            .arg(&cfg_path)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status()?;
        if !status.success() {
            return Err(io::Error::other(format!(
                "SITL --config exited with {status}"
            )));
        }
        Ok(())
    }

    /// Spawn the external SITL process bound to loopback simulator IP `127.0.0.1`.
    pub fn spawn(cfg: SitlConfig) -> io::Result<Self> {
        fs::create_dir_all(&cfg.work_dir)?;
        let mut cmd = Command::new(&cfg.binary);
        cmd.current_dir(&cfg.work_dir)
            .arg("--ip")
            .arg("127.0.0.1")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null());
        if let Some(ref c) = cfg.config_file {
            cmd.arg("--config").arg(c);
        }
        let child = cmd.spawn()?;
        Ok(Self {
            child: Some(child),
            work_dir: cfg.work_dir,
            remove_work_dir_on_drop: cfg.remove_work_dir_on_drop,
        })
    }

    /// Wait until the SITL UART1 TCP CLI port responds on `127.0.0.1`.
    pub fn wait_ready(&self, timeout: Duration) -> io::Result<()> {
        let deadline = Instant::now() + timeout;
        loop {
            match std::net::TcpStream::connect_timeout(
                &std::net::SocketAddr::from(([127, 0, 0, 1], PORT_CLI_TCP)),
                Duration::from_millis(100),
            ) {
                Ok(_stream) => return Ok(()),
                Err(_) if Instant::now() < deadline => {
                    std::thread::sleep(Duration::from_millis(25));
                }
                Err(e) => {
                    return Err(io::Error::new(
                        io::ErrorKind::TimedOut,
                        format!("SITL CLI port {PORT_CLI_TCP} did not become ready: {e}"),
                    ));
                }
            }
        }
    }

    /// Open a CLI TCP client to `127.0.0.1:PORT_CLI_TCP`, retrying briefly after a prior close.
    pub fn connect_cli(&self, timeout: Duration) -> io::Result<CliClient> {
        let deadline = Instant::now() + timeout;
        loop {
            match CliClient::connect(PORT_CLI_TCP, Duration::from_millis(500)) {
                Ok(c) => return Ok(c),
                Err(_) if Instant::now() < deadline => {
                    std::thread::sleep(Duration::from_millis(50));
                }
                Err(e) => return Err(e),
            }
        }
    }

    /// Child process identifier.
    pub fn pid(&self) -> Option<u32> {
        self.child.as_ref().map(Child::id)
    }

    /// Isolated working directory holding this instance's `eeprom.bin`.
    pub fn work_dir(&self) -> &Path {
        &self.work_dir
    }

    /// Terminate this child process and reap it.
    pub fn stop(&mut self) {
        if let Some(mut child) = self.child.take() {
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

impl Drop for SitlProcess {
    fn drop(&mut self) {
        self.stop();
        if self.remove_work_dir_on_drop {
            let _ = fs::remove_dir_all(&self.work_dir);
        }
    }
}
