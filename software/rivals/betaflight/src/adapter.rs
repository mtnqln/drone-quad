//! Closed-loop `simu::controleur::Controleur` adapter for external Betaflight SITL.

use std::io;
use std::path::Path;
use std::time::Duration;

use simu::{
    controleur::{Consigne, Controleur, Mesures, Mode, Sortie},
    modele::Etat,
};

use crate::{
    bridge::{BridgeConfig, SitlBridge},
    process::{SitlConfig, SitlProcess},
    protocol::{flu_to_sitl_frd, FdmPacket, RcPacket},
};

/// Default simulation rate supported cleanly by unmodified Betaflight SITL (proven in Step 2).
pub const DEFAULT_HZ: u32 = 1000;
/// Angle tilt limit matching our kernel's `0.65 rad = 37.24 deg`.
pub const ANGLE_LIMIT_DEG: f64 = 37.0;
/// Linear ACTUAL roll/pitch max rate (`230 deg/s = 4.01 rad/s`, matching our `4.0 rad/s`).
pub const ROLL_RATE_LIMIT_DEG_S: u16 = 230;
/// Pitch max rate (`230 deg/s = 4.01 rad/s`).
pub const PITCH_RATE_LIMIT_DEG_S: u16 = 230;
/// Yaw stick max rate (`260 deg/s = 4.54 rad/s`, matching our `4.5 rad/s`).
pub const YAW_RATE_LIMIT_DEG_S: f64 = 260.0;

/// Base Betaflight CLI configuration enforcing fair sensor/limit parity with our kernel.
///
/// - AUX1 (`1700..2100`) = ARM, AUX2 (`1700..2100`) = ANGLE mode.
/// - `mag_hardware = NONE`, `baro_hardware = NONE`, `feature -GPS` so only gyro + accel are used.
/// - `use_unsynced_pwm = ON` (proven required in Step 2; `OFF` stalls SITL at ~52 ms/pkt).
/// - `angle_limit = 37`, linear ACTUAL rates (`23/23/0` = `230 deg/s` R/P, `26/26/0` = `260 deg/s` Y),
///   and `*_rate_limit = 1998` so Betaflight does not rescale the Angle-mode stick throw.
/// - `feature AIRMODE` stays ON (Betaflight default; documented explicitly).
pub fn base_cli_config(extra_cli: &str) -> String {
    let mut cfg = format!(
        "aux 0 0 0 1700 2100 0 0\n\
         aux 1 1 1 1700 2100 0 0\n\
         set small_angle = 180\n\
         set use_unsynced_pwm = ON\n\
         set mag_hardware = NONE\n\
         set baro_hardware = NONE\n\
         feature -GPS\n\
         set angle_limit = {}\n\
         set rates_type = ACTUAL\n\
         set roll_expo = 0\n\
         set roll_rc_rate = 23\n\
         set roll_srate = 23\n\
         set roll_rate_limit = 1998\n\
         set pitch_expo = 0\n\
         set pitch_rc_rate = 23\n\
         set pitch_srate = 23\n\
         set pitch_rate_limit = 1998\n\
         set yaw_expo = 0\n\
         set yaw_rc_rate = 26\n\
         set yaw_srate = 26\n\
         set yaw_rate_limit = 1998\n",
        ANGLE_LIMIT_DEG as u16,
    );
    if !extra_cli.trim().is_empty() {
        cfg.push_str(extra_cli.trim());
        cfg.push('\n');
    }
    cfg.push_str("save\n");
    cfg
}

/// Configuration for the closed-loop adapter.
#[derive(Clone, Copy, Debug)]
pub struct AdapterConfig {
    pub hz: u32,
    /// Simulated bootgrace duration sent while disarmed before the first flight.
    pub boot_wait_ms: u64,
    /// Simulated rest duration sent while disarmed when reusing a warm SITL process.
    pub reset_wait_ms: u64,
    /// Optional wall-clock sleep injected per step (for load-invariance tests).
    pub sleep_per_step: Duration,
    /// Maximum consecutive UDP receive timeouts before declaring `Mode::Arret`.
    pub max_consecutive_timeouts: u32,
}

impl Default for AdapterConfig {
    fn default() -> Self {
        Self {
            hz: DEFAULT_HZ,
            boot_wait_ms: 4700,
            reset_wait_ms: 400,
            sleep_per_step: Duration::ZERO,
            max_consecutive_timeouts: 5,
        }
    }
}

/// Diagnostic counters collected during one flight.
#[derive(Clone, Copy, Debug, Default)]
pub struct AdapterDiagnostics {
    pub steps: u64,
    pub timeouts: u64,
    pub non_finite_imu: u64,
    pub non_finite_motors: u64,
    pub aborted: bool,
}

/// Running Betaflight SITL process + bound loopback UDP bridge.
pub struct SitlSession {
    proc: SitlProcess,
    bridge: SitlBridge,
    sim_time_s: f64,
    cfg: AdapterConfig,
    booted: bool,
}

impl SitlSession {
    /// Spawn a fresh SITL instance configured with `base_cli_config(extra_cli)` and warm it up.
    pub fn start(
        binary: &Path,
        label: &str,
        extra_cli: &str,
        cfg: AdapterConfig,
    ) -> io::Result<Self> {
        let sitl_cfg = SitlConfig::isolated(binary.to_path_buf(), label)?;
        let cli = base_cli_config(extra_cli);
        SitlProcess::apply_cli_config(binary, &sitl_cfg.work_dir, &cli)?;
        let bridge = SitlBridge::bind(BridgeConfig {
            recv_timeout: Duration::from_millis(500),
            ..BridgeConfig::default()
        })?;
        let proc = SitlProcess::spawn(sitl_cfg)?;
        proc.wait_ready(Duration::from_secs(10))?;

        let mut session = Self {
            proc,
            bridge,
            sim_time_s: 0.0,
            cfg,
            booted: false,
        };
        session.warm_rest(cfg.boot_wait_ms, false)?;
        session.booted = true;
        Ok(session)
    }

    /// Disarm and feed level rest frames so a booted SITL instance can be reused.
    pub fn reset_for_next_flight(&mut self) -> io::Result<()> {
        self.warm_rest(self.cfg.reset_wait_ms, false)
    }

    /// Prepare the session for a flight: optionally reset after a prior flight, then pre-arm at idle.
    pub fn prepare_flight(&mut self, first_flight: bool) -> io::Result<()> {
        if !first_flight {
            self.reset_for_next_flight()?;
        }
        self.warm_rest(200, true)
    }

    /// Advance the SITL clock while disarmed or armed-idle with level zero-gyro 1 g sensor data.
    pub fn warm_rest(&mut self, duration_ms: u64, armed: bool) -> io::Result<()> {
        let dt = 1.0 / f64::from(self.cfg.hz);
        let steps = ((duration_ms as f64 * 1e-3) * f64::from(self.cfg.hz)).round() as u64;
        let rc_every = (self.cfg.hz as u64 / 50).max(1);
        let mut rc = RcPacket::default();
        rc.channels[2] = 1000;
        rc.channels[4] = if armed { 1800 } else { 1000 };
        rc.channels[5] = 1800;

        let fdm_base = FdmPacket {
            imu_angular_velocity_rpy: flu_to_sitl_frd([0.0; 3]),
            imu_linear_acceleration_xyz: flu_to_sitl_frd([0.0, 0.0, 9.80665]),
            imu_orientation_quat: [1.0, 0.0, 0.0, 0.0],
            velocity_xyz: [0.0; 3],
            position_xyz: [0.0, 0.0, 2.0],
            pressure: 101_325.0,
            timestamp_s: 0.0,
        };
        for k in 0..steps {
            self.sim_time_s += dt;
            if k % rc_every == 0 {
                rc.timestamp_s = self.sim_time_s;
                self.bridge.send_rc(&rc)?;
            }
            let mut fdm = fdm_base;
            fdm.timestamp_s = self.sim_time_s;
            let _ = self.bridge.step(&fdm)?;
        }
        Ok(())
    }

    /// Open a temporary CLI connection to inspect status/settings.
    pub fn process(&self) -> &SitlProcess {
        &self.proc
    }

    /// Access bridge counters.
    pub fn bridge(&self) -> &SitlBridge {
        &self.bridge
    }

    /// Stop the underlying SITL child process.
    pub fn stop(&mut self) {
        self.proc.stop();
    }

    /// Borrow this session as a `Controleur` for one flight.
    pub fn controller(&mut self) -> BetaflightController<'_> {
        BetaflightController {
            session: self,
            last_state: None,
            last_gyro: [0.0; 3],
            last_accel: [0.0, 0.0, 9.80665],
            last_motors: [0.0; 4],
            last_rc_t_us: None,
            last_armed: false,
            flown: false,
            consecutive_timeouts: 0,
            aborted: false,
            diag: AdapterDiagnostics::default(),
        }
    }
}

/// Convert pilot `Consigne` to Betaflight RC packet channels (default `map AETR1234`).
///
/// Roll/pitch angle sticks map `[-ANGLE_LIMIT_DEG, +ANGLE_LIMIT_DEG]` to `[1000, 2000]`.
/// Yaw rate stick maps `+yaw` (CCW in FLU) toward `1000` (Betaflight right stick is CW).
pub fn consigne_to_rc(timestamp_s: f64, c: Consigne) -> RcPacket {
    let angle_lim = ANGLE_LIMIT_DEG.to_radians();
    let yaw_lim = YAW_RATE_LIMIT_DEG_S.to_radians();
    let to_us = |norm: f64| -> u16 { (1500.0 + norm.clamp(-1.0, 1.0) * 500.0).round() as u16 };
    let mut channels = [1500u16; 16];
    channels[0] = to_us(c.axes[0] / angle_lim);
    channels[1] = to_us(c.axes[1] / angle_lim);
    channels[2] = (1000.0 + c.gaz.clamp(0.0, 1.0) * 1000.0).round() as u16;
    channels[3] = to_us(-c.axes[2] / yaw_lim);
    channels[4] = if c.active { 1800 } else { 1000 };
    channels[5] = 1800; // AUX2 = ANGLE mode
    RcPacket {
        timestamp_s,
        channels,
    }
}

/// Per-flight `Controleur` adapter borrowing a running `SitlSession`.
pub struct BetaflightController<'a> {
    session: &'a mut SitlSession,
    last_state: Option<Etat>,
    last_gyro: [f64; 3],
    last_accel: [f64; 3],
    last_motors: [f64; 4],
    last_rc_t_us: Option<u64>,
    last_armed: bool,
    flown: bool,
    consecutive_timeouts: u32,
    aborted: bool,
    pub diag: AdapterDiagnostics,
}

impl BetaflightController<'_> {
    fn build_fdm(&mut self, m: &Mesures) -> FdmPacket {
        let gyro_flu = if m.gyro.iter().all(|v| v.is_finite()) {
            self.last_gyro = m.gyro;
            m.gyro
        } else {
            self.diag.non_finite_imu += 1;
            self.last_gyro
        };
        let accel_flu = if m.accel.iter().all(|v| v.is_finite()) {
            self.last_accel = m.accel;
            m.accel
        } else {
            self.diag.non_finite_imu += 1;
            self.last_accel
        };
        let (quat, vel, pos) = match self.last_state {
            Some(e) => (
                // Conjugate y/z to match Gazebo plugin Rx(pi) convention described in sitl_attitude.h.
                [e.q[0], e.q[1], -e.q[2], -e.q[3]],
                e.vitesse,
                [0.0, 0.0, e.position[2]],
            ),
            None => ([1.0, 0.0, 0.0, 0.0], [0.0; 3], [0.0, 0.0, 2.0]),
        };
        FdmPacket {
            timestamp_s: self.session.sim_time_s,
            imu_angular_velocity_rpy: flu_to_sitl_frd(gyro_flu),
            imu_linear_acceleration_xyz: flu_to_sitl_frd(accel_flu),
            imu_orientation_quat: quat,
            velocity_xyz: vel,
            position_xyz: pos,
            pressure: 101_325.0,
        }
    }
}

impl Controleur for BetaflightController<'_> {
    fn etat(&mut self, _t_us: u64, e: &Etat) {
        self.last_state = Some(*e);
    }

    fn pas(&mut self, m: &Mesures, radio: Option<Consigne>, _aide: Option<Consigne>) -> Sortie {
        let dt = 1.0 / f64::from(self.session.cfg.hz);
        self.session.sim_time_s += dt;
        self.diag.steps += 1;

        if self.aborted {
            return Sortie {
                moteurs: [0.0; 4],
                angles: [0.0; 3],
                mode: Mode::Arret,
                aide_suivie: false,
                regime_suivi: false,
            };
        }

        // Transmit RC at ~50 Hz (matching `essai.periode_us = 20_000`) and on arm transitions.
        // On radio loss (`radio.is_none()`), withhold RC frames so Betaflight observes RX loss.
        if let Some(r) = radio {
            if r.active && r.gaz > 0.05 {
                self.flown = true;
            }
            let due = self
                .last_rc_t_us
                .is_none_or(|prev| m.temps_us.saturating_sub(prev) >= 20_000);
            let edge = r.active != self.last_armed;
            if due || edge {
                let rc = consigne_to_rc(self.session.sim_time_s, r);
                if self.session.bridge.send_rc(&rc).is_err() {
                    self.aborted = true;
                    self.diag.aborted = true;
                }
                self.last_rc_t_us = Some(m.temps_us);
                self.last_armed = r.active;
            }
        }

        if !self.session.cfg.sleep_per_step.is_zero() {
            std::thread::sleep(self.session.cfg.sleep_per_step);
        }

        let fdm = self.build_fdm(m);
        match self.session.bridge.step(&fdm) {
            Ok(Some(servo)) => {
                self.consecutive_timeouts = 0;
                if servo.motor_speed.iter().all(|v| v.is_finite()) {
                    self.last_motors = servo.motor_speed.map(|v| f64::from(v).clamp(0.0, 1.0));
                } else {
                    self.diag.non_finite_motors += 1;
                    self.aborted = true;
                    self.diag.aborted = true;
                }
            }
            Ok(None) => {
                self.diag.timeouts += 1;
                self.consecutive_timeouts += 1;
                if self.consecutive_timeouts >= self.session.cfg.max_consecutive_timeouts {
                    self.aborted = true;
                    self.diag.aborted = true;
                }
            }
            Err(_) => {
                self.aborted = true;
                self.diag.aborted = true;
            }
        }

        let mode = if self.aborted {
            Mode::Arret
        } else if self.flown || self.last_armed {
            Mode::Pilote
        } else {
            Mode::Repos
        };

        Sortie {
            moteurs: if self.aborted {
                [0.0; 4]
            } else {
                self.last_motors
            },
            angles: self.last_state.map_or([0.0; 3], |e| e.angles()),
            mode,
            aide_suivie: false,
            regime_suivi: false,
        }
    }
}
