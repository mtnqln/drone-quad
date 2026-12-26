//! Loopback UDP bridge for Betaflight SITL (`127.0.0.1`).

use std::io;
use std::net::{SocketAddr, UdpSocket};
use std::time::Duration;

use crate::protocol::{
    FdmPacket, RcPacket, ServoPacket, PORT_PWM, PORT_RC, PORT_STATE, SERVO_PACKET_SIZE,
};

/// Configuration for the UDP loopback bridge.
#[derive(Clone, Copy, Debug)]
pub struct BridgeConfig {
    pub state_port: u16,
    pub rc_port: u16,
    pub pwm_port: u16,
    pub recv_timeout: Duration,
}

impl Default for BridgeConfig {
    fn default() -> Self {
        Self {
            state_port: PORT_STATE,
            rc_port: PORT_RC,
            pwm_port: PORT_PWM,
            recv_timeout: Duration::from_millis(500),
        }
    }
}

/// Summary counters recorded during a bridge session.
#[derive(Clone, Copy, Debug, Default)]
pub struct StepStats {
    pub fdm_sent: u64,
    pub rc_sent: u64,
    pub servo_received: u64,
    pub servo_timeouts: u64,
    pub extra_drained: u64,
}

/// UDP socket pair bound exclusively to `127.0.0.1`.
pub struct SitlBridge {
    pwm_rx: UdpSocket,
    tx: UdpSocket,
    state_addr: SocketAddr,
    rc_addr: SocketAddr,
    recv_timeout: Duration,
    pub stats: StepStats,
}

impl SitlBridge {
    /// Bind the outbound PWM receiver on `127.0.0.1:<pwm_port>` and open a sender on `127.0.0.1:0`.
    pub fn bind(cfg: BridgeConfig) -> io::Result<Self> {
        let pwm_addr = SocketAddr::from(([127, 0, 0, 1], cfg.pwm_port));
        let pwm_rx = UdpSocket::bind(pwm_addr)?;
        pwm_rx.set_read_timeout(Some(cfg.recv_timeout))?;

        let tx = UdpSocket::bind(SocketAddr::from(([127, 0, 0, 1], 0)))?;
        let state_addr = SocketAddr::from(([127, 0, 0, 1], cfg.state_port));
        let rc_addr = SocketAddr::from(([127, 0, 0, 1], cfg.rc_port));

        Ok(Self {
            pwm_rx,
            tx,
            state_addr,
            rc_addr,
            recv_timeout: cfg.recv_timeout,
            stats: StepStats::default(),
        })
    }

    /// Discard any queued motor packets already sitting in the OS socket buffer.
    pub fn drain(&mut self) -> io::Result<u64> {
        self.pwm_rx.set_nonblocking(true)?;
        let mut buf = [0u8; 256];
        let mut count = 0u64;
        loop {
            match self.pwm_rx.recv(&mut buf) {
                Ok(_) => count += 1,
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(e) => {
                    let _ = self.pwm_rx.set_nonblocking(false);
                    let _ = self.pwm_rx.set_read_timeout(Some(self.recv_timeout));
                    return Err(e);
                }
            }
        }
        self.pwm_rx.set_nonblocking(false)?;
        self.pwm_rx.set_read_timeout(Some(self.recv_timeout))?;
        self.stats.extra_drained += count;
        Ok(count)
    }

    /// Send an RC packet to SITL port 9004.
    pub fn send_rc(&mut self, rc: &RcPacket) -> io::Result<()> {
        self.tx.send_to(&rc.to_bytes(), self.rc_addr)?;
        self.stats.rc_sent += 1;
        Ok(())
    }

    /// Send an FDM sensor packet to SITL port 9003.
    pub fn send_fdm(&mut self, fdm: &FdmPacket) -> io::Result<()> {
        self.tx.send_to(&fdm.to_bytes(), self.state_addr)?;
        self.stats.fdm_sent += 1;
        Ok(())
    }

    /// Wait for the next 16-byte motor speed packet on port 9002.
    pub fn recv_servo(&mut self) -> io::Result<Option<ServoPacket>> {
        let mut buf = [0u8; 64];
        match self.pwm_rx.recv(&mut buf) {
            Ok(SERVO_PACKET_SIZE) => {
                self.stats.servo_received += 1;
                Ok(ServoPacket::from_bytes(&buf[..SERVO_PACKET_SIZE]))
            }
            Ok(other) => Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("unexpected servo packet length: {other}"),
            )),
            Err(e)
                if e.kind() == io::ErrorKind::WouldBlock || e.kind() == io::ErrorKind::TimedOut =>
            {
                self.stats.servo_timeouts += 1;
                Ok(None)
            }
            Err(e) => Err(e),
        }
    }

    /// Send one FDM packet and wait for the corresponding motor output packet.
    pub fn step(&mut self, fdm: &FdmPacket) -> io::Result<Option<ServoPacket>> {
        self.send_fdm(fdm)?;
        self.recv_servo()
    }
}
