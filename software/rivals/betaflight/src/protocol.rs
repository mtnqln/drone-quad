//! Clean-room encoding and decoding of the Betaflight SITL UDP packets.
//!
//! Packet layouts, byte sizes, units, and port numbers are taken strictly from
//! the SITL platform interface of Betaflight release `2026.12.2`
//! (commit `f2dcc029b93038e3bb7db1f6add578cea8463cbb`):
//! - `src/platform/SIMULATOR/target/SITL/target.h` (struct definitions and units)
//! - `src/platform/SIMULATOR/sitl.c` (ports, scaling, and bridge behavior)
//! - `src/platform/SIMULATOR/sitl_gyro.h` (FRD-to-NWU sensor axis mapping)
//! - `src/platform/SIMULATOR/sitl_attitude.h` (Gazebo attitude quaternion mapping)
//!
//! All multi-byte fields use native x86_64 little-endian encoding.

/// SITL outbound UDP port carrying raw PWM motor/servo values (`servo_packet_raw`).
pub const PORT_PWM_RAW: u16 = 9001;
/// SITL outbound UDP port carrying normalized motor speeds (`servo_packet`).
pub const PORT_PWM: u16 = 9002;
/// SITL inbound UDP port receiving simulated sensor/state packets (`fdm_packet`).
pub const PORT_STATE: u16 = 9003;
/// SITL inbound UDP port receiving RC channel packets (`rc_packet`).
pub const PORT_RC: u16 = 9004;
/// SITL UART1 TCP port used for MSP and CLI.
pub const PORT_CLI_TCP: u16 = 5761;

/// Number of RC channels carried in an RC UDP packet.
pub const RC_CHANNEL_COUNT: usize = 16;
/// Number of PWM channels carried in a raw motor output packet.
pub const PWM_CHANNEL_COUNT: usize = 16;

/// Serialized size in bytes of the inbound state/sensor packet (`fdm_packet`).
pub const FDM_PACKET_SIZE: usize = 144;
/// Serialized size in bytes of the inbound RC packet (`rc_packet`).
pub const RC_PACKET_SIZE: usize = 40;
/// Serialized size in bytes of the outbound normalized motor packet (`servo_packet`).
pub const SERVO_PACKET_SIZE: usize = 16;
/// Serialized size in bytes of the outbound raw PWM motor packet (`servo_packet_raw`).
pub const SERVO_RAW_PACKET_SIZE: usize = 68;

/// Simulated flight dynamics and IMU state sent to SITL on UDP port 9003.
///
/// With the default `TARGET=SITL` build (Gazebo bridge enabled):
/// - `imu_angular_velocity_rpy`: rad/s in FRD sensor frame (X fwd, Y right, Z down).
/// - `imu_linear_acceleration_xyz`: m/s^2 specific force in FRD sensor frame;
///   at rest level, Z is about `-9.81` m/s^2.
/// - `imu_orientation_quat`: `(w, x, y, z)` in the Gazebo plugin convention
///   (FLU-to-ENU conjugated by `Rx(pi)`).
/// - `velocity_xyz`: m/s in ENU world frame `(Ve, Vn, Vup)`.
/// - `position_xyz`: `(longitude, latitude, altitude_m)` when virtual GPS is active;
///   altitude in meters derives barometric pressure.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FdmPacket {
    pub timestamp_s: f64,
    pub imu_angular_velocity_rpy: [f64; 3],
    pub imu_linear_acceleration_xyz: [f64; 3],
    pub imu_orientation_quat: [f64; 4],
    pub velocity_xyz: [f64; 3],
    pub position_xyz: [f64; 3],
    pub pressure: f64,
}

impl Default for FdmPacket {
    fn default() -> Self {
        Self {
            timestamp_s: 0.0,
            imu_angular_velocity_rpy: [0.0; 3],
            imu_linear_acceleration_xyz: [0.0, 0.0, -9.80665],
            imu_orientation_quat: [1.0, 0.0, 0.0, 0.0],
            velocity_xyz: [0.0; 3],
            position_xyz: [0.0; 3],
            pressure: 101_325.0,
        }
    }
}

impl FdmPacket {
    /// Encode into the 144-byte little-endian UDP payload.
    pub fn to_bytes(&self) -> [u8; FDM_PACKET_SIZE] {
        let mut buf = [0u8; FDM_PACKET_SIZE];
        let mut off = 0;
        let mut put = |v: f64| {
            buf[off..off + 8].copy_from_slice(&v.to_le_bytes());
            off += 8;
        };
        put(self.timestamp_s);
        for v in self.imu_angular_velocity_rpy {
            put(v);
        }
        for v in self.imu_linear_acceleration_xyz {
            put(v);
        }
        for v in self.imu_orientation_quat {
            put(v);
        }
        for v in self.velocity_xyz {
            put(v);
        }
        for v in self.position_xyz {
            put(v);
        }
        put(self.pressure);
        debug_assert_eq!(off, FDM_PACKET_SIZE);
        buf
    }

    /// Decode from a 144-byte little-endian UDP payload.
    pub fn from_bytes(buf: &[u8]) -> Option<Self> {
        if buf.len() != FDM_PACKET_SIZE {
            return None;
        }
        let get = |idx: usize| -> f64 {
            let start = idx * 8;
            let bytes: [u8; 8] = buf[start..start + 8].try_into().expect("8-byte slice");
            f64::from_le_bytes(bytes)
        };
        Some(Self {
            timestamp_s: get(0),
            imu_angular_velocity_rpy: [get(1), get(2), get(3)],
            imu_linear_acceleration_xyz: [get(4), get(5), get(6)],
            imu_orientation_quat: [get(7), get(8), get(9), get(10)],
            velocity_xyz: [get(11), get(12), get(13)],
            position_xyz: [get(14), get(15), get(16)],
            pressure: get(17),
        })
    }
}

/// RC channel packet sent to SITL on UDP port 9004.
///
/// Channel values are standard microsecond PWM-equivalent readings (typically 1000..=2000).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RcPacket {
    pub timestamp_s: f64,
    pub channels: [u16; RC_CHANNEL_COUNT],
}

impl Default for RcPacket {
    fn default() -> Self {
        let mut channels = [1500u16; RC_CHANNEL_COUNT];
        channels[2] = 1000; // throttle low in default AETR order
        channels[4] = 1000; // AUX1 disarmed
        Self {
            timestamp_s: 0.0,
            channels,
        }
    }
}

impl RcPacket {
    /// Encode into the 40-byte little-endian UDP payload.
    pub fn to_bytes(&self) -> [u8; RC_PACKET_SIZE] {
        let mut buf = [0u8; RC_PACKET_SIZE];
        buf[0..8].copy_from_slice(&self.timestamp_s.to_le_bytes());
        for (i, ch) in self.channels.iter().enumerate() {
            let off = 8 + i * 2;
            buf[off..off + 2].copy_from_slice(&ch.to_le_bytes());
        }
        buf
    }

    /// Decode from a 40-byte little-endian UDP payload.
    pub fn from_bytes(buf: &[u8]) -> Option<Self> {
        if buf.len() != RC_PACKET_SIZE {
            return None;
        }
        let timestamp_s = f64::from_le_bytes(buf[0..8].try_into().ok()?);
        let mut channels = [0u16; RC_CHANNEL_COUNT];
        for (i, ch) in channels.iter_mut().enumerate() {
            let off = 8 + i * 2;
            *ch = u16::from_le_bytes(buf[off..off + 2].try_into().ok()?);
        }
        Some(Self {
            timestamp_s,
            channels,
        })
    }
}

/// Normalized motor speeds received from SITL on UDP port 9002.
///
/// Normal mode uses `[0.0, 1.0]`; 3D mode uses `[-1.0, 1.0]`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ServoPacket {
    pub motor_speed: [f32; 4],
}

impl ServoPacket {
    /// Encode into the 16-byte little-endian UDP payload.
    pub fn to_bytes(&self) -> [u8; SERVO_PACKET_SIZE] {
        let mut buf = [0u8; SERVO_PACKET_SIZE];
        for (i, m) in self.motor_speed.iter().enumerate() {
            let off = i * 4;
            buf[off..off + 4].copy_from_slice(&m.to_le_bytes());
        }
        buf
    }

    /// Decode from a 16-byte little-endian UDP payload.
    pub fn from_bytes(buf: &[u8]) -> Option<Self> {
        if buf.len() != SERVO_PACKET_SIZE {
            return None;
        }
        let mut motor_speed = [0.0f32; 4];
        for (i, m) in motor_speed.iter_mut().enumerate() {
            let off = i * 4;
            *m = f32::from_le_bytes(buf[off..off + 4].try_into().ok()?);
        }
        Some(Self { motor_speed })
    }
}

/// Raw PWM motor and servo outputs received from SITL on UDP port 9001.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ServoRawPacket {
    pub motor_count: u16,
    pub pwm_output_raw: [f32; PWM_CHANNEL_COUNT],
}

impl Default for ServoRawPacket {
    fn default() -> Self {
        Self {
            motor_count: 0,
            pwm_output_raw: [0.0; PWM_CHANNEL_COUNT],
        }
    }
}

impl ServoRawPacket {
    /// Encode into the 68-byte little-endian UDP payload (2 bytes padding after `motor_count`).
    pub fn to_bytes(&self) -> [u8; SERVO_RAW_PACKET_SIZE] {
        let mut buf = [0u8; SERVO_RAW_PACKET_SIZE];
        buf[0..2].copy_from_slice(&self.motor_count.to_le_bytes());
        // Bytes 2..4 are natural C struct alignment padding before the float array.
        for (i, v) in self.pwm_output_raw.iter().enumerate() {
            let off = 4 + i * 4;
            buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
        }
        buf
    }

    /// Decode from a 68-byte little-endian UDP payload.
    pub fn from_bytes(buf: &[u8]) -> Option<Self> {
        if buf.len() != SERVO_RAW_PACKET_SIZE {
            return None;
        }
        let motor_count = u16::from_le_bytes(buf[0..2].try_into().ok()?);
        let mut pwm_output_raw = [0.0f32; PWM_CHANNEL_COUNT];
        for (i, v) in pwm_output_raw.iter_mut().enumerate() {
            let off = 4 + i * 4;
            *v = f32::from_le_bytes(buf[off..off + 4].try_into().ok()?);
        }
        Some(Self {
            motor_count,
            pwm_output_raw,
        })
    }
}

/// Convert FLU body-frame angular rate or specific force to the FRD sensor frame expected by SITL.
///
/// With the default Gazebo bridge enabled, SITL negates Y and Z to return to NWU/FLU.
#[inline]
pub fn flu_to_sitl_frd(v: [f64; 3]) -> [f64; 3] {
    [v[0], -v[1], -v[2]]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fdm_packet_layout_and_roundtrip() {
        let pkt = FdmPacket {
            timestamp_s: 1.25,
            imu_angular_velocity_rpy: [0.1, -0.2, 0.3],
            imu_linear_acceleration_xyz: [0.4, -0.5, -9.81],
            imu_orientation_quat: [
                std::f64::consts::FRAC_1_SQRT_2,
                0.0,
                std::f64::consts::FRAC_1_SQRT_2,
                0.0,
            ],
            velocity_xyz: [1.0, 2.0, -3.0],
            position_xyz: [4.0, 5.0, 6.0],
            pressure: 100_000.0,
        };
        let bytes = pkt.to_bytes();
        assert_eq!(bytes.len(), 144);
        assert_eq!(f64::from_le_bytes(bytes[0..8].try_into().unwrap()), 1.25);
        assert_eq!(f64::from_le_bytes(bytes[8..16].try_into().unwrap()), 0.1);
        assert_eq!(f64::from_le_bytes(bytes[32..40].try_into().unwrap()), 0.4);
        assert_eq!(
            f64::from_le_bytes(bytes[56..64].try_into().unwrap()),
            std::f64::consts::FRAC_1_SQRT_2
        );
        assert_eq!(f64::from_le_bytes(bytes[88..96].try_into().unwrap()), 1.0);
        assert_eq!(f64::from_le_bytes(bytes[112..120].try_into().unwrap()), 4.0);
        assert_eq!(
            f64::from_le_bytes(bytes[136..144].try_into().unwrap()),
            100_000.0
        );
        assert_eq!(FdmPacket::from_bytes(&bytes), Some(pkt));
        assert_eq!(FdmPacket::from_bytes(&bytes[..143]), None);
    }

    #[test]
    fn rc_packet_layout_and_roundtrip() {
        let mut channels = [1500u16; RC_CHANNEL_COUNT];
        channels[0] = 1234;
        channels[3] = 1800;
        channels[15] = 2000;
        let pkt = RcPacket {
            timestamp_s: 2.5,
            channels,
        };
        let bytes = pkt.to_bytes();
        assert_eq!(bytes.len(), 40);
        assert_eq!(f64::from_le_bytes(bytes[0..8].try_into().unwrap()), 2.5);
        assert_eq!(u16::from_le_bytes(bytes[8..10].try_into().unwrap()), 1234);
        assert_eq!(u16::from_le_bytes(bytes[38..40].try_into().unwrap()), 2000);
        assert_eq!(RcPacket::from_bytes(&bytes), Some(pkt));
        assert_eq!(RcPacket::from_bytes(&bytes[..39]), None);
    }

    #[test]
    fn servo_packets_layout_and_roundtrip() {
        let servo = ServoPacket {
            motor_speed: [0.0, 0.25, 0.5, 1.0],
        };
        let bytes = servo.to_bytes();
        assert_eq!(bytes.len(), 16);
        assert_eq!(ServoPacket::from_bytes(&bytes), Some(servo));
        assert_eq!(ServoPacket::from_bytes(&bytes[..15]), None);

        let mut raw = ServoRawPacket {
            motor_count: 4,
            pwm_output_raw: [0.0; PWM_CHANNEL_COUNT],
        };
        raw.pwm_output_raw[0] = 1000.0;
        raw.pwm_output_raw[3] = 1750.0;
        raw.pwm_output_raw[15] = 1500.0;
        let rbytes = raw.to_bytes();
        assert_eq!(rbytes.len(), 68);
        assert_eq!(u16::from_le_bytes(rbytes[0..2].try_into().unwrap()), 4);
        assert_eq!(rbytes[2..4], [0, 0]);
        assert_eq!(f32::from_le_bytes(rbytes[4..8].try_into().unwrap()), 1000.0);
        assert_eq!(ServoRawPacket::from_bytes(&rbytes), Some(raw));
        assert_eq!(ServoRawPacket::from_bytes(&rbytes[..67]), None);
    }

    #[test]
    fn flu_to_frd_negates_y_and_z() {
        assert_eq!(flu_to_sitl_frd([1.0, 2.0, 3.0]), [1.0, -2.0, -3.0]);
        assert_eq!(flu_to_sitl_frd([0.0, 0.0, 9.81]), [0.0, 0.0, -9.81]);
    }
}
