//! Clean-room black-box bridge between our simulator and an external Betaflight SITL process.
//!
//! No GPL code is included or translated here. The external SITL executable is
//! launched as a separate process and accessed exclusively over loopback (`127.0.0.1`)
//! using its documented UDP and TCP interfaces.

pub mod adapter;
pub mod bridge;
pub mod cli;
pub mod process;
pub mod protocol;
pub mod runner;
pub mod tune;

pub use adapter::{
    base_cli_config, AdapterConfig, AdapterDiagnostics, BetaflightController, SitlSession,
    ANGLE_LIMIT_DEG, DEFAULT_HZ, PITCH_RATE_LIMIT_DEG_S, ROLL_RATE_LIMIT_DEG_S,
    YAW_RATE_LIMIT_DEG_S,
};
pub use bridge::{BridgeConfig, SitlBridge, StepStats};
pub use cli::CliClient;
pub use process::{default_sitl_binary, sitl_binary_path, SitlConfig, SitlProcess};
pub use protocol::{
    flu_to_sitl_frd, FdmPacket, RcPacket, ServoPacket, ServoRawPacket, FDM_PACKET_SIZE,
    PORT_CLI_TCP, PORT_PWM, PORT_PWM_RAW, PORT_RC, PORT_STATE, PWM_CHANNEL_COUNT, RC_CHANNEL_COUNT,
    RC_PACKET_SIZE, SERVO_PACKET_SIZE, SERVO_RAW_PACKET_SIZE,
};
pub use runner::{
    present_tuned_gains, run_controller_flight, run_controller_flight_diag, run_kernel_flight,
    run_kernel_flight_diag, set_sim_diag, DelayWrapper, FlightDiag, KernelKind, KnockDetail,
    NoRpmWrapper,
};
