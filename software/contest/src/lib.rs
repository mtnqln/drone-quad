#![cfg_attr(not(feature = "std"), no_std)]
#![forbid(unsafe_code)]
//! Pre-registered flight controller contest crate.
//!
//! Runs `no_std`, zero-allocation, `f32` control laws inside an identical `Shell<F, C>`
//! mirroring `controle::Vol<F>`.

pub mod classic;
pub mod indi;
pub mod lab;
pub mod math;
pub mod present;
pub mod shell;

#[cfg(feature = "std")]
pub mod fleets;
#[cfg(feature = "std")]
pub mod hard;
#[cfg(feature = "std")]
pub mod judge;
#[cfg(feature = "std")]
pub mod safety_gate;
#[cfg(feature = "std")]
pub mod sim;
#[cfg(feature = "std")]
pub mod stats;
#[cfg(feature = "std")]
pub mod tune;
