#![cfg_attr(not(feature = "std"), no_std)]
#![forbid(unsafe_code)]
//! Tiny integer-only rate predictor experiment for Crossfire STM32F103 (issue 212).
//!
//! Only `model` is compiled for `no_std` / `thumbv7m-none-eabi`.
//! It uses integer arithmetic only and fixed weights (no learning in flight).

pub mod model;

#[cfg(feature = "std")]
pub mod controller;
#[cfg(feature = "std")]
pub mod data;
#[cfg(feature = "std")]
pub mod drones;
#[cfg(feature = "std")]
pub mod eval;
#[cfg(feature = "std")]
pub mod train;
