#![forbid(unsafe_code)]
//! Research prototypes for quadrotor flight control on small MCUs.
//! Standalone crate: does not modify `vol`, `fixed`, `simu`, `contest`, or boards.

pub mod adaptive;
pub mod anf;
pub mod bench;
pub mod fixed_math;
pub mod ftc;
pub mod lostprop;
pub mod stats;
