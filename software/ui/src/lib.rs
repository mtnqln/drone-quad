#![forbid(unsafe_code)]
//! Read-only local web dashboard for the flight controller.
//!
//! One data source produces one [`state::State`] per [`state::Source::next`] call.
//! No command can ever be sent to a board from this crate.

pub mod demo;
pub mod guide;
pub mod server;
pub mod settings;
pub mod state;
