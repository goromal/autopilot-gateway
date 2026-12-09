//! Decision logic of the autopilot gateway (SPEC.md in goromal/designs,
//! `drone/autopilot-gateway/`).
//!
//! Everything here is pure: no I/O, no clock reads. Time arrives as the
//! `now_ns` of each recorded [`msrs_transport::Cycle`], so a copper log of the
//! cycles replays every decision bit for bit.

pub mod config;
pub mod geo;
pub mod guards;
pub mod machine;
pub mod mav;
pub mod route;
pub mod store;
pub mod types;

pub use config::GatewayConfig;
pub use machine::GatewayMachine;
pub use types::{Inbound, Outbound};
