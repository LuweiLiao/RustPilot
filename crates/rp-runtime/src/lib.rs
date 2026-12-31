#![no_std]
#![forbid(unsafe_code)]
#![allow(
    clippy::field_reassign_with_default,
    clippy::new_without_default,
    clippy::unnecessary_map_or,
    clippy::suspicious_assignment_formatting
)]

pub mod esc_4way;
pub mod flight_kernel;
pub mod gcs;
pub mod rc;
pub mod state;

pub use state::*;
