//! Hardware independent part of the CANable 2.5 firmware.
//!
//! Everything in this crate is pure logic without any register access, so it can be tested on the
//! development machine:
//!
//! ```text
//! cd firmware-rs/core && cargo test --target x86_64-unknown-linux-gnu
//! ```
#![cfg_attr(not(test), no_std)]

pub mod bitrate;
pub mod bridge;
pub mod busload;
pub mod dlc;
pub mod error;
pub mod fifo;
pub mod frame;
pub mod gs;
pub mod hex;
pub mod slcan;
pub mod spsc;
pub mod types;
