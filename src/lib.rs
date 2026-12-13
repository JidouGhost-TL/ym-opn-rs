//! # ym-opn
//!
//! Pure Rust, zero-dependency, `no_std`-compatible clean-room model of the
//! **Yamaha YM2203 (OPN / PC-9801-26K)** and **Yamaha YM2608 (OPNA / PC-9801-86)**
//! sound chips sharing one core FM + SSG + Timer + ADPCM engine.
//!
//! ## Subsystems
//!
//! - [`ssg`]: Embedded 3-channel SSG (AY-3-8910 / YM2149 compatible, registers `0x00`–`0x0F`).
//! - [`fm`]: Shared 4-operator FM synthesis core (3-ch YM2203 / 6-ch YM2608, 8 algorithms,
//!   feedback, ADSR + SSG-EG, Channel 3 Special/CSM mode, YM2608 LFO and stereo panning).
//! - [`timers`]: Timer A (10-bit), Timer B (8-bit), mode/control (`0x27`), and status/IRQ state.
//! - [`adpcm`]: YM2608 6-channel ADPCM-A rhythm engine (with caller-supplied sample slices;
//!   zero copyrighted rhythm ROM bytes) and 1-channel ADPCM-B Delta-T engine (with caller-supplied
//!   RAM buffer).
//! - [`ym2203`] & [`ym2608`]: Register-latched bus interfaces (`write_address`, `write_data`,
//!   `read_status`, `read_data`, plus YM2608 Bank 1 `*_hi` ports) and stereo audio rendering.
//!
//! ## Quickstart
//!
//! ```rust
//! use ym_opn::Ym2608;
//!
//! let mut chip = Ym2608::with_sample_rate(44_100);
//! // Probe OPNA ID register (0xFF => 0x01)
//! chip.write_address(0xFF);
//! assert_eq!(chip.read_data(), 0x01);
//!
//! // Play an SSG tone on channel A
//! chip.write_address(0x00); chip.write_data(0x1C); // Period = 284 (~439 Hz)
//! chip.write_address(0x01); chip.write_data(0x01);
//! chip.write_address(0x07); chip.write_data(0x3E); // Enable tone A
//! chip.write_address(0x08); chip.write_data(0x0F); // Volume 15
//!
//! let mut pcm = [0i16; 128];
//! chip.render_stereo(&mut pcm);
//! assert!(pcm.iter().any(|&s| s != 0));
//! ```

#![cfg_attr(not(feature = "std"), no_std)]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(feature = "alloc")]
extern crate alloc;

pub mod adpcm;
pub mod fm;
pub mod ssg;
mod tables;
pub mod timers;
pub mod ym2203;
pub mod ym2608;

pub use adpcm::{AdpcmA, AdpcmARom, AdpcmB, RhythmSample, ADPCM_A_CHANNELS};
pub use fm::{EgState, FmChannel, FmCore, FmOperator, MAX_FM_CHANNELS};
pub use ssg::{Ssg, SSG_REG_COUNT};
pub use timers::{Ch3Mode, TimerEvents, Timers};
pub use ym2203::{Ym2203, NATIVE_SAMPLE_RATE_HZ, YM2203_CLOCK_HZ};
pub use ym2608::{Ym2608, YM2608_CLOCK_HZ, YM2608_ID_BYTE};
