//! # SBF - Septentrio Binary Format Parser
//!
//! Parse Septentrio Binary Format (SBF) streams from GNSS receivers.
//!
//! ## Features
//!
//! - Read SBF blocks from any [`std::io::Read`] source with [`SbfReader`]
//! - Filter [borrowed frames](SbfFrame) or scan a byte slice with [`SbfSliceReader`]
//! - Decode a selected type with [`SbfFrame::decode_as`] or dispatch to [`SbfBlock`]
//! - Look up wire IDs, revisions and decoding levels in [`BLOCK_CATALOG`]
//! - Decode [`MeasEpochBlock`] observations and match [`MeasExtraBlock`] channels
//! - Decode `Meas3` epochs with the stateful [`Meas3Decoder`]
//! - Keep unknown blocks as raw payloads
//! - Parse-only API
//!
//! The `serde` feature enables serialization of owned blocks and observations.
//! Use the `parallel` feature for ordered, batched decoding of in-memory recordings.
//! Use [`SbfFrame::bytes`] for lossless access to extensions and padding.
//!
//! ## Quick Start
//!
//! ```no_run
//! use std::fs::File;
//! use sbf_tools::{SbfBlock, SbfError, SbfReader};
//!
//! let file = File::open("data.sbf")?;
//! for result in SbfReader::new(file) {
//!     match result? {
//!         SbfBlock::PvtGeodetic(pvt) => {
//!             if let (Some(lat), Some(lon)) = (pvt.latitude_deg(), pvt.longitude_deg()) {
//!                 println!("Position: {lat:.6}°, {lon:.6}°");
//!             }
//!         }
//!         SbfBlock::MeasEpoch(epoch) if !epoch.is_scrambled() => {
//!             for m in &epoch.measurements {
//!                 println!("{} {} {:?} m", m.sat_id, m.signal_type, m.pseudorange_m());
//!             }
//!         }
//!         _ => {}
//!     }
//! }
//! # Ok::<(), SbfError>(())
//! ```
//!
//! The example stops at the first returned error. See [`SbfReader::read_block`] for
//! recovery after a typed parser error and for non-blocking input. For buffers already
//! aligned to a block boundary, [`SbfBlock::parse`] returns the block and bytes consumed
//! without checking the CRC.
//!
//! ## Measurements
//!
//! [`SatelliteMeasurement::raw`] exposes the original Type1 fields or Type2 offsets.
//! Use [`SatelliteMeasurement::doppler_hz_opt`] for absolute Doppler from either type.
//! [`MeasEpochBlock::num_satellites`] counts distinct satellites; use
//! [`MeasEpochBlock::num_measurements`] for the number of decoded signals.
//! Scrambled epochs retain their [bytes](MeasEpochBlock::scrambled_data) but have
//! no decoded measurements.
//!
//! See the [examples](https://github.com/Burrdi/sbf-tools/tree/main/examples) for
//! block counting, `MeasEpoch`/`MeasExtra` matching and stateful `Meas3` decoding.

// Compile the published README examples, including the optional parallel API.
#[cfg(all(doctest, feature = "parallel"))]
#[doc = include_str!("../README.md")]
struct ReadmeExamples;

pub mod blocks;
pub mod crc;
pub mod error;
pub mod header;
pub mod reader;
pub mod types;

// Re-export commonly used items at crate root
pub use blocks::*;

pub use crc::{calculate_block_crc, crc16_ccitt, validate_block};
pub use error::{SbfError, SbfResult};
pub use header::{SbfHeader, SBF_SYNC};
pub use reader::{ReaderStats, SbfFrame, SbfReadExt, SbfReader, SbfSliceReader};
pub use types::{Constellation, PvtError, PvtMode, SatelliteId, SignalType};

// Serde currently implements its array traits for up to 32 elements.
#[cfg(feature = "serde")]
mod array_serde {
    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    pub fn serialize<T: Serialize, S: Serializer, const N: usize>(
        value: &[T; N],
        s: S,
    ) -> Result<S::Ok, S::Error> {
        value.as_slice().serialize(s)
    }

    pub fn deserialize<'de, T: Deserialize<'de>, D: Deserializer<'de>, const N: usize>(
        d: D,
    ) -> Result<[T; N], D::Error> {
        Vec::<T>::deserialize(d)?
            .try_into()
            .map_err(|_: Vec<T>| serde::de::Error::custom(format!("expected {N} array elements")))
    }
}

#[cfg(feature = "parallel")]
pub use reader::decode_parallel;
