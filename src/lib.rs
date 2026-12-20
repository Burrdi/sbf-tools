//! # SBF - Septentrio Binary Format Parser
//!
//! Parse Septentrio Binary Format (SBF) streams from GNSS receivers.
//!
//! ## Features
//!
//! - Read SBF blocks from any [`std::io::Read`] source with [`SbfReader`]
//! - Decode measurement, PVT, nav, status, SBAS, INS, and event blocks
//! - Decode [`MeasEpochBlock`] observations and match [`MeasExtraBlock`] channels
//! - Decode `Meas3` epochs with the stateful [`Meas3Decoder`]
//! - Keep unknown blocks as raw payloads
//! - Parse-only API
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

pub mod blocks;
pub mod crc;
pub mod error;
pub mod header;
pub mod reader;
pub mod types;

// Re-export commonly used items at crate root
pub use blocks::{
    // Block IDs
    block_ids,
    block_name,
    fallback_name,
    // Position
    BaseVectorCartBlock,
    BaseVectorGeodBlock,
    BdsAlmBlock,
    BdsCNav2Block,
    BdsCNav3Block,
    // Extended nav / position
    BdsNavBlock,
    BdsRawB1cBlock,
    BdsRawB2aBlock,
    BdsRawB2bBlock,
    BdsUtcBlock,
    // Status
    ChannelStatusBlock,
    CosmosStatusBlock,
    DiskData,
    DiskStatusBlock,
    DopBlock,
    DynDnsStatusBlock,
    EncapsulatedOutputBlock,
    // Time
    EndOfPvtBlock,
    ExtEventAttEulerBlock,
    ExtEventBaseVectGeodBlock,
    // Navigation
    GalAuthStatusBlock,
    GalNavBlock,
    GeoRawL5Block,
    GisActionBlock,
    GisDatabaseStatus,
    GisStatusBlock,
    GloNavBlock,
    GpsNavBlock,
    IrnssRawBlock,
    LBandBeamInfo,
    LBandBeamsBlock,
    Meas3BlockSet,
    Meas3Cn0HiResBlock,
    Meas3DecodedEpoch,
    Meas3Decoder,
    Meas3DopplerBlock,
    Meas3Measurement,
    Meas3MpBlock,
    Meas3PpBlock,
    Meas3RangesBlock,
    Meas3Satellite,
    // Measurement
    MeasEpochBlock,
    MeasEpochMeasurementRaw,
    MeasEpochType1Raw,
    MeasEpochType2Raw,
    MeasExtraBlock,
    MeasExtraChannel,
    NtripClientStatusBlock,
    NtripConnectionSlot,
    NtripServerStatusBlock,
    P2ppSession,
    P2ppStatusBlock,
    PosCartBlock,
    PosCovCartesianBlock,
    PosCovGeodeticBlock,
    PosLocalBlock,
    PosProjectedBlock,
    PvtCartesianBlock,
    PvtGeodeticBlock,
    PvtSupportABlock,
    QzsAlmBlock,
    QzsNavBlock,
    ReceiverStatusBlock,
    ReceiverTimeBlock,
    RfBandEntry,
    RfStatusBlock,
    RtcmDatumBlock,
    RxMessageBlock,
    SatVisibilityBlock,
    SatVisibilityInfo,
    SatelliteMeasurement,
    // Main enum
    SbfBlock,
    VelCovCartesianBlock,
    VelCovGeodeticBlock,
};

pub use crc::{calculate_block_crc, crc16_ccitt, validate_block};
pub use error::{SbfError, SbfResult};
pub use header::{SbfHeader, SBF_SYNC};
pub use reader::{ReaderStats, SbfReadExt, SbfReader};
pub use types::{Constellation, PvtError, PvtMode, SatelliteId, SignalType};
