//! SBF block definitions and parsing
//!
//! This module contains all supported SBF block types and the main `SbfBlock` enum.

mod attitude;
pub mod catalog;
mod differential;
mod dnu;
mod extended;
mod external;
mod ins;
mod meas3;
mod meas3_decoder;
mod measurement;
mod navigation;
mod position;
mod sbas;
mod status;
mod time;
mod wire;

pub use attitude::*;
pub use differential::*;
pub use extended::*;
pub use external::*;
pub use ins::*;
pub use meas3::*;
pub use meas3_decoder::*;
pub use measurement::*;
pub use navigation::*;
pub use position::*;
pub use sbas::*;
pub use status::*;
pub use time::*;
pub use wire::*;

pub use catalog::fallback_name;

use crate::error::{SbfError, SbfResult};
use crate::header::SbfHeader;

/// Trait for SBF block parsing
pub trait SbfBlockParse: Sized {
    /// The block ID for this block type
    const BLOCK_ID: u16;

    /// Parse a block after its sync bytes. The built-in implementations
    /// limit access to the declared frame length and reject short input.
    /// Use a parsed header for this block type. No CRC is computed here.
    ///
    /// # Arguments
    /// * `header` - Parsed block header
    /// * `data` - Block data starting from CRC field (after sync bytes)
    ///
    /// # Returns
    /// Parsed block or error
    fn parse(header: &SbfHeader, data: &[u8]) -> SbfResult<Self>;
}

/// How an SBF block is represented.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Coverage {
    /// Structured fields, including any defined raw navigation words.
    Typed,
    /// Only a subset of the payload has a published interpretation.
    Partial,
    /// Payload preserved without interpreting its private structure.
    Opaque,
}

/// Registry entry for one wire number. Revisions are backwards-compatible.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BlockInfo {
    pub id: u16,
    pub name: &'static str,
    pub latest_revision: u8,
    pub coverage: Coverage,
}

impl<T: SbfBlockParse> SbfBlockParse for Box<T> {
    const BLOCK_ID: u16 = T::BLOCK_ID;
    fn parse(header: &SbfHeader, data: &[u8]) -> SbfResult<Self> {
        T::parse(header, data).map(Box::new)
    }
}

// Only called with exactly one frame, starting at CRC. Both the public
// block parsers and the reader enforce this boundary before dispatch.
trait DecodeFields: Sized {
    fn decode_fields(header: &SbfHeader, data: &[u8]) -> SbfResult<Self>;
}

impl<T: DecodeFields> DecodeFields for Box<T> {
    fn decode_fields(header: &SbfHeader, data: &[u8]) -> SbfResult<Self> {
        T::decode_fields(header, data).map(Box::new)
    }
}

fn frame_fields<'a>(header: &SbfHeader, data: &'a [u8]) -> SbfResult<&'a [u8]> {
    if header.length < crate::header::MIN_BLOCK_LENGTH {
        return Err(SbfError::InvalidLength(header.length));
    }
    let needed = usize::from(header.length);
    data.get(..needed - 2).ok_or(SbfError::IncompleteBlock {
        needed,
        have: data.len() + 2,
    })
}

// The registry chooses how to store the type in SbfBlock. The public
// parser is always implemented on the underlying type, including boxes.
macro_rules! public_parser {
    ($id:literal, Box<$ty:ident>) => {
        public_parser!($id, $ty);
    };
    ($id:literal, $ty:ident) => {
        impl SbfBlockParse for $ty {
            const BLOCK_ID: u16 = $id;
            fn parse(header: &SbfHeader, data: &[u8]) -> SbfResult<Self> {
                Self::decode_fields(header, frame_fields(header, data)?)
            }
        }
    };
}

// Keep names, IDs, parser dispatch and the reverse mapping together. The
// legacy DOP variant shares its typed payload but retains its own number.
macro_rules! registry {
    ( $($key:ident = $id:literal, $rev:literal, $label:literal, $level:ident, $variant:ident($($ty:tt)+);)*
      @legacy $legacy:ident = $legacy_id:literal, $legacy_rev:literal, $legacy_label:literal;
      @opaque $opaque:ident = $opaque_id:literal, $opaque_rev:literal, $opaque_label:literal;
    ) => {
        $(public_parser!($id, $($ty)+);)*

        /// Numeric SBF block identifiers, excluding the upper revision bits.
        pub mod block_ids {
            $(pub const $key: u16 = $id;)*
            pub const $legacy: u16 = $legacy_id;
            pub const $opaque: u16 = $opaque_id;
        }

        /// Supported numeric IDs with their names and latest catalogued revisions.
        ///
        /// Each entry covers revisions from zero through the listed revision.
        /// See [`Coverage`] for the meaning of each representation.
        ///
        #[doc = concat!(
            "| ID | Block | Latest revision | Representation |\n",
            "|---:|---|---:|---|\n",
            $("| ", $id, " | ", $label, " | ", $rev, " | ", stringify!($level), " |\n",)*
            "| ", $legacy_id, " | ", $legacy_label, " | ", $legacy_rev, " | Typed |\n",
            "| ", $opaque_id, " | ", $opaque_label, " | ", $opaque_rev, " | Opaque |\n",
        )]
        pub static BLOCK_CATALOG: &[BlockInfo] = &[
            $( BlockInfo { id: $id, name: $label, latest_revision: $rev, coverage: Coverage::$level }, )*
            BlockInfo { id: $legacy_id, name: $legacy_label, latest_revision: $legacy_rev, coverage: Coverage::Typed },
            BlockInfo { id: $opaque_id, name: $opaque_label, latest_revision: $opaque_rev, coverage: Coverage::Opaque },
        ];

        /// Resolve a block number, including legacy numbers.
        pub fn block_name(id: u16) -> &'static str {
            match id {
                $($id => $label,)*
                $legacy_id => $legacy_label,
                $opaque_id => $opaque_label,
                _ => "Unknown",
            }
        }

        /// Whether the block uses the generic `KnownOpaque` variant.
        pub fn is_known_opaque_id(id: u16) -> bool {
            id == $opaque_id
        }

        /// Decoded SBF block. Match with a wildcard to allow new receiver types.
        #[non_exhaustive]
        #[derive(Debug, Clone)]
        #[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
        pub enum SbfBlock {
            $($variant($($ty)+),)*
            /// Known ID with undocumented payload, including any padding.
            KnownOpaque { id: u16, rev: u8, data: Vec<u8> },
            /// Unrecognised ID, with all bytes after the eight-byte header.
            Unknown { id: u16, rev: u8, data: Vec<u8> },
        }

        impl SbfBlock {
            pub(crate) fn decode(header: SbfHeader, data: &[u8]) -> SbfResult<Self> {
                let fields = &data[2..];
                Ok(match header.block_id {
                    $($id => Self::$variant(<$($ty)+>::decode_fields(&header, fields)?),)*
                    $legacy_id => Self::Dop(DopBlock::decode_fields(&header, fields)?),
                    $opaque_id => Self::KnownOpaque { id: $opaque_id, rev: header.block_rev, data: data[8..].to_vec() },
                    id => Self::Unknown { id, rev: header.block_rev, data: data[8..].to_vec() },
                })
            }

            /// Original wire number, including aliases.
            pub fn block_id(&self) -> u16 {
                match self {
                    Self::Dop(d) if d.wire_id() == $legacy_id => $legacy_id,
                    $(Self::$variant(_) => $id,)*
                    Self::KnownOpaque { id, .. } | Self::Unknown { id, .. } => *id,
                }
            }
        }
    };
}

include!("registry.rs");

impl SbfBlock {
    /// Parse the first complete block in `data`, starting at the sync bytes.
    ///
    /// Returns the block and the number of bytes consumed, including sync bytes.
    /// Any following blocks can be parsed from `&data[consumed..]`.
    pub fn parse(data: &[u8]) -> SbfResult<(Self, usize)> {
        // Verify sync bytes
        if data.len() < 2 || data[0] != 0x24 || data[1] != 0x40 {
            return Err(SbfError::InvalidSync);
        }

        // Parse header
        let header = SbfHeader::parse(&data[2..])?;
        let total_len = header.length as usize;

        // Verify we have enough data
        if data.len() < total_len {
            return Err(SbfError::IncompleteBlock {
                needed: total_len,
                have: data.len(),
            });
        }

        Self::decode(header, &data[..total_len]).map(|block| (block, total_len))
    }

    /// Get the block name
    pub fn name(&self) -> &'static str {
        block_name(self.block_id())
    }

    /// Bytes after the eight-byte header of generic opaque and unknown blocks.
    /// For PVTSupport and PVTSupportA use the named block's payload method
    /// (after the time header), or use a borrowed frame for the exact wire image.
    pub fn unsupported_payload(&self) -> Option<&[u8]> {
        match self {
            SbfBlock::KnownOpaque { data, .. } | SbfBlock::Unknown { data, .. } => Some(data),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn build_min_block(block_id: u16, block_rev: u8) -> Vec<u8> {
        let total_len = 16u16;
        let mut data = vec![0u8; total_len as usize];
        data[0] = 0x24;
        data[1] = 0x40;

        let id_rev = block_id | ((block_rev as u16 & 0x07) << 13);
        data[4..6].copy_from_slice(&id_rev.to_le_bytes());
        data[6..8].copy_from_slice(&total_len.to_le_bytes());
        data[8..12].copy_from_slice(&123_456u32.to_le_bytes());
        data[12..14].copy_from_slice(&2150u16.to_le_bytes());
        data[14] = 0xAA;
        data[15] = 0x55;
        data
    }

    #[test]
    fn test_meas3_ranges_min_block_parse() {
        // Minimum valid Meas3Ranges: block_data length 18 (fixed header through Reserved, empty Data).
        let total_len = 20u16;
        let mut data = vec![0u8; total_len as usize];
        data[0] = 0x24;
        data[1] = 0x40;
        let id_rev = block_ids::MEAS3_RANGES | ((2u16 & 0x07) << 13);
        data[4..6].copy_from_slice(&id_rev.to_le_bytes());
        data[6..8].copy_from_slice(&total_len.to_le_bytes());
        data[8..12].copy_from_slice(&123_456u32.to_le_bytes());
        data[12..14].copy_from_slice(&2150u16.to_le_bytes());

        let (block, consumed) = SbfBlock::parse(&data).unwrap();
        assert_eq!(consumed, usize::from(total_len));
        match block {
            SbfBlock::Meas3Ranges(m) => {
                assert_eq!(m.tow_ms(), 123_456);
                assert_eq!(m.wnc(), 2150);
                assert_eq!(m.data, Vec::<u8>::new());
            }
            other => panic!("expected Meas3Ranges, got {:?}", other),
        }
    }

    #[test]
    fn test_pvt_support_parse() {
        let data = build_min_block(block_ids::PVT_SUPPORT, 1);
        let (block, consumed) = SbfBlock::parse(&data).unwrap();

        assert_eq!(consumed, 16);
        assert_eq!(block.block_id(), block_ids::PVT_SUPPORT);
        match block {
            SbfBlock::PvtSupport(pvt) => {
                assert_eq!(pvt.tow_ms(), 123_456);
                assert_eq!(pvt.wnc(), 2150);
                assert!((pvt.tow_seconds() - 123.456).abs() < 1e-6);
            }
            other => panic!("expected PvtSupport, got {:?}", other),
        }
    }

    #[test]
    fn test_bds_raw_b2b_min_block_parse() {
        let total_len: u16 = 144; // 2 sync + 142 block bytes (B2b min)
        let mut data = vec![0u8; total_len as usize];
        data[0] = 0x24;
        data[1] = 0x40;
        let id_rev = block_ids::BDS_RAW_B2B;
        data[4..6].copy_from_slice(&id_rev.to_le_bytes());
        data[6..8].copy_from_slice(&total_len.to_le_bytes());
        data[8..12].copy_from_slice(&1_000u32.to_le_bytes());
        data[12..14].copy_from_slice(&200u16.to_le_bytes());
        data[14] = 5;
        data[15] = 1;

        let (block, consumed) = SbfBlock::parse(&data).unwrap();
        assert_eq!(consumed, total_len as usize);
        match block {
            SbfBlock::BdsRawB2b(b) => {
                assert_eq!(b.tow_ms(), 1_000);
                assert_eq!(b.wnc(), 200);
                assert_eq!(b.svid, 5);
            }
            other => panic!("expected BdsRawB2b, got {:?}", other),
        }
    }

    #[test]
    fn test_gal_auth_status_min_block_parse() {
        let total_len: u16 = 52;
        let mut data = vec![0u8; total_len as usize];
        data[0] = 0x24;
        data[1] = 0x40;
        let id_rev = block_ids::GAL_AUTH_STATUS;
        data[4..6].copy_from_slice(&id_rev.to_le_bytes());
        data[6..8].copy_from_slice(&total_len.to_le_bytes());
        data[8..12].copy_from_slice(&2_000u32.to_le_bytes());
        data[12..14].copy_from_slice(&201u16.to_le_bytes());
        data[14..16].copy_from_slice(&0xABCDu16.to_le_bytes());
        data[16..20].copy_from_slice(&1.5f32.to_le_bytes());
        for i in 0..8usize {
            data[20 + i] = 0x10 + i as u8;
            data[28 + i] = 0x20 + i as u8;
            data[36 + i] = 0x30 + i as u8;
            data[44 + i] = 0x40 + i as u8;
        }

        let (block, consumed) = SbfBlock::parse(&data).unwrap();
        assert_eq!(consumed, total_len as usize);
        match block {
            SbfBlock::GalAuthStatus(a) => {
                assert_eq!(a.tow_ms(), 2_000);
                assert_eq!(a.wnc(), 201);
                assert_eq!(a.osnma_status, 0xABCD);
                assert!((a.trusted_time_delta - 1.5).abs() < 1e-6);
            }
            other => panic!("expected GalAuthStatus, got {:?}", other),
        }
    }

    #[test]
    fn test_unknown_id_stays_unknown() {
        let data = build_min_block(4999, 0);
        let (block, _) = SbfBlock::parse(&data).unwrap();

        match block {
            SbfBlock::Unknown { id, rev, data } => {
                assert_eq!(id, 4999);
                assert_eq!(rev, 0);
                assert_eq!(data, vec![0x40, 0xE2, 0x01, 0x00, 0x66, 0x08, 0xAA, 0x55]);
            }
            other => panic!("expected Unknown, got {:?}", other),
        }
    }

    #[test]
    fn test_unsupported_payload_helper() {
        let known_data = build_min_block(block_ids::FUGRO_DDS, 0);
        let (known, _) = SbfBlock::parse(&known_data).unwrap();
        assert_eq!(
            known.unsupported_payload(),
            Some([0x40, 0xE2, 0x01, 0x00, 0x66, 0x08, 0xAA, 0x55].as_slice())
        );

        let unknown_data = build_min_block(4998, 1);
        let (unknown, _) = SbfBlock::parse(&unknown_data).unwrap();
        assert_eq!(
            unknown.unsupported_payload(),
            Some([0x40, 0xE2, 0x01, 0x00, 0x66, 0x08, 0xAA, 0x55].as_slice())
        );
    }
}
