//! SBF stream/file reader
//!
//! Provides `SbfReader` for reading SBF blocks from any `Read` source.

use std::io::{ErrorKind, Read};

use crate::blocks::SbfBlock;
use crate::error::{SbfError, SbfResult};
use crate::header::{SbfHeader, MIN_BLOCK_LENGTH, SBF_SYNC};

const DEFAULT_BUFFER_CAPACITY: usize = 64 * 1024;

/// SBF block reader
///
/// Reads SBF blocks from any source implementing [`Read`]. The iterator calls
/// [`Self::read_block`] and yields each block or error until EOF.
///
/// CRC mismatches are counted and skipped internally. A known block that passes
/// CRC but fails decoding produces [`SbfError::ParseError`]. The reader has
/// already consumed that block, so iteration can continue.
///
/// # Example
///
/// ```no_run
/// use std::fs::File;
/// use sbf_tools::{SbfError, SbfReader};
///
/// let file = File::open("data.sbf")?;
/// for result in SbfReader::new(file) {
///     match result {
///         Ok(block) => println!("Got block: {}", block.name()),
///         Err(SbfError::ParseError(message)) => eprintln!("Skipped block: {message}"),
///         Err(error) => return Err(error),
///     }
/// }
/// # Ok::<(), SbfError>(())
/// ```
pub struct SbfReader<R: Read> {
    inner: R,
    buffer: Vec<u8>,
    start: usize,
    end: usize,
    truncated: bool,
    /// Whether to validate CRC
    validate_crc: bool,
    /// Statistics
    stats: ReaderStats,
}

/// Reader statistics
#[derive(Debug, Clone, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ReaderStats {
    /// Total bytes read from source
    pub bytes_read: u64,
    /// Number of blocks successfully parsed
    pub blocks_parsed: u64,
    /// Number of CRC errors
    pub crc_errors: u64,
    /// Number of parse errors, including failures handled during resynchronization.
    pub parse_errors: u64,
    /// Bytes skipped looking for sync, excluding CRC-validated blocks consumed on error.
    pub bytes_skipped: u64,
}

impl<R: Read> SbfReader<R> {
    /// Create a new SBF reader
    pub fn new(reader: R) -> Self {
        Self::with_capacity(reader, DEFAULT_BUFFER_CAPACITY)
    }

    /// Use a custom read-ahead buffer. Small buffers grow to fit a single frame.
    pub fn with_capacity(reader: R, capacity: usize) -> Self {
        Self {
            inner: reader,
            buffer: vec![0; capacity.max(8)],
            start: 0,
            end: 0,
            truncated: false,
            validate_crc: true,
            stats: ReaderStats::default(),
        }
    }

    /// Enable or disable CRC validation (default: enabled).
    ///
    /// With validation disabled, typed-parser failures are counted and the
    /// reader scans for the next sync marker rather than trusting the failed
    /// candidate's declared length.
    pub fn validate_crc(mut self, validate: bool) -> Self {
        self.validate_crc = validate;
        self
    }

    /// Get reader statistics
    pub fn stats(&self) -> &ReaderStats {
        &self.stats
    }

    /// Reset statistics
    pub fn reset_stats(&mut self) {
        self.stats = ReaderStats::default();
    }

    /// Read the next SBF block.
    ///
    /// Returns:
    /// - `Ok(Some(block))` - a block was parsed successfully.
    /// - `Ok(None)` - end of stream: the source reported EOF and no partial
    ///   block remains in the buffer.
    /// - `Err(SbfError::WouldBlock)` - a non-blocking source has no data
    ///   available yet; call again later. Blocking sources (files, `Cursor`)
    ///   never return this and report EOF instead.
    /// - `Err(SbfError::IncompleteBlock { .. })` - the stream ended in the
    ///   middle of a block. The partial block remains buffered; do not retry
    ///   at EOF unless the source can supply more bytes.
    /// - `Err(SbfError::ParseError(_))` - a CRC-validated known block failed
    ///   typed parsing and was consumed. Read again to continue from its end.
    ///   Without CRC validation the reader resynchronizes internally instead.
    /// - `Err(e)` - another error, such as an I/O failure.
    #[inline]
    pub fn read_block(&mut self) -> SbfResult<Option<SbfBlock>> {
        loop {
            let Some(header) = self.next_header()? else {
                return Ok(None);
            };
            let end = self.start + header.length as usize;
            let result = SbfBlock::decode(header, &self.buffer[self.start..end]);
            match result {
                Ok(block) => {
                    self.start = end;
                    self.stats.blocks_parsed += 1;
                    return Ok(Some(block));
                }
                Err(error) => {
                    self.stats.parse_errors += 1;
                    if self.validate_crc {
                        self.start = end;
                        return Err(error);
                    }
                    self.start += 1;
                    self.stats.bytes_skipped += 1;
                }
            }
        }
    }

    /// Borrow the next complete frame without decoding its payload.
    /// The bytes remain valid until the next mutable operation on this reader.
    /// Each returned frame counts as one block. A later call to
    /// [`SbfFrame::decode`] cannot change the reader statistics.
    pub fn read_frame(&mut self) -> SbfResult<Option<SbfFrame<'_>>> {
        let Some(header) = self.next_header()? else {
            return Ok(None);
        };
        let start = self.start;
        self.start += header.length as usize;
        self.stats.blocks_parsed += 1;
        Ok(Some(SbfFrame {
            header,
            bytes: &self.buffer[start..self.start],
        }))
    }

    #[inline]
    fn next_header(&mut self) -> SbfResult<Option<SbfHeader>> {
        self.truncated = false;
        loop {
            let scan = scan(
                &self.buffer[self.start..self.end],
                self.validate_crc,
                &mut self.stats,
            );
            self.start += scan.skipped;
            match scan.found {
                Ok(header) => return Ok(Some(header)),
                Err(needed) => {
                    if !self.fill(needed)? {
                        let have = self.end - self.start;
                        if have >= 2 {
                            self.truncated = true;
                            return Err(SbfError::IncompleteBlock { needed, have });
                        }
                        return Ok(None);
                    }
                }
            }
        }
    }

    #[cold]
    fn fill(&mut self, needed: usize) -> SbfResult<bool> {
        if self.start == self.end {
            self.start = 0;
            self.end = 0;
        } else if self.buffer.len() - self.start < needed {
            self.buffer.copy_within(self.start..self.end, 0);
            self.end -= self.start;
            self.start = 0;
        }
        if self.buffer.len() < needed {
            self.buffer.resize(needed, 0);
        }
        loop {
            match self.inner.read(&mut self.buffer[self.end..]) {
                Ok(n) => {
                    self.end += n;
                    self.stats.bytes_read += n as u64;
                    return Ok(n != 0);
                }
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(e) if e.kind() == ErrorKind::WouldBlock => return Err(SbfError::WouldBlock),
                Err(e) => return Err(e.into()),
            }
        }
    }
}

// An incomplete candidate must remain buffered across a short read.
struct Scan {
    skipped: usize,
    found: Result<SbfHeader, usize>,
}

#[inline]
fn scan(bytes: &[u8], crc: bool, stats: &mut ReaderStats) -> Scan {
    let mut pos = 0;
    let found = loop {
        let rest = &bytes[pos..];
        if !rest.starts_with(&SBF_SYNC) {
            let Some(off) = memchr::memmem::find(rest, &SBF_SYNC) else {
                pos = bytes.len() - usize::from(rest.last() == Some(&SBF_SYNC[0]));
                break Err(8);
            };
            pos += off;
        }
        let data = &bytes[pos..];
        if data.len() < 8 {
            break Err(8);
        }
        let length = u16::from_le_bytes([data[6], data[7]]);
        if length < MIN_BLOCK_LENGTH || length & 3 != 0 {
            pos += 1;
            stats.parse_errors += 1;
            continue;
        }
        if data.len() < length as usize {
            break Err(length as usize);
        }
        let header = SbfHeader::from_valid_length(&data[2..], length);
        if crc && header.validate_crc(data).is_err() {
            pos += 1;
            stats.crc_errors += 1;
            continue;
        }
        break Ok(header);
    };
    stats.bytes_skipped += pos as u64;
    Scan {
        skipped: pos,
        found,
    }
}

/// A borrowed SBF frame including its original header, padding and revision.
/// Use [`Self::decode`] only for the block types of interest.
#[derive(Debug, Clone, Copy)]
pub struct SbfFrame<'a> {
    header: SbfHeader,
    bytes: &'a [u8],
}

impl<'a> SbfFrame<'a> {
    /// Parse and CRC-check the first aligned frame. Trailing frames are excluded.
    pub fn parse(data: &'a [u8]) -> SbfResult<Self> {
        let header = SbfHeader::parse_from_block(data)?;
        header.validate_crc(data)?;
        Ok(Self {
            header,
            bytes: &data[..header.length as usize],
        })
    }
    /// Header exactly as received, including the wire block ID.
    pub fn header(&self) -> &SbfHeader {
        &self.header
    }
    /// Complete frame including sync and CRC.
    pub fn bytes(&self) -> &'a [u8] {
        self.bytes
    }
    /// Payload after the eight-byte frame header.
    pub fn payload(&self) -> &'a [u8] {
        &self.bytes[8..]
    }
    /// Decode a specific block type directly, without constructing [`SbfBlock`].
    /// Returns `Ok(None)` for an unrelated wire ID. Both DOP identifiers
    /// are accepted for [`DopBlock`](crate::DopBlock).
    #[inline]
    pub fn decode_as<T: crate::SbfBlockParse>(&self) -> SbfResult<Option<T>> {
        use crate::block_ids;
        let id = self.header.block_id;
        if id == T::BLOCK_ID || (T::BLOCK_ID == block_ids::DOP && id == block_ids::DOP_LEGACY) {
            T::parse(&self.header, &self.bytes[2..]).map(Some)
        } else {
            Ok(None)
        }
    }

    /// Decode an owned block without recomputing its CRC or header.
    #[inline]
    pub fn decode(&self) -> SbfResult<SbfBlock> {
        SbfBlock::decode(self.header, self.bytes)
    }
}

/// An in-memory iterator yielding borrowed frames. CRC validation defaults to on.
/// Filter on [`SbfFrame::header`] before decoding to avoid unrelated allocations.
pub struct SbfSliceReader<'a> {
    data: &'a [u8],
    validate_crc: bool,
    stats: ReaderStats,
}

impl<'a> SbfSliceReader<'a> {
    /// Start at the first sync marker in the slice.
    pub fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            validate_crc: true,
            stats: ReaderStats::default(),
        }
    }
    /// Control checksum validation for trusted recordings.
    pub fn validate_crc(mut self, validate: bool) -> Self {
        self.validate_crc = validate;
        self
    }
    /// Frame counts and skipped bytes. Bytes read are the slice bytes examined.
    pub fn stats(&self) -> &ReaderStats {
        &self.stats
    }
}

impl<'a> Iterator for SbfSliceReader<'a> {
    type Item = SbfResult<SbfFrame<'a>>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.data.is_empty() {
            return None;
        }
        let scan = scan(self.data, self.validate_crc, &mut self.stats);
        self.data = &self.data[scan.skipped..];
        self.stats.bytes_read += scan.skipped as u64;
        match scan.found {
            Ok(header) => {
                let (bytes, rest) = self.data.split_at(header.length as usize);
                self.data = rest;
                self.stats.bytes_read += bytes.len() as u64;
                self.stats.blocks_parsed += 1;
                Some(Ok(SbfFrame { header, bytes }))
            }
            Err(needed) => {
                let have = self.data.len();
                self.data = &[];
                self.stats.bytes_read += have as u64;
                (have >= 2).then_some(Err(SbfError::IncompleteBlock { needed, have }))
            }
        }
    }
}

/// Iterator implementation for SbfReader
impl<R: Read> Iterator for SbfReader<R> {
    type Item = SbfResult<SbfBlock>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.truncated {
            return None;
        }
        match self.read_block() {
            Ok(Some(block)) => Some(Ok(block)),
            Ok(None) => None,
            Err(e) => Some(Err(e)),
        }
    }
}

/// Extension trait for creating SbfReader from Read types
pub trait SbfReadExt: Read + Sized {
    /// Create an SbfReader from this Read source
    fn sbf_blocks(self) -> SbfReader<Self> {
        SbfReader::new(self)
    }
}

impl<R: Read> SbfReadExt for R {}

/// CRC-check and decode a recording in bounded parallel batches, in wire order.
///
/// The callback runs on the calling thread. Keep any stateful measurement
/// decoder there. At the first bad checksum, speculative boundaries are discarded
/// and scanning resumes one byte after the failed sync, just like [`SbfReader`].
#[cfg(feature = "parallel")]
pub fn decode_parallel(
    mut data: &[u8],
    mut accept: impl FnMut(SbfResult<SbfBlock>),
) -> ReaderStats {
    use rayon::prelude::*;
    const BATCH: usize = 4096;
    let mut stats = ReaderStats {
        bytes_read: data.len() as u64,
        ..Default::default()
    };
    let mut frames = Vec::with_capacity(BATCH);
    let mut decoded = Vec::with_capacity(BATCH);
    while !data.is_empty() {
        let mut rest = data;
        frames.clear();
        while frames.len() < BATCH && rest.starts_with(&SBF_SYNC) {
            let Ok(header) = SbfHeader::parse(&rest[2..]) else {
                break;
            };
            let Some((bytes, next)) = rest.split_at_checked(header.length as usize) else {
                break;
            };
            frames.push(SbfFrame { header, bytes });
            rest = next;
        }
        if frames.is_empty() {
            // After losing sync, find one verified boundary serially. In a
            // run of bad checksums this avoids decoding a speculative batch
            // again for every rejected candidate.
            let scan = scan(data, true, &mut stats);
            data = &data[scan.skipped..];
            match scan.found {
                Ok(header) => {
                    let (frame, rest) = data.split_at(usize::from(header.length));
                    data = rest;
                    let result = SbfBlock::decode(header, frame);
                    if result.is_ok() {
                        stats.blocks_parsed += 1;
                    } else {
                        stats.parse_errors += 1;
                    }
                    accept(result);
                }
                Err(needed) => {
                    if data.len() >= 2 {
                        accept(Err(SbfError::IncompleteBlock {
                            needed,
                            have: data.len(),
                        }));
                    }
                    break;
                }
            }
            continue;
        }
        frames
            .par_iter()
            .with_min_len(64)
            .map(|frame| {
                frame
                    .header
                    .validate_crc(frame.bytes)
                    .and_then(|_| frame.decode())
            })
            .collect_into_vec(&mut decoded);
        for (frame, result) in frames.iter().zip(decoded.drain(..)) {
            match &result {
                Err(SbfError::CrcMismatch { .. }) => {
                    stats.crc_errors += 1;
                    stats.bytes_skipped += 1;
                    data = &data[1..];
                    break;
                }
                Err(_) => stats.parse_errors += 1,
                Ok(_) => stats.blocks_parsed += 1,
            }
            data = &data[frame.bytes.len()..];
            accept(result);
        }
    }
    stats
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    #[test]
    fn test_reader_empty() {
        let data: &[u8] = &[];
        let mut reader = SbfReader::new(Cursor::new(data));

        assert!(reader.read_block().unwrap().is_none());
    }

    #[test]
    fn test_reader_no_sync() {
        let data = [0x00, 0x00, 0x00, 0x00];
        let mut reader = SbfReader::new(Cursor::new(&data[..]));

        assert!(reader.read_block().unwrap().is_none());
    }

    #[test]
    fn test_reader_stats() {
        let data: &[u8] = &[0x00, 0x00];
        let mut reader = SbfReader::new(Cursor::new(data));

        let _ = reader.read_block();

        assert_eq!(reader.stats().bytes_read, 2);
    }

    #[test]
    fn test_sbf_read_ext() {
        let data: &[u8] = &[];
        let reader = Cursor::new(data).sbf_blocks();

        assert!(reader.validate_crc);
    }

    #[test]
    fn crc_mismatch_reports_computed_actual() {
        // 16-byte block; corrupt a body byte so the stored CRC no longer matches
        // the recomputed one. Guards that CrcMismatch.actual is the real value.
        let mut block = vec![0u8; 16];
        block[0] = SBF_SYNC[0];
        block[1] = SBF_SYNC[1];
        block[4..6].copy_from_slice(&5922u16.to_le_bytes()); // EndOfMeas id, rev 0
        block[6..8].copy_from_slice(&16u16.to_le_bytes()); // length
        let stored = crate::crc::crc16_ccitt(&block[4..16]);
        block[2..4].copy_from_slice(&stored.to_le_bytes());
        block[12] ^= 0xFF; // corrupt body: computed CRC changes, stored stays
        let computed = crate::crc::crc16_ccitt(&block[4..16]);
        assert_ne!(stored, computed);

        match SbfFrame::parse(&block) {
            Err(SbfError::CrcMismatch { expected, actual }) => {
                assert_eq!(expected, stored);
                assert_eq!(actual, computed);
                assert_ne!(actual, 0);
            }
            other => panic!("expected CrcMismatch, got {other:?}"),
        }
    }
}
