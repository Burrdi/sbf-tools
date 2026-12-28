use std::io::{self, Cursor, Read};

use sbf_tools::{
    block_ids, calculate_block_crc, SbfBlock, SbfError, SbfHeader, SbfReadExt, SbfReader,
};

const UNKNOWN_BLOCK_ID: u16 = 8190;
const TEST_WNC: u16 = 2200;

struct ChunkedReader {
    inner: Cursor<Vec<u8>>,
    chunk_size: usize,
}

impl ChunkedReader {
    fn new(data: Vec<u8>, chunk_size: usize) -> Self {
        Self {
            inner: Cursor::new(data),
            chunk_size,
        }
    }
}

impl Read for ChunkedReader {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let max = buf.len().min(self.chunk_size);
        self.inner.read(&mut buf[..max])
    }
}

fn build_block(block_id: u16, block_rev: u8, tow_ms: u32, wnc: u16, body: &[u8]) -> Vec<u8> {
    let mut total_len = 8 + 6 + body.len();
    while (total_len & 0x03) != 0 {
        total_len += 1;
    }

    let mut block = vec![0u8; total_len];
    let id_rev = block_id | ((u16::from(block_rev) & 0x07) << 13);

    block[0] = 0x24;
    block[1] = 0x40;
    block[4..6].copy_from_slice(&id_rev.to_le_bytes());
    block[6..8].copy_from_slice(&(total_len as u16).to_le_bytes());
    block[8..12].copy_from_slice(&tow_ms.to_le_bytes());
    block[12..14].copy_from_slice(&wnc.to_le_bytes());
    block[14..14 + body.len()].copy_from_slice(body);

    let crc = calculate_block_crc(&block[4..total_len]);
    block[2..4].copy_from_slice(&crc.to_le_bytes());
    block
}

fn with_bad_crc(mut block: Vec<u8>) -> Vec<u8> {
    block[2] ^= 0xff;
    block
}

fn decode_hex(value: &str) -> Vec<u8> {
    assert_eq!(value.len() & 1, 0);
    (0..value.len())
        .step_by(2)
        .map(|offset| u8::from_str_radix(&value[offset..offset + 2], 16).unwrap())
        .collect()
}

#[test]
fn parse_meas_extra_leaves_the_next_block_intact() {
    let mut body = [0; 6 + 16];
    body[0] = 1; // One channel
    body[1] = 16; // SBLength
    let extra = build_block(block_ids::MEAS_EXTRA, 3, 1_000, TEST_WNC, &body);
    let end = build_block(block_ids::END_OF_MEAS, 0, 1_000, TEST_WNC, &[]);
    let stream = [extra.as_slice(), end.as_slice()].concat();

    let (block, consumed) = SbfBlock::parse(&stream).unwrap();
    assert!(matches!(block, SbfBlock::MeasExtra(m) if m.num_channels() == 1));
    assert_eq!(consumed, extra.len());

    let (next, used) = SbfBlock::parse(&stream[consumed..]).unwrap();
    assert!(matches!(next, SbfBlock::EndOfMeas(_)));
    assert_eq!(consumed + used, stream.len());
}

#[test]
fn parse_scrambled_epoch_preserves_only_its_own_bytes() {
    let mut body = [0; 6 + 20];
    body[..6].copy_from_slice(&[1, 20, 12, 0x80, 0, 0]); // CommonFlags: scrambled
    let epoch = build_block(block_ids::MEAS_EPOCH, 1, 1_000, TEST_WNC, &body);
    let end = build_block(block_ids::END_OF_MEAS, 0, 1_000, TEST_WNC, &[]);
    let stream = [epoch.as_slice(), end.as_slice()].concat();

    let (SbfBlock::MeasEpoch(parsed), consumed) = SbfBlock::parse(&stream).unwrap() else {
        panic!("expected MeasEpoch");
    };
    assert_eq!(consumed, epoch.len());
    assert_eq!(parsed.scrambled_data(), Some(&epoch[2..]));
}

#[test]
fn parse_short_header_does_not_read_time_from_next_block() {
    let mut stream = vec![0x24, 0x40, 0, 0, 0, 0, 8, 0];
    stream[4..6].copy_from_slice(&UNKNOWN_BLOCK_ID.to_le_bytes());
    let crc = calculate_block_crc(&stream[4..]);
    stream[2..4].copy_from_slice(&crc.to_le_bytes());
    let header = SbfHeader::parse_from_block(&stream).unwrap();
    stream.extend(build_block(block_ids::END_OF_MEAS, 0, 1_000, TEST_WNC, &[]));
    assert_eq!(SbfHeader::parse_from_block(&stream).unwrap(), header);
}

#[test]
fn parse_rejects_truncated_block_before_dispatch() {
    let block = build_block(block_ids::END_OF_MEAS, 0, 1_000, TEST_WNC, &[]);
    let truncated = &block[..block.len() - 1];
    assert!(matches!(
        SbfBlock::parse(truncated),
        Err(SbfError::IncompleteBlock { needed, have })
            if needed == block.len() && have == truncated.len()
    ));
}

#[test]
fn reader_resynchronizes_after_crc_error_and_preserves_unknown_block() {
    let receiver_time = build_block(
        block_ids::RECEIVER_TIME,
        0,
        1_000,
        TEST_WNC,
        &[24, 3, 31, 23, 59, 58, 18u8, 4],
    );
    let corrupted_end_of_meas =
        with_bad_crc(build_block(block_ids::END_OF_MEAS, 0, 1_001, TEST_WNC, &[]));
    let unknown = build_block(UNKNOWN_BLOCK_ID, 1, 1_002, TEST_WNC, &[0xde, 0xad, 0xbe]);
    let end_of_meas = build_block(block_ids::END_OF_MEAS, 0, 1_003, TEST_WNC, &[]);

    let mut stream = vec![0xaa, 0xbb, 0xcc];
    stream.extend_from_slice(&receiver_time);
    stream.extend_from_slice(&corrupted_end_of_meas);
    stream.extend_from_slice(&unknown);
    stream.extend_from_slice(&end_of_meas);

    let mut reader = ChunkedReader::new(stream.clone(), 5).sbf_blocks();

    let first = reader.read_block().unwrap().unwrap();
    let SbfBlock::ReceiverTime(time) = first else {
        panic!("expected ReceiverTime");
    };
    assert_eq!(time.tow_ms(), 1_000);
    assert_eq!(time.wnc(), TEST_WNC);
    assert_eq!(time.utc_string(), "2024-03-31T23:59:58Z");
    assert!(time.is_synchronized());

    let second = reader.read_block().unwrap().unwrap();
    let SbfBlock::Unknown { id, rev, data } = second else {
        panic!("expected Unknown block");
    };
    assert_eq!(id, UNKNOWN_BLOCK_ID);
    assert_eq!(rev, 1);
    assert_eq!(data, unknown[8..].to_vec());

    let third = reader.read_block().unwrap().unwrap();
    let SbfBlock::EndOfMeas(block) = third else {
        panic!("expected EndOfMeas");
    };
    assert_eq!(block.tow_ms(), 1_003);
    assert_eq!(block.wnc(), TEST_WNC);

    assert!(reader.read_block().unwrap().is_none());

    let stats = reader.stats();
    assert_eq!(stats.bytes_read, stream.len() as u64);
    assert_eq!(stats.blocks_parsed, 3);
    assert_eq!(stats.crc_errors, 1);
    assert_eq!(stats.parse_errors, 0);
    assert!(stats.bytes_skipped >= 4);
}

#[test]
fn reader_reports_incomplete_final_block() {
    let receiver_time = build_block(
        block_ids::RECEIVER_TIME,
        0,
        2_000,
        TEST_WNC,
        &[24, 4, 1, 0, 0, 0, 18u8, 3],
    );
    let mut truncated_end_of_meas = build_block(block_ids::END_OF_MEAS, 0, 2_001, TEST_WNC, &[]);
    truncated_end_of_meas.truncate(truncated_end_of_meas.len() - 3);

    let mut stream = receiver_time;
    stream.extend_from_slice(&truncated_end_of_meas);

    let mut reader = ChunkedReader::new(stream, 4).sbf_blocks();

    let first = reader.read_block().unwrap().unwrap();
    assert!(matches!(first, SbfBlock::ReceiverTime(_)));

    let err = reader.read_block().unwrap_err();
    let SbfError::IncompleteBlock { needed, have } = err else {
        panic!("expected IncompleteBlock");
    };
    assert_eq!(needed, 16);
    assert!(have >= 2);
}

#[test]
fn reader_reports_known_block_parse_error_and_resumes_at_next_block() {
    let too_short_gps_nav = build_block(block_ids::GPS_NAV, 0, 3_000, TEST_WNC, &[]);
    let end_of_meas = build_block(block_ids::END_OF_MEAS, 0, 3_001, TEST_WNC, &[]);
    let mut stream = too_short_gps_nav;
    stream.extend_from_slice(&end_of_meas);

    let mut reader = Cursor::new(stream).sbf_blocks();

    let error = reader.read_block().unwrap_err();
    assert!(matches!(error, SbfError::ParseError(message) if message == "GPSNav too short"));

    let parsed = reader.read_block().unwrap().unwrap();
    assert!(matches!(parsed, SbfBlock::EndOfMeas(_)));
    assert!(reader.read_block().unwrap().is_none());

    let stats = reader.stats();
    assert_eq!(stats.blocks_parsed, 1);
    assert_eq!(stats.parse_errors, 1);
    assert_eq!(stats.bytes_skipped, 0);
}

#[test]
fn reader_resumes_after_unsupported_short_record_without_crc_validation() {
    // Use the same short legacy record and subsequent measurement marker as
    // the CRC-enabled test. Without CRC validation, retain silent recovery.
    let short_record = build_block(block_ids::GPS_NAV, 0, 3_000, TEST_WNC, &[]);
    let short_len = short_record.len() as u64;
    let mut stream = short_record;
    stream.extend_from_slice(&build_block(
        block_ids::END_OF_MEAS,
        0,
        3_001,
        TEST_WNC,
        &[],
    ));

    let mut reader = ChunkedReader::new(stream, 5)
        .sbf_blocks()
        .validate_crc(false);
    let parsed = reader.read_block().unwrap().unwrap();
    let SbfBlock::EndOfMeas(block) = parsed else {
        panic!("expected EndOfMeas");
    };
    assert_eq!(block.tow_ms(), 3_001);
    assert!(reader.read_block().unwrap().is_none());
    let stats = reader.stats();
    assert_eq!(stats.blocks_parsed, 1);
    assert_eq!(stats.parse_errors, 1);
    assert_eq!(stats.crc_errors, 0);
    assert_eq!(stats.bytes_skipped, short_len);
}

#[test]
fn repository_gps_nav_fixture_parses_at_its_declared_length() {
    // First GPSNav block from SbfParser/sbf_files/all_blocks_0000.sbf.
    let fixture = decode_hex(concat!(
        "2440b64003178c00805243173f0901ff3f0101000000e503e5e500ff000020b2",
        "e00a06000000000000005c2db0b08c3900a015c200b8c430000080f4b60adc3f",
        "0000f4b5000000405491413f00b828370000e0e5b921b440e00a06000000a033",
        "00008051414be43f0000b032000000a02b8bd33f00a836430000008c00f7af3f",
        "006e31b10080caae3f013f01"
    ));
    assert_eq!(fixture.len(), 140);

    let mut reader = Cursor::new(fixture).sbf_blocks();
    let block = reader.read_block().unwrap().unwrap();
    let SbfBlock::GpsNav(gps_nav) = block else {
        panic!("expected GPSNav");
    };
    assert_eq!(gps_nav.prn, 1);
    assert_eq!(gps_nav.wn, 319);
    assert_eq!(gps_nav.iode2, 229);
    assert_eq!(gps_nav.iode3, 229);
    assert!(reader.read_block().unwrap().is_none());
}

#[test]
fn repository_geo_service_level_fixture_respects_reserved_byte() {
    // GEOServiceLevel block from SbfParser/sbf_files/large_0000.sbf.
    let fixture = decode_hex("24403e4b1d17200018993b183d09880000000000000f01084814d8ff28000101");
    assert_eq!(fixture.len(), 32);

    let mut reader = Cursor::new(fixture).sbf_blocks();
    let block = reader.read_block().unwrap().unwrap();
    let SbfBlock::GeoServiceLevel(service) = block else {
        panic!("expected GEOServiceLevel");
    };
    assert_eq!(service.prn, 136);
    assert_eq!(service.iods, 0);
    assert_eq!(service.n, 1);
    assert_eq!(service.sb_length, 8);
    assert_eq!(service.regions.len(), 1);
    assert_eq!(service.regions[0].latitude1, 72);
    assert_eq!(service.regions[0].latitude2, 20);
    assert_eq!(service.regions[0].longitude1, -40);
    assert_eq!(service.regions[0].longitude2, 40);
    assert_eq!(service.regions[0].region_shape, 1);
    assert!(reader.read_block().unwrap().is_none());
}

/// A `Read` that replays a scripted sequence of results, including transient
/// `WouldBlock` errors, to emulate a non-blocking source.
struct FlakyReader {
    chunks: std::collections::VecDeque<io::Result<Vec<u8>>>,
}

impl FlakyReader {
    fn new(chunks: Vec<io::Result<Vec<u8>>>) -> Self {
        Self {
            chunks: chunks.into_iter().collect(),
        }
    }
}

impl Read for FlakyReader {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        match self.chunks.pop_front() {
            Some(Ok(data)) => {
                let n = data.len().min(buf.len());
                buf[..n].copy_from_slice(&data[..n]);
                if n < data.len() {
                    self.chunks.push_front(Ok(data[n..].to_vec()));
                }
                Ok(n)
            }
            Some(Err(e)) => Err(e),
            None => Ok(0),
        }
    }
}

#[test]
fn reader_signals_would_block_then_resumes() {
    let block = build_block(
        block_ids::RECEIVER_TIME,
        0,
        5_000,
        TEST_WNC,
        &[24, 3, 31, 23, 59, 58, 18u8, 4],
    );
    let mid = block.len() / 2;
    let first = block[..mid].to_vec();
    let second = block[mid..].to_vec();

    let mut reader = FlakyReader::new(vec![
        Err(io::Error::from(io::ErrorKind::WouldBlock)),
        Ok(first),
        Err(io::Error::from(io::ErrorKind::WouldBlock)),
        Ok(second),
    ])
    .sbf_blocks();

    // No data available yet -> WouldBlock, not end of stream.
    assert!(matches!(reader.read_block(), Err(SbfError::WouldBlock)));
    // Partial block buffered, then WouldBlock again mid-block.
    assert!(matches!(reader.read_block(), Err(SbfError::WouldBlock)));
    // Remaining bytes arrive -> the block completes.
    let parsed = reader.read_block().unwrap().unwrap();
    assert!(matches!(parsed, SbfBlock::ReceiverTime(_)));
    // Source now returns Ok(0) -> genuine end of stream.
    assert!(reader.read_block().unwrap().is_none());
}

#[test]
fn reader_skips_bounded_garbage_with_no_sync() {
    const GARBAGE: usize = 10_000;
    // 0x00 bytes contain no 0x24 0x40 sync, so the reader must traverse the whole
    // run via the no-sync branch without losing the following block.
    let mut stream = vec![0u8; GARBAGE];
    let block = build_block(block_ids::END_OF_MEAS, 0, 7_000, TEST_WNC, &[]);
    stream.extend_from_slice(&block);

    let mut reader = Cursor::new(stream).sbf_blocks();
    let parsed = reader.read_block().unwrap().unwrap();
    assert!(matches!(parsed, SbfBlock::EndOfMeas(_)));
    assert!(reader.read_block().unwrap().is_none());

    let stats = reader.stats();
    assert_eq!(stats.blocks_parsed, 1);
    assert_eq!(stats.bytes_skipped, GARBAGE as u64);
}

#[test]
fn invalid_length_cannot_hide_the_next_frame() {
    let mut data = vec![0x24, 0x40, 0, 0, 1, 0, 255, 255];
    data.extend(build_block(block_ids::END_OF_MEAS, 0, 77, TEST_WNC, &[]));
    for size in [1, 4, 8, 64] {
        let mut r = SbfReader::with_capacity(ChunkedReader::new(data.clone(), size), size);
        assert!(matches!(r.next(), Some(Ok(SbfBlock::EndOfMeas(_)))));
        assert_eq!(r.stats().bytes_skipped, 8);
        assert_eq!(r.stats().parse_errors, 1);
        assert!(r.next().is_none());
    }
}

#[test]
fn iterator_reports_truncation_once_and_explicit_reads_can_resume() {
    let block = build_block(block_ids::END_OF_MEAS, 0, 10, TEST_WNC, &[]);
    let mut r = FlakyReader::new(vec![
        Ok(block[..9].to_vec()),
        Ok(vec![]),
        Ok(block[9..].to_vec()),
    ])
    .sbf_blocks();
    assert!(matches!(
        r.next(),
        Some(Err(SbfError::IncompleteBlock {
            needed: 16,
            have: 9
        }))
    ));
    assert!(r.next().is_none());
    assert!(matches!(r.read_block(), Ok(Some(SbfBlock::EndOfMeas(_)))));
}

#[test]
fn malformed_channel_count_is_not_a_partial_success() {
    let block = build_block(
        block_ids::CHANNEL_STATUS,
        0,
        1,
        TEST_WNC,
        &[1, 12, 8, 0, 0, 0],
    );
    assert!(matches!(
        SbfBlock::parse(&block),
        Err(SbfError::ParseError(_))
    ));
}

#[test]
fn slice_stream_and_parallel_recover_in_wire_order() {
    let good = build_block(block_ids::END_OF_MEAS, 0, 10, TEST_WNC, &[]);
    let bad = with_bad_crc(good.clone());
    let typed_error = build_block(block_ids::GPS_NAV, 0, 0, TEST_WNC, &[]);
    let unknown = build_block(UNKNOWN_BLOCK_ID, 7, 12, TEST_WNC, &[0, 255, 36, 64, 0, 3]);
    let pieces: [&[u8]; 7] = [
        &[0, 0, 36],
        &good,
        &bad,
        &typed_error,
        &unknown,
        &good,
        &good[..9],
    ];
    let input = pieces.concat();
    let describe =
        |item: Result<SbfBlock, SbfError>| item.map(|b| b.block_id()).map_err(|e| e.to_string());
    let mut reader = SbfReader::new(input.as_slice());
    let expected: Vec<_> = reader.by_ref().map(describe).collect();
    assert_eq!(expected.len(), 5);
    for width in [1, 2, 3, 7, 8, 9, 13, 15, 31, 53, 97, 128] {
        let mut chunks = SbfReader::with_capacity(ChunkedReader::new(input.clone(), width), width);
        assert_eq!(chunks.by_ref().map(describe).collect::<Vec<_>>(), expected);
        assert_eq!(chunks.stats().crc_errors, 1);
        assert_eq!(chunks.stats().parse_errors, 1);
        assert_eq!(chunks.stats().bytes_skipped, reader.stats().bytes_skipped);
    }
    let mut frames = sbf_tools::SbfSliceReader::new(&input);
    let from_slice: Vec<_> = frames
        .by_ref()
        .map(|res| describe(res.and_then(|f| f.decode())))
        .collect();
    assert_eq!(from_slice, expected);
    assert_eq!(frames.stats().crc_errors, 1);
    assert_eq!(frames.stats().bytes_read, input.len() as u64);
    #[cfg(feature = "parallel")]
    {
        let mut actual = Vec::new();
        let stats = sbf_tools::decode_parallel(&input, |v| actual.push(describe(v)));
        assert_eq!(expected, actual);
        assert_eq!(stats.parse_errors, reader.stats().parse_errors);
        assert_eq!(stats.crc_errors, reader.stats().crc_errors);
        assert_eq!(stats.bytes_skipped, reader.stats().bytes_skipped);
    }
}

#[test]
fn interrupted_reads_do_not_grow_the_stack() {
    let mut interruptions: Vec<_> = (0..50_000)
        .map(|_| Err(io::Error::from(io::ErrorKind::Interrupted)))
        .collect();
    let block = build_block(UNKNOWN_BLOCK_ID, 6, 42, TEST_WNC, &[1, 2, 3, 4]);
    interruptions.push(Ok(block.clone()));
    let mut r = FlakyReader::new(interruptions).sbf_blocks();
    let frame = r.read_frame().unwrap().unwrap();
    assert_eq!(frame.bytes(), block);
    assert_eq!(frame.payload(), &block[8..]);
    assert_eq!(frame.header().block_rev, 6);
    assert_eq!(
        frame.decode().unwrap().unsupported_payload(),
        Some(&block[8..])
    );
}

#[test]
fn maximum_length_and_embedded_sync_survive_small_reads() {
    let frame = build_block(UNKNOWN_BLOCK_ID, 3, 42, TEST_WNC, &[36, 64].repeat(32759));
    assert_eq!(frame.len(), 65532);
    let mut r = SbfReader::with_capacity(ChunkedReader::new(frame.clone(), 37), 0);
    assert_eq!(r.read_frame().unwrap().unwrap().bytes(), frame);
    assert!(r.read_frame().unwrap().is_none());
    assert_eq!(r.stats().bytes_skipped, 0);
}

#[test]
fn arbitrary_chunks_and_corruption_have_consistent_boundaries() {
    let mut seed = 123456789u32;
    let mut random = || {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        seed
    };
    for _ in 0..160 {
        let mut input = Vec::new();
        for _ in 0..12 {
            for _ in 0..random() % 8 {
                input.push(random() as u8);
            }
            let mut frame = build_block(
                UNKNOWN_BLOCK_ID,
                (random() % 8) as u8,
                random(),
                TEST_WNC,
                &vec![0x24; random() as usize % 251],
            );
            if random() % 3 == 0 {
                frame[3] ^= 1;
            }
            input.extend(frame);
        }
        input.truncate(input.len() - random() as usize % 27);
        let expected: Vec<_> = sbf_tools::SbfSliceReader::new(&input)
            .map(|f| f.map(|f| f.bytes().to_vec()).map_err(|e| e.to_string()))
            .collect();
        let mut reader = SbfReader::with_capacity(
            ChunkedReader::new(input, 1 + random() as usize % 40),
            1 + random() as usize % 64,
        );
        for item in expected {
            assert_eq!(
                reader
                    .read_frame()
                    .map(|f| f.unwrap().bytes().to_vec())
                    .map_err(|e| e.to_string()),
                item
            );
        }
    }
}

#[cfg(feature = "parallel")]
#[test]
fn parallel_reader_recovers_after_a_corrupt_run_and_embedded_boundary() {
    let good = build_block(block_ids::END_OF_MEAS, 0, 10, TEST_WNC, &[]);
    let bad = with_bad_crc(good.clone());
    let mut input = bad.repeat(4500);
    input.extend(with_bad_crc(build_block(
        UNKNOWN_BLOCK_ID,
        2,
        1,
        TEST_WNC,
        &good,
    )));
    input.extend(&good);
    let mut stream = SbfReader::new(input.as_slice());
    let expected = stream
        .by_ref()
        .map(|b| b.unwrap().block_id())
        .collect::<Vec<_>>();
    let mut actual = Vec::new();
    let stats = sbf_tools::decode_parallel(&input, |b| actual.push(b.unwrap().block_id()));
    assert_eq!(actual, expected);
    assert_eq!(stats.blocks_parsed, 2);
    assert_eq!(stats.crc_errors, 4501);
    assert_eq!(stats.bytes_skipped, stream.stats().bytes_skipped);
    assert_eq!(stats.parse_errors, stream.stats().parse_errors);
}
