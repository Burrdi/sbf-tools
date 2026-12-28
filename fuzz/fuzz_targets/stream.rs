#![no_main]

use libfuzzer_sys::fuzz_target;
use sbf_tools::{
    crc16_ccitt, Meas3Decoder, Meas3EpochAssembler, SbfFrame, SbfReader, SbfSliceReader,
    BLOCK_CATALOG,
};

fuzz_target!(|data: &[u8]| {
    let mut stream = SbfReader::with_capacity(data, 31);
    let mut frames = SbfSliceReader::new(data);
    let mut assembler = Meas3EpochAssembler::new();
    let mut decoder = Meas3Decoder::new();
    // Drive both readers through EOF. The final call can skip bad frames
    // even when there is no valid frame left to yield.
    loop {
        let frame = match (frames.next(), stream.read_frame()) {
            (None, Ok(None)) => break,
            (Some(Err(a)), Err(b)) => {
                assert_eq!(a.to_string(), b.to_string());
                break;
            }
            (Some(Ok(frame)), Ok(Some(borrowed))) => {
                assert_eq!(frame.bytes(), borrowed.bytes());
                frame
            }
            mismatch => panic!("reader disagreement: {mismatch:?}"),
        };
        if let Ok(block) = frame.decode() {
            if let Ok(epochs) = assembler.push(block) {
                for set in epochs {
                    let _ = decoder.decode_block_set(&set);
                }
            }
        }
    }
    for set in assembler.finish() {
        let _ = decoder.decode_block_set(&set);
    }
    assert_eq!(frames.stats().crc_errors, stream.stats().crc_errors);
    assert_eq!(frames.stats().parse_errors, stream.stats().parse_errors);
    assert_eq!(frames.stats().bytes_skipped, stream.stats().bytes_skipped);
    assert_eq!(frames.stats().bytes_read, stream.stats().bytes_read);
    assert_eq!(frames.stats().blocks_parsed, stream.stats().blocks_parsed);
    assert!(SbfReader::new(data).validate_crc(false).count() <= data.len() / 8 + 1);

    // Get past the framing checks even when the raw input has no valid CRC.
    let Some((&choice, body)) = data.split_first() else {
        return;
    };
    let entry = &BLOCK_CATALOG[choice as usize % BLOCK_CATALOG.len()];
    let rev = body.first().copied().unwrap_or(0) & 7;
    let len = (8 + body.len().min(65524)).next_multiple_of(4);
    let mut raw = vec![0; len];
    raw[..2].copy_from_slice(b"$@");
    raw[4..6].copy_from_slice(&(entry.id | u16::from(rev) << 13).to_le_bytes());
    raw[6..8].copy_from_slice(&(len as u16).to_le_bytes());
    raw[8..8 + body.len().min(65524)].copy_from_slice(&body[..body.len().min(65524)]);
    let crc = crc16_ccitt(&raw[4..]);
    raw[2..4].copy_from_slice(&crc.to_le_bytes());
    let frame = SbfFrame::parse(&raw).unwrap();
    if let Ok(block) = frame.decode() {
        assert_eq!(block.block_id(), entry.id);
        let _ = assembler.push(block);
        for set in assembler.finish() {
            let _ = decoder.decode_block_set(&set);
        }
    }
});
