//! Check reader agreement on a clean recording outside the timing loop.
//! Run from this directory with
//! cargo run --release --example verify --features parallel -- recording.sbf
//!
//! Add the reference feature to check CRC, I/Q words and MeasEpoch values against 0.5.0.
//! The parsed types have no common equality trait. Compare their derived
//! Debug representations, retaining only one set of results per reader.
use sbf_tools::{decode_parallel, SbfReader, SbfSliceReader};
use std::fmt::Write as _;

fn main() {
    let bytes = std::fs::read(std::env::args_os().nth(1).expect("recording path")).unwrap();
    // A non-power-of-two buffer exercises compaction across frame boundaries.
    let mut stream = SbfReader::with_capacity(&bytes[..], 4993);
    let mut slices = SbfSliceReader::new(&bytes);
    let mut offset = 0usize;
    let mut count = 0usize;
    let mut ids = std::collections::BTreeSet::new();
    let mut parallel_fields = String::new();
    let mut stream_fields = String::new();
    let mut slice_fields = String::new();
    #[cfg(feature = "reference")]
    let mut reference = ReferenceCheck::default();
    let stats = decode_parallel(&bytes, |item| {
        let block = item.unwrap();
        let next = stream.next().unwrap().unwrap();
        let f = slices.next().unwrap().unwrap();
        assert_eq!(f.bytes().as_ptr(), bytes[offset..].as_ptr());
        offset += f.bytes().len();
        assert_eq!(block.block_id(), f.header().block_id);
        ids.insert(f.header().block_id);
        #[cfg(feature = "reference")]
        reference.compare(count, &f, &block);
        parallel_fields.clear();
        stream_fields.clear();
        slice_fields.clear();
        write!(parallel_fields, "{block:?}").unwrap();
        write!(stream_fields, "{next:?}").unwrap();
        write!(slice_fields, "{:?}", f.decode().unwrap()).unwrap();
        assert!(
            parallel_fields == stream_fields && stream_fields == slice_fields,
            "decoded fields differ at frame {count}"
        );
        count += 1;
    });
    assert!(count > 0, "empty recording");
    assert!(stream.next().is_none() && slices.next().is_none());
    for st in [&stats, stream.stats(), slices.stats()] {
        assert_eq!(st.blocks_parsed, count as u64);
        assert_eq!(st.bytes_read, bytes.len() as u64);
        assert_eq!(st.bytes_skipped + st.crc_errors + st.parse_errors, 0);
    }
    assert_eq!(offset, bytes.len());
    println!(
        "{count} ordered blocks matched across stream, slice and parallel readers ({} bytes, {} IDs)",
        bytes.len(),
        ids.len()
    );
    #[cfg(feature = "reference")]
    println!(
        "Matched {count} CRCs, {} I/Q words and {} MeasEpoch observations against 0.5.0",
        reference.samples, reference.observations
    );
}

#[cfg(feature = "reference")]
#[derive(Default)]
struct ReferenceCheck {
    samples: u64,
    observations: u64,
}

#[cfg(feature = "reference")]
impl ReferenceCheck {
    fn compare(
        &mut self,
        frame_index: usize,
        frame: &sbf_tools::SbfFrame<'_>,
        block: &sbf_tools::SbfBlock,
    ) {
        use baseline::SbfBlock as Old;
        use sbf_tools::SbfBlock;

        let wire = frame.bytes();
        assert_eq!(
            baseline::crc16_ccitt(&wire[4..]),
            frame.header().crc,
            "CRC at frame {frame_index}"
        );
        match block {
            SbfBlock::BBSamples(new) => {
                let Old::BBSamples(old) = Old::parse(wire).unwrap().0 else {
                    panic!("expected BBSamples at frame {frame_index}");
                };
                assert_eq!(
                    old.tow_delta_seconds().map(f32::to_bits),
                    new.tow_delta_seconds().map(f32::to_bits)
                );
                assert_eq!(old.samples().len(), new.samples().len());
                for (i, (a, b)) in old.samples().iter().zip(new.samples()).enumerate() {
                    assert_eq!(a.raw(), b.raw(), "I/Q at frame {frame_index}, sample {i}");
                }
                self.samples += old.samples().len() as u64;
            }
            SbfBlock::MeasEpoch(new) => {
                let Old::MeasEpoch(old) = Old::parse(wire).unwrap().0 else {
                    panic!("expected MeasEpoch at frame {frame_index}");
                };
                // The two releases have distinct Rust types. Compare the public
                // identifiers and the exact binary values of common observables.
                macro_rules! values {
                    ($m:ident) => {
                        (
                            $m.sat_id.to_svid(),
                            $m.signal_number(),
                            $m.rx_channel(),
                            $m.antenna_id(),
                            $m.pseudorange_m().map(f64::to_bits),
                            $m.carrier_phase_cycles().map(f64::to_bits),
                            $m.doppler_hz_opt().map(f64::to_bits),
                            $m.cn0_dbhz_opt().map(f64::to_bits),
                            $m.lock_time_seconds_opt().map(f64::to_bits),
                        )
                    };
                }
                assert_eq!(old.measurements.len(), new.measurements.len());
                for (i, (a, b)) in old.measurements.iter().zip(&new.measurements).enumerate() {
                    assert_eq!(
                        values!(a),
                        values!(b),
                        "frame {frame_index}, observation {i}"
                    );
                }
                self.observations += old.measurements.len() as u64;
            }
            _ => {}
        }
    }
}
