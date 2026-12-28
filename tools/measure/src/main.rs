//! Focused single-process measurements on a clean recording. Run with --release.
//! The reference build uses --no-default-features --features reference.
//! With both versions enabled, the reference build takes precedence.
#[cfg(feature = "reference")]
use baseline as sbf_tools;
use sbf_tools::{crc16_ccitt, Meas3BlockSet, Meas3Decoder, SbfBlock, SbfReader};
use std::{fs::File, hint::black_box, io::Cursor, time::Instant};

#[cfg(feature = "allocations")]
mod allocations {
    use std::alloc::{GlobalAlloc, Layout, System};
    use std::hint::black_box;
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};

    #[global_allocator]
    static ALLOCATOR: Counter = Counter;
    struct Counter;
    pub static CALLS: AtomicUsize = AtomicUsize::new(0);
    pub static LIVE: AtomicUsize = AtomicUsize::new(0);
    pub static PEAK: AtomicUsize = AtomicUsize::new(0);

    // SAFETY: all layouts and addresses are forwarded directly to System.
    // The bookkeeping does not allocate or call user code.
    unsafe impl GlobalAlloc for Counter {
        unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
            let p = unsafe { System.alloc(layout) };
            if !p.is_null() {
                record(layout.size());
            }
            p
        }
        unsafe fn dealloc(&self, p: *mut u8, layout: Layout) {
            LIVE.fetch_sub(layout.size(), Relaxed);
            unsafe { System.dealloc(p, layout) };
        }
        unsafe fn realloc(&self, p: *mut u8, old: Layout, new: usize) -> *mut u8 {
            let output = unsafe { System.realloc(p, old, new) };
            if !output.is_null() {
                LIVE.fetch_sub(old.size(), Relaxed);
                record(new);
            }
            output
        }
    }
    fn record(n: usize) {
        CALLS.fetch_add(1, Relaxed);
        PEAK.fetch_max(LIVE.fetch_add(n, Relaxed) + n, Relaxed);
    }

    pub fn profile(name: &str, mut run: impl FnMut() -> usize) {
        let start = LIVE.load(Relaxed);
        PEAK.store(start, Relaxed);
        CALLS.store(0, Relaxed);
        let n = black_box(run());
        let calls = CALLS.load(Relaxed);
        let peak = PEAK.load(Relaxed) - start;
        println!("{name}: {n} results, {calls} allocations, {peak} peak extra heap bytes");
    }
}

fn measure(name: &str, bytes: usize, mut run: impl FnMut() -> usize) {
    if let Some(filter) = std::env::args().nth(2) {
        if !name.contains(&filter) {
            return;
        }
    }
    if bytes == 0 {
        return;
    }
    let expected = black_box(run());
    #[cfg(feature = "allocations")]
    allocations::profile(name, &mut run);
    if cfg!(feature = "allocations") {
        return;
    }
    let mut times = [0.0; 7];
    for time in &mut times {
        let now = Instant::now();
        let mut count = 0;
        loop {
            assert_eq!(black_box(run()), expected);
            count += 1;
            let elapsed = now.elapsed().as_secs_f64();
            if elapsed >= 0.03 {
                *time = elapsed / f64::from(count);
                break;
            }
        }
    }
    times.sort_by(f64::total_cmp);
    println!(
        "{name}: {expected} results, {:.3} ms, {:.2} MiB/s",
        times[3] * 1e3,
        bytes as f64 / 1048576.0 / times[3]
    );
}

fn main() {
    let path = std::env::args_os()
        .nth(1)
        .expect("provide an SBF recording");
    let data = std::fs::read(&path).unwrap();
    println!("SbfBlock size {}", std::mem::size_of::<SbfBlock>());
    #[cfg(all(feature = "default", feature = "reference"))]
    println!(
        "Local SbfBlock size {}",
        std::mem::size_of::<::sbf_tools::SbfBlock>()
    );
    for crc in [true, false] {
        measure(
            if crc {
                "reader CRC"
            } else {
                "reader unchecked"
            },
            data.len(),
            || {
                SbfReader::new(Cursor::new(&data))
                    .validate_crc(crc)
                    .fold(0, |n, b| {
                        black_box(b.unwrap());
                        n + 1
                    })
            },
        );
    }
    measure("file reader CRC", data.len(), || {
        SbfReader::new(File::open(&path).unwrap()).fold(0, |n, b| {
            black_box(b.unwrap());
            n + 1
        })
    });
    #[cfg(not(feature = "reference"))]
    {
        measure("borrowed stream CRC", data.len(), || {
            let mut stream = SbfReader::new(Cursor::new(&data));
            let mut n = 0;
            while let Some(frame) = stream.read_frame().unwrap() {
                black_box(frame);
                n += 1;
            }
            n
        });
        for crc in [true, false] {
            measure(
                if crc { "slice CRC" } else { "slice unchecked" },
                data.len(),
                || {
                    sbf_tools::SbfSliceReader::new(&data)
                        .validate_crc(crc)
                        .fold(0, |n, b| {
                            black_box(b.unwrap());
                            n + 1
                        })
                },
            );
        }
    }
    let noise = vec![0x55u8; 1024 * 1024];
    measure("sync search", noise.len(), || {
        let mut reader = SbfReader::new(Cursor::new(&noise));
        assert!(reader.next().is_none());
        reader.stats().bytes_skipped as usize
    });

    let mut frames = Vec::new();
    let mut rest = data.as_slice();
    while !rest.is_empty() {
        let header = sbf_tools::SbfHeader::parse_from_block(rest).unwrap();
        let (frame, tail) = rest.split_at(header.length as usize);
        frames.push((header.block_id, frame));
        rest = tail;
    }
    measure("CRC per frame", data.len(), || {
        frames
            .iter()
            .map(|(_, bytes)| black_box(crc16_ccitt(&bytes[4..])) as usize)
            .sum()
    });
    for id in [0, 4040, 4000, 4027, 4013] {
        let selected: Vec<_> = frames
            .iter()
            .filter(|(key, _)| id == 0 || id == *key)
            .map(|(_, b)| *b)
            .collect();
        measure(
            &format!("aligned {id}"),
            selected.iter().map(|b| b.len()).sum(),
            || {
                selected.iter().fold(0, |n, b| {
                    black_box(SbfBlock::parse(b).unwrap());
                    n + 1
                })
            },
        );
    }

    // This focused measurement assumes a single antenna and one of each
    // companion per epoch. Pre-decode inputs outside the measured section.
    let mut sets = Vec::new();
    let mut set = Meas3BlockSet::default();
    let mut epoch = None;
    let mut pairs = Vec::new();
    let mut packed = 0;
    for (id, frame) in &frames {
        if !matches!(*id, 4109..=4113 | 4027 | 4000) {
            continue;
        }
        match SbfBlock::parse(frame).unwrap().0 {
            SbfBlock::MeasEpoch(e) => epoch = Some(e),
            SbfBlock::MeasExtra(extra) => {
                if let Some(e) = epoch.take().filter(|e| e.epoch_key() == extra.epoch_key()) {
                    pairs.push((e, extra));
                }
            }
            b => {
                if *id == 4109 && set.ranges.is_some() {
                    sets.push(std::mem::take(&mut set));
                }
                set.insert_block(&b);
                packed += frame.len();
            }
        }
    }
    if set.ranges.is_some() {
        sets.push(set);
    }
    measure("Meas3 decode", packed, || {
        let mut decoder = Meas3Decoder::new();
        sets.iter()
            .filter_map(|set| decoder.decode_block_set(set).ok())
            .map(|e| black_box(e).num_measurements())
            .sum()
    });
    #[cfg(not(feature = "reference"))]
    measure("Meas3 reused", packed, || {
        let mut decoder = Meas3Decoder::new();
        sets.iter()
            .filter_map(|set| {
                decoder
                    .decode_reusing(set)
                    .ok()
                    .map(|e| black_box(e).num_measurements())
            })
            .sum()
    });
    let pair_bytes = frames
        .iter()
        .filter(|(id, _)| matches!(*id, 4027 | 4000))
        .map(|(_, b)| b.len())
        .sum();
    measure("epoch matching", pair_bytes, || {
        pairs
            .iter()
            .map(|(e, x)| {
                #[cfg(feature = "reference")]
                let count = e
                    .measurements
                    .iter()
                    .filter(|m| e.matching_extra_channel(x, m).is_some())
                    .count();
                #[cfg(not(feature = "reference"))]
                let count = e
                    .measurements_with_extra(Some(x))
                    .filter(|(_, m)| m.is_some())
                    .count();
                count
            })
            .sum()
    });
    #[cfg(all(feature = "parallel", not(feature = "reference")))]
    measure("parallel owned CRC", data.len(), || {
        sbf_tools::decode_parallel(&data, |b| {
            black_box(b.unwrap());
        })
        .blocks_parsed as usize
    });
}
