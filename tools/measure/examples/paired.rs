//! Compare aligned parsing in a single process using exactly the same frame addresses.
use std::{hint::black_box, time::Instant};
fn time(bytes: usize, mut parse: impl FnMut()) -> f64 {
    let start = Instant::now();
    let mut passes = 0;
    loop {
        parse();
        passes += 1;
        let seconds = start.elapsed().as_secs_f64();
        if seconds >= 0.075 {
            return bytes as f64 / 1048576.0 * f64::from(passes) / seconds;
        }
    }
}
fn median(values: &mut [f64]) -> f64 {
    values.sort_by(f64::total_cmp);
    (values[values.len() / 2 - 1] + values[values.len() / 2]) / 2.0
}
fn main() {
    let path = std::env::args_os().nth(1).expect("recording path");
    let id: u16 = std::env::args()
        .nth(2)
        .unwrap_or_else(|| "4040".into())
        .parse()
        .unwrap();
    let data = std::fs::read(path).unwrap();
    let mut frames = Vec::new();
    let mut reader = sbf_tools::SbfSliceReader::new(&data);
    for frame in reader.by_ref() {
        let frame = frame.unwrap();
        if id == 0 || frame.header().block_id == id {
            frames.push(frame.bytes());
        }
    }
    assert_eq!(reader.stats().bytes_skipped, 0);
    assert!(!frames.is_empty());
    let bytes = frames.iter().map(|b| b.len()).sum();
    println!("{} frames, {} bytes", frames.len(), bytes);
    let old = || {
        for frame in &frames {
            black_box(baseline::SbfBlock::parse(frame).unwrap());
        }
    };
    let new = || {
        for frame in &frames {
            black_box(sbf_tools::SbfBlock::parse(frame).unwrap());
        }
    };
    old();
    new();
    let mut prev = [0.0; 16];
    let mut next = [0.0; 16];
    let mut ratios = [0.0; 16];
    for n in 0..ratios.len() {
        let (a, b) = if n % 2 == 0 {
            (time(bytes, old), time(bytes, new))
        } else {
            let b = time(bytes, new);
            (time(bytes, old), b)
        };
        prev[n] = a;
        next[n] = b;
        ratios[n] = b / a;
        println!("{} {a:.2} {b:.2} {:.3}", n + 1, ratios[n]);
    }
    println!(
        "MiB/s {:.2} -> {:.2}, median paired {:.3}x",
        median(&mut prev),
        median(&mut next),
        median(&mut ratios)
    );
}
