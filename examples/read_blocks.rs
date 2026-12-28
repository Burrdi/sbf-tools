use std::env;
use std::error::Error;
use std::fs::File;

use sbf_tools::{block_name, SbfReader};

fn main() -> Result<(), Box<dyn Error>> {
    let path = env::args()
        .nth(1)
        .ok_or("usage: cargo run --example read_blocks -- <path-to-file.sbf>")?;

    let file = File::open(&path)?;
    let mut reader = SbfReader::new(file);
    // The ID is 13 bits. Counting by ID distinguishes legacy layouts and
    // unknown numbers that share one display name.
    let mut counts = vec![0u64; 1 << 13];
    while let Some(frame) = reader.read_frame()? {
        counts[frame.header().block_id as usize] += 1;
    }
    for (id, count) in counts.iter().enumerate() {
        if *count > 0 {
            println!("{count:>8}  {id:>4}  {}", block_name(id as u16));
        }
    }
    eprintln!("{:?}", reader.stats());
    Ok(())
}
