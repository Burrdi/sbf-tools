//! Print decoded observations, continuing after cold-start delta epochs.
use sbf_tools::{block_ids, Meas3BlockSet, Meas3Decoder, Meas3EpochAssembler, SbfReader};
use std::{
    env,
    error::Error,
    fmt,
    fs::File,
    io::{self, BufWriter, Write},
};

fn main() -> Result<(), Box<dyn Error>> {
    let path = env::args()
        .nth(1)
        .ok_or("usage: cargo run --example decode_meas3 -- <path-to-file.sbf>")?;
    let mut assembler = Meas3EpochAssembler::new();
    let mut decoder = Meas3Decoder::new();
    let mut out = BufWriter::new(io::stdout().lock());
    writeln!(
        out,
        "week,tow_ms,antenna,satellite,signal,code_m,phase_cycles,doppler_hz,cn0_dbhz,lock_ms"
    )?;
    let mut reader = SbfReader::new(File::open(path)?);
    while let Some(frame) = reader.read_frame()? {
        if matches!(
            frame.header().block_id,
            block_ids::MEAS3_RANGES..=block_ids::MEAS3_MP | block_ids::END_OF_MEAS
        ) {
            for set in assembler.push(frame.decode()?)? {
                print_set(&mut decoder, set, &mut out)?;
            }
        }
    }
    for set in assembler.finish() {
        print_set(&mut decoder, set, &mut out)?;
    }
    out.flush()?;
    Ok(())
}

// Empty CSV fields denote missing measurements. Format directly into the buffer.
struct Field<T>(Option<T>);
impl<T: fmt::Display> fmt::Display for Field<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match &self.0 {
            Some(value) => value.fmt(f),
            None => Ok(()),
        }
    }
}

fn print_set(
    decoder: &mut Meas3Decoder,
    set: Meas3BlockSet,
    out: &mut impl Write,
) -> io::Result<()> {
    match decoder.decode_reusing(&set) {
        Err(err) => eprintln!(
            "Skipping epoch {:?} at {:?} ms ({err})",
            set.wnc(),
            set.tow_ms()
        ),
        Ok(epoch) => {
            for sat in &epoch.satellites {
                for m in &sat.measurements {
                    writeln!(
                        out,
                        "{},{},{},{},{},{},{},{},{},{}",
                        epoch.wnc(),
                        epoch.tow_ms(),
                        epoch.antenna_id,
                        sat.sat_id,
                        m.signal_type,
                        Field(m.pseudorange_m()),
                        Field(m.carrier_phase_cycles()),
                        Field(m.doppler_hz()),
                        Field(m.cn0_dbhz()),
                        Field(m.lock_time_ms())
                    )?;
                }
            }
        }
    }
    Ok(())
}
