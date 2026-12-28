use std::env;
use std::error::Error;
use std::fs::File;
use std::io::{self, BufWriter, Write};

use sbf_tools::{block_ids, MeasEpochBlock, MeasExtraBlock, SbfBlock, SbfReader};

#[derive(Default)]
struct EpochBundle {
    epoch: Option<MeasEpochBlock>,
    extra: Option<MeasExtraBlock>,
}

fn main() -> Result<(), Box<dyn Error>> {
    let path = env::args()
        .nth(1)
        .ok_or("usage: cargo run --example decode_meas_epoch -- <path-to-file.sbf>")?;
    let mut reader = SbfReader::new(File::open(path)?);
    let mut current_key: Option<(u16, u32)> = None;
    let mut bundle = EpochBundle::default();

    let mut out = BufWriter::new(io::stdout().lock());
    while let Some(frame) = reader.read_frame()? {
        if !matches!(
            frame.header().block_id,
            block_ids::MEAS_EPOCH | block_ids::MEAS_EXTRA | block_ids::END_OF_MEAS
        ) {
            continue;
        }
        let block = frame.decode()?;
        if let SbfBlock::MeasEpoch(epoch) = &block {
            if epoch.is_scrambled() {
                if current_key != epoch.epoch_key() {
                    emit_bundle(&mut bundle, &mut out)?;
                    current_key = None;
                }
                eprintln!(
                    "Skipping scrambled MeasEpoch (WNc={}, TOW={})",
                    epoch.wnc(),
                    epoch.tow_ms()
                );
                continue;
            }
        }
        let key = match &block {
            SbfBlock::MeasEpoch(value) => value.epoch_key(),
            SbfBlock::MeasExtra(value) => value.epoch_key(),
            _ => None,
        };
        if key.is_none() && matches!(&block, SbfBlock::MeasEpoch(_) | SbfBlock::MeasExtra(_)) {
            emit_bundle(&mut bundle, &mut out)?;
            current_key = None;
            if let SbfBlock::MeasEpoch(epoch) = block {
                bundle.epoch = Some(epoch);
                emit_bundle(&mut bundle, &mut out)?;
            }
            continue;
        }

        if let Some(key) = key {
            if current_key.is_some() && current_key != Some(key) {
                emit_bundle(&mut bundle, &mut out)?;
            }
            current_key = Some(key);
        }

        match block {
            SbfBlock::MeasEpoch(value) => bundle.epoch = Some(value),
            SbfBlock::MeasExtra(value) => bundle.extra = Some(value),
            SbfBlock::EndOfMeas(_) => {
                emit_bundle(&mut bundle, &mut out)?;
                current_key = None;
            }
            _ => {}
        }
    }

    emit_bundle(&mut bundle, &mut out)?;
    out.flush()?;
    Ok(())
}

fn emit_bundle(bundle: &mut EpochBundle, out: &mut impl Write) -> io::Result<()> {
    let Some(epoch) = bundle.epoch.take() else {
        bundle.extra = None;
        return Ok(());
    };

    for (measurement, extra) in epoch.measurements_with_extra(bundle.extra.as_ref()) {
        let refined_cn0_dbhz = measurement.cn0_dbhz_opt().map(|cn0| {
            cn0 + extra
                .and_then(|channel| channel.cn0_high_res_dbhz_offset())
                .unwrap_or(0.0)
        });

        writeln!(out,
            "WNc={} TOW={} satellite={} signal={} antenna={} channel={} PR={:?}m L={:?}cycles D={:?}Hz CN0={:?}dB-Hz raw={:?}",
            epoch.wnc(),
            epoch.tow_ms(),
            measurement.sat_id,
            measurement.signal_type,
            measurement.antenna_id(),
            measurement.rx_channel(),
            measurement.pseudorange_m(),
            measurement.carrier_phase_cycles(),
            measurement.doppler_hz_opt(),
            refined_cn0_dbhz,
            measurement.raw(),
        )?;
    }

    bundle.extra = None;
    Ok(())
}
