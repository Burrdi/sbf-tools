# SBF Tools

[![crates.io](https://img.shields.io/crates/v/sbf-tools.svg)](https://crates.io/crates/sbf-tools)
[![docs.rs](https://docs.rs/sbf-tools/badge.svg)](https://docs.rs/sbf-tools)

`sbf-tools` is a parse-only Rust library for Septentrio Binary Format (SBF)
recordings and live receiver streams. CRC checking is enabled by default.
It supports typed decoding, borrowed frames and stateful GNSS measurements.

[Supported blocks](#supported-blocks) | [Migration guide and release notes](https://github.com/Burrdi/sbf-tools/blob/main/CHANGELOG.md)

## Installation

```toml
[dependencies]
sbf-tools = "0.6"
```

The minimum supported Rust version is 1.88. Import the crate as `sbf_tools`.
Optional features can be combined.

| Feature | What it enables |
|---|---|
| `serde` | Serialize and deserialize owned blocks, headers, shared types, observation results and reader statistics. |
| `parallel` | Decode in-memory recordings with Rayon and deliver results to a callback in wire order. |

The default build has no worker pool. On x86-64 the CRC implementation
selects PCLMULQDQ and SSSE3 at runtime on supported CPUs. Short inputs and
other platforms use portable Rust. Both paths implement the same SBF checksum.

## Choosing a reader

| Input and task | API |
|---|---|
| File or serial port, decode every block | `SbfReader::new(source)` |
| File or serial port, filter by ID first | `SbfReader::read_frame()` |
| Byte slice containing a recording | `SbfSliceReader::new(bytes)` |
| One aligned frame, check CRC | `SbfFrame::parse(bytes)` |
| One aligned block, already checked | `SbfBlock::parse(bytes)` |
| In-memory recording, independent block decoding | `decode_parallel(bytes, callback)` |

## Quick start

```rust,no_run
use std::fs::File;

use sbf_tools::{SbfBlock, SbfReader};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let file = File::open("data.sbf")?;

    for block in SbfReader::new(file) {
        match block? {
            SbfBlock::PvtGeodetic(pvt) => {
                if let (Some(lat), Some(lon), Some(height)) =
                    (pvt.latitude_deg(), pvt.longitude_deg(), pvt.height_m())
                {
                    println!("PVT {lat:.6} {lon:.6} {height:.2} m");
                }
            }
            SbfBlock::ReceiverTime(time) => {
                if time.is_synchronized() {
                    println!("UTC {}", time.utc_string());
                }
            }
            other => {
                println!("{}", other.name());
            }
        }
    }

    Ok(())
}
```

## Reader API

`SbfReader<R: Read>` is an iterator. Use `read_block()` for explicit control over EOF
and non-blocking input. `SbfReadExt::sbf_blocks()` constructs a reader from any `Read` source.

The quick start stops at the first returned error. To skip a known block that failed
decoding and continue reading a file, handle `ParseError` separately:

```rust,no_run
use std::fs::File;

use sbf_tools::{SbfError, SbfReadExt};

fn main() -> Result<(), SbfError> {
    let mut reader = File::open("data.sbf")?.sbf_blocks();
    for result in reader.by_ref() {
        match result {
            Ok(block) => println!("{}", block.name()),
            Err(SbfError::ParseError(message)) => eprintln!("Skipped block: {message}"),
            Err(error) => return Err(error),
        }
    }
    println!("{:?}", reader.stats());
    Ok(())
}
```

CRC mismatches are counted and skipped internally. With `.validate_crc(false)`, a typed
parser failure is counted and the reader scans for the next sync marker without trusting
the failed block's declared length.

For an in-memory buffer starting at a sync marker, `SbfBlock::parse(data)` returns the
first block and its length in bytes. Pass `&data[consumed..]` to parse the next block.
This lower-level API does not check the CRC or scan for sync.

### Borrowed frames

Use the original frame for lossless storage. `bytes()` includes sync, CRC,
revision, unknown fields and any padding. `payload()` starts after the
eight-byte header. `decode()` creates an owned block without recomputing the CRC.

```rust
use sbf_tools::{block_ids, SbfResult, SbfSliceReader};

fn inspect(data: &[u8]) -> SbfResult<()> {
    for frame in SbfSliceReader::new(data) {
        let frame = frame?;
        match frame.header().block_id {
            block_ids::PVT_GEODETIC => println!("{:?}", frame.decode()?),
            block_ids::BB_SAMPLES => {
                if let Some(view) = frame.bb_samples()? {
                    println!("{} baseband samples", view.words.len());
                }
            }
            _ => {}
        }
    }
    Ok(())
}
```

Use `frame.decode_as::<PvtGeodeticBlock>()?` to decode only positions.
It returns `Some(position)` for a matching frame and `None` for other IDs.
A malformed matching payload returns a parse error. For callers that already
have a header, `SbfBlockParse::parse` takes a slice starting at the CRC and
bounds the built-in parser to `header.length` including the two sync bytes.

A stream frame borrows the read-ahead buffer until the next mutable operation.
A slice frame borrows the input and may outlive the iterator. `read_frame()`
counts complete frames. A later decoding error belongs to the caller. The
owned iterator counts successfully decoded blocks and records typed failures.

With the `parallel` feature, `decode_parallel` checks CRC and decodes owned
blocks in bounded batches. The callback runs on the calling thread in stream
order. Keep the Meas3 decoder in the callback so that reference history stays
ordered. The function returns `ReaderStats`. Parallel decoding needs extra
memory and can cost more than sequential decoding on small records.

```rust
use sbf_tools::decode_parallel;

fn inspect(data: &[u8]) {
    let stats = decode_parallel(data, |result| {
        if let Err(error) = result {
            eprintln!("{error}");
        }
    });
    println!("{} blocks decoded", stats.blocks_parsed);
}
```

## Examples

Run from the repository root with your own recording. The first example
counts frames by ID and reports CRC and framing statistics. The measurement
examples decode only their input block types.

```bash
cargo run --release --example read_blocks -- data.sbf
cargo run --release --example decode_meas_epoch -- data.sbf
cargo run --release --example decode_meas3 -- data.sbf
```

## Positions and navigation

Use `mode()` and `error()` together or call `has_fix()` on a PVT solution.
`is_2d_fix()` and `is_3d_fix()` also check the mode's height flag. The raw
mode includes separate flags for static initialization and assumed height.
Integrated GNSS/INS blocks have their own mode codes. When a separate GNSS
solution is present, `gnss_mode()` decodes it independently.

Optional physical values return `None` for the SBF do-not-use marker,
non-finite input or overflow. Standard deviations also require a nonnegative
variance. The receiver's raw fields remain available through the original
frame. In navigation messages, orbital angles and their rates use semi-circles
and semi-circles per second. Angular harmonic corrections use radians.
Check field documentation before converting units.

For `ExtSensorMeas`, use `measurement()` to select the sensor's data layout.
Velocity reports three components and three standard deviations. Sensor
information carries a raw temperature and sequence number. `raw_data()`
preserves all 24 bytes for every type, including reserved fields.

## MeasEpoch observables

`MeasEpoch` measurements preserve their original Type1 or Type2 wire fields through
`SatelliteMeasurement::raw()` and expose decoded observables in physical units:

```rust
use sbf_tools::{MeasEpochMeasurementRaw, SbfBlock};

fn inspect(block: &SbfBlock) {
    let SbfBlock::MeasEpoch(epoch) = block else {
        return;
    };

    for measurement in &epoch.measurements {
        println!(
            "{} {} PR={:?}m L={:?}cycles D={:?}Hz raw={:?}",
            measurement.sat_id,
            measurement.signal_type,
            measurement.pseudorange_m(),
            measurement.carrier_phase_cycles(),
            measurement.doppler_hz_opt(),
            measurement.raw(),
        );

        if let MeasEpochMeasurementRaw::Type2(raw) = measurement.raw() {
            println!("signed code-offset MSB={}", raw.code_offset_msb());
        }
    }
}
```

Type2 measurements use the parent Type1 pseudorange and Doppler to reconstruct absolute
observations. Carrier phase uses each signal's own pseudorange and wavelength. The optional
accessors return `None` for do-not-use values or missing inputs.

GLONASS FDMA signals use the parent Type1 frequency number (supported channels −7 through +6).
If the channel is unavailable or unsupported, frequency-dependent values are unavailable, but
the raw fields, valid pseudoranges and absolute Type1 Doppler remain accessible.

Use `epoch.measurements_with_extra(Some(&extra))` to match all observations
in one pass by week, time, antenna, receiver channel and signal. The iterator
keeps measurement order and selects the first duplicate. For one observation,
`matching_extra_channel()` performs a direct search. Missing week or time
values never match. `MeasExtraBlock::num_channels()` gives the decoded count
even when the byte-sized field `n` wraps.

## Meas3

`Meas3Ranges` is only one piece of a complete Meas3 epoch. To recover code, carrier, C/N0,
Doppler, lock time, and the companion post-processing and multipath fields, collect the matching
Meas3 blocks for one epoch and feed them to `Meas3Decoder`.

```rust
use sbf_tools::{Meas3BlockSet, Meas3Decoder, SbfError};

fn print_epoch(decoder: &mut Meas3Decoder, blocks: &Meas3BlockSet) -> Result<(), SbfError> {
    let decoded = decoder.decode_block_set(blocks)?;
    println!(
        "antenna {}: {} satellites, {} measurements",
        decoded.antenna_id,
        decoded.num_satellites(),
        decoded.num_measurements()
    );
    Ok(())
}
```

The public mosaic reference guide does not publish the packed `Meas3` payload layout. The decoder
in this crate follows the C implementation shipped with Septentrio RxTools.

For streaming, use `Meas3EpochAssembler::push(block)` and process each returned
set. The assembler accepts companions in any order within a time stamp,
groups by week, time and antenna, and flushes on a time change or `EndOfMeas`.
Call `finish()` at EOF. A repeated companion replaces the previous one.
Missing ranges produce a decoder error.

`decode_reusing(&set)` lends an epoch from the decoder and reuses its buffers.
`decode_block_set(&set)` returns an independently owned epoch. Both need the
reference epoch for the same antenna and interval. A recording may begin
with deltas. Report those errors and continue to the next reference.
Call `reset()` when changing receivers or seeking to an unrelated recording.
Scrambled payloads remain available as bytes.

A valid measurement record can have missing observables. When a carrier
is unknown, `carrier_phase_cycles()` and dependent Doppler values return
`None`. A delta also needs the relevant reference phases and matching
FDMA channel. Independent code and C/N0 values remain available.

## Block parsing notes

- SBF sync bytes are `0x24 0x40`.
- CRC validation is enabled by default. If a CRC fails, `SbfReader` counts it, skips forward, and
  keeps scanning for the next valid sync.
- Variable-length blocks such as `MeasEpoch`, `MeasExtra`, `ChannelStatus`, `InputLink`,
  `OutputLink`, `LBandTrackerStatus`, `LBandBeams`, `DiskStatus`, and `P2PPStatus` are parsed
  from their sub-block length fields.
- Padding bytes at the end of a block are ignored.
- Revisions are handled where the layout actually changes. For example, blocks such as
  `ReceiverStatus`, `DynDNSStatus`, and `DiskStatus` expose revision-specific fields when the
  data is present.
- When the receiver uses a documented do-not-use value, accessors return `None` instead of the raw
  sentinel where that makes sense. For `NrSV`, `255` means unavailable. `num_satellites_opt()`
  returns `None`, `num_satellites_raw()` returns the wire value, and `num_satellites()` returns `0`
  for unavailable so it is safe for counts and UI display.
- In `DopBlock`, the SBF `DOP` table uses `0` for unavailable `NrSV` and `PDOP`/`TDOP`/`HDOP`/`VDOP`.
  Use `pdop_opt()`, `tdop_opt()`, `hdop_opt()`, `vdop_opt()`, and `gdop_opt()` when the unavailable
  state matters. The numeric DOP helpers return `0.0` for unavailable values, while `*_raw()` returns
  the wire value.
- `MeasEpoch` and `MeasExtra` keep raw measurement fields available and add `*_opt()` helpers for
  documented sentinels such as CN0 `255`, Doppler `-2147483648`, lock time DNU values, and tracking
  variance `65535`.
- `ChannelStatus` uses `azimuth_deg_opt()` and `elevation_deg_opt()` for unavailable azimuth `511`
  and elevation `-128`. The numeric helpers return `0.0` for those unavailable fields.
- Some blocks are public in name but not in field layout. `PVTSupportA` is kept as a named raw
  payload wrapper for that reason.
- `fallback_name(id)` is a compatibility alias for `block_name(id)`.

## Raw vs scaled values

Not every block exposes both raw and scaled accessors, but the crate tries to do so where the SBF
format uses compact integer storage with a published scale factor.

```rust
use sbf_tools::DopBlock;

fn example(dop: &DopBlock) {
    let pdop_raw: u16 = dop.pdop_raw();
    let pdop: Option<f32> = dop.pdop_opt();

    println!("raw={pdop_raw}, scaled={pdop:?}");
}
```

A few common patterns in the API:

- `DopBlock` exposes raw DOP integers, `Option` scaled values, and legacy numeric helpers that return
  `0.0` when the corresponding raw value is unavailable.
- Measurement and channel-status blocks follow the same pattern for documented unavailable numeric
  fields: use `*_opt()` for validity-aware values and `*_raw()` where a raw accessor exists.
- Visibility and base-vector blocks keep raw azimuth/elevation fields internally and expose degree
  accessors such as `azimuth_deg()` and `elevation_deg()`.
- PVT, covariance, and attitude blocks expose unit-ready accessors like `latitude_deg()`,
  `height_m()`, `heading_deg()`, `corr_age_seconds()`, or standard deviations derived from
  covariance fields.
- `MeasEpoch` and `Meas3` surface measurements in physical units directly through helpers such as
  `cn0_dbhz()`, `doppler_hz()`, `pseudorange_m()`, and `carrier_phase_cycles()`.

## Common scaling factors

The same conversions show up repeatedly across SBF blocks. The exact accessor name varies by block,
but these are the ones you will run into most often:

- TOW: milliseconds in the wire format, seconds through `tow_seconds()`
- DOP values: `raw * 0.01`, except raw `0` means unavailable in the `DOP` and `PosCart` blocks
- Azimuth and elevation in visibility/vector blocks: `raw * 0.01` degrees
- Accuracy and correction age fields in many PVT-related blocks: `raw * 0.01`
- `MeasEpoch` Type1 Doppler: `raw * 0.0001` Hz. Type2 adds the scaled offset to the
  parent Doppler multiplied by the Type2-to-Type1 carrier frequency ratio.
- `MeasEpoch` CN0: `raw * 0.25`, with a `+10 dB` offset for most signals and no offset for
  GPS `L1P/L2P`
- `Meas3Ranges` CN0: integer dB-Hz, with fractional refinement from `Meas3CN0HiRes`
- `BBSamples` I/Q words: packed signed 8-bit `I` and `Q` values inside each `u16`

The main thing to keep in mind is that there is no single global scaling rule for SBF. Use the
block-specific accessor if it exists.

## Recovery and buffering

The default stream buffer is 64 KiB. `SbfReader::with_capacity` changes the
initial size. A smaller buffer grows to hold a frame when necessary.

| Condition | Default stream behavior |
|---|---|
| Invalid length or bad CRC | Count the error and resume scanning after the failed sync byte. |
| Valid CRC, payload fails typed parsing | Consume that frame and report the error. Continue with the next block. |
| Short read or interrupted read | Keep buffered bytes and retry. |
| Non-blocking source has no data | `read_block()` and `read_frame()` return `WouldBlock`. Retry when data is available. |
| EOF after a sync pair and an incomplete frame | Return `IncompleteBlock`. The iterator reports it once. Explicit reads can resume when more data arrives. |
| Clean EOF | Return `Ok(None)`. |

With `validate_crc(false)`, a failed typed parse causes the owned reader
to rescan from the next byte. Only use this setting on trusted data.
`stats()` reports bytes, blocks and errors. `reset_stats()` clears counters
without discarding buffered input.

## Supported blocks

`sbf-tools` recognizes **229 block IDs** across **290 ID and revision
combinations**, including legacy receivers. Look up a name with
`block_name(id)` or inspect `BLOCK_CATALOG` for revision and decoding details.
Several generations share a block name, so use the wire ID to identify the layout.
Include a wildcard when matching `SbfBlock` variants.

| Representation | IDs | What the decoder returns |
|---|---:|---|
| Typed | 224 | Structured fields. Navigation words, status bits and receiver-defined arrays may retain their raw values. |
| Partial | 3 | Known fields and the remaining bytes for `PVTSupport`, `ExtSensorInfo` and `ExtSensorStatus`. |
| Opaque | 2 | A named time and payload wrapper for `PVTSupportA` and `SbfBlock::KnownOpaque` for `FugroDDS`. |

Unknown IDs retain the ID, revision and payload in `SbfBlock::Unknown`.
For lossless storage, keep `SbfFrame::bytes()`. Owned blocks can omit
padding, reserved bits and extensions in newer revisions. Scrambled
measurement payloads remain encoded.

<details>
<summary>All block IDs, names, revisions and representations</summary>

| ID | Block | Revisions | Representation |
|---:|---|---|---|
| 4000 | MeasExtra | 0..=3 | Typed |
| 4001 | DOP | 0 | Typed |
| 4002 | GALNav | 0 | Typed |
| 4003 | GALAlm | 0 | Typed |
| 4004 | GLONav | 0..=1 | Typed |
| 4005 | GLOAlm | 0 | Typed |
| 4006 | PVTCartesian | 0..=3 | Typed |
| 4007 | PVTGeodetic | 0..=3 | Typed |
| 4008 | PVTSatCartesian | 0..=1 | Typed |
| 4009 | PVTResiduals_v2 | 0..=1 | Typed |
| 4010 | TURHPCAInfo | 0 | Typed |
| 4011 | RAIMStatistics_v2 | 0 | Typed |
| 4012 | SatVisibility | 0..=1 | Typed |
| 4013 | ChannelStatus | 0 | Typed |
| 4014 | ReceiverStatus | 0..=1 | Typed |
| 4015 | Commands | 0 | Typed |
| 4016 | CorrPeakSample | 0 | Typed |
| 4017 | GPSRawCA | 0 | Typed |
| 4018 | GPSRawL2C | 0 | Typed |
| 4019 | GPSRawL5 | 0 | Typed |
| 4020 | GEORawL1 | 0 | Typed |
| 4021 | GEORawL5 | 0 | Typed |
| 4022 | GALRawFNAV | 0 | Typed |
| 4023 | GALRawINAV | 0 | Typed |
| 4024 | GALRawCNAV | 0 | Typed |
| 4025 | GALRawGNAV | 0 | Typed |
| 4026 | GLORawCA | 0 | Typed |
| 4027 | MeasEpoch | 0..=1 | Typed |
| 4028 | BaseVectorGeod | 0 | Typed |
| 4029 | GALRawGNAVe | 0 | Typed |
| 4030 | GALIon | 0 | Typed |
| 4031 | GALUtc | 0 | Typed |
| 4032 | GALGstGps | 0 | Typed |
| 4033 | GALIntegrity | 0 | Typed |
| 4034 | GALSARRLM | 0 | Typed |
| 4035 | TURPVTSatCorrections | 0..=1 | Typed |
| 4036 | GLOTime | 0 | Typed |
| 4037 | ExtEventPVTCartesian | 0..=3 | Typed |
| 4038 | ExtEventPVTGeodetic | 0..=3 | Typed |
| 4039 | SysTimeOffset | 0..=1 | Typed |
| 4040 | BBSamples | 0 | Typed |
| 4041 | TURStatus | 0..=2 | Typed |
| 4042 | GPSCNav | 0 | Typed |
| 4043 | BaseVectorCart | 0 | Typed |
| 4044 | PosCart | 0..=1 | Typed |
| 4045 | IntPVAAGeod | 0 | Typed |
| 4046 | IQCorr | 0..=1 | Typed |
| 4047 | CMPRaw | 0 | Typed |
| 4049 | RTCMDatum | 0 | Typed |
| 4050 | ExtSensorMeas | 0 | Typed |
| 4051 | BluetoothStatus | 0 | Typed |
| 4052 | PosLocal | 0 | Typed |
| 4053 | NTRIPClientStatus | 0 | Typed |
| 4054 | WiFiAPStatus | 0 | Typed |
| 4055 | CellularStatus | 0..=2 | Typed |
| 4056 | ExtSensorStatus | 0 | Typed |
| 4057 | ExtSensorSetup | 0..=2 | Typed |
| 4058 | IPStatus | 0..=1 | Typed |
| 4059 | DiskStatus | 0..=1 | Typed |
| 4060 | IntPVCart | 0 | Typed |
| 4061 | IntPVGeod | 0 | Typed |
| 4062 | IntPosCovCart | 0 | Typed |
| 4063 | IntVelCovCart | 0 | Typed |
| 4064 | IntPosCovGeod | 0 | Typed |
| 4065 | IntVelCovGeod | 0 | Typed |
| 4066 | QZSRawL1CA | 0 | Typed |
| 4067 | QZSRawL2C | 0 | Typed |
| 4068 | QZSRawL5 | 0 | Typed |
| 4069 | QZSRawL6 | 0 | Typed |
| 4070 | IntAttEuler | 0..=1 | Typed |
| 4072 | IntAttCovEuler | 0 | Typed |
| 4075 | ASCIIIn | 0 | Typed |
| 4076 | PVTSupport | 0..=1 | Partial |
| 4079 | PVTSupportA | 0 | Opaque |
| 4080 | TURFormat | 0 | Typed |
| 4081 | BDSNav | 0 | Typed |
| 4082 | QualityInd | 0 | Typed |
| 4083 | BatteryStatus | 0..=2 | Typed |
| 4084 | RxComponents | 0 | Typed |
| 4085 | UHFStatus | 0 | Typed |
| 4086 | ISMR | 0 | Typed |
| 4087 | SQMSamples | 0 | Typed |
| 4088 | GNSSNavBits | 0 | Typed |
| 4089 | RIMSHealth | 0 | Typed |
| 4090 | InputLink | 0 | Typed |
| 4091 | OutputLink | 0..=1 | Typed |
| 4092 | RFStatus | 0 | Typed |
| 4093 | NAVICRaw | 0 | Typed |
| 4094 | PosProjected | 0 | Typed |
| 4095 | QZSNav | 0 | Typed |
| 4096 | WiFiClientStatus | 0..=1 | Typed |
| 4097 | EncapsulatedOutput | 0 | Typed |
| 4098 | MeasFullRange | 0..=1 | Typed |
| 4099 | GNSSSymbols | 0 | Typed |
| 4100 | CorrValues | 0 | Typed |
| 4101 | PowerStatus | 0 | Typed |
| 4102 | LogStatus | 0 | Typed |
| 4103 | RxMessage | 0 | Typed |
| 4105 | DynDNSStatus | 0..=2 | Typed |
| 4106 | GISAction | 0 | Typed |
| 4107 | GISStatus | 0 | Typed |
| 4108 | GALNavMonitor | 0 | Typed |
| 4109 | Meas3Ranges | 0 | Typed |
| 4110 | Meas3CN0HiRes | 0 | Typed |
| 4111 | Meas3Doppler | 0 | Typed |
| 4112 | Meas3PP | 0 | Typed |
| 4113 | Meas3MP | 0 | Typed |
| 4115 | SISMeas | 0 | Typed |
| 4116 | QZSAlm | 0 | Typed |
| 4119 | BDSAlm | 0 | Typed |
| 4120 | BDSIon | 0 | Typed |
| 4121 | BDSUtc | 0 | Typed |
| 4122 | NTRIPServerStatus | 0 | Typed |
| 4200 | LBandReceiverStatus | 0 | Typed |
| 4201 | LBandTrackerStatus | 0..=3 | Typed |
| 4202 | LBAS1DecoderStatus | 0..=2 | Typed |
| 4203 | LBAS1Messages | 0 | Typed |
| 4204 | LBandBeams | 0 | Typed |
| 4211 | FugroDDS | 0 | Opaque |
| 4212 | LBandRaw | 0..=1 | Typed |
| 4214 | FugroStatus | 0..=1 | Typed |
| 4215 | CalibrationValues | 0 | Typed |
| 4216 | ExtEventBaseVectCart | 0 | Typed |
| 4217 | ExtEventBaseVectGeod | 0 | Typed |
| 4218 | BDSRawB1C | 0 | Typed |
| 4219 | BDSRawB2a | 0 | Typed |
| 4220 | MultipathMonitor | 0 | Typed |
| 4221 | GPSRawL1C | 0 | Typed |
| 4222 | ExtSensorInfo | 0 | Partial |
| 4223 | ExtSensorStatus | 0 | Partial |
| 4224 | IMUSetup | 0..=1 | Typed |
| 4225 | INSNavCart | 0 | Typed |
| 4226 | INSNavGeod | 0 | Typed |
| 4227 | QZSRawL1C | 0 | Typed |
| 4228 | QZSRawL1S | 0 | Typed |
| 4229 | ExtEventINSNavCart | 0 | Typed |
| 4230 | ExtEventINSNavGeod | 0 | Typed |
| 4231 | OSNMAStatus | 0 | Typed |
| 4232 | PVTGeodeticAuth | 0..=3 | Typed |
| 4233 | INAVmonitor | 0 | Typed |
| 4234 | FOCTURNStatus | 0..=1 | Typed |
| 4235 | TGVFXStatus | 0 | Typed |
| 4236 | RawDataIn | 0 | Typed |
| 4237 | ExtEventAttEuler | 0 | Typed |
| 4238 | P2PPStatus | 0 | Typed |
| 4239 | AuthenticationStatus | 0 | Typed |
| 4240 | Ambiguities | 0 | Typed |
| 4241 | IMUBias | 0 | Typed |
| 4242 | BDSRawB2b | 0 | Typed |
| 4243 | CosmosStatus | 0 | Typed |
| 4244 | VelSensorSetup | 0 | Typed |
| 4245 | GALAuthStatus | 0 | Typed |
| 4246 | QZSRawL5S | 0 | Typed |
| 4247 | DOPAuth | 0 | Typed |
| 4248 | LeverArmSupport | 0 | Typed |
| 4249 | GALNavRCEDMonitor | 0 | Typed |
| 4251 | BDSCNav1 | 0 | Typed |
| 4252 | BDSCNav2 | 0 | Typed |
| 4253 | BDSCNav3 | 0 | Typed |
| 4254 | NavICLNav | 0 | Typed |
| 4255 | FugroTimeOffset | 0 | Typed |
| 4256 | FugroAuthStatus | 0 | Typed |
| 4257 | OSNMAKey | 0 | Typed |
| 4258 | GPSCNav2 | 0 | Typed |
| 4259 | QZSCNav | 0 | Typed |
| 4260 | QZSCNav2 | 0 | Typed |
| 4261 | InterfaceStats | 0 | Typed |
| 4262 | NAVICRawL1 | 0 | Typed |
| 4267 | IPv6Status | 0 | Typed |
| 4268 | WiFiAPIPv6Status | 0 | Typed |
| 4270 | QZSRawL6D | 0 | Typed |
| 4271 | QZSRawL6E | 0 | Typed |
| 4272 | NavCart | 0..=1 | Typed |
| 4273 | XonaRawX1 | 0 | Typed |
| 4274 | XonaRawX5 | 0 | Typed |
| 4275 | NavGeod | 0..=1 | Typed |
| 5891 | GPSNav | 0 | Typed |
| 5892 | GPSAlm | 0 | Typed |
| 5893 | GPSIon | 0 | Typed |
| 5894 | GPSUtc | 0 | Typed |
| 5895 | GPSRaw | 0 | Typed |
| 5896 | GEONav | 0 | Typed |
| 5897 | GEOAlm | 0 | Typed |
| 5898 | GEORaw | 0 | Typed |
| 5902 | ReceiverSetup | 0..=4 | Typed |
| 5903 | PVTCartesian | 0 | Typed |
| 5904 | PVTGeodetic | 0 | Typed |
| 5905 | PosCovCartesian | 0 | Typed |
| 5906 | PosCovGeodetic | 0 | Typed |
| 5907 | VelCovCartesian | 0 | Typed |
| 5908 | VelCovGeodetic | 0 | Typed |
| 5909 | DOP | 0 | Typed |
| 5910 | PVTResiduals | 0 | Typed |
| 5911 | xPPSOffset | 0 | Typed |
| 5912 | TrackingStatus | 0 | Typed |
| 5913 | ReceiverStatus | 0 | Typed |
| 5914 | ReceiverTime | 0 | Typed |
| 5915 | RAIMStatistics | 0 | Typed |
| 5917 | GEOServiceLevel | 0 | Typed |
| 5918 | GEONetworkTime | 0 | Typed |
| 5919 | DiffCorrIn | 0 | Typed |
| 5921 | EndOfPVT | 0 | Typed |
| 5922 | EndOfMeas | 0 | Typed |
| 5924 | ExtEvent | 0..=1 | Typed |
| 5925 | GEOMT00 | 0 | Typed |
| 5926 | GEOPRNMask | 0 | Typed |
| 5927 | GEOFastCorr | 0 | Typed |
| 5928 | GEOIntegrity | 0 | Typed |
| 5929 | GEOFastCorrDegr | 0 | Typed |
| 5930 | GEODegrFactors | 0 | Typed |
| 5931 | GEOIGPMask | 0 | Typed |
| 5932 | GEOLongTermCorr | 0 | Typed |
| 5933 | GEOIonoDelay | 0 | Typed |
| 5934 | GEOClockEphCovMatrix | 0 | Typed |
| 5935 | GEOCorrections | 0 | Typed |
| 5936 | Comment | 0 | Typed |
| 5938 | AttEuler | 0 | Typed |
| 5939 | AttCovEuler | 0 | Typed |
| 5940 | AttQuat | 0 | Typed |
| 5941 | AttCovQuat | 0 | Typed |
| 5942 | AuxAntPositions | 0 | Typed |
| 5943 | EndOfAtt | 0 | Typed |
| 5944 | GenMeasEpoch | 0 | Typed |
| 5947 | CNAVRaw | 0 | Typed |
| 5948 | BaseLink | 0 | Typed |
| 5949 | BaseStation | 0 | Typed |
| 5950 | BaseLine | 0 | Typed |
| 5958 | SBASL5Nav | 0 | Typed |
| 5959 | SBASL5Alm | 0 | Typed |

</details>

The catalog covers the 226 IDs in Septentrio RxTools `sbf2asc` 3.1.13
(`sbfdef.h`) plus `PVTSupport`, `PVTSupportA` and `FugroDDS`. Receiver-specific
fields and units follow the mosaic-X5 firmware 4.15.1 Reference Guide.
Every listed revision has a structural test for dispatch and layout bounds.
Numerical checks against receiver recordings cover a subset of the catalog.

### Layout differences

- **PVT mode** uses the low four bits. The cross-receiver definitions in
  RxTools include fixed PPP (9), wide-lane fixed RTK (11) and Locata (12).
  These codes are reserved or absent on some receivers. Mode 10 is reported
  as `PvtMode::Ppp` because the mosaic-X5 guide specifies PPP without
  guaranteeing an ambiguity state. RxTools labels it float PPP.
- **ExtSensorMeas (4050)** uses a type-dependent 24-byte union. RxTools
  assigns type 2 to magnetic field measurements without specifying a member
  layout. Its bytes are exposed as `ExtSensorMeasurement::MagneticField`.
- **ExtEventAttEuler (4237)** has a two-byte reserved field in the mosaic-X5
  4.15.1 guide and a one-byte field in RxTools 3.1.13. Both forms are 44 bytes.
  The default decoder follows the receiver guide. For data known to use the
  packed RxTools form, call `ExtEventAttEulerBlock::from_rxtools_frame(&frame)`.
- **GPSRawCA (4017)** has ten navigation words in the receiver guide and in
  the tested recordings. The RxTools header provides room for eighteen.
  The typed accessor exposes the ten documented words. Keep `frame.bytes()`
  for any additional bytes. Tests exercise 60- and 92-byte frames.

## License

MIT. See [NOTICE](https://github.com/Burrdi/sbf-tools/blob/main/NOTICE) for the Septentrio source attribution.
