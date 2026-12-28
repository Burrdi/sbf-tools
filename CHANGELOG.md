# Changelog

## 0.6.0

### Migrating from 0.5.x

- Rust 1.88 or later is required. Both optional features can be enabled together.
- GNSS mode codes 4 and 5 now decode as fixed and float RTK, 6 as SBAS,
  7 and 8 as moving-base RTK, and 10 as PPP. `PvtMode` and `PvtError`
  have additional variants. Update exhaustive matches. Integrated navigation
  blocks report the integration mode separately from the GNSS solution.
  The corrected `PvtError::NoConvergence` accepts the old `NoCovergence`
  spelling in qualified Rust paths and when deserializing by name.
- GLONASS `slot()` handles slots 25 through 30 and returns zero for an
  unknown slot. In GLONav, GLOAlm and GLOTime, `freq_nr` retains the biased
  wire value. Use `glonass_frequency_number()` for the signed channel.
  `SatelliteId::to_svid()` returns zero for out-of-range constellation PRNs.
- Optional floating-point accessors reject non-finite inputs and conversion
  overflow. Meas3 preserves independent observations when a carrier or
  reference phase is unavailable. Raw frames are unchanged.
- `ExtSensorMeasSet::measurement()` distinguishes acceleration, angular
  rate, sensor information, velocity and zero-velocity flags. The component
  helpers now read velocity as `f32` and return `None` for non-vector types.
  Use `raw_data()` to inspect the 24-byte union.
- `SbfReader`, `SbfReadExt`, the shared enums and the return type of
  `SbfBlock::parse` remain available. Match `SbfBlock` with a wildcard.
  IDs previously reported as unknown can now return named variants.
- `ReceiverSetup` and `BdsRawB1c` now hold `Box<T>`. Field and method access
  still work. Move the value out with `*block` when passing it by value.
  Boxing these and the new `TurFormat` reduced the size of `SbfBlock` from
  400 to 192 bytes on the tested x86-64 Windows build.
- `ChannelSatInfo::states` now uses `ChannelStates`, a small vector with one
  inline element. Borrow it as a slice, use `states.into_vec()` when ownership
  of a `Vec` is required, or use `vec.into()` to construct it. This removes
  one allocation per single-antenna satellite record.
- Legacy `TrackingStatus` (5912) has a distinct `TrackingStatusBlock` with
  `channels`. `ChannelStatus` (4013) retains the two-level satellite/state
  layout. `Dop` now reports the legacy wire ID 5909 when that ID was received.
  `GeoRawL5Block::nav_bits` contains 32 bytes as specified for GEORawL5.
- Hand-built revision 0 `MeasEpoch` fixtures need **two reserved bytes** after
  `CommonFlags`. Type1 records start at byte 20 counting from the sync pair,
  for both revisions. Revision 1 uses the first reserved byte for `CumClkJumps`.
  `IQCorr` now reads `N_MSB` and `Nc` before the first record.
- Raw GPS, GLONASS, Galileo, SBAS, BeiDou and QZSS messages now expose
  `rx_channel` separately from navigation words. Check offsets when comparing
  earlier exports. Corrections also cover GPS almanac, ionosphere and UTC,
  Galileo navigation, GEO navigation, almanac and integrity, PosCart,
  IntPVAAGeod and IntAttEuler. See [layout differences](README.md#layout-differences)
  for the alternate ExtEventAttEuler layout.
- Meas3 companions retain the previous `flags` and `data` fields. Use
  `flags_raw()` for both flag bytes and `payload()` for the packed data.
  Doppler validity now uses the documented master and slave range-rate
  sentinels. Short negative extrema remain valid.
- Update struct literals for new receiver-channel, full satellite identifier,
  PVT quality, delay, host-name and revision fields where applicable.
  Invalid sub-block counts now produce errors instead of partial records.
  Review updated offsets in `PVTResiduals_v2`, `GEOLongTermCorr` and
  `GEOClockEphCovMatrix`, including the MT28 exponent bias. ReceiverStatus
  exposes command count and temperature in both revisions of ID 4014.
  Iteration reports truncation once. Explicit reads can retry.
- Direct calls to `SbfBlockParse::parse` now honor the header length for every
  built-in block. Include both sync bytes in `header.length` and start the
  data slice at the CRC. A short slice returns `IncompleteBlock`. Any bytes
  after the declared frame are ignored.
- The `serde` feature includes owned blocks and decoded observations. Keep
  original frame bytes for archival or exact wire compatibility.

### Added

- [Cross-receiver and legacy catalog](README.md#supported-blocks) with one registry for
  block IDs, names, revision coverage and decoding.
- `SbfFrame`, `SbfSliceReader`, `read_frame()`, a borrowed `BBSamplesView`,
  direct selection with `frame.decode_as::<T>()` and optional ordered parallel
  decoding of recordings.
- `Meas3EpochAssembler`, reusable Meas3 decoding, transactional reference
  updates, and indexed `MeasEpoch`/`MeasExtra` matching.
- Hardware-accelerated CRC with a portable fallback, receiver fixtures and
  a fuzz target for stream recovery and decoding.

### Performance

On a 410,744-block recording, `SbfReader` decoded owned blocks **4.59× faster**
with CRC enabled and **1.53× faster** with CRC disabled than in 0.5.0. It made
**73% fewer allocations**. Speedups are medians of five paired runs from
memory on Windows x86-64 and vary with CPU and block mix.

## 0.5.0

### Migrating from 0.4.x

- With CRC validation enabled, `SbfReader` now reports `SbfError::ParseError`
  when a known block passes CRC but fails decoding. The block is consumed;
  read again to continue. Using `?` stops processing at the first such error.
  CRC mismatches still trigger automatic resynchronization.
- `MeasEpochBlock::num_satellites()` counts distinct satellite IDs. Use
  `num_measurements()` for the previous count of decoded signals.
- For Type2 observations, `SatelliteMeasurement::doppler_raw()` returns
  `i32::MIN` instead of zero. Use `doppler_hz_opt()` for reconstructed
  Doppler or `raw()` for the original offset fields.
- Scrambled `MeasEpoch` blocks no longer produce decoded observations.
  Use `is_scrambled()` and `scrambled_data()` to identify and retain them.

### Added

- `MeasEpoch` pseudorange, carrier phase, carrier frequency and wavelength,
  Type2 Doppler reconstruction, and raw Type1 and Type2 fields.
- GLONASS FDMA frequency handling for slots −7 through +6. Missing or
  unsupported slots leave frequency-dependent observations unavailable.
- `MeasEpochBlock::matching_extra_channel()` matches `MeasExtra` by valid
  timestamp, antenna, receiver channel and signal number.
- `decode_meas_epoch` example for reading observations and companion data.

### Fixed

- Accept complete 140-byte `GPSNav` blocks and skip the reserved byte before
  `IODS` in `GEOServiceLevel`.
- Keep typed parsing, scrambled data and optional header timestamps within
  the declared block length when a buffer contains consecutive blocks.
- Recover the full `MeasExtra` channel count when the wire count wraps at 256.

### Contributors

[@htyeim](https://github.com/htyeim) contributed the
[parser fixes](https://github.com/Burrdi/sbf-tools/pull/3) and
[MeasEpoch decoding](https://github.com/Burrdi/sbf-tools/pull/4).
