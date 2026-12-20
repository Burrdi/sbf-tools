# Changelog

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
