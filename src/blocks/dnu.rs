//! Shared do-not-use sentinels for SBF fields.

/// Do-not-use value for `f32` fields.
pub(super) const F32_DNU: f32 = -2e10;

/// Do-not-use value for `f64` fields.
pub(super) const F64_DNU: f64 = -2e10;

/// Do-not-use value for `u16` fields.
pub(super) const U16_DNU: u16 = 65535;

/// Do-not-use value for `u8` fields.
pub(super) const U8_DNU: u8 = 255;

/// Do-not-use value for `i16` fields.
pub(super) const I16_DNU: i16 = -32768;

/// Do-not-use value for `i32` fields.
pub(super) const I32_DNU: i32 = -2147483648;

/// Do-not-use value for `i8` fields.
pub(super) const I8_DNU: i8 = -128;

// Keep raw wire values untouched. Optional accessors should never turn an
// unavailable value, NaN or infinity into a usable physical measurement.
#[inline]
pub(super) fn f32_or_none(value: f32) -> Option<f32> {
    (value.is_finite() && value != F32_DNU).then_some(value)
}

#[inline]
pub(super) fn f64_or_none(value: f64) -> Option<f64> {
    (value.is_finite() && value != F64_DNU).then_some(value)
}

pub(super) fn degrees_or_none(radians: f64) -> Option<f64> {
    f64_or_none(radians)
        .map(f64::to_degrees)
        .filter(|v| v.is_finite())
}

pub(super) fn std_dev_or_none(variance: f32) -> Option<f32> {
    f32_or_none(variance).filter(|&v| v >= 0.0).map(f32::sqrt)
}

pub(super) fn u16_or_none(value: u16) -> Option<u16> {
    if value == U16_DNU {
        None
    } else {
        Some(value)
    }
}

pub(super) fn u8_or_none(value: u8) -> Option<u8> {
    if value == U8_DNU {
        None
    } else {
        Some(value)
    }
}
