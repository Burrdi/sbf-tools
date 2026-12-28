//! Checked little-endian field and sub-block decoding for the receiver catalog.
//! Offsets are relative to the payload or the current sub-block. The Rust
//! representation never depends on C alignment or host endianness.

use super::{DecodeFields, SbfError, SbfHeader, SbfResult};

#[cold]
fn invalid() -> SbfError {
    SbfError::ParseError("SBF field or sub-block exceeds its declared bounds".into())
}

#[derive(Clone, Copy)]
struct Wire<'a> {
    bytes: &'a [u8],
    header: SbfHeader,
}

trait Field: Copy + Default {
    const SIZE: usize;
    fn from_le(bytes: &[u8]) -> Self;
}

macro_rules! fields {
    ($($t:ty),*) => {$(
        impl Field for $t {
            const SIZE: usize = size_of::<Self>();
            fn from_le(bytes: &[u8]) -> Self {
                Self::from_le_bytes(bytes.try_into().expect("fixed-width field"))
            }
        }
    )*};
}
fields!(i8, u8, i16, u16, i32, u32, i64, u64, f32, f64);

trait Record: Sized {
    fn read(wire: Wire<'_>) -> SbfResult<Self>;
}

impl<'a> Wire<'a> {
    fn slice(self, start: usize, len: usize) -> SbfResult<&'a [u8]> {
        self.bytes
            .get(start..)
            .and_then(|b| b.get(..len))
            .ok_or_else(invalid)
    }

    #[inline]
    fn get<T: Field>(self, start: usize) -> SbfResult<T> {
        Ok(T::from_le(self.slice(start, T::SIZE)?))
    }

    fn array<T: Field, const N: usize>(self, start: usize) -> SbfResult<[T; N]> {
        let bytes = self.slice(start, N * T::SIZE)?;
        let mut output = [T::default(); N];
        for (value, chunk) in output.iter_mut().zip(bytes.chunks_exact(T::SIZE)) {
            *value = T::from_le(chunk);
        }
        Ok(output)
    }

    fn section(self, start: usize, len: usize) -> SbfResult<Self> {
        Ok(Self {
            bytes: self.slice(start, len)?,
            ..self
        })
    }

    /// A common single-level group has adjacent N and SBLength bytes.
    fn group<T: Record>(self, count_offset: usize, start: usize) -> SbfResult<Vec<T>> {
        self.rows(
            start,
            usize::from(self.get::<u8>(count_offset)?),
            usize::from(self.get::<u8>(count_offset + 1)?),
        )
    }

    fn rows<T: Record>(self, start: usize, count: usize, stride: usize) -> SbfResult<Vec<T>> {
        if count == 0 {
            self.slice(start, 0)?;
            return Ok(Vec::new());
        }
        if stride == 0 {
            return Err(invalid());
        }
        let bytes = self.slice(start, count.checked_mul(stride).ok_or_else(invalid)?)?;
        bytes
            .chunks_exact(stride)
            .map(|bytes| T::read(Self { bytes, ..self }))
            .collect()
    }

    fn pairs<A: Record, B: Record>(
        self,
        child_count: fn(Wire<'_>) -> SbfResult<usize>,
    ) -> SbfResult<Vec<Subblocks<A, B>>> {
        // All paired layouts start with time, N1, two strides and three
        // header bytes. Children immediately follow each parent.
        let count = usize::from(self.get::<u8>(6)?);
        let first = usize::from(self.get::<u8>(7)?);
        let second = usize::from(self.get::<u8>(8)?);
        let mut off = 12;
        self.slice(off, count * first)?;
        let mut rows = Vec::with_capacity(count);
        for _ in 0..count {
            let parent = self.section(off, first)?;
            let n = child_count(parent)?;
            off += first;
            let children = self.rows(off, n, second)?;
            off += n * second;
            rows.push(Subblocks {
                parent: A::read(parent)?,
                children,
            });
        }
        Ok(rows)
    }
}

/// A first-level sub-block and its associated second-level sub-blocks.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Subblocks<A, B> {
    pub parent: A,
    pub children: Vec<B>,
}

/// A set bit in the INS SBList, followed by its three parameters in wire order.
/// Bits 0 through 7 represent position standard deviation, attitude, attitude
/// standard deviation, velocity, velocity standard deviation, position
/// covariance, attitude covariance and velocity covariance respectively.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct InsNavSection {
    pub bit: u8,
    pub values: [f32; 3],
}

fn ins_sections(w: Wire<'_>, mut off: usize, mask: u16) -> SbfResult<Vec<InsNavSection>> {
    w.slice(off, mask.count_ones() as usize * 12)?;
    let mut sections = Vec::with_capacity(mask.count_ones() as usize);
    for bit in 0..16 {
        if mask & (1 << bit) != 0 {
            sections.push(InsNavSection {
                bit,
                values: w.array(off)?,
            });
            off += 12;
        }
    }
    Ok(sections)
}

macro_rules! record {
    ($name:ident, $w:ident, $($field:ident : $ty:ty = $expr:expr),+ $(,)?) => {
        #[doc = concat!("Wire fields of `",stringify!($name),"`. Numeric fields are unscaled. Optional fields depend on revision.")]
        #[derive(Debug, Clone)]
        #[cfg_attr(feature="serde",derive(serde::Serialize, serde::Deserialize))]
        pub struct $name { $(pub $field: $ty,)+ }
        impl Record for $name {
            fn read($w: Wire<'_>) -> SbfResult<Self> {
                Ok(Self { $($field: $expr,)+ })
            }
        }
    };
}

macro_rules! block {
    ($name:ident, $w:ident, $($field:ident : $ty:ty = $expr:expr),+ $(,)?) => {
        record!($name, $w, header: SbfHeader = $w.header, $($field: $ty = $expr,)+);
        impl $name {
            /// GPS time of week, in milliseconds.
            pub fn tow_ms(&self) -> u32 {self.header.tow_ms}
            /// GPS week counter.
            pub fn wnc(&self) -> u16 {self.header.wnc}
            /// GPS time of week, in seconds.
            pub fn tow_seconds(&self) -> f64 {self.tow_ms() as f64 * 0.001}
        }
        impl DecodeFields for $name {
            fn decode_fields(header: &SbfHeader, data: &[u8]) -> SbfResult<Self> {
                let bytes = &data[6..];
                Self::read(Wire {bytes,header:*header}).map_err(|_| SbfError::ParseError(
                    format!("{} rev {} has a truncated field or invalid sub-block length",
                    super::block_name(header.block_id), header.block_rev)))
            }
        }
    };
}

include!("layouts.rs");
