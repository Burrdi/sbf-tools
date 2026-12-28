//! CRC-16-CCITT implementation for SBF block validation
//!
//! SBF uses CRC-16-CCITT with polynomial 0x1021 and initial value 0.
//! The CRC covers ID + Length + Body (excludes sync bytes and CRC field itself).

/// CRC-16-CCITT lookup table (polynomial 0x1021)
const CRC_TABLE: [u16; 256] = compute_crc_table();

/// Compute the CRC lookup table at compile time
const fn compute_crc_table() -> [u16; 256] {
    let mut table = [0u16; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = (i as u16) << 8;
        let mut j = 0;
        while j < 8 {
            if crc & 0x8000 != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
            j += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
}

// Row i advances one byte's contribution by i more bytes.
const fn slicing_tables() -> [[u16; 256]; 16] {
    let mut tables = [CRC_TABLE; 16];
    let mut i = 1;
    while i < 16 {
        let mut j = 0;
        while j < 256 {
            let v = tables[i - 1][j];
            tables[i][j] = (v << 8) ^ CRC_TABLE[(v >> 8) as usize];
            j += 1;
        }
        i += 1;
    }
    tables
}
static SLICE: [[u16; 256]; 16] = slicing_tables();

#[inline(always)]
fn advance(crc: u16, bytes: &[u8; 16]) -> u16 {
    let mut sum = SLICE[15][(bytes[0] ^ (crc >> 8) as u8) as usize]
        ^ SLICE[14][(bytes[1] ^ crc as u8) as usize];
    for i in 2..16 {
        sum ^= SLICE[15 - i][bytes[i] as usize];
    }
    sum
}

#[inline]
fn portable(mut crc: u16, data: &[u8]) -> u16 {
    let (chunks, tail) = data.as_chunks::<16>();
    for chunk in chunks {
        crc = advance(crc, chunk);
    }
    for &byte in tail {
        crc = (crc << 8) ^ CRC_TABLE[((crc >> 8) as u8 ^ byte) as usize];
    }
    crc
}

/// SBF CRC-16 (polynomial 0x1021, initial value zero, MSB first).
#[inline]
pub fn crc16_ccitt(data: &[u8]) -> u16 {
    #[cfg(target_arch = "x86_64")]
    if data.len() >= 64
        && is_x86_feature_detected!("pclmulqdq")
        && is_x86_feature_detected!("ssse3")
    {
        // SAFETY: both required target features were detected above.
        return unsafe { x86::checksum(data) };
    }
    portable(0, data)
}

#[cfg(target_arch = "x86_64")]
mod x86 {
    use std::arch::x86_64::*;

    // x^power modulo the SBF generator, for each half of a 128-bit lane.
    const fn factor(power: usize) -> i64 {
        let mut rem = 1u16;
        let mut i = 0;
        while i < power {
            rem = (rem << 1) ^ if rem & 0x8000 != 0 { 0x1021 } else { 0 };
            i += 1;
        }
        rem as i64
    }

    #[target_feature(enable = "pclmulqdq,ssse3")]
    pub(super) unsafe fn checksum(data: &[u8]) -> u16 {
        let (mut chunks, tail) = data.as_chunks::<16>();
        let shuffle = _mm_set_epi8(0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15);
        let load = |bytes: &[u8; 16]| {
            // SAFETY: the array has exactly 16 readable bytes. No alignment needed.
            let lane = unsafe { _mm_loadu_si128(bytes.as_ptr().cast()) };
            _mm_shuffle_epi8(lane, shuffle)
        };
        let fold = |lane, k, next| {
            let lo = _mm_clmulepi64_si128::<0x00>(lane, k);
            let hi = _mm_clmulepi64_si128::<0x11>(lane, k);
            _mm_xor_si128(next, _mm_xor_si128(lo, hi))
        };
        // Force evaluation at compile time even when LLVM does not unroll
        // the modular reduction loop.
        const STEP: (i64, i64) = (factor(192), factor(128));
        const STRIDE: (i64, i64) = (factor(576), factor(512));
        let step = _mm_set_epi64x(STEP.0, STEP.1);
        let stride = _mm_set_epi64x(STRIDE.0, STRIDE.1);
        // Four independent chains hide the latency on long payloads.
        let mut a = load(&chunks[0]);
        let mut b = load(&chunks[1]);
        let mut c = load(&chunks[2]);
        let mut d = load(&chunks[3]);
        chunks = &chunks[4..];
        while let [aa, bb, cc, dd, rest @ ..] = chunks {
            a = fold(a, stride, load(aa));
            b = fold(b, stride, load(bb));
            c = fold(c, stride, load(cc));
            d = fold(d, stride, load(dd));
            chunks = rest;
        }
        a = fold(fold(fold(a, step, b), step, c), step, d);
        for bytes in chunks {
            a = fold(a, step, load(bytes));
        }
        let mut last = [0u8; 16];
        // SAFETY: last contains 16 writable bytes. No alignment needed.
        unsafe { _mm_storeu_si128(last.as_mut_ptr().cast(), _mm_shuffle_epi8(a, shuffle)) };
        super::portable(super::advance(0, &last), tail)
    }
}

/// Validate an SBF block's CRC
///
/// # Arguments
/// * `block_data` - Complete block data starting from sync bytes (0x24 0x40)
///
/// # Returns
/// `true` if the CRC is valid, `false` otherwise
///
/// # Block Structure
/// ```text
/// [Sync: 2] [CRC: 2] [ID: 2] [Length: 2] [Body: Length-8]
/// ```
/// CRC is calculated over [ID + Length + Body], i.e., from offset 4 to end
pub fn validate_block(block_data: &[u8]) -> bool {
    crate::SbfHeader::parse_from_block(block_data)
        .and_then(|h| h.validate_crc(block_data))
        .is_ok()
}

/// Calculate CRC for block data (ID + Length + Body) and return expected CRC
///
/// # Arguments
/// * `id_length_body` - Block data starting from ID field (excludes sync and CRC)
///
/// # Returns
/// The calculated CRC-16 value
pub fn calculate_block_crc(id_length_body: &[u8]) -> u16 {
    crc16_ccitt(id_length_body)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_crc_empty() {
        assert_eq!(crc16_ccitt(&[]), 0);
    }

    #[test]
    fn test_crc_known_value() {
        // Test vector: "123456789" gives 0x31C3 for CRC-16-CCITT with init=0
        // (0x29B1 is for CRC-16-CCITT-FALSE with init=0xFFFF)
        let data = b"123456789";
        assert_eq!(crc16_ccitt(data), 0x31C3);
    }

    #[test]
    fn test_crc_table_generation() {
        // Verify table was generated correctly
        assert_eq!(CRC_TABLE[0], 0x0000);
        assert_eq!(CRC_TABLE[1], 0x1021);
        assert_eq!(CRC_TABLE[255], 0x1EF0);
    }

    #[test]
    fn test_validate_block_too_short() {
        let short_data = [0x24, 0x40, 0x00, 0x00];
        assert!(!validate_block(&short_data));
    }

    #[test]
    fn test_validate_block_wrong_sync() {
        let bad_sync = [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x00];
        assert!(!validate_block(&bad_sync));
    }

    #[test]
    fn invalid_lengths_never_panic() {
        let mut bytes = [0x24, 0x40, 0, 0, 0, 0, 0, 0];
        for len in 0..8 {
            bytes[6] = len;
            assert!(!validate_block(&bytes));
        }
    }

    #[test]
    fn all_backends_agree_with_bitwise_crc() {
        let mut seed = 0xa791e25fu32;
        let data: Vec<_> = (0..65536)
            .map(|_| {
                seed ^= seed << 13;
                seed ^= seed >> 17;
                seed ^= seed << 5;
                seed as u8
            })
            .collect();
        for shift in 0..16 {
            let bytes = &data[shift..];
            let mut reference = 0u16;
            for (i, &b) in bytes.iter().enumerate() {
                reference ^= (b as u16) << 8;
                for _ in 0..8 {
                    reference = (reference << 1) ^ if reference & 0x8000 != 0 { 0x1021 } else { 0 };
                }
                if i < 512 || i % 4096 == 0 || i + 1 == bytes.len() {
                    assert_eq!(portable(0, &bytes[..=i]), reference);
                    assert_eq!(crc16_ccitt(&bytes[..=i]), reference, "len {}", i + 1);
                }
            }
        }
    }
}
