//! External sensor blocks (ExtSensorMeas, ExtSensorStatus, ExtSensorSetup)

use crate::error::{SbfError, SbfResult};
use crate::header::SbfHeader;

use super::dnu::{f32_or_none, f64_or_none};
use super::DecodeFields;

#[cfg(test)]
use super::dnu::F64_DNU;

// ============================================================================
// ExtSensorMeas Block
// ============================================================================

/// Single measurement from an external sensor (ExtSensorMeas sub-block)
#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ExtSensorMeasSet {
    pub source: u8,
    pub sensor_model: u8,
    pub meas_type: u8,
    pub obs_info: u8,
    data: [u8; 24],
}

/// Interpretation of the 24-byte ExtSensorMeas union. Values are raw,
/// including any do-not-use markers. The sensor determines the units.
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ExtSensorMeasurement {
    Acceleration([f64; 3]),
    AngularRate([f64; 3]),
    /// RxTools assigns the type number without defining the member layout.
    MagneticField([u8; 24]),
    Info {
        temperature_raw: i16,
        sequence_number: u16,
    },
    Velocity {
        velocity: [f32; 3],
        std_dev: [f32; 3],
    },
    ZeroVelocityFlag(f64),
    Unknown {
        meas_type: u8,
        data: [u8; 24],
    },
}

impl ExtSensorMeasSet {
    /// Exact union bytes, including any reserved fields.
    pub fn raw_data(&self) -> &[u8; 24] {
        &self.data
    }

    /// Select the wire layout using the measurement type byte.
    pub fn measurement(&self) -> ExtSensorMeasurement {
        use ExtSensorMeasurement::*;
        let data = &self.data;
        match self.meas_type {
            0 | 1 => {
                let values = std::array::from_fn(|i| {
                    f64::from_le_bytes(data[i * 8..i * 8 + 8].try_into().unwrap())
                });
                if self.meas_type == 0 {
                    Acceleration(values)
                } else {
                    AngularRate(values)
                }
            }
            2 => MagneticField(*data),
            3 => Info {
                temperature_raw: i16::from_le_bytes([data[0], data[1]]),
                sequence_number: u16::from_le_bytes([data[2], data[3]]),
            },
            4 => {
                let component =
                    |i: usize| f32::from_le_bytes(data[i * 4..i * 4 + 4].try_into().unwrap());
                Velocity {
                    velocity: std::array::from_fn(component),
                    std_dev: std::array::from_fn(|i| component(i + 3)),
                }
            }
            20 => ZeroVelocityFlag(f64::from_le_bytes(data[..8].try_into().unwrap())),
            meas_type => Unknown {
                meas_type,
                data: *data,
            },
        }
    }

    fn component(&self, index: usize) -> Option<f64> {
        use ExtSensorMeasurement::*;
        match self.measurement() {
            Acceleration(values) | AngularRate(values) => f64_or_none(values[index]),
            Velocity { velocity, .. } => f32_or_none(velocity[index]).map(f64::from),
            _ => None,
        }
    }

    /// X component in the sensor's units for acceleration, angular rate or velocity.
    pub fn x_m(&self) -> Option<f64> {
        self.component(0)
    }
    /// Y component in the sensor's units for acceleration, angular rate or velocity.
    pub fn y_m(&self) -> Option<f64> {
        self.component(1)
    }
    /// Z component in the sensor's units for acceleration, angular rate or velocity.
    pub fn z_m(&self) -> Option<f64> {
        self.component(2)
    }
}

/// ExtSensorMeas block (Block ID 4050)
///
/// External sensor measurements (accelerometer, gyro, etc.).
#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ExtSensorMeasBlock {
    tow_ms: u32,
    wnc: u16,
    pub n: u8,
    pub sb_length: u8,
    pub meas_sets: Vec<ExtSensorMeasSet>,
}

impl ExtSensorMeasBlock {
    pub fn tow_seconds(&self) -> f64 {
        self.tow_ms as f64 * 0.001
    }
    pub fn tow_ms(&self) -> u32 {
        self.tow_ms
    }
    pub fn wnc(&self) -> u16 {
        self.wnc
    }
}

impl DecodeFields for ExtSensorMeasBlock {
    fn decode_fields(header: &SbfHeader, data: &[u8]) -> SbfResult<Self> {
        const MIN_LEN: usize = 14;
        if data.len() < MIN_LEN {
            return Err(SbfError::ParseError("ExtSensorMeas too short".into()));
        }

        let n = data[12];
        let sb_length = data[13];

        if sb_length < 28 {
            return Err(SbfError::ParseError(
                "ExtSensorMeas SBLength too small for MeasSet".into(),
            ));
        }

        let stride = usize::from(sb_length);
        let records = data.get(14..14 + usize::from(n) * stride).ok_or_else(|| {
            SbfError::ParseError("ExtSensorMeas sub-block exceeds block length".into())
        })?;
        let meas_sets = records
            .chunks_exact(stride)
            .map(|row| ExtSensorMeasSet {
                source: row[0],
                sensor_model: row[1],
                meas_type: row[2],
                obs_info: row[3],
                data: row[4..28].try_into().unwrap(),
            })
            .collect();

        Ok(Self {
            tow_ms: header.tow_ms,
            wnc: header.wnc,
            n,
            sb_length,
            meas_sets,
        })
    }
}

// ============================================================================
// ExtSensorStatus Block
// ============================================================================

/// ExtSensorStatus block (Block ID 4056)
///
/// External sensor status/health information.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ExtSensorStatusBlock {
    tow_ms: u32,
    wnc: u16,
    pub source: u8,
    pub sensor_model: u8,
    pub status_type: u8,
    pub status_bits: Vec<u8>,
}

impl ExtSensorStatusBlock {
    pub fn tow_seconds(&self) -> f64 {
        self.tow_ms as f64 * 0.001
    }
    pub fn tow_ms(&self) -> u32 {
        self.tow_ms
    }
    pub fn wnc(&self) -> u16 {
        self.wnc
    }
}

impl DecodeFields for ExtSensorStatusBlock {
    fn decode_fields(header: &SbfHeader, data: &[u8]) -> SbfResult<Self> {
        const MIN_LEN: usize = 18;
        if data.len() < MIN_LEN {
            return Err(SbfError::ParseError("ExtSensorStatus too short".into()));
        }

        let source = data[12];
        let sensor_model = data[13];
        let status_type = data[14];
        let status_bits = data[18..].to_vec();

        Ok(Self {
            tow_ms: header.tow_ms,
            wnc: header.wnc,
            source,
            sensor_model,
            status_type,
            status_bits,
        })
    }
}

// ============================================================================
// ExtSensorSetup Block
// ============================================================================

/// Single sensor setup entry (ExtSensorSetup sub-block)
#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ExtSensorSetupEntry {
    pub source: u8,
    pub sensor_model: u8,
    pub meas_type: u16,
    pub lever_arm_source: Option<u8>,
    /// Receiver lever arm X, Y, Z in the original wire units.
    pub lever_arm: Option<[i16; 3]>,
    pub lever_arm_std: Option<[u16; 3]>,
}

/// ExtSensorSetup block (Block ID 4057)
///
/// External sensor configuration/setup.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ExtSensorSetupBlock {
    tow_ms: u32,
    wnc: u16,
    pub n: u8,
    pub sb_length: u8,
    pub sensors: Vec<ExtSensorSetupEntry>,
}

impl ExtSensorSetupBlock {
    pub fn tow_seconds(&self) -> f64 {
        self.tow_ms as f64 * 0.001
    }
    pub fn tow_ms(&self) -> u32 {
        self.tow_ms
    }
    pub fn wnc(&self) -> u16 {
        self.wnc
    }
}

impl DecodeFields for ExtSensorSetupBlock {
    fn decode_fields(header: &SbfHeader, data: &[u8]) -> SbfResult<Self> {
        const MIN_LEN: usize = 14;
        if data.len() < MIN_LEN {
            return Err(SbfError::ParseError("ExtSensorSetup too short".into()));
        }

        let n = data[12];
        let sb_length = data[13];

        if sb_length
            < match header.block_rev {
                0 => 4,
                1 => 5,
                _ => 18,
            }
        {
            return Err(SbfError::ParseError(
                "ExtSensorSetup SBLength too small for OneSensor".into(),
            ));
        }

        let mut sensors = Vec::with_capacity(n as usize);
        let mut offset = 14usize;

        for _ in 0..n {
            if offset + sb_length as usize > data.len() {
                return Err(SbfError::ParseError(
                    "ExtSensorSetup sub-block exceeds block length".into(),
                ));
            }

            let source = data[offset];
            let sensor_model = data[offset + 1];
            let meas_type = u16::from_le_bytes([data[offset + 2], data[offset + 3]]);

            sensors.push(ExtSensorSetupEntry {
                source,
                sensor_model,
                meas_type,
                lever_arm_source: (header.block_rev >= 1).then(|| data[offset + 4]),
                lever_arm: (header.block_rev >= 2).then(|| {
                    std::array::from_fn(|i| {
                        let start = offset + 6 + 2 * i;
                        i16::from_le_bytes([data[start], data[start + 1]])
                    })
                }),
                lever_arm_std: (header.block_rev >= 2).then(|| {
                    std::array::from_fn(|i| {
                        let start = offset + 12 + 2 * i;
                        u16::from_le_bytes([data[start], data[start + 1]])
                    })
                }),
            });

            offset += sb_length as usize;
        }

        Ok(Self {
            tow_ms: header.tow_ms,
            wnc: header.wnc,
            n,
            sb_length,
            sensors,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::block_ids;
    use crate::header::SbfHeader;
    use crate::SbfBlockParse;

    fn header_for(block_id: u16, data_len: usize, tow_ms: u32, wnc: u16) -> SbfHeader {
        SbfHeader {
            crc: 0,
            block_id,
            block_rev: 0,
            length: (data_len + 2) as u16,
            tow_ms,
            wnc,
        }
    }

    #[test]
    fn test_ext_sensor_meas_parse() {
        let mut data = vec![0u8; 70];
        data[6..10].copy_from_slice(&5000u32.to_le_bytes());
        data[10..12].copy_from_slice(&2400u16.to_le_bytes());
        data[12] = 2; // N
        data[13] = 28; // SBLength
        data[14] = 1; // Source
        data[15] = 2; // SensorModel
        data[16] = 0; // Acceleration
        data[17] = 0; // ObsInfo
        data[18..26].copy_from_slice(&1.5f64.to_le_bytes());
        data[26..34].copy_from_slice(&2.5f64.to_le_bytes());
        data[34..42].copy_from_slice(&3.5f64.to_le_bytes());
        data[42] = 2; // Source
        data[43] = 3; // SensorModel
        data[44] = 1; // Angular rate
        data[45] = 0; // ObsInfo
        data[46..54].copy_from_slice(&4.0f64.to_le_bytes());
        data[54..62].copy_from_slice(&5.0f64.to_le_bytes());
        data[62..70].copy_from_slice(&6.0f64.to_le_bytes());

        let header = header_for(block_ids::EXT_SENSOR_MEAS, data.len(), 5000, 2400);
        let block = ExtSensorMeasBlock::parse(&header, &data).unwrap();
        assert_eq!(block.tow_seconds(), 5.0);
        assert_eq!(block.wnc(), 2400);
        assert_eq!(block.n, 2);
        assert_eq!(block.meas_sets.len(), 2);
        assert_eq!(block.meas_sets[0].source, 1);
        assert_eq!(block.meas_sets[0].x_m(), Some(1.5));
        assert_eq!(block.meas_sets[0].y_m(), Some(2.5));
        assert_eq!(block.meas_sets[0].z_m(), Some(3.5));
        assert_eq!(block.meas_sets[1].x_m(), Some(4.0));
    }

    #[test]
    fn test_ext_sensor_meas_dnu() {
        let mut data = vec![0u8; 50];
        data[6..10].copy_from_slice(&5000u32.to_le_bytes());
        data[10..12].copy_from_slice(&2400u16.to_le_bytes());
        data[12] = 1;
        data[13] = 28;
        data[18..26].copy_from_slice(&F64_DNU.to_le_bytes());

        let header = header_for(block_ids::EXT_SENSOR_MEAS, data.len(), 5000, 2400);
        let block = ExtSensorMeasBlock::parse(&header, &data).unwrap();
        assert!(block.meas_sets[0].x_m().is_none());
    }

    #[test]
    fn test_ext_sensor_status_parse() {
        let mut data = vec![0u8; 23];
        data[6..10].copy_from_slice(&6000u32.to_le_bytes());
        data[10..12].copy_from_slice(&2500u16.to_le_bytes());
        data[12] = 1; // Source
        data[13] = 2; // SensorModel
        data[14] = 0; // StatusType
        data[18..23].copy_from_slice(&[0x01, 0x02, 0x03, 0x04, 0x05]);

        let header = header_for(block_ids::EXT_SENSOR_STATUS, data.len(), 6000, 2500);
        let block = ExtSensorStatusBlock::parse(&header, &data).unwrap();
        assert_eq!(block.tow_seconds(), 6.0);
        assert_eq!(block.source, 1);
        assert_eq!(block.sensor_model, 2);
        assert_eq!(block.status_bits.len(), 5);
    }

    #[test]
    fn test_ext_sensor_setup_parse() {
        let mut data = vec![0u8; 30];
        data[6..10].copy_from_slice(&7000u32.to_le_bytes());
        data[10..12].copy_from_slice(&2600u16.to_le_bytes());
        data[12] = 2; // N
        data[13] = 4; // SBLength
        data[14] = 1;
        data[15] = 2;
        data[16..18].copy_from_slice(&0x0102u16.to_le_bytes());
        data[18] = 2;
        data[19] = 3;
        data[20..22].copy_from_slice(&0x0304u16.to_le_bytes());

        let header = header_for(block_ids::EXT_SENSOR_SETUP, data.len(), 7000, 2600);
        let block = ExtSensorSetupBlock::parse(&header, &data).unwrap();
        assert_eq!(block.tow_seconds(), 7.0);
        assert_eq!(block.n, 2);
        assert_eq!(block.sensors.len(), 2);
        assert_eq!(block.sensors[0].source, 1);
        assert_eq!(block.sensors[0].meas_type, 0x0102);
        assert_eq!(block.sensors[1].sensor_model, 3);
    }
}
