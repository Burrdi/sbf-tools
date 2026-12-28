//! CRC-valid frames exercising dependencies between decoded observables.
use sbf_tools::{
    block_ids, crc16_ccitt, Meas3Decoder, Meas3RangesBlock, SbfBlock, SbfFrame, SignalType,
};

fn block(id: u16, tow: u32, body: &[u8]) -> SbfBlock {
    let mut bytes = vec![0; (14 + body.len()).next_multiple_of(4)];
    let size = bytes.len() as u16;
    bytes[..2].copy_from_slice(b"$@");
    bytes[4..6].copy_from_slice(&id.to_le_bytes());
    bytes[6..8].copy_from_slice(&size.to_le_bytes());
    bytes[8..12].copy_from_slice(&tow.to_le_bytes());
    bytes[12..14].copy_from_slice(&2200u16.to_le_bytes());
    bytes[14..14 + body.len()].copy_from_slice(body);
    let crc = crc16_ccitt(&bytes[4..]);
    bytes[2..4].copy_from_slice(&crc.to_le_bytes());
    let frame = SbfFrame::parse(&bytes).unwrap();
    let result = frame.decode().unwrap();
    assert_eq!(frame.bytes(), bytes);
    result
}

fn ranges(tow: u32, system: u8, data: &[u8]) -> Meas3RangesBlock {
    // One second between reference epochs.
    let mut body = vec![0, 0, system, 0, 0x20, 0];
    body.extend_from_slice(data);
    let SbfBlock::Meas3Ranges(value) = block(block_ids::MEAS3_RANGES, tow, &body) else {
        panic!()
    };
    value
}

fn short_master(cmc: u32, slaves: u32) -> [u8; 8] {
    let mut data = [0; 8];
    let bits = 1 | (cmc << 1) | (1 << 20) | (10 << 23) | (slaves << 28);
    data[..4].copy_from_slice(&bits.to_le_bytes());
    data[4..].copy_from_slice(&10_000u32.to_le_bytes());
    data
}

#[test]
fn unknown_carriers_do_not_invent_phase_or_discard_code() {
    for (system, index, field, channel, phase) in [
        (1, 0, 0, None, true),
        (1, 15, 0, None, false),
        (2, 0, 0, None, false),
        (2, 0, 1, Some(-7), true),
        (2, 0, 14, Some(6), true),
        (2, 0, 15, None, false),
        (2, 4, 0, None, true), // G3 has a fixed frequency.
    ] {
        let mut data = vec![1 | index << 3, 1];
        if system == 2 {
            data.push(field);
        }
        data.extend_from_slice(&short_master(1000, 0));
        let ranges = ranges(1000, system, &data);
        let epoch = Meas3Decoder::new()
            .decode(&ranges, None, None, None, None)
            .unwrap();
        let sat = &epoch.satellites[0];
        let obs = &sat.measurements[0];
        assert!(obs.is_valid());
        assert_eq!(sat.glonass_frequency_number, channel);
        assert_eq!(obs.pseudorange_m(), Some(19_000_010.0));
        assert_eq!(obs.cn0_dbhz(), Some(34.0));
        assert_eq!(obs.carrier_phase_cycles().is_some(), phase);
        assert_eq!(obs.raw_carrier_phase_cycles().is_some(), phase);
    }
}

#[test]
fn missing_carrier_still_consumes_its_doppler_bytes() {
    let mut data = vec![1, 3, 0x80]; // G1 satellites with unknown channel, then k=0.
    data.extend_from_slice(&short_master(1000, 0));
    data.extend_from_slice(&short_master(1000, 0));
    let ranges = ranges(1000, 2, &data);
    let SbfBlock::Meas3Doppler(doppler) =
        block(block_ids::MEAS3_DOPPLER, 1000, &[0, 0, 0x02, 1, 4])
    else {
        panic!()
    };
    let epoch = Meas3Decoder::new()
        .decode(&ranges, None, Some(&doppler), None, None)
        .unwrap();
    assert_eq!(epoch.satellites[0].measurements[0].doppler_hz(), None);
    assert_eq!(
        epoch.satellites[1].measurements[0].doppler_hz(),
        Some((-0.001 / (299_792_458.0 / 1_602.0e6)) as f32)
    );
}

#[test]
fn missing_phase_propagates_only_where_the_packed_encoding_depends_on_it() {
    for (master_cmc, slave_cmc) in [(0, 1), (1, 0), (1, 1)] {
        let mut data = vec![1, 1];
        data.extend_from_slice(&short_master(master_cmc, 1));
        let short_slave = 1u32 | (slave_cmc << 1) | (10_000 << 17);
        data.extend_from_slice(&short_slave.to_le_bytes());
        data.push(1);
        let mut decoder = Meas3Decoder::new();
        let reference = decoder
            .decode(&ranges(1000, 1, &data), None, None, None, None)
            .unwrap();
        let slave = &reference.satellites[0].measurements[1];
        assert_eq!(slave.signal_type, SignalType::L2C);
        assert_eq!(slave.pseudorange_m(), Some(19_000_010.0));
        let has_phase = master_cmc != 0 && slave_cmc != 0;
        assert_eq!(slave.carrier_phase_cycles().is_some(), has_phase);

        // Reuse the layout with both lengths of master delta and a slave delta.
        for delta in [&[2, 0, 4, 0][..], &[14, 0, 0, 1, 0][..]] {
            let mut packed = vec![0];
            packed.extend_from_slice(delta);
            packed.extend_from_slice(&[2, 0, 1]);
            let epoch = decoder
                .decode(&ranges(1100, 1, &packed), None, None, None, None)
                .unwrap();
            let obs = &epoch.satellites[0].measurements;
            assert!(obs[0].pseudorange_m().is_some());
            assert_eq!(obs[0].carrier_phase_cycles().is_some(), master_cmc != 0);
            assert_eq!(obs[1].pseudorange_m().is_some(), has_phase);
            assert_eq!(obs[1].carrier_phase_cycles().is_some(), has_phase);
            assert!(obs[1].cn0_dbhz().is_some());
        }
    }
}

#[test]
fn long_slave_can_recover_phase_without_the_master_phase() {
    let mut data = vec![1, 1];
    data.extend_from_slice(&short_master(0, 1));
    data.extend_from_slice(&[4, 0, 0, 0, 0, 0, 0]);
    let epoch = Meas3Decoder::new()
        .decode(&ranges(1000, 1, &data), None, None, None, None)
        .unwrap();
    let obs = &epoch.satellites[0].measurements;
    assert!(obs[0].carrier_phase_cycles().is_none());
    assert!(obs[1].pseudorange_m().is_some());
    assert!(obs[1].carrier_phase_cycles().is_some());
}

#[test]
fn optional_accessors_preserve_raw_values_and_reject_invalid_results() {
    for invalid in [
        f64::from_bits(0x7ff8_0000_0000_0042),
        f64::INFINITY,
        f64::NEG_INFINITY,
        -2e10,
        f64::MAX,
    ] {
        let mut pvt = [0; 74];
        pvt[2..10].copy_from_slice(&invalid.to_le_bytes());
        pvt[10..18].copy_from_slice(&0.5_f64.to_le_bytes());
        let SbfBlock::PvtGeodetic(pvt) = block(block_ids::PVT_GEODETIC, 1, &pvt) else {
            panic!()
        };
        assert_eq!(pvt.latitude_rad().to_bits(), invalid.to_bits());
        assert_eq!(pvt.latitude_deg(), None);
        assert_eq!(pvt.longitude_deg(), Some(0.5_f64.to_degrees()));
        let mut nav = [0; 126];
        nav[66..74].copy_from_slice(&invalid.to_le_bytes());
        let SbfBlock::GpsNav(nav) = block(block_ids::GPS_NAV, 1, &nav) else {
            panic!()
        };
        assert_eq!(nav.sqrt_a.to_bits(), invalid.to_bits());
        assert_eq!(nav.semi_major_axis_m_opt(), None);
    }
    for invalid in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -2e10, -1.0] {
        let mut cov = [0; 42];
        cov[2..6].copy_from_slice(&invalid.to_le_bytes());
        cov[6..10].copy_from_slice(&4f32.to_le_bytes());
        let SbfBlock::PosCovCartesian(cov) = block(block_ids::POS_COV_CARTESIAN, 1, &cov) else {
            panic!()
        };
        assert_eq!(cov.cov_xx.to_bits(), invalid.to_bits());
        assert_eq!(cov.x_std_m(), None);
        assert_eq!(cov.y_std_m(), Some(2.0));
    }
}

#[test]
fn satellite_wire_ids_round_trip_and_invalid_prns_do_not_alias_other_systems() {
    use sbf_tools::{Constellation::*, SatelliteId};
    assert_eq!(SatelliteId::from_svid(0), None);
    for svid in 1..=255 {
        assert_eq!(SatelliteId::from_svid(svid).unwrap().to_svid(), svid);
    }
    for system in [GPS, GLONASS, Galileo, BeiDou, QZSS, SBAS, NavIC] {
        for prn in 0..=255 {
            let id = SatelliteId::new(system, prn);
            if id.to_svid() != 0 {
                assert_eq!(SatelliteId::from_svid(id.to_svid()), Some(id));
            }
        }
    }
}

#[test]
fn glonass_navigation_uses_the_same_slot_and_channel_as_measurements() {
    for (svid, slot, raw, channel) in [
        (38, 1, 1, Some(-7)),
        (61, 24, 14, Some(6)),
        (62, 0, 0, None),
        (63, 25, 8, Some(0)),
        (68, 30, 15, None),
        (0, 0, 255, None),
    ] {
        let mut body = [0; 82];
        body[0] = svid;
        body[1] = raw;
        body[2..10].copy_from_slice(&1.5f64.to_le_bytes());
        body[26..30].copy_from_slice(&(-2e10f32).to_le_bytes());
        body[38..42].copy_from_slice(&f32::INFINITY.to_le_bytes());
        let SbfBlock::GloNav(nav) = block(block_ids::GLO_NAV, 1, &body) else {
            panic!()
        };
        let SbfBlock::GloAlm(alm) = block(block_ids::GLO_ALM, 1, &body[..46]) else {
            panic!()
        };
        let SbfBlock::GloTime(time) = block(block_ids::GLO_TIME, 1, &body[..26]) else {
            panic!()
        };
        assert_eq!([nav.slot(), alm.slot(), time.slot()], [slot; 3]);
        assert_eq!(
            [
                nav.glonass_frequency_number(),
                alm.glonass_frequency_number(),
                time.glonass_frequency_number()
            ],
            [channel; 3]
        );
        assert_eq!(nav.freq_nr as u8, raw);
        assert_eq!(nav.position_m_opt(), Some((1500.0, 0.0, 0.0)));
        assert_eq!(nav.velocity_mps_opt(), None);
        assert_eq!(nav.acceleration_mps2_opt(), None);
    }
}

#[test]
fn gnss_modes_and_flags_follow_the_wire_table() {
    use sbf_tools::PvtMode::*;
    let modes = [
        NoFix,
        StandAlone,
        Dgps,
        Fixed,
        RtkFixed,
        RtkFloat,
        Sbas,
        MovingBaseRtkFixed,
        MovingBaseRtkFloat,
        FixedPpp,
        Ppp,
        RtkFloatWideLaneFixed,
        Locata,
        Unknown(13),
        Unknown(14),
        Unknown(15),
    ];
    for mode in 0u8..=255 {
        let mut body = [0; 74];
        body[0] = mode;
        let SbfBlock::PvtGeodetic(pvt) = block(block_ids::PVT_GEODETIC, 1, &body) else {
            panic!()
        };
        let code = mode & 15;
        assert_eq!(pvt.mode_raw(), mode);
        assert_eq!(pvt.mode(), modes[code as usize]);
        assert_eq!(pvt.mode().is_rtk(), matches!(code, 4 | 5 | 7 | 8 | 11));
        assert_eq!(pvt.mode().is_ppp(), matches!(code, 9 | 10));
        let fixed = (1..=12).contains(&code);
        assert_eq!(pvt.has_fix(), fixed);
        assert_eq!(pvt.is_2d_fix(), fixed && mode & 128 != 0);
        assert_eq!(pvt.is_3d_fix(), fixed && mode & 128 == 0);
    }
}

#[test]
fn cartesian_and_event_pvt_share_physical_units_and_quality() {
    use sbf_tools::{PvtError, PvtMode};
    let mut body = [0; 82];
    body[0] = 0x44;
    body[1] = 10;
    body[26..30].copy_from_slice(&3.25f32.to_le_bytes());
    body[42..46].copy_from_slice(&75f32.to_le_bytes());
    body[46..54].copy_from_slice(&(-0.25f64).to_le_bytes());
    body[54..58].copy_from_slice(&1.5f32.to_le_bytes());
    body[64..66].copy_from_slice(&450u16.to_le_bytes());
    body[74..76].copy_from_slice(&1000u16.to_le_bytes());
    body[76..78].copy_from_slice(&125u16.to_le_bytes());
    body[78..80].copy_from_slice(&u16::MAX.to_le_bytes());
    body[80] = 0x51;
    macro_rules! check {
        ($pvt:ident) => {{
            assert_eq!($pvt.mode(), PvtMode::RtkFixed);
            assert_eq!($pvt.mode_raw(), 0x44);
            assert_eq!($pvt.error_raw(), 10);
            assert_eq!($pvt.error(), PvtError::AmbiguitiesNotFixed);
            assert!(!$pvt.has_fix() && !$pvt.is_2d_fix() && !$pvt.is_3d_fix());
            assert_eq!($pvt.undulation_m(), Some(3.25));
            assert_eq!($pvt.course_over_ground_deg(), Some(75.0));
            assert_eq!($pvt.clock_bias_ms(), Some(-0.25));
            assert_eq!($pvt.clock_drift_ppm(), Some(1.5));
            assert_eq!($pvt.mean_corr_age_seconds(), Some(4.5));
            assert_eq!($pvt.latency_raw(), 1000);
            assert_eq!($pvt.latency_seconds(), Some(0.1));
            assert_eq!($pvt.h_accuracy_m(), Some(1.25));
            assert_eq!($pvt.v_accuracy_m(), None);
            assert_eq!($pvt.misc, Some(0x51));
        }};
    }
    for id in [
        block_ids::PVT_CARTESIAN,
        block_ids::PVT_GEODETIC,
        block_ids::EXT_EVENT_PVT_CARTESIAN,
        block_ids::EXT_EVENT_PVT_GEODETIC,
    ] {
        match block(id | (2 << 13), 1, &body) {
            SbfBlock::PvtCartesian(b) => check!(b),
            SbfBlock::PvtGeodetic(b) => check!(b),
            SbfBlock::ExtEventPvtCartesian(b) => check!(b),
            SbfBlock::ExtEventPvtGeodetic(b) => check!(b),
            _ => panic!(),
        }
    }
}

#[test]
fn integrated_navigation_has_a_separate_gnss_mode_and_error_codes() {
    use sbf_tools::{PvtError, PvtMode};
    for (code, expected) in [
        (0, PvtMode::NoFix),
        (1, PvtMode::ExtrapolatedExternalSensors),
        (2, PvtMode::LooselyIntegrated),
        (3, PvtMode::TightlyIntegrated),
        (4, PvtMode::ExtrapolatedGnss),
        (5, PvtMode::Unknown(5)),
    ] {
        let mut body = [0; 50];
        body[0] = code;
        body[1] = 23;
        body[6] = 5;
        let SbfBlock::IntPvCart(pvt) = block(block_ids::INT_PV_CART, 1, &body) else {
            panic!()
        };
        assert_eq!(pvt.mode(), expected);
        assert_eq!(pvt.gnss_mode(), PvtMode::RtkFloat);
        assert_eq!(pvt.error(), PvtError::AlignmentInProgress);
    }
    assert_eq!(PvtError::from_error_byte(5), PvtError::NoCovergence);
    assert_eq!(PvtError::from_error_byte(5), PvtError::NoConvergence);
    assert_eq!(PvtError::from_error_byte(255), PvtError::Unknown(255));
}

#[cfg(feature = "serde")]
#[test]
fn previous_error_spelling_remains_readable() {
    use sbf_tools::PvtError;
    let legacy = r#""NoCovergence""#;
    assert_eq!(
        serde_json::from_str::<PvtError>(legacy).unwrap(),
        PvtError::NoConvergence
    );
}

#[test]
fn external_sensor_union_respects_type_stride_and_reserved_bytes() {
    use sbf_tools::ExtSensorMeasurement::*;
    let mut body = vec![5, 32];
    for kind in [3, 4, 20, 2, 255] {
        let mut row = [0xa5; 32];
        row[2] = kind;
        match kind {
            3 => {
                row[4..6].copy_from_slice(&(-31i16).to_le_bytes());
                row[6..8].copy_from_slice(&6093u16.to_le_bytes());
            }
            4 => {
                for (dst, v) in row[4..28]
                    .as_chunks_mut::<4>()
                    .0
                    .iter_mut()
                    .zip([1.5f32, -2.0, -2e10, 0.25, 0.5, 0.75])
                {
                    dst.copy_from_slice(&v.to_le_bytes());
                }
            }
            20 => row[4..12].copy_from_slice(&1.0f64.to_le_bytes()),
            _ => (),
        }
        body.extend_from_slice(&row);
    }
    let SbfBlock::ExtSensorMeas(sensor) = block(block_ids::EXT_SENSOR_MEAS, 1, &body) else {
        panic!()
    };
    let sets = &sensor.meas_sets;
    assert_eq!(
        sets[0].measurement(),
        Info {
            temperature_raw: -31,
            sequence_number: 6093
        }
    );
    assert_eq!(sets[0].x_m(), None);
    assert_eq!(
        sets[1].measurement(),
        Velocity {
            velocity: [1.5, -2.0, -2e10],
            std_dev: [0.25, 0.5, 0.75]
        }
    );
    assert_eq!(
        (sets[1].x_m(), sets[1].y_m(), sets[1].z_m()),
        (Some(1.5), Some(-2.0), None)
    );
    assert_eq!(sets[2].measurement(), ZeroVelocityFlag(1.0));
    assert_eq!(sets[3].measurement(), MagneticField([0xa5; 24]));
    assert_eq!(
        sets[4].measurement(),
        Unknown {
            meas_type: 255,
            data: [0xa5; 24]
        }
    );
    for (set, row) in sets.iter().zip(body[2..].as_chunks::<32>().0) {
        assert_eq!(set.raw_data(), &row[4..28]);
    }
}

#[test]
fn a_channel_change_cannot_reuse_an_fdma_carrier_phase() {
    let mut decoder = Meas3Decoder::new();
    let mut reference = vec![1, 1, 8];
    reference.extend_from_slice(&short_master(1000, 0));
    decoder
        .decode(&ranges(1000, 2, &reference), None, None, None, None)
        .unwrap();
    for (channel, available) in [(9, false), (8, true)] {
        let delta = ranges(1100, 2, &[1, 1, channel, 2, 0, 4, 0]);
        let epoch = decoder.decode(&delta, None, None, None, None).unwrap();
        let obs = &epoch.satellites[0].measurements[0];
        assert!(obs.pseudorange_m().is_some());
        assert_eq!(obs.carrier_phase_cycles().is_some(), available);
    }
}

#[test]
fn sparse_masks_keep_satellite_channels_and_slave_deltas_in_wire_order() {
    // Only R01 and R25. Each master has slaves at signal indices 1 and 4.
    let mut packed = vec![4, 1, 0, 0, 1, 0xe1];
    for _ in 0..2 {
        packed.extend_from_slice(&short_master(1000, 0b1001));
        for _ in 0..2 {
            packed.extend_from_slice(&(1u32 | 2 | (10_000 << 17)).to_le_bytes());
            packed.push(1);
        }
    }
    let mut decoder = Meas3Decoder::new();
    let mut delta = vec![0]; // Reuse the satellite layout from the reference.
    for _ in 0..2 {
        delta.extend_from_slice(&[2, 0, 4, 0, 2, 0, 1, 2, 0, 1]);
    }
    for frame in [ranges(1000, 2, &packed), ranges(1100, 2, &delta)] {
        let result = decoder.decode(&frame, None, None, None, None).unwrap();
        assert_eq!(result.satellites.len(), 2);
        for (satellite, (slot, channel)) in result.satellites.iter().zip([(1, -7), (25, 6)]) {
            assert_eq!(satellite.sat_id.prn, slot);
            assert_eq!(satellite.glonass_frequency_number, Some(channel));
            assert_eq!(satellite.measurements.len(), 3);
            for (obs, signal) in satellite.measurements.iter().zip([
                SignalType::G1CA,
                SignalType::G2CA,
                SignalType::G3,
            ]) {
                assert_eq!(obs.signal_type, signal);
                assert!(obs.carrier_phase_cycles().is_some());
                assert!(obs.pseudorange_m().is_some());
            }
        }
    }
}
