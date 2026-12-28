//! Independent shape fixtures from RxTools sbfdef.h 3.1.13. Variable groups
//! have zero members with their real record strides, then targeted tests below
//! exercise populated records. Field patches use offsets from the sync marker.
use sbf_tools::{block_ids, calculate_block_crc, SbfBlock, SbfFrame, BLOCK_CATALOG};
use std::collections::BTreeSet;

type Shape = (u16, u8, usize, &'static [(usize, u8)]);
const SHAPES: &[Shape] = &[
    (4000, 0, 20, &[(15, 12)]),
    (4000, 1, 20, &[(15, 16)]),
    (4000, 2, 20, &[(15, 16)]),
    (4000, 3, 20, &[(15, 16)]),
    (4001, 0, 32, &[]),
    (4002, 0, 152, &[]),
    (4003, 0, 64, &[]),
    (4004, 0, 96, &[]),
    (4004, 1, 100, &[]),
    (4005, 0, 60, &[]),
    (4006, 0, 88, &[]),
    (4006, 1, 88, &[]),
    (4006, 2, 96, &[]),
    (4006, 3, 96, &[]),
    (4007, 0, 88, &[]),
    (4007, 1, 88, &[]),
    (4007, 2, 96, &[]),
    (4007, 3, 96, &[]),
    (4008, 0, 16, &[(15, 40)]),
    (4008, 1, 16, &[(15, 48)]),
    (4009, 0, 20, &[(15, 12), (16, 12)]),
    (4009, 1, 20, &[(15, 12), (16, 12)]),
    (4010, 0, 36, &[(15, 24)]),
    (4011, 0, 36, &[]),
    (4012, 0, 16, &[(15, 8)]),
    (4012, 1, 16, &[(15, 12)]),
    (4013, 0, 20, &[(15, 12), (16, 8)]),
    (4014, 0, 32, &[(29, 4)]),
    (4014, 1, 32, &[(29, 4)]),
    (4015, 0, 16, &[]),
    (4016, 0, 20, &[(15, 4)]),
    (4017, 0, 92, &[]),
    (4018, 0, 60, &[]),
    (4019, 0, 60, &[]),
    (4020, 0, 52, &[]),
    (4021, 0, 52, &[]),
    (4022, 0, 52, &[]),
    (4023, 0, 52, &[]),
    (4024, 0, 84, &[]),
    (4025, 0, 44, &[]),
    (4026, 0, 32, &[]),
    (4027, 0, 20, &[(15, 20), (16, 12)]),
    (4027, 1, 20, &[(15, 20), (16, 12)]),
    (4028, 0, 16, &[(15, 52)]),
    (4029, 0, 64, &[]),
    (4030, 0, 32, &[]),
    (4031, 0, 40, &[]),
    (4032, 0, 32, &[]),
    (4033, 0, 60, &[]),
    (4034, 0, 40, &[]),
    (4035, 0, 20, &[(15, 20), (16, 8)]),
    (4035, 1, 20, &[(15, 28), (16, 8)]),
    (4036, 0, 40, &[]),
    (4037, 0, 88, &[]),
    (4037, 1, 88, &[]),
    (4037, 2, 96, &[]),
    (4037, 3, 96, &[]),
    (4038, 0, 88, &[]),
    (4038, 1, 88, &[]),
    (4038, 2, 96, &[]),
    (4038, 3, 96, &[]),
    (4039, 0, 20, &[(16, 8)]),
    (4039, 1, 20, &[(16, 8)]),
    (4040, 0, 32, &[]),
    (4041, 0, 16, &[]),
    (4041, 1, 44, &[]),
    (4041, 2, 80, &[]),
    (4042, 0, 172, &[]),
    (4043, 0, 16, &[(15, 52)]),
    (4044, 0, 108, &[]),
    (4044, 1, 108, &[]),
    (4045, 0, 60, &[]),
    (4046, 0, 20, &[(15, 8)]),
    (4046, 1, 20, &[(15, 8)]),
    (4047, 0, 60, &[]),
    (4049, 0, 84, &[]),
    (4050, 0, 16, &[(15, 28)]),
    (4051, 0, 20, &[(15, 32)]),
    (4052, 0, 44, &[]),
    (4053, 0, 16, &[(15, 4)]),
    (4054, 0, 36, &[(15, 56)]),
    (4055, 0, 40, &[]),
    (4055, 1, 40, &[]),
    (4055, 2, 120, &[]),
    (4056, 0, 80, &[]),
    (4057, 0, 16, &[(15, 4)]),
    (4057, 1, 16, &[(15, 8)]),
    (4057, 2, 16, &[(15, 20)]),
    (4058, 0, 56, &[]),
    (4058, 1, 88, &[]),
    (4059, 0, 20, &[(15, 16)]),
    (4059, 1, 20, &[(15, 16)]),
    (4060, 0, 64, &[]),
    (4061, 0, 64, &[]),
    (4062, 0, 40, &[]),
    (4063, 0, 40, &[]),
    (4064, 0, 40, &[]),
    (4065, 0, 40, &[]),
    (4066, 0, 60, &[]),
    (4067, 0, 60, &[]),
    (4068, 0, 60, &[]),
    (4069, 0, 272, &[]),
    (4070, 0, 48, &[]),
    (4070, 1, 48, &[]),
    (4072, 0, 40, &[]),
    (4075, 0, 80, &[]),
    (4076, 0, 32, &[]),
    (4076, 1, 32, &[]),
    (4079, 0, 32, &[]),
    (4080, 0, 264, &[]),
    (4081, 0, 140, &[]),
    (4082, 0, 16, &[]),
    (4083, 0, 20, &[(15, 4)]),
    (4083, 1, 20, &[(15, 8)]),
    (4083, 2, 20, &[(15, 12)]),
    (4084, 0, 20, &[(15, 112)]),
    (4085, 0, 20, &[(15, 8)]),
    (4086, 0, 20, &[(15, 8)]),
    (4087, 0, 20, &[(15, 4), (16, 6)]),
    (4088, 0, 84, &[]),
    (4089, 0, 36, &[]),
    (4090, 0, 16, &[(15, 20)]),
    (4091, 0, 20, &[(15, 12), (16, 4)]),
    (4091, 1, 20, &[(15, 16), (16, 2)]),
    (4092, 0, 20, &[(15, 8)]),
    (4093, 0, 60, &[]),
    (4094, 0, 44, &[]),
    (4095, 0, 140, &[]),
    (4096, 0, 68, &[]),
    (4096, 1, 68, &[(67, 16)]),
    (4097, 0, 20, &[]),
    (4098, 0, 20, &[(15, 16)]),
    (4098, 1, 20, &[(15, 20)]),
    (4099, 0, 148, &[]),
    (4100, 0, 24, &[(16, 8)]),
    (4101, 0, 16, &[]),
    (4102, 0, 20, &[(15, 4), (16, 4)]),
    (4103, 0, 24, &[]),
    (4105, 0, 16, &[]),
    (4105, 1, 32, &[]),
    (4105, 2, 48, &[]),
    (4106, 0, 28, &[]),
    (4107, 0, 16, &[(15, 12)]),
    (4108, 0, 32, &[]),
    (4109, 0, 20, &[]),
    (4110, 0, 16, &[]),
    (4111, 0, 16, &[]),
    (4112, 0, 16, &[]),
    (4113, 0, 16, &[]),
    (4115, 0, 20, &[(15, 20), (16, 12)]),
    (4116, 0, 60, &[]),
    (4119, 0, 60, &[]),
    (4120, 0, 48, &[]),
    (4121, 0, 32, &[]),
    (4122, 0, 16, &[(15, 4)]),
    (4200, 0, 28, &[]),
    (4201, 0, 16, &[(15, 20)]),
    (4201, 1, 16, &[(15, 24)]),
    (4201, 2, 16, &[(15, 24)]),
    (4201, 3, 16, &[(15, 24)]),
    (4202, 0, 24, &[]),
    (4202, 1, 68, &[]),
    (4202, 2, 72, &[]),
    (4203, 0, 16, &[]),
    (4204, 0, 16, &[(15, 16)]),
    (4211, 0, 32, &[]),
    (4212, 0, 20, &[]),
    (4212, 1, 24, &[]),
    (4214, 0, 52, &[]),
    (4214, 1, 56, &[]),
    (4215, 0, 24, &[(23, 12)]),
    (4216, 0, 16, &[(15, 52)]),
    (4217, 0, 16, &[(15, 52)]),
    (4218, 0, 248, &[]),
    (4219, 0, 92, &[]),
    (4220, 0, 16, &[(15, 8)]),
    (4221, 0, 248, &[]),
    (4222, 0, 76, &[]),
    (4223, 0, 20, &[]),
    (4224, 0, 40, &[]),
    (4224, 1, 64, &[]),
    (4225, 0, 52, &[]),
    (4226, 0, 56, &[]),
    (4227, 0, 248, &[]),
    (4228, 0, 52, &[]),
    (4229, 0, 52, &[]),
    (4230, 0, 56, &[]),
    (4231, 0, 48, &[]),
    (4232, 0, 88, &[]),
    (4232, 1, 88, &[]),
    (4232, 2, 96, &[]),
    (4232, 3, 96, &[]),
    (4233, 0, 20, &[]),
    (4234, 0, 60, &[]),
    (4234, 1, 64, &[]),
    (4235, 0, 24, &[]),
    (4236, 0, 16, &[]),
    (4237, 0, 44, &[]),
    (4238, 0, 16, &[(15, 4)]),
    (4239, 0, 88, &[]),
    (4240, 0, 16, &[(15, 12)]),
    (4241, 0, 68, &[]),
    (4242, 0, 144, &[]),
    (4243, 0, 16, &[]),
    (4244, 0, 28, &[]),
    (4245, 0, 52, &[]),
    (4246, 0, 52, &[]),
    (4247, 0, 32, &[]),
    (4248, 0, 52, &[]),
    (4249, 0, 36, &[]),
    (4251, 0, 160, &[]),
    (4252, 0, 160, &[]),
    (4253, 0, 152, &[]),
    (4254, 0, 128, &[]),
    (4255, 0, 20, &[(15, 20)]),
    (4256, 0, 80, &[]),
    (4257, 0, 48, &[]),
    (4258, 0, 176, &[]),
    (4259, 0, 172, &[]),
    (4260, 0, 176, &[]),
    (4261, 0, 16, &[(15, 36)]),
    (4262, 0, 248, &[]),
    (4267, 0, 72, &[(69, 20)]),
    (4268, 0, 36, &[(15, 56)]),
    (4270, 0, 272, &[]),
    (4271, 0, 272, &[]),
    (4272, 0, 136, &[]),
    (4272, 1, 136, &[]),
    (4273, 0, 148, &[]),
    (4274, 0, 520, &[]),
    (4275, 0, 136, &[]),
    (4275, 1, 136, &[]),
    (5891, 0, 140, &[]),
    (5892, 0, 60, &[]),
    (5893, 0, 48, &[]),
    (5894, 0, 40, &[]),
    (5895, 0, 56, &[]),
    (5896, 0, 104, &[]),
    (5897, 0, 72, &[]),
    (5898, 0, 48, &[]),
    (5902, 0, 268, &[]),
    (5902, 1, 288, &[]),
    (5902, 2, 328, &[]),
    (5902, 3, 368, &[]),
    (5902, 4, 424, &[]),
    (5903, 0, 76, &[]),
    (5904, 0, 80, &[]),
    (5905, 0, 56, &[]),
    (5906, 0, 56, &[]),
    (5907, 0, 56, &[]),
    (5908, 0, 56, &[]),
    (5909, 0, 32, &[]),
    (5910, 0, 16, &[(15, 12)]),
    (5911, 0, 20, &[]),
    (5912, 0, 16, &[(15, 12)]),
    (5913, 0, 28, &[]),
    (5914, 0, 24, &[]),
    (5915, 0, 40, &[(39, 12)]),
    (5917, 0, 24, &[(23, 8)]),
    (5918, 0, 48, &[]),
    (5919, 0, 16, &[]),
    (5921, 0, 16, &[]),
    (5922, 0, 16, &[]),
    (5924, 0, 28, &[]),
    (5924, 1, 32, &[]),
    (5925, 0, 16, &[]),
    (5926, 0, 68, &[]),
    (5927, 0, 20, &[(19, 8)]),
    (5928, 0, 72, &[]),
    (5929, 0, 68, &[]),
    (5930, 0, 112, &[]),
    (5931, 0, 220, &[]),
    (5932, 0, 20, &[(16, 40)]),
    (5933, 0, 20, &[(18, 8)]),
    (5934, 0, 20, &[(17, 24)]),
    (5935, 0, 16, &[(15, 64)]),
    (5936, 0, 16, &[]),
    (5938, 0, 44, &[]),
    (5939, 0, 40, &[]),
    (5940, 0, 48, &[]),
    (5941, 0, 56, &[]),
    (5942, 0, 16, &[(15, 52)]),
    (5943, 0, 16, &[]),
    (5944, 0, 20, &[(15, 20), (16, 12)]),
    (5947, 0, 56, &[]),
    (5948, 0, 36, &[]),
    (5949, 0, 44, &[]),
    (5950, 0, 40, &[]),
    (5958, 0, 92, &[]),
    (5959, 0, 52, &[]),
];

fn fixture(id: u16, rev: u8, len: usize, fields: &[(usize, u8)]) -> Vec<u8> {
    let mut bytes = vec![0; len];
    bytes[..2].copy_from_slice(b"$@");
    bytes[4..6].copy_from_slice(&(id | (u16::from(rev) << 13)).to_le_bytes());
    bytes[6..8].copy_from_slice(&(len as u16).to_le_bytes());
    for &(i, b) in fields {
        bytes[i] = b;
    }
    let crc = calculate_block_crc(&bytes[4..]);
    bytes[2..4].copy_from_slice(&crc.to_le_bytes());
    bytes
}

#[test]
fn every_catalogued_revision_has_a_decodable_fixture() {
    let mut seen = BTreeSet::new();
    let mut errors = Vec::new();
    for &(id, rev, len, fields) in SHAPES {
        assert!(seen.insert((id, rev)));
        let bytes = fixture(id, rev, len, fields);
        let frame = SbfFrame::parse(&bytes).unwrap();
        let block = match frame.decode() {
            Ok(block) => block,
            Err(e) => {
                errors.push((id, rev, len, e.to_string()));
                continue;
            }
        };
        assert_eq!(block.block_id(), id);
        assert!(!matches!(block, SbfBlock::Unknown { .. }));
        assert_eq!(frame.header().block_rev, rev);
        assert_eq!(frame.bytes(), bytes);
        #[cfg(feature = "serde")]
        {
            let json = serde_json::to_string(&block).unwrap();
            let round_trip: SbfBlock = serde_json::from_str(&json).unwrap();
            assert_eq!(format!("{round_trip:?}"), format!("{block:?}"));
        }
    }
    assert!(errors.is_empty(), "{errors:?}");
    let mut registered = BTreeSet::new();
    for item in BLOCK_CATALOG {
        assert_eq!(sbf_tools::block_name(item.id), item.name);
        for rev in 0..=item.latest_revision {
            assert!(registered.insert((item.id, rev)));
        }
    }
    assert_eq!(seen, registered);
}

#[test]
fn legacy_tracking_uses_one_record_level() {
    let bytes = fixture(
        block_ids::TRACKING_STATUS,
        0,
        28,
        &[
            (14, 1),
            (15, 12),
            (16, 7),
            (17, 8),
            (20, 0xfe),
            (21, 0xff),
            (22, 0xf7),
        ],
    );
    let SbfBlock::TrackingStatus(s) = SbfFrame::parse(&bytes).unwrap().decode().unwrap() else {
        panic!()
    };
    assert_eq!(s.channels.len(), 1);
    let ch = &s.channels[0];
    assert_eq!(
        (ch.rx_channel, ch.svid, ch.azimuth, ch.elevation),
        (7, 8, -2, -9)
    );
}

#[test]
fn lband_variable_payload_stops_before_channel_and_padding() {
    for rev in 0..=2 {
        let bytes = fixture(
            block_ids::LBAND_RAW,
            rev,
            24,
            &[(14, 2), (16, 1), (20, 3), (21, 4), (22, 5), (23, 9)],
        );
        let SbfBlock::LBandRaw(s) = SbfFrame::parse(&bytes).unwrap().decode().unwrap() else {
            panic!()
        };
        assert_eq!(s.user_data, [3, 4]);
        assert_eq!(s.channel, (rev > 0).then_some(5));
        assert_eq!(s.frequency, 1);
    }
}

#[test]
fn ins_sections_follow_the_mask_in_ascending_bit_order() {
    let bytes = fixture(
        block_ids::INS_NAV_CART,
        0,
        76,
        &[(50, 10), (54, 128), (55, 63), (67, 64)],
    );
    let SbfBlock::InsNavCart(ins) = SbfFrame::parse(&bytes).unwrap().decode().unwrap() else {
        panic!()
    };
    assert_eq!(ins.sections[0].bit, 1);
    assert_eq!(ins.sections[0].values[0], 1.0);
    assert_eq!(ins.sections[1].bit, 3);
    assert_eq!(ins.sections[1].values[0], 2.0);
}

#[test]
fn all_decoders_stay_inside_the_declared_length() {
    // Exercise short prefixes, maximum field values, malformed counts,
    // sub-block strides and combinations that a CRC-only fuzzer rarely finds.
    let mut state = 0xf3cd_68b5u32;
    for &(id, rev, len, fields) in SHAPES {
        let original = fixture(id, rev, len, fields);
        for cut in (8..len).step_by(4) {
            let mut bytes = original.clone();
            bytes[6..8].copy_from_slice(&(cut as u16).to_le_bytes());
            let short = SbfBlock::parse(&bytes[..cut]);
            let with_tail = SbfBlock::parse(&bytes);
            assert_eq!(
                format!("{short:?}"),
                format!("{with_tail:?}"),
                "block {id} rev {rev} at {cut}"
            );
        }
        for i in 0..32 {
            let mut bytes = fixture(id, rev, len + 64, &[]);
            for byte in &mut bytes[8..] {
                state ^= state << 13;
                state ^= state >> 17;
                state ^= state << 5;
                *byte = if i == 0 { 255 } else { state as u8 };
            }
            if let Ok((block, n)) = SbfBlock::parse(&bytes) {
                assert_eq!(n, bytes.len());
                assert_eq!(id, block.block_id());
            }
        }
    }
}

#[test]
fn pvt_quality_is_gated_by_revision_even_when_padding_is_nonzero() {
    let patch = &[
        (85, 4),
        (86, 0x34),
        (87, 0x12),
        (88, 25),
        (90, 100),
        (92, 255),
        (93, 255),
        (94, 7),
    ];
    for id in [4006, 4007, 4037, 4038] {
        for rev in 0..=3 {
            let bytes = fixture(id, rev, 96, patch);
            let frame = SbfFrame::parse(&bytes).unwrap();
            macro_rules! quality {
                ($p:expr) => {
                    (
                        $p.nr_bases,
                        $p.ppp_info,
                        $p.latency_seconds(),
                        $p.h_accuracy_m(),
                        $p.v_accuracy_m(),
                        $p.misc,
                    )
                };
            }
            let actual = match frame.decode().unwrap() {
                SbfBlock::PvtCartesian(b) => quality!(b),
                SbfBlock::PvtGeodetic(b) => quality!(b),
                SbfBlock::ExtEventPvtCartesian(b) => quality!(b),
                SbfBlock::ExtEventPvtGeodetic(b) => quality!(b),
                _ => panic!(),
            };
            let expected = match rev {
                0 => (0, 0, None, None, None, None),
                1 => (4, 0x1234, None, None, None, None),
                _ => (4, 0x1234, Some(0.0025), Some(1.0), None, Some(7)),
            };
            assert_eq!(actual, expected);
        }
    }
}

#[test]
fn borrowed_baseband_view_is_unaligned_and_bounded() {
    let mut storage = vec![0];
    storage.extend(fixture(
        4040,
        0,
        36,
        &[(14, 1), (28, 0x82), (29, 0x7f), (33, 0x3f), (34, 0xff)],
    ));
    let frame = SbfFrame::parse(&storage[1..]).unwrap();
    let samples = frame.bb_samples().unwrap().unwrap();
    assert_eq!(samples.words.as_ptr().cast::<u8>(), storage[29..].as_ptr());
    let SbfBlock::BBSamples(owned) = frame.decode().unwrap() else {
        panic!()
    };
    assert_eq!(owned.sample_iq(0), Some((127, -126)));
    assert_eq!(samples.tow_delta_seconds(), Some(0.5));
    assert_eq!(owned.tow_delta_seconds(), samples.tow_delta_seconds());
    assert!(samples.samples().eq(owned.samples().iter().copied()));
    let bad = fixture(4040, 0, 36, &[(14, 3)]);
    assert!(SbfFrame::parse(&bad).unwrap().bb_samples().is_err());
}

#[test]
fn opaque_support_data_stays_with_the_correct_frame() {
    for (id, rev) in [(4076, 1), (4079, 0), (4211, 0), (7777, 7)] {
        let mut raw = fixture(
            id,
            rev,
            20,
            &[(14, 0x24), (15, 0x40), (18, 0x85), (19, 0xaa)],
        );
        raw.extend(fixture(4001, 0, 32, &[]));
        let frame = SbfFrame::parse(&raw).unwrap();
        assert_eq!(frame.bytes(), &raw[..20]);
        let block = frame.decode().unwrap();
        match &block {
            SbfBlock::PvtSupport(x) => assert_eq!(x.payload(), &raw[14..20]),
            SbfBlock::PvtSupportA(x) => assert_eq!(x.payload(), &raw[14..20]),
            _ => assert_eq!(block.unsupported_payload().unwrap(), &raw[8..20]),
        }
    }
}

#[test]
fn readme_coverage_matches_the_registry() {
    let mut lines = include_str!("../README.md").lines();
    assert!(lines.any(|line| line == "| ID | Block | Revisions | Representation |"));
    assert_eq!(lines.next(), Some("|---:|---|---|---|"));
    let published = lines.take_while(|line| line.starts_with('|'));
    let mut entries = BLOCK_CATALOG.to_vec();
    entries.sort_unstable_by_key(|entry| entry.id);
    let mut table = String::new();
    for entry in entries {
        let revision = match entry.latest_revision {
            0 => "0".into(),
            n => format!("0..={n}"),
        };
        use std::fmt::Write;
        writeln!(
            table,
            "| {} | {} | {revision} | {:?} |",
            entry.id, entry.name, entry.coverage
        )
        .unwrap();
    }
    assert!(
        published.eq(table.lines()),
        "Update the supported blocks table in README.md"
    );
}

#[test]
fn both_meas_epoch_revisions_use_the_six_byte_prefix() {
    for rev in [0, 1] {
        let bytes = fixture(
            4027,
            rev,
            40,
            &[
                (14, 1),
                (15, 20),
                (16, 12),
                (18, 7),
                (19, 0x55),
                (20, 3),
                (22, 1),
                (28, 0x39),
                (29, 0x30),
                (35, 80),
                (36, 10),
            ],
        );
        let SbfBlock::MeasEpoch(epoch) = SbfFrame::parse(&bytes).unwrap().decode().unwrap() else {
            panic!()
        };
        assert_eq!(epoch.cum_clk_jumps, rev * 7);
        assert_eq!(epoch.measurements.len(), 1);
        let m = &epoch.measurements[0];
        assert_eq!(m.rx_channel(), 3);
        assert!((m.doppler_hz_opt().unwrap() - 1.2345).abs() < 1e-9);
    }
}

#[test]
fn channel_states_keep_antenna_order_and_extended_strides() {
    for n in 0..=3 {
        let bytes = fixture(
            4013,
            0,
            64,
            &[
                (14, 1),
                (15, 14),
                (16, 10),
                (20, 1),
                (22, 1),
                (29, n),
                (30, 13),
                (34, 0),
                (36, 9),
                (44, 1),
                (46, 10),
                (54, 2),
                (56, 11),
            ],
        );
        let SbfBlock::ChannelStatus(ch) = SbfFrame::parse(&bytes).unwrap().decode().unwrap() else {
            panic!()
        };
        let sat = &ch.satellites[0];
        assert_eq!((sat.rx_channel, sat.svid_full), (13, 1));
        assert_eq!(sat.states.len(), n as usize);
        assert_eq!(sat.states.spilled(), n > 1);
        for (idx, state) in sat.states.iter().enumerate() {
            assert_eq!(state.antenna, idx as u8);
            assert_eq!(state.tracking_status, idx as u16 + 9);
        }
    }
}

#[test]
fn repeated_layouts_check_the_last_record_including_its_stride() {
    // In these shapes the first patched byte is SBLength (or SB1Length).
    // N precedes it immediately, except for the two-byte N of CorrValues.
    let mut failures = Vec::new();
    for &(id, rev, prefix, fields) in SHAPES {
        let Some(&(offset, stride)) = fields.first() else {
            continue;
        };
        let mut fields = fields.to_vec();
        fields.push((offset - if id == 4100 { 2 } else { 1 }, 2));
        let end = prefix + 2 * usize::from(stride);
        let full = fixture(id, rev, end, &fields);
        let short = fixture(id, rev, end - 4, &fields);
        if let Err(e) = SbfFrame::parse(&full).unwrap().decode() {
            failures.push((id, rev, e.to_string()));
        }
        if SbfFrame::parse(&short).unwrap().decode().is_ok() {
            failures.push((id, rev, "accepted a truncated record".into()));
        }
    }
    assert!(failures.is_empty(), "{failures:?}");
}

#[test]
fn revision_zero_receiver_status_includes_command_and_temperature() {
    let bytes = fixture(
        4014,
        0,
        36,
        &[(28, 1), (29, 4), (30, 42), (31, 127), (32, 9), (33, 255)],
    );
    let SbfBlock::ReceiverStatus(s) = SbfFrame::parse(&bytes).unwrap().decode().unwrap() else {
        panic!()
    };
    assert_eq!(s.cmd_count(), Some(42));
    assert_eq!(s.temperature_celsius(), Some(27));
    assert_eq!(s.agc_data[0].frontend_id, 9);
    assert_eq!(s.agc_data[0].gain_db, -1);
}

#[test]
fn raw_words_are_separate_from_receiver_channel() {
    for (id, len) in [(4017, 60), (4017, 92), (4023, 52), (4026, 32), (4047, 60)] {
        let bytes = fixture(id, 0, len, &[(19, 53), (20, 0x5a), (len - 1, 0x99)]);
        let frame = SbfFrame::parse(&bytes).unwrap();
        let block = frame.decode().unwrap();
        let (rx, words): (u8, &[u8]) = match &block {
            SbfBlock::GpsRawCa(b) => (b.rx_channel, b.nav_bits_slice()),
            SbfBlock::GalRawInav(b) => (b.rx_channel, b.nav_bits_slice()),
            SbfBlock::GloRawCa(b) => (b.rx_channel, b.nav_bits_slice()),
            SbfBlock::CmpRaw(b) => (b.rx_channel, b.nav_bits_slice()),
            _ => panic!(),
        };
        assert_eq!(rx, 53);
        assert_eq!(words, &bytes[20..20 + words.len()]);
        assert_eq!(frame.bytes()[len - 1], 0x99);
    }
}

#[test]
fn galileo_week_numbers_and_signal_fields_have_distinct_offsets() {
    let bytes = fixture(
        4002,
        0,
        152,
        &[
            (124, 5),
            (126, 9),
            (132, 7),
            (133, 11),
            (134, 14),
            (135, 17),
            (148, 0xa5),
        ],
    );
    let SbfBlock::GalNav(nav) = SbfFrame::parse(&bytes).unwrap().decode().unwrap() else {
        panic!()
    };
    assert_eq!((nav.wnt_oe, nav.wnt_oc), (5, 9));
    assert_eq!(
        (
            nav.health_prs,
            nav.sisa_l1e5a,
            nav.sisa_l1e5b,
            nav.sisa_l1ae6a
        ),
        (7, 11, 14, 17)
    );
    assert_eq!(nav.cnav_enc, 0xa5);
}

#[test]
fn event_attitude_layout_is_explicit_when_references_disagree() {
    for start in [19, 20] {
        let bytes = fixture(4237, 0, 44, &[(start + 2, 0x34), (start + 3, 0x42)]);
        let frame = SbfFrame::parse(&bytes).unwrap();
        let angles = if start == 19 {
            sbf_tools::ExtEventAttEulerBlock::from_rxtools_frame(&frame).unwrap()
        } else {
            let SbfBlock::ExtEventAttEuler(e) = frame.decode().unwrap() else {
                panic!()
            };
            e
        };
        assert_eq!(angles.heading_deg(), Some(45.0));
    }
}

#[test]
fn direct_parsers_cannot_consume_bytes_from_the_next_block() {
    use sbf_tools::{GpsRawCaBlock, MeasEpochBlock, ReceiverSetupBlock, SbfBlockParse, SbfError};

    // A complete prefix declares one Type1 record but contains no record.
    let mut bytes = fixture(4027, 1, 20, &[(14, 1), (15, 20), (16, 12)]);
    bytes.extend(fixture(4017, 0, 60, &[]));
    let header = *SbfFrame::parse(&bytes).unwrap().header();
    assert!(MeasEpochBlock::parse(&header, &bytes[2..]).is_err());

    // Scrambled bytes include the CRC but stop at the declared boundary.
    bytes[17] = 0x80;
    let epoch = MeasEpochBlock::parse(&header, &bytes[2..]).unwrap();
    assert_eq!(epoch.scrambled_data(), Some(&bytes[2..20]));

    let fields = &bytes[22..];
    let header = *SbfFrame::parse(&bytes[20..]).unwrap().header();
    assert_eq!(GpsRawCaBlock::BLOCK_ID, header.block_id);
    assert!(matches!(
        GpsRawCaBlock::parse(&header, &fields[..57]),
        Err(SbfError::IncompleteBlock {
            needed: 60,
            have: 59
        })
    ));
    assert!(GpsRawCaBlock::parse(&header, fields).is_ok());
    assert_eq!(ReceiverSetupBlock::BLOCK_ID, block_ids::RECEIVER_SETUP);
    assert_eq!(
        Box::<ReceiverSetupBlock>::BLOCK_ID,
        ReceiverSetupBlock::BLOCK_ID
    );
}

#[test]
fn typed_selection_accepts_aliases_and_skips_unrelated_payloads() {
    use sbf_tools::{DopBlock, MeasEpochBlock};
    for id in [block_ids::DOP_LEGACY, block_ids::DOP] {
        let bytes = fixture(id, 0, 32, &[(16, 123)]);
        let frame = SbfFrame::parse(&bytes).unwrap();
        let dop = frame.decode_as::<DopBlock>().unwrap().unwrap();
        assert_eq!(dop.pdop_raw(), 123);
        assert!(frame.decode_as::<MeasEpochBlock>().unwrap().is_none());
    }
    let bytes = fixture(block_ids::DOP, 0, 16, &[]);
    let frame = SbfFrame::parse(&bytes).unwrap();
    assert!(frame.decode_as::<DopBlock>().is_err());
    assert!(frame.decode_as::<MeasEpochBlock>().unwrap().is_none());
}
