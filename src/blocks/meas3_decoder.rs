//! High-level Meas3 decoding.
//!
//! Septentrio does not publish the packed Meas3 payload layout in the public reference guide.
//! The decoder in this module follows the `sbf2asc` / `sbfread_meas.c` sources shipped with
//! RxTools.

use crate::error::{SbfError, SbfResult};
use crate::types::{SatelliteId, SignalType};

use super::{
    Meas3Cn0HiResBlock, Meas3DopplerBlock, Meas3MpBlock, Meas3PpBlock, Meas3RangesBlock, SbfBlock,
};

use super::measurement::{carrier_frequency_hz, glonass_channel, SPEED_OF_LIGHT_M_S};

const MEAS3_SIG_MAX: usize = 16;
const MEAS3_SAT_MAX: usize = 64;
const MAX_ANTENNAS: usize = 3;

const MEASFLAG_SMOOTHING: u8 = 1 << 0;
const MEASFLAG_HALFCYCLEAMBIGUITY: u8 = 1 << 2;
const MEASFLAG_FIRSTMEAS: u8 = 1 << 3;
const MEASFLAG_APMEINSYNC: u8 = 1 << 5;
const MEASFLAG_VALIDITY: u8 = 1 << 7;

const PR_BASE_M: [f64; 7] = [19e6, 19e6, 22e6, 20e6, 34e6, 34e6, 34e6];
const LOCK_INDICATOR_TO_MS: [u32; 16] = [
    0, 60_000, 30_000, 15_000, 10_000, 5_000, 2_000, 1_000, 500, 200, 100, 50, 40, 20, 10, 0,
];

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum Meas3SatSystem {
    Gps = 0,
    Glo = 1,
    Gal = 2,
    Bds = 3,
    Sbas = 4,
    Qzs = 5,
    Irn = 6,
}

impl Meas3SatSystem {
    fn from_index(index: usize) -> Option<Self> {
        match index {
            0 => Some(Self::Gps),
            1 => Some(Self::Glo),
            2 => Some(Self::Gal),
            3 => Some(Self::Bds),
            4 => Some(Self::Sbas),
            5 => Some(Self::Qzs),
            6 => Some(Self::Irn),
            _ => None,
        }
    }

    // Meas3 masks are indexed by constellation PRN. SBF's compact SVID
    // ranges are discontinuous for BDS, GLONASS, SBAS and NavIC.
    fn satellite(self, index: u8) -> SbfResult<SatelliteId> {
        use crate::Constellation::*;
        let constellation = match self {
            Self::Gps => GPS,
            Self::Glo => GLONASS,
            Self::Gal => Galileo,
            Self::Bds => BeiDou,
            Self::Sbas => SBAS,
            Self::Qzs => QZSS,
            Self::Irn => NavIC,
        };
        let prn = match self {
            Self::Sbas => index + 20,
            Self::Glo if index == 30 => 0,
            _ => index + 1,
        };
        let id = SatelliteId::new(constellation, prn);
        if id.to_svid() == 0 {
            return Err(SbfError::ParseError(
                "Meas3 satellite mask exceeds the constellation range".into(),
            ));
        }
        Ok(id)
    }
}

#[derive(Debug, Clone, Copy)]
struct InternalMeasurement {
    signal_index: u8,
    signal_type: SignalType,
    flags: u8,
    pr_m: Option<f64>,
    l_cycles: Option<f64>,
    doppler_hz: Option<f32>,
    cn0_dbhz: f32,
    raw_cn0_dbhz: Option<u8>,
    pll_timer_ms: u32,
    mp_mm: i16,
    carrier_mp_1_512c: i8,
    smoothing_corr_mm: i16,
    lock_count: u8,
}

impl Default for InternalMeasurement {
    fn default() -> Self {
        Self {
            signal_index: 0,
            signal_type: SignalType::Other(u8::MAX),
            flags: 0,
            pr_m: None,
            l_cycles: None,
            doppler_hz: None,
            cn0_dbhz: 0.0,
            raw_cn0_dbhz: None,
            pll_timer_ms: 0,
            mp_mm: 0,
            carrier_mp_1_512c: 0,
            smoothing_corr_mm: 0,
            lock_count: 0,
        }
    }
}

impl InternalMeasurement {
    fn into_public(self, cn0_adjustment: f32) -> Meas3Measurement {
        let valid = self.flags & MEASFLAG_VALIDITY != 0;
        Meas3Measurement {
            signal_index: self.signal_index,
            signal_type: self.signal_type,
            flags: self.flags,
            pseudorange_m: self.pr_m.filter(|_| valid),
            carrier_phase_cycles: self.l_cycles.filter(|_| valid),
            doppler_hz: self.doppler_hz.filter(|_| valid),
            cn0_dbhz: valid.then_some(self.cn0_dbhz + cn0_adjustment),
            raw_cn0_dbhz: self.raw_cn0_dbhz.filter(|_| valid),
            lock_time_ms: (valid && self.pll_timer_ms != 0).then_some(self.pll_timer_ms),
            multipath_mm: self.mp_mm,
            carrier_multipath_1_512c: self.carrier_mp_1_512c,
            smoothing_correction_mm: self.smoothing_corr_mm,
            lock_count: if self.lock_count == 0 {
                None
            } else {
                Some(self.lock_count)
            },
        }
    }
}

// A delta refers to the packed observation before companion corrections.
// Do not keep Doppler, multipath or high-resolution C/N0 in the reference.
#[derive(Debug, Clone, Copy)]
struct ReferenceObservation {
    signal_index: u8,
    signal_type: SignalType,
    glonass_fn: Option<i8>,
    flags: u8,
    pr_m: Option<f64>,
    l_cycles: Option<f64>,
    cn0_dbhz: f32,
    pll_timer_ms: u32,
}

impl ReferenceObservation {
    fn new(meas: &InternalMeasurement, glonass_fn: Option<i8>) -> Self {
        Self {
            signal_index: meas.signal_index,
            signal_type: meas.signal_type,
            glonass_fn,
            flags: meas.flags & (MEASFLAG_VALIDITY | MEASFLAG_HALFCYCLEAMBIGUITY),
            pr_m: meas.pr_m,
            l_cycles: meas.l_cycles,
            cn0_dbhz: meas.cn0_dbhz,
            pll_timer_ms: meas.pll_timer_ms,
        }
    }

    fn phase(&self, glonass_fn: Option<i8>) -> Option<f64> {
        // FDMA carrier cycles cannot be transferred between channels.
        if self.glonass_fn != glonass_fn && self.signal_type != SignalType::G3 {
            return None;
        }
        self.l_cycles
    }
}

#[derive(Debug, Clone, Default)]
struct ReferenceSatellite {
    // Master first, followed by slaves in ascending signal-mask order.
    measurements: Vec<ReferenceObservation>,
    slave_sig_mask: u32,
    pr_rate_64mm_s: i16,
}

impl ReferenceSatellite {
    // Deltas inherit the reference timer. Only absolute measurements can increase it.
    fn timer_update(&self, measurement: &InternalMeasurement) -> Option<usize> {
        self.measurements.iter().position(|v| {
            v.signal_index == measurement.signal_index
                && v.signal_type == measurement.signal_type
                && measurement.pll_timer_ms > v.pll_timer_ms
        })
    }
}

#[derive(Debug, Clone, Default)]
struct ReferenceConstellation {
    m3satdata_copy: Vec<u8>,
    satellites: Vec<ReferenceSatellite>,
}

#[derive(Debug, Clone, Default)]
struct AntennaReferenceEpoch {
    key: Option<(u16, u32, u32)>,
    constellations: [ReferenceConstellation; 7],
}

#[derive(Debug, Clone, Copy)]
struct MasterDecodeContext<'a> {
    signal_table: &'a [SignalType; MEAS3_SIG_MAX],
    glonass_fn: Option<i8>,
    short_pr_base_m: f64,
    sig_idx_master_short: u8,
    reference_sat: &'a ReferenceSatellite,
    time_since_ref_epoch_ms: u32,
    pr_rate_available: bool,
}

#[derive(Debug, Clone, Copy)]
struct SlaveDecodeContext<'a> {
    signal_type: SignalType,
    sig_idx: u8,
    glonass_fn: Option<i8>,
    master: &'a InternalMeasurement,
    wavelength_master: Option<f64>,
    wavelength_slave: Option<f64>,
    reference_sat: &'a ReferenceSatellite,
    position: usize,
}

#[derive(Debug)]
struct DecodedMaster {
    measurement: InternalMeasurement,
    wavelength: Option<f64>,
    slave_sig_mask: u32,
    pr_rate_64mm_s: i16,
    consumed: usize,
}

/// A single decoded measurement from a Meas3 epoch.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Meas3Measurement {
    pub signal_index: u8,
    pub signal_type: SignalType,
    flags: u8,
    pseudorange_m: Option<f64>,
    carrier_phase_cycles: Option<f64>,
    doppler_hz: Option<f32>,
    cn0_dbhz: Option<f32>,
    raw_cn0_dbhz: Option<u8>,
    lock_time_ms: Option<u32>,
    pub multipath_mm: i16,
    pub carrier_multipath_1_512c: i8,
    pub smoothing_correction_mm: i16,
    pub lock_count: Option<u8>,
}

impl Meas3Measurement {
    pub fn pseudorange_m(&self) -> Option<f64> {
        self.pseudorange_m
    }
    pub fn carrier_phase_cycles(&self) -> Option<f64> {
        self.carrier_phase_cycles
    }
    pub fn doppler_hz(&self) -> Option<f32> {
        self.doppler_hz
    }
    pub fn cn0_dbhz(&self) -> Option<f32> {
        self.cn0_dbhz
    }
    pub fn raw_cn0_dbhz(&self) -> Option<u8> {
        self.raw_cn0_dbhz
    }
    pub fn lock_time_ms(&self) -> Option<u32> {
        self.lock_time_ms
    }
    /// Whether the measurement record is valid. Individual observables can
    /// still be absent, for example when the carrier frequency is unknown.
    pub fn is_valid(&self) -> bool {
        (self.flags & MEASFLAG_VALIDITY) != 0
    }
    pub fn smoothing_active(&self) -> bool {
        (self.flags & MEASFLAG_SMOOTHING) != 0
    }
    pub fn has_half_cycle_ambiguity(&self) -> bool {
        (self.flags & MEASFLAG_HALFCYCLEAMBIGUITY) != 0
    }
    pub fn is_first_measurement(&self) -> bool {
        (self.flags & MEASFLAG_FIRSTMEAS) != 0
    }
    pub fn apme_in_sync(&self) -> bool {
        (self.flags & MEASFLAG_APMEINSYNC) != 0
    }
    pub fn raw_pseudorange_m(&self) -> Option<f64> {
        self.pseudorange_m.map(|value| {
            value + self.multipath_mm as f64 * 0.001 + self.smoothing_correction_mm as f64 * 0.001
        })
    }
    pub fn raw_carrier_phase_cycles(&self) -> Option<f64> {
        self.carrier_phase_cycles
            .map(|value| value + self.carrier_multipath_1_512c as f64 / 512.0)
    }
}

/// All decoded measurements for one satellite in a Meas3 epoch.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Meas3Satellite {
    pub sat_id: SatelliteId,
    /// FDMA channel (-7 through 6) when the satellite provides a usable one.
    pub glonass_frequency_number: Option<i8>,
    pub measurements: Vec<Meas3Measurement>,
}

/// One decoded Meas3 epoch for a single antenna.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Meas3DecodedEpoch {
    tow_ms: u32,
    wnc: u16,
    pub antenna_id: u8,
    pub common_flags: u8,
    pub total_clock_jump_ms: i32,
    pub reference_epoch_interval_ms: u32,
    pub is_reference_epoch: bool,
    pub reference_epoch_contains_pr_rate: bool,
    pub satellites: Vec<Meas3Satellite>,
}

impl Meas3DecodedEpoch {
    pub fn tow_seconds(&self) -> f64 {
        self.tow_ms as f64 * 0.001
    }
    pub fn tow_ms(&self) -> u32 {
        self.tow_ms
    }
    pub fn wnc(&self) -> u16 {
        self.wnc
    }
    pub fn num_satellites(&self) -> usize {
        self.satellites.len()
    }
    pub fn num_measurements(&self) -> usize {
        self.satellites
            .iter()
            .map(|sat| sat.measurements.len())
            .sum()
    }
}

/// One same-epoch bundle of Meas3 blocks for a single antenna.
#[derive(Debug, Clone, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Meas3BlockSet {
    pub ranges: Option<Meas3RangesBlock>,
    pub cn0_hi_res: Option<Meas3Cn0HiResBlock>,
    pub doppler: Option<Meas3DopplerBlock>,
    pub pp: Option<Meas3PpBlock>,
    pub mp: Option<Meas3MpBlock>,
}

impl Meas3BlockSet {
    pub fn tow_ms(&self) -> Option<u32> {
        self.ranges.as_ref().map(Meas3RangesBlock::tow_ms)
    }

    pub fn wnc(&self) -> Option<u16> {
        self.ranges.as_ref().map(Meas3RangesBlock::wnc)
    }

    pub fn antenna_id(&self) -> Option<u8> {
        self.ranges.as_ref().map(Meas3RangesBlock::antenna_id)
    }

    pub fn insert_block(&mut self, block: &SbfBlock) -> bool {
        match block {
            SbfBlock::Meas3Ranges(value) => {
                self.ranges = Some(value.clone());
                true
            }
            SbfBlock::Meas3Cn0HiRes(value) => {
                self.cn0_hi_res = Some(value.clone());
                true
            }
            SbfBlock::Meas3Doppler(value) => {
                self.doppler = Some(value.clone());
                true
            }
            SbfBlock::Meas3Pp(value) => {
                self.pp = Some(value.clone());
                true
            }
            SbfBlock::Meas3Mp(value) => {
                self.mp = Some(value.clone());
                true
            }
            _ => false,
        }
    }

    /// Move a companion or ranges block into the set, avoiding payload copies.
    pub fn insert_owned(&mut self, block: SbfBlock) -> bool {
        match block {
            SbfBlock::Meas3Ranges(value) => {
                self.ranges = Some(value);
                true
            }
            SbfBlock::Meas3Cn0HiRes(value) => {
                self.cn0_hi_res = Some(value);
                true
            }
            SbfBlock::Meas3Doppler(value) => {
                self.doppler = Some(value);
                true
            }
            SbfBlock::Meas3Pp(value) => {
                self.pp = Some(value);
                true
            }
            SbfBlock::Meas3Mp(value) => {
                self.mp = Some(value);
                true
            }
            _ => false,
        }
    }

    pub fn clear(&mut self) {
        *self = Self::default();
    }
}

/// Groups consecutive Meas3 companions by week, time of week and antenna.
/// Unrelated blocks are ignored. Push the EndOfMeas marker when present,
/// then call [`Self::finish`] once more at EOF. The last duplicate wins.
#[derive(Debug, Default)]
pub struct Meas3EpochAssembler {
    time: Option<(u16, u32)>,
    sets: [Option<Meas3BlockSet>; MAX_ANTENNAS],
}

impl Meas3EpochAssembler {
    /// Start an empty epoch.
    pub fn new() -> Self {
        Self::default()
    }

    /// Consume a block, returning any completed sets in antenna order.
    /// Companion-only sets are returned too, so missing ranges are observable.
    pub fn push(&mut self, block: SbfBlock) -> SbfResult<Vec<Meas3BlockSet>> {
        let (week, tow, antenna) = match &block {
            SbfBlock::Meas3Ranges(b) => (b.wnc(), b.tow_ms(), b.antenna_id()),
            SbfBlock::Meas3Cn0HiRes(b) => (b.wnc(), b.tow_ms(), b.antenna_id()),
            SbfBlock::Meas3Doppler(b) => (b.wnc(), b.tow_ms(), b.antenna_id()),
            SbfBlock::Meas3Mp(b) => (b.wnc(), b.tow_ms(), b.antenna_id()),
            SbfBlock::Meas3Pp(b) => (b.wnc(), b.tow_ms(), b.antenna_id()),
            SbfBlock::EndOfMeas(_) => return Ok(self.finish()),
            _ => return Ok(Vec::new()),
        };
        if antenna as usize >= MAX_ANTENNAS || week == u16::MAX || tow == u32::MAX {
            return Err(SbfError::ParseError("Meas3 invalid epoch key".into()));
        }
        let completed = if self.time.is_some_and(|key| key != (week, tow)) {
            self.finish()
        } else {
            Vec::new()
        };
        self.time = Some((week, tow));
        self.sets[antenna as usize]
            .get_or_insert_with(Meas3BlockSet::default)
            .insert_owned(block);
        Ok(completed)
    }

    /// Flush the current epoch without discarding decoder reference history.
    pub fn finish(&mut self) -> Vec<Meas3BlockSet> {
        self.time = None;
        self.sets.iter_mut().filter_map(Option::take).collect()
    }
}

// One cursor per companion. Offsets span every constellation in wire order.
#[derive(Default)]
struct Companions<'a> {
    cn0: Option<&'a Meas3Cn0HiResBlock>,
    doppler: Option<&'a Meas3DopplerBlock>,
    pp: Option<&'a Meas3PpBlock>,
    mp: Option<&'a Meas3MpBlock>,
    cn0_idx: usize,
    doppler_idx: usize,
    pp1_idx: usize,
    pp2_idx: usize,
    mp_idx: usize,
}

impl Companions<'_> {
    fn corrections(&mut self, meas: &mut InternalMeasurement) -> SbfResult<f32> {
        add_pp_info(meas, self.pp, &mut self.pp1_idx, &mut self.pp2_idx)?;
        add_mp_info(meas, self.mp, &mut self.mp_idx)?;
        match self.cn0 {
            Some(cn0) => decode_cn0_hires(cn0.payload(), &mut self.cn0_idx),
            None => Ok(0.0),
        }
    }
}

// Recycle each satellite's signal buffer independently. The next epoch may
// change the satellite order or contain fewer satellites.
#[derive(Default)]
struct EpochOutput {
    satellites: Vec<Meas3Satellite>,
    used: usize,
}

impl EpochOutput {
    fn begin(
        &mut self,
        sat_id: SatelliteId,
        glonass_frequency_number: Option<i8>,
        count: usize,
    ) -> &mut Vec<Meas3Measurement> {
        let idx = self.used;
        self.used += 1;
        if idx == self.satellites.len() {
            self.satellites.push(Meas3Satellite {
                sat_id,
                glonass_frequency_number,
                measurements: Vec::with_capacity(count),
            });
        } else {
            let sat = &mut self.satellites[idx];
            sat.sat_id = sat_id;
            sat.glonass_frequency_number = glonass_frequency_number;
            sat.measurements.clear();
            sat.measurements.reserve(count);
        }
        &mut self.satellites[idx].measurements
    }

    fn finish(mut self) -> Vec<Meas3Satellite> {
        self.satellites.truncate(self.used);
        self.satellites
    }
}

impl AntennaReferenceEpoch {
    fn prepare(&mut self, key: (u16, u32, u32)) {
        self.key = Some(key);
        for system in &mut self.constellations {
            system.m3satdata_copy.clear();
            for satellite in &mut system.satellites {
                satellite.measurements.clear();
                satellite.slave_sig_mask = 0;
                satellite.pr_rate_64mm_s = 0;
            }
        }
    }
}

/// Stateful Meas3 decoder.
#[derive(Debug, Clone)]
pub struct Meas3Decoder {
    references: Vec<AntennaReferenceEpoch>,
    staged: AntennaReferenceEpoch,
    timers: Vec<(usize, usize, usize, u32)>,
    last: Option<Meas3DecodedEpoch>,
}

impl Default for Meas3Decoder {
    fn default() -> Self {
        Self::new()
    }
}

impl Meas3Decoder {
    pub fn new() -> Self {
        Self {
            references: vec![AntennaReferenceEpoch::default(); MAX_ANTENNAS],
            staged: AntennaReferenceEpoch::default(),
            timers: Vec::new(),
            last: None,
        }
    }

    /// Forget all previous reference measurements, for example after switching receivers.
    pub fn reset(&mut self) {
        self.references.fill_with(AntennaReferenceEpoch::default);
        self.staged = AntennaReferenceEpoch::default();
        self.last = None;
        self.timers.clear();
    }

    pub fn decode_block_set(&mut self, set: &Meas3BlockSet) -> SbfResult<Meas3DecodedEpoch> {
        self.decode_set(set, Vec::new())
    }

    /// Borrow an epoch until the next mutable operation on this decoder.
    /// Use this when processing observations immediately. Signal buffers are
    /// reused across calls. For independent ownership use [`Self::decode_block_set`].
    pub fn decode_reusing(&mut self, set: &Meas3BlockSet) -> SbfResult<&Meas3DecodedEpoch> {
        let slots = self.last.take().map(|e| e.satellites).unwrap_or_default();
        let epoch = self.decode_set(set, slots)?;
        Ok(self.last.insert(epoch))
    }

    fn decode_set(
        &mut self,
        set: &Meas3BlockSet,
        slots: Vec<Meas3Satellite>,
    ) -> SbfResult<Meas3DecodedEpoch> {
        let ranges = set
            .ranges
            .as_ref()
            .ok_or_else(|| SbfError::ParseError("Meas3 block set is missing Meas3Ranges".into()))?;
        let companions = Companions {
            cn0: set.cn0_hi_res.as_ref(),
            doppler: set.doppler.as_ref(),
            pp: set.pp.as_ref(),
            mp: set.mp.as_ref(),
            ..Default::default()
        };
        self.decode_epoch(ranges, companions, slots)
    }

    pub fn decode(
        &mut self,
        ranges: &Meas3RangesBlock,
        cn0_hi_res: Option<&Meas3Cn0HiResBlock>,
        doppler: Option<&Meas3DopplerBlock>,
        pp: Option<&Meas3PpBlock>,
        mp: Option<&Meas3MpBlock>,
    ) -> SbfResult<Meas3DecodedEpoch> {
        self.decode_epoch(
            ranges,
            Companions {
                cn0: cn0_hi_res,
                doppler,
                pp,
                mp,
                ..Default::default()
            },
            Vec::new(),
        )
    }

    fn decode_epoch(
        &mut self,
        ranges: &Meas3RangesBlock,
        mut companions: Companions<'_>,
        slots: Vec<Meas3Satellite>,
    ) -> SbfResult<Meas3DecodedEpoch> {
        if ranges.has_scrambled_measurements() {
            return Err(SbfError::ParseError(
                "Meas3 scrambling is not supported by this crate".into(),
            ));
        }
        if ranges.constellations & !0x7f != 0 {
            return Err(SbfError::ParseError(
                "Unrecognized Meas3 constellation mask".into(),
            ));
        }
        if ranges.reserved > 31 {
            return Err(SbfError::ParseError(
                "Meas3Ranges revision marker is not supported".into(),
            ));
        }

        let antenna_id = ranges.antenna_id() as usize;
        if antenna_id >= self.references.len() {
            return Err(SbfError::ParseError(
                "Meas3 antenna index out of range".into(),
            ));
        }

        for block in [
            companions
                .cn0
                .map(|b| (b.tow_ms(), b.wnc(), b.antenna_id(), "Meas3CN0HiRes")),
            companions
                .doppler
                .map(|b| (b.tow_ms(), b.wnc(), b.antenna_id(), "Meas3Doppler")),
            companions
                .pp
                .map(|b| (b.tow_ms(), b.wnc(), b.antenna_id(), "Meas3PP")),
            companions
                .mp
                .map(|b| (b.tow_ms(), b.wnc(), b.antenna_id(), "Meas3MP")),
        ]
        .into_iter()
        .flatten()
        {
            if block.0 != ranges.tow_ms()
                || block.1 != ranges.wnc()
                || block.2 != ranges.antenna_id()
            {
                return Err(SbfError::ParseError(format!(
                    "{} does not match the Meas3Ranges epoch",
                    block.3
                )));
            }
        }

        let ref_interval_ms = ranges.reference_epoch_interval_ms();
        let is_reference_epoch = ranges.is_reference_epoch();
        let ref_epoch_contains_pr_rate = ranges.reference_epoch_contains_pr_rate();
        if ranges.wnc() == u16::MAX || ranges.tow_ms() == u32::MAX || ranges.misc >> 4 > 9 {
            return Err(SbfError::ParseError(
                "Meas3 epoch has invalid time or reference interval".into(),
            ));
        }
        let required = (
            ranges.wnc(),
            ranges.tow_ms() / ref_interval_ms * ref_interval_ms,
            ref_interval_ms,
        );
        // Publish a new reference only when every constellation and companion
        // has passed validation. Delay all changes to a delta's PLL timers too.
        self.timers.clear();
        let ant_ref = if is_reference_epoch {
            self.staged.prepare(required);
            &mut self.staged
        } else {
            let current = &mut self.references[antenna_id];
            if current.key != Some(required) {
                return Err(SbfError::ParseError(
                    "Meas3 delta epoch received before its reference epoch".into(),
                ));
            }
            current
        };

        let mut payload = ranges.data.as_slice();
        let mut output = EpochOutput {
            satellites: slots,
            used: 0,
        };
        if output.satellites.is_empty() && ranges.constellations != 0 {
            output.satellites.reserve(32);
        }

        for index in 0..7 {
            if (ranges.constellations & (1 << index)) == 0 {
                continue;
            }
            let system = Meas3SatSystem::from_index(index).unwrap();
            let consumed = Self::decode_constellation(
                payload,
                system,
                ant_ref,
                ranges,
                &mut companions,
                &mut output,
                &mut self.timers,
            )?;
            payload = &payload[consumed..];
        }

        if is_reference_epoch {
            std::mem::swap(&mut self.references[antenna_id], &mut self.staged);
        } else {
            for (system, sat, position, timer) in self.timers.drain(..) {
                self.references[antenna_id].constellations[system].satellites[sat].measurements
                    [position]
                    .pll_timer_ms = timer;
            }
        }

        let total_clock_jump_ms = if ranges.cum_clk_jumps >= 128 {
            ranges.cum_clk_jumps as i32 - 256
        } else {
            ranges.cum_clk_jumps as i32
        };

        Ok(Meas3DecodedEpoch {
            tow_ms: ranges.tow_ms(),
            wnc: ranges.wnc(),
            antenna_id: ranges.antenna_id(),
            common_flags: ranges.common_flags,
            total_clock_jump_ms,
            reference_epoch_interval_ms: ref_interval_ms,
            is_reference_epoch,
            reference_epoch_contains_pr_rate: ref_epoch_contains_pr_rate,
            satellites: output.finish(),
        })
    }

    fn decode_constellation(
        buf: &[u8],
        system: Meas3SatSystem,
        antenna_ref: &mut AntennaReferenceEpoch,
        ranges: &Meas3RangesBlock,
        companions: &mut Companions<'_>,
        output: &mut EpochOutput,
        timers: &mut Vec<(usize, usize, usize, u32)>,
    ) -> SbfResult<usize> {
        if buf.is_empty() {
            return Err(SbfError::ParseError(
                "Meas3 constellation data is empty".into(),
            ));
        }

        let is_reference_epoch = ranges.is_reference_epoch();
        let time_since_ref_epoch_ms = ranges.tow_ms() % ranges.reference_epoch_interval_ms();
        let start = buf;
        let ref_const = &mut antenna_ref.constellations[system as usize];
        let sat_data_buf = if buf[0] == 0 {
            if ref_const.m3satdata_copy.is_empty() {
                return Err(SbfError::ParseError(
                    "Meas3 delta constellation is missing its reference layout".into(),
                ));
            }
            ref_const.m3satdata_copy.as_slice()
        } else {
            buf
        };

        let mut n = 0usize;
        let mut sat_mask = 0u64;
        let mut glo_fn_list = [0u8; 32];

        let bf1 = sat_data_buf[0];
        let mut nb = (bf1 & 0x07) as usize;
        if nb == 7 {
            nb = 8;
        }
        let sig_idx_master_short = (bf1 >> 3) & 0x0f;
        let sig_excluded_present = (bf1 & 0x80) != 0;
        n += 1;

        if sat_data_buf.len() < n + nb {
            return Err(SbfError::ParseError("Meas3 SatMask is truncated".into()));
        }
        for ii in 0..nb {
            let byte = sat_data_buf[n + ii];
            sat_mask |= (byte as u64) << (ii * 8);
        }
        n += nb;
        let nsats = sat_mask.count_ones() as usize;

        if system == Meas3SatSystem::Glo {
            let len = nsats.div_ceil(2);
            if sat_data_buf.len() < n + len {
                return Err(SbfError::ParseError(
                    "Meas3 GLO frequency list is truncated".into(),
                ));
            }
            glo_fn_list[..len].copy_from_slice(&sat_data_buf[n..n + len]);
            n += len;
        }

        let bds_long_range = if system == Meas3SatSystem::Bds {
            if sat_data_buf.len() < n + 2 {
                return Err(SbfError::ParseError(
                    "Meas3 BDS long-range flags are truncated".into(),
                ));
            }
            let value = u16::from_le_bytes(sat_data_buf[n..n + 2].try_into().unwrap());
            n += 2;
            value
        } else {
            0
        };

        let sig_excluded = if sig_excluded_present {
            if sat_data_buf.len() <= n {
                return Err(SbfError::ParseError(
                    "Meas3 SigExcluded is truncated".into(),
                ));
            }
            let value = sat_data_buf[n];
            n += 1;
            value
        } else {
            0
        };

        let mut buf = if start[0] == 0 {
            &start[1..]
        } else {
            &start[n..]
        };

        if is_reference_epoch {
            ref_const.m3satdata_copy.extend_from_slice(&start[..n]);
        }

        let signal_table = prepare_signal_table(system, sig_excluded);
        if is_reference_epoch {
            let slots = MEAS3_SAT_MAX - sat_mask.leading_zeros() as usize;
            ref_const
                .satellites
                .resize_with(slots, ReferenceSatellite::default);
        }

        // Each set bit has one packed record, in ascending satellite order.
        for sat_count in 0..nsats {
            let sat_idx = sat_mask.trailing_zeros() as usize;
            sat_mask &= sat_mask - 1;
            let glonass_fn = if system == Meas3SatSystem::Glo {
                let nibble = (glo_fn_list[sat_count / 2] >> (4 * (sat_count % 2))) & 0x0f;
                glonass_channel(nibble)
            } else {
                None
            };
            let short_pr_base = if system == Meas3SatSystem::Bds
                && sat_count < 16
                && (bds_long_range & (1 << sat_count)) != 0
            {
                34e6
            } else {
                PR_BASE_M[system as usize]
            };

            let mut empty = ReferenceSatellite::default();
            let reference_sat = ref_const.satellites.get_mut(sat_idx).unwrap_or(&mut empty);
            let master_is_delta = buf.first().is_some_and(|first| first & 3 == 2);
            let DecodedMaster {
                measurement: mut master,
                wavelength: master_wavelength,
                mut slave_sig_mask,
                pr_rate_64mm_s,
                consumed: master_size,
            } = decode_master(
                buf,
                MasterDecodeContext {
                    signal_table: &signal_table,
                    glonass_fn,
                    short_pr_base_m: short_pr_base,
                    sig_idx_master_short,
                    reference_sat,
                    time_since_ref_epoch_ms,
                    pr_rate_available: ranges.reference_epoch_contains_pr_rate(),
                },
            )?;
            buf = &buf[master_size..];

            if slave_sig_mask >> MEAS3_SIG_MAX != 0 {
                return Err(SbfError::ParseError(
                    "Meas3 signal mask out of range".into(),
                ));
            }
            let count = 1 + slave_sig_mask.count_ones() as usize;
            if is_reference_epoch {
                reference_sat.slave_sig_mask = slave_sig_mask;
                reference_sat.pr_rate_64mm_s = pr_rate_64mm_s;
                reference_sat.measurements.reserve(count);
                reference_sat
                    .measurements
                    .push(ReferenceObservation::new(&master, glonass_fn));
            } else if !master_is_delta {
                if let Some(position) = reference_sat.timer_update(&master) {
                    timers.push((system as usize, sat_idx, position, master.pll_timer_ms));
                }
            }

            add_master_doppler(
                &mut master,
                companions.doppler,
                master_wavelength,
                reference_sat.pr_rate_64mm_s,
                &mut companions.doppler_idx,
            )?;
            let master_hi_res_adjust = companions.corrections(&mut master)?;
            let sat_id = system.satellite(sat_idx as u8)?;
            let current_measurements = output.begin(sat_id, glonass_fn, count);
            current_measurements.push(master.into_public(master_hi_res_adjust));
            for position in 1..count {
                let sig_idx = slave_sig_mask.trailing_zeros() as u8;
                slave_sig_mask &= slave_sig_mask - 1;
                let signal_type = signal_table[sig_idx as usize];
                let slave_wavelength = wavelength_for_signal(signal_type, glonass_fn);
                let slave_is_delta = buf.first().is_some_and(|first| first & 3 == 2);
                let (mut slave, consumed) = decode_slave(
                    buf,
                    SlaveDecodeContext {
                        signal_type,
                        sig_idx,
                        glonass_fn,
                        master: &master,
                        wavelength_master: master_wavelength,
                        wavelength_slave: slave_wavelength,
                        reference_sat,
                        position,
                    },
                )?;
                buf = &buf[consumed..];

                add_slave_doppler(
                    &mut slave,
                    &master,
                    companions.doppler,
                    master_wavelength,
                    slave_wavelength,
                    &mut companions.doppler_idx,
                )?;
                let adjustment = companions.corrections(&mut slave)?;

                if is_reference_epoch {
                    reference_sat
                        .measurements
                        .push(ReferenceObservation::new(&slave, glonass_fn));
                } else if !slave_is_delta {
                    if let Some(index) = reference_sat.timer_update(&slave) {
                        timers.push((system as usize, sat_idx, index, slave.pll_timer_ms));
                    }
                }
                current_measurements.push(slave.into_public(adjustment));
            }
        }

        let consumed = start.len() - buf.len();
        Ok(consumed)
    }
}

fn decode_cn0_hires(data: &[u8], idx: &mut usize) -> SbfResult<f32> {
    let byte = *data
        .get(*idx / 2)
        .ok_or_else(|| SbfError::ParseError("Meas3CN0HiRes payload is truncated".into()))?;
    let nibble = (byte >> ((*idx % 2) * 4)) & 0x0f;
    *idx += 1;
    Ok(nibble as f32 * 0.0625 - 0.5)
}

fn prepare_signal_table(system: Meas3SatSystem, sig_excluded: u8) -> [SignalType; MEAS3_SIG_MAX] {
    let defaults = default_signal_table(system);
    let mut result = [SignalType::Other(u8::MAX); MEAS3_SIG_MAX];
    if sig_excluded == 0 {
        return defaults;
    }
    let mut dst = 0;
    for (i, ty) in defaults.into_iter().enumerate() {
        if i >= 8 || (sig_excluded & (1 << i)) == 0 {
            result[dst] = ty;
            dst += 1;
        }
    }
    result
}

fn default_signal_table(system: Meas3SatSystem) -> [SignalType; MEAS3_SIG_MAX] {
    let invalid = SignalType::Other(u8::MAX);
    match system {
        Meas3SatSystem::Gps => [
            SignalType::L1CA,
            SignalType::L2C,
            SignalType::L5,
            SignalType::L1PY,
            SignalType::L2P,
            SignalType::L1C,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
        ],
        Meas3SatSystem::Glo => [
            SignalType::G1CA,
            SignalType::G2CA,
            SignalType::G1P,
            SignalType::G2P,
            SignalType::G3,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
        ],
        Meas3SatSystem::Gal => [
            SignalType::E1,
            SignalType::E5a,
            SignalType::E5b,
            SignalType::E6,
            SignalType::E5AltBOC,
            SignalType::Other(16),
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
        ],
        Meas3SatSystem::Bds => [
            SignalType::B1I,
            SignalType::B2I,
            SignalType::B3I,
            SignalType::B1C,
            SignalType::B2a,
            SignalType::B2b,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
        ],
        Meas3SatSystem::Sbas => [
            SignalType::SBASL1,
            SignalType::SBASL5,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
        ],
        Meas3SatSystem::Qzs => [
            SignalType::QZSSL1CA,
            SignalType::QZSSL2C,
            SignalType::QZSSL5,
            SignalType::QZSSL6,
            SignalType::QZSSL1C,
            SignalType::QZSSL1S,
            SignalType::QZSSL5S,
            SignalType::QZSSL1CB,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
        ],
        Meas3SatSystem::Irn => [
            SignalType::NavICL5,
            SignalType::NavICL1,
            SignalType::Other(36),
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
            invalid,
        ],
    }
}

#[inline]
fn wavelength_for_signal(signal_type: SignalType, glonass_fn: Option<i8>) -> Option<f64> {
    // RxTools assigns two additional carriers in the packed Meas3 table.
    let frequency_hz = match signal_type {
        SignalType::Other(16) => 1_176.45e6,  // SIG_RES16
        SignalType::Other(36) => 2_492.028e6, // SIG_IRNS1
        _ => carrier_frequency_hz(signal_type, glonass_fn)?,
    };
    Some(SPEED_OF_LIGHT_M_S / frequency_hz)
}

fn absolute_phase(pr_m: Option<f64>, wavelength: Option<f64>, cmc: u32, bias: f64) -> Option<f64> {
    if cmc == 0 {
        return None;
    }
    Some(pr_m? / wavelength? - bias + cmc as f64 * 0.001)
}

fn is_gps_p_code(signal_type: SignalType) -> bool {
    matches!(signal_type, SignalType::L1PY | SignalType::L2P)
}

fn read_u16(bytes: &[u8], offset: usize) -> SbfResult<u16> {
    let slice = bytes
        .get(offset..offset + 2)
        .ok_or_else(|| SbfError::ParseError("Meas3 payload is truncated".into()))?;
    Ok(u16::from_le_bytes(slice.try_into().unwrap()))
}

fn read_u32(bytes: &[u8], offset: usize) -> SbfResult<u32> {
    let slice = bytes
        .get(offset..offset + 4)
        .ok_or_else(|| SbfError::ParseError("Meas3 payload is truncated".into()))?;
    Ok(u32::from_le_bytes(slice.try_into().unwrap()))
}

fn read_i16(bytes: &[u8], offset: usize) -> SbfResult<i16> {
    let slice = bytes
        .get(offset..offset + 2)
        .ok_or_else(|| SbfError::ParseError("Meas3 payload is truncated".into()))?;
    Ok(i16::from_le_bytes(slice.try_into().unwrap()))
}

fn read_u8(bytes: &[u8], offset: usize) -> SbfResult<u8> {
    bytes
        .get(offset)
        .copied()
        .ok_or_else(|| SbfError::ParseError("Meas3 payload is truncated".into()))
}

fn decode_master(buf: &[u8], ctx: MasterDecodeContext<'_>) -> SbfResult<DecodedMaster> {
    let MasterDecodeContext {
        signal_table,
        glonass_fn,
        short_pr_base_m,
        sig_idx_master_short,
        reference_sat,
        time_since_ref_epoch_ms,
        pr_rate_available,
    } = ctx;

    if buf.is_empty() {
        return Err(SbfError::ParseError(
            "Meas3 master sub-block is missing".into(),
        ));
    }

    let mut meas = InternalMeasurement::default();

    if (buf[0] & 1) == 1 {
        if buf.len() < if pr_rate_available { 10 } else { 8 } {
            return Err(SbfError::ParseError(
                "Meas3 master-short is truncated".into(),
            ));
        }
        let bf1 = read_u32(buf, 0)?;
        let pr_lsb = read_u32(buf, 4)?;
        let cmc = (bf1 >> 1) & 0x3ffff;
        let pr_msb = (bf1 >> 19) & 1;
        let lti = ((bf1 >> 20) & 0x7) as usize;
        let cn0 = (bf1 >> 23) & 0x1f;
        let sig_list = (bf1 >> 28) & 0x0f;
        let master_sig_idx = sig_idx_master_short;
        let signal_type = signal_table[master_sig_idx as usize];
        let wavelength = wavelength_for_signal(signal_type, glonass_fn);

        meas.signal_index = master_sig_idx;
        meas.signal_type = signal_type;
        meas.flags = MEASFLAG_VALIDITY;
        meas.pr_m =
            Some(short_pr_base_m + (pr_lsb as f64 + 4_294_967_296.0 * pr_msb as f64) * 0.001);
        meas.l_cycles = absolute_phase(meas.pr_m, wavelength, cmc, 131.072);
        meas.cn0_dbhz = cn0 as f32 + 24.0;
        meas.pll_timer_ms = LOCK_INDICATOR_TO_MS[lti];
        if lti == 0 {
            meas.flags |= MEASFLAG_HALFCYCLEAMBIGUITY;
        }

        let pr_rate_64mm_s = if pr_rate_available {
            read_i16(buf, 8)?
        } else {
            0
        };
        let slave_sig_mask = sig_list << (master_sig_idx + 1);
        Ok(DecodedMaster {
            measurement: meas,
            wavelength,
            slave_sig_mask,
            pr_rate_64mm_s,
            consumed: if pr_rate_available { 10 } else { 8 },
        })
    } else if (buf[0] & 3) == 0 {
        if buf.len() < 10 {
            return Err(SbfError::ParseError(
                "Meas3 master-long is truncated".into(),
            ));
        }
        let bf1 = read_u32(buf, 0)?;
        let pr_lsb = read_u32(buf, 4)?;
        let bf2 = read_u16(buf, 8)?;
        let pr_msb = (bf1 >> 2) & 0x0f;
        let cmc = (bf1 >> 6) & 0x3fffff;
        let lti = ((bf1 >> 28) & 0x0f) as usize;
        let cn0 = (bf2 & 0x3f) as u32;
        let mut sig_mask = ((bf2 >> 6) & 0x1ff) as u32;
        let cont = ((bf2 >> 15) & 1) != 0;
        let pr_rate_offset = 10 + cont as usize;
        let consumed = if pr_rate_available {
            pr_rate_offset + 2
        } else {
            pr_rate_offset
        };
        if buf.len() < consumed {
            return Err(SbfError::ParseError(
                "Meas3 master-long is truncated".into(),
            ));
        }
        if cont {
            let bf3 = read_u8(buf, 10)?;
            sig_mask |= ((bf3 & 0x7f) as u32) << 9;
        }
        if sig_mask == 0 {
            return Err(SbfError::ParseError(
                "Meas3 master-long has an empty signal mask".into(),
            ));
        }
        let master_sig_idx = sig_mask.trailing_zeros() as u8;
        let signal_type = signal_table[master_sig_idx as usize];
        let wavelength = wavelength_for_signal(signal_type, glonass_fn);

        meas.signal_index = master_sig_idx;
        meas.signal_type = signal_type;
        meas.flags = MEASFLAG_VALIDITY;
        meas.pr_m = Some((pr_lsb as f64 + 4_294_967_296.0 * pr_msb as f64) * 0.001);
        meas.l_cycles = absolute_phase(meas.pr_m, wavelength, cmc, 2_097.152);
        meas.cn0_dbhz = if is_gps_p_code(signal_type) {
            cn0 as f32
        } else {
            cn0 as f32 + 10.0
        };
        meas.pll_timer_ms = LOCK_INDICATOR_TO_MS[lti];
        if lti == 0 {
            meas.flags |= MEASFLAG_HALFCYCLEAMBIGUITY;
        }

        let pr_rate_64mm_s = if pr_rate_available {
            read_i16(buf, pr_rate_offset)?
        } else {
            0
        };
        let slave_sig_mask = sig_mask ^ (1 << master_sig_idx);
        Ok(DecodedMaster {
            measurement: meas,
            wavelength,
            slave_sig_mask,
            pr_rate_64mm_s,
            consumed,
        })
    } else {
        let (pr, cmc, cn0_delta, pr_bias, phase_bias, size) = if (buf[0] & 0x0c) == 0x0c {
            let bf2 = read_u32(buf, 1)?;
            let pr = ((buf[0] as u32 >> 4) << 13) | (bf2 & 0x1fff);
            let cn0 = (bf2 >> 13) & 0x07;
            (pr, bf2 >> 16, cn0 as f32 - 4.0, 65.536, 32.768, 5)
        } else {
            let bf1 = read_u32(buf, 0)?;
            let pr = (bf1 >> 4) & 0x3fff;
            let cn0 = (bf1 >> 2) & 0x03;
            (pr, bf1 >> 18, cn0 as f32 - 1.0, 8.192, 8.192, 4)
        };
        let master_ref = reference_sat.measurements.first().ok_or_else(|| {
            SbfError::ParseError("Meas3 master delta is missing reference data".into())
        })?;
        let master_sig_idx = master_ref.signal_index;
        let signal_type = signal_table[master_sig_idx as usize];
        if signal_type != master_ref.signal_type {
            return Err(SbfError::ParseError(
                "Meas3 master delta signal differs from reference".into(),
            ));
        }
        let wavelength = wavelength_for_signal(signal_type, glonass_fn);
        let prediction_mm =
            reference_sat.pr_rate_64mm_s as i64 * 64 * time_since_ref_epoch_ms as i64 / 1000;
        meas.signal_index = master_sig_idx;
        meas.signal_type = signal_type;
        meas.flags = master_ref.flags;
        meas.pll_timer_ms = master_ref.pll_timer_ms;
        if let Some(reference_m) = master_ref.pr_m {
            let range_m = reference_m + prediction_mm as f64 * 0.001 + pr as f64 * 0.001 - pr_bias;
            meas.pr_m = Some(range_m);
            if cmc != 0 {
                meas.l_cycles =
                    master_ref
                        .phase(glonass_fn)
                        .zip(wavelength)
                        .map(|(phase, lambda)| {
                            (range_m - reference_m) / lambda + phase - phase_bias
                                + cmc as f64 * 0.001
                        });
            }
        }
        meas.cn0_dbhz = master_ref.cn0_dbhz + cn0_delta;
        Ok(DecodedMaster {
            measurement: meas,
            wavelength,
            slave_sig_mask: reference_sat.slave_sig_mask,
            pr_rate_64mm_s: 0,
            consumed: size,
        })
    }
}

fn decode_slave(
    buf: &[u8],
    ctx: SlaveDecodeContext<'_>,
) -> SbfResult<(InternalMeasurement, usize)> {
    let SlaveDecodeContext {
        signal_type,
        sig_idx,
        glonass_fn,
        master,
        wavelength_master,
        wavelength_slave,
        reference_sat,
        position,
    } = ctx;

    if buf.is_empty() {
        return Err(SbfError::ParseError(
            "Meas3 slave sub-block is missing".into(),
        ));
    }

    let mut meas = InternalMeasurement {
        flags: MEASFLAG_VALIDITY,
        signal_index: sig_idx,
        signal_type,
        ..Default::default()
    };

    if (buf[0] & 1) == 1 {
        if buf.len() < 5 {
            return Err(SbfError::ParseError(
                "Meas3 slave-short is truncated".into(),
            ));
        }
        let bf1 = read_u32(buf, 0)?;
        let bf2 = read_u8(buf, 4)?;
        let cmc_res = (bf1 >> 1) & 0xffff;
        let pr_rel = bf1 >> 17;
        let lti = (bf2 & 0x07) as usize;
        let cn0 = (bf2 >> 3) as u32;

        // The ordering of the two wavelengths supplies the sign of the code offset.
        if let (Some(master_m), Some(master_lambda), Some(slave_lambda)) =
            (master.pr_m, wavelength_master, wavelength_slave)
        {
            let range_m = if master_lambda < slave_lambda {
                master_m + pr_rel as f64 * 0.001 - 10.0
            } else {
                master_m - pr_rel as f64 * 0.001 + 10.0
            };
            meas.pr_m = Some(range_m);
            if cmc_res != 0 {
                meas.l_cycles = master.l_cycles.map(|phase| {
                    range_m / slave_lambda
                        + (phase - master_m / master_lambda) * slave_lambda / master_lambda
                        - 32.768
                        + cmc_res as f64 * 0.001
                });
            }
        }

        meas.cn0_dbhz = if is_gps_p_code(signal_type) {
            master.cn0_dbhz - 3.0 - cn0 as f32
        } else {
            cn0 as f32 + 24.0
        };
        meas.pll_timer_ms = LOCK_INDICATOR_TO_MS[lti];
        if lti == 0 {
            meas.flags |= MEASFLAG_HALFCYCLEAMBIGUITY;
        }
        Ok((meas, 5))
    } else if (buf[0] & 3) == 0 {
        if buf.len() < 7 {
            return Err(SbfError::ParseError("Meas3 slave-long is truncated".into()));
        }
        let bf1 = read_u32(buf, 0)?;
        let pr_lsb_rel = read_u16(buf, 4)?;
        let bf3 = read_u8(buf, 6)?;
        let cmc = (bf1 >> 2) & 0x3fffff;
        let lti = ((bf1 >> 24) & 0x0f) as usize;
        let pr_msb_rel = (bf1 >> 28) & 0x07;
        let cn0 = (bf3 & 0x3f) as u32;

        meas.pr_m = master.pr_m.map(|range| {
            range + (pr_msb_rel * 65_536 + pr_lsb_rel as u32) as f64 * 0.001 - 262.144
        });
        meas.l_cycles = absolute_phase(meas.pr_m, wavelength_slave, cmc, 2_097.152);
        meas.cn0_dbhz = if is_gps_p_code(signal_type) {
            cn0 as f32
        } else {
            cn0 as f32 + 10.0
        };
        meas.pll_timer_ms = LOCK_INDICATOR_TO_MS[lti];
        if lti == 0 {
            meas.flags |= MEASFLAG_HALFCYCLEAMBIGUITY;
        }
        Ok((meas, 7))
    } else {
        if buf.len() < 3 {
            return Err(SbfError::ParseError(
                "Meas3 slave delta is truncated".into(),
            ));
        }
        let master_ref = reference_sat.measurements.first().ok_or_else(|| {
            SbfError::ParseError("Meas3 slave delta is missing reference data".into())
        })?;
        let slave_ref = reference_sat.measurements.get(position).ok_or_else(|| {
            SbfError::ParseError("Meas3 slave delta is missing reference data".into())
        })?;
        let bf1 = read_u16(buf, 0)?;
        let d_carrier = read_u8(buf, 2)?;
        let d_pr = ((bf1 >> 2) & 0x0fff) as u32;
        let cn0 = (bf1 >> 14) as u32;

        meas.flags = slave_ref.flags;
        if master_ref.signal_type != master.signal_type || slave_ref.signal_type != signal_type {
            return Err(SbfError::ParseError(
                "Meas3 slave delta signal differs from reference".into(),
            ));
        }
        // In this encoding even the code delta depends on both phase histories.
        if let (
            Some(phase),
            Some(master_start),
            Some(slave_start),
            Some(master_lambda),
            Some(slave_lambda),
        ) = (
            master.l_cycles,
            master_ref.phase(glonass_fn),
            slave_ref.phase(glonass_fn),
            wavelength_master,
            wavelength_slave,
        ) {
            let cycles = slave_start + (phase - master_start) * master_lambda / slave_lambda
                - 0.128
                + d_carrier as f64 * 0.001;
            meas.l_cycles = Some(cycles);
            meas.pr_m = slave_ref.pr_m.map(|range| {
                range + (cycles - slave_start) * slave_lambda - 2.048 + d_pr as f64 * 0.001
            });
        }
        meas.cn0_dbhz = slave_ref.cn0_dbhz - 2.0 + cn0 as f32;
        meas.pll_timer_ms = slave_ref.pll_timer_ms;
        Ok((meas, 3))
    }
}

fn get_pr_rate_mm_s(
    doppler: Option<&Meas3DopplerBlock>,
    idx: &mut usize,
) -> SbfResult<Option<i32>> {
    let Some(doppler) = doppler else {
        return Ok(None);
    };

    let bytes = doppler
        .payload()
        .get(*idx..)
        .ok_or_else(companion_truncated)?;
    let first = *bytes.first().ok_or_else(companion_truncated)?;
    let (width, shift) = if first & 2 == 0 {
        (1, 2)
    } else if first & 6 == 2 {
        (2, 3)
    } else if first & 14 == 6 {
        (3, 4)
    } else {
        (4, 4)
    };
    let mut encoded = [0; 4];
    encoded[..width].copy_from_slice(bytes.get(..width).ok_or_else(companion_truncated)?);
    let value = u32::from_le_bytes(encoded);
    let abs_prr_mm_s = (value >> shift) as i32;
    *idx += width;
    let negative = (value & 1) != 0;
    Ok(Some(if negative {
        -abs_prr_mm_s
    } else {
        abs_prr_mm_s
    }))
}

fn add_master_doppler(
    meas: &mut InternalMeasurement,
    doppler: Option<&Meas3DopplerBlock>,
    wavelength_m: Option<f64>,
    ref_pr_rate_64mm_s: i16,
    idx: &mut usize,
) -> SbfResult<()> {
    // Always consume the rate, including when a carrier is unknown. RxTools
    // reserves different rates for master and slave. -63 mm/s is valid.
    let rate = get_pr_rate_mm_s(doppler, idx)?.filter(|&rate| rate != -268_435_455);
    meas.doppler_hz = rate.zip(wavelength_m).map(|(prr_mm_s, lambda)| {
        -((prr_mm_s + ref_pr_rate_64mm_s as i32 * 64) as f64 * 0.001 / lambda) as f32
    });
    Ok(())
}

fn add_slave_doppler(
    meas: &mut InternalMeasurement,
    master: &InternalMeasurement,
    doppler: Option<&Meas3DopplerBlock>,
    wavelength_master_m: Option<f64>,
    wavelength_slave_m: Option<f64>,
    idx: &mut usize,
) -> SbfResult<()> {
    let rate = get_pr_rate_mm_s(doppler, idx)?.filter(|&rate| rate != -1_048_575);
    meas.doppler_hz = match (
        rate,
        master.doppler_hz,
        wavelength_master_m,
        wavelength_slave_m,
    ) {
        (Some(prr_mm_s), Some(doppler), Some(master_lambda), Some(slave_lambda)) => Some(
            ((doppler as f64 * master_lambda * 1000.0 - prr_mm_s as f64) * 0.001 / slave_lambda)
                as f32,
        ),
        _ => None,
    };
    Ok(())
}

#[cold]
fn companion_truncated() -> SbfError {
    SbfError::ParseError("Meas3 companion payload is truncated".into())
}

// Read the requested little-endian bit field, including one that ends on
// the final byte. Never borrow bits from the following companion section.
#[inline]
fn bits(data: &[u8], idx: usize, width: usize) -> SbfResult<u32> {
    let offset = idx / 8;
    let end = (idx + width).div_ceil(8);
    let bytes = data.get(offset..end).ok_or_else(companion_truncated)?;
    let mut value = 0;
    for (i, b) in bytes.iter().enumerate() {
        value |= u32::from(*b) << (8 * i);
    }
    Ok((value >> (idx % 8)) & ((1 << width) - 1))
}

fn add_pp_info(
    meas: &mut InternalMeasurement,
    pp: Option<&Meas3PpBlock>,
    pp1_idx: &mut usize,
    pp2_idx: &mut usize,
) -> SbfResult<()> {
    meas.raw_cn0_dbhz = Some(((meas.cn0_dbhz as i32 / 2) * 2).max(0) as u8);
    let Some(pp) = pp else { return Ok(()) };
    let payload = pp.payload();
    let start2 = usize::from(pp.flags_raw() >> 8) * 4;
    let first = if start2 == 0 {
        payload
    } else {
        payload.get(..start2).ok_or_else(companion_truncated)?
    };
    let val = bits(first, *pp1_idx, 5)?;
    if val & 1 != 0 {
        meas.flags |= MEASFLAG_APMEINSYNC;
    }
    meas.lock_count = (val >> 1) as u8;
    *pp1_idx += 5;
    if start2 != 0 && payload.get(start2).ok_or_else(companion_truncated)? & 0x0f == 0 {
        let section = payload.get(start2 + 2..).ok_or_else(companion_truncated)?;
        // The optional raw-C/N0 section can run out before the lock
        // records do. Never fill a missing value from the next frame.
        if *pp2_idx >= section.len() * 8 {
            meas.raw_cn0_dbhz = None;
        } else if bits(section, *pp2_idx, 1)? == 0 {
            *pp2_idx += 1;
        } else {
            let base = if is_gps_p_code(meas.signal_type) {
                0
            } else {
                10
            };
            meas.raw_cn0_dbhz = bits(section, *pp2_idx + 1, 5)
                .ok()
                .map(|value| base + (value * 2) as u8);
            *pp2_idx += 6;
        }
    }
    Ok(())
}

fn add_mp_info(
    meas: &mut InternalMeasurement,
    mp: Option<&Meas3MpBlock>,
    idx: &mut usize,
) -> SbfResult<()> {
    let Some(mp) = mp else { return Ok(()) };
    let data = mp.payload();
    let width = match bits(data, *idx, 2)? {
        0 => 2,
        1 | 2 => 14,
        _ => 21,
    };
    let value = bits(data, *idx, width)?;
    match value & 3 {
        0 => {
            meas.mp_mm = 0;
            meas.carrier_mp_1_512c = 0;
            *idx += 2;
        }
        1 | 2 => {
            let code = ((value >> 2) & 0x7f) as i16 * 10;
            let carrier = ((value >> 9) & 0x1f) as i16;
            meas.mp_mm = if (value & 3) == 1 { code } else { -code };
            meas.carrier_mp_1_512c = if carrier < 16 {
                carrier as i8
            } else {
                (carrier - 32) as i8
            };
            *idx += 14;
        }
        _ => {
            let code = ((value >> 2) & 0x7ff) as i16;
            let carrier = ((value >> 13) & 0xff) as i16;
            meas.mp_mm = if code < 1024 {
                code * 10
            } else {
                (code - 2048) * 10
            };
            meas.carrier_mp_1_512c = if carrier < 128 {
                carrier as i8
            } else {
                (carrier - 256) as i8
            };
            *idx += 21;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::blocks::block_ids;

    fn build_sbf_block(block_id: u16, body: &[u8]) -> Vec<u8> {
        let block_data_len = 12 + body.len();
        let mut total_len = (2 + block_data_len) as u16;
        while (total_len as usize & 0x03) != 0 {
            total_len += 1;
        }
        let mut data = vec![0u8; total_len as usize];
        data[0] = 0x24;
        data[1] = 0x40;
        data[4..6].copy_from_slice(&block_id.to_le_bytes());
        data[6..8].copy_from_slice(&total_len.to_le_bytes());
        data[8..12].copy_from_slice(&1000u32.to_le_bytes());
        data[12..14].copy_from_slice(&2200u16.to_le_bytes());
        data[14..14 + body.len()].copy_from_slice(body);
        data
    }

    fn parse_doppler_block(payload: &[u8]) -> Meas3DopplerBlock {
        let mut body = vec![0u8; 2];
        body.extend_from_slice(payload);
        let raw = build_sbf_block(block_ids::MEAS3_DOPPLER, &body);
        let (block, _) = SbfBlock::parse(&raw).unwrap();
        let SbfBlock::Meas3Doppler(doppler) = block else {
            panic!("expected Meas3Doppler");
        };
        doppler
    }

    fn encode_pr_rate(abs_prr_mm_s: u32, width_bytes: usize, negative: bool) -> Vec<u8> {
        let sign = u32::from(negative);
        let value = match width_bytes {
            1 => (abs_prr_mm_s << 2) | sign,
            2 => (abs_prr_mm_s << 3) | 0b010 | sign,
            3 => (abs_prr_mm_s << 4) | 0b0110 | sign,
            4 => (abs_prr_mm_s << 4) | 0b1110 | sign,
            _ => panic!("unsupported Meas3Doppler width"),
        };
        value.to_le_bytes()[..width_bytes].to_vec()
    }

    #[test]
    fn meas3_decoder_decodes_single_reference_measurement() {
        let constellation_header = [0x01u8, 0x01];
        let bf1 = 1u32 | (1000u32 << 1) | (1u32 << 20) | (10u32 << 23);
        let mut master = Vec::new();
        master.extend_from_slice(&bf1.to_le_bytes());
        master.extend_from_slice(&10_000u32.to_le_bytes());

        let mut body = vec![0u8; 6];
        body[2..4].copy_from_slice(&(1u16).to_le_bytes());
        body.extend_from_slice(&constellation_header);
        body.extend_from_slice(&master);

        let raw = build_sbf_block(block_ids::MEAS3_RANGES, &body);
        let (block, _) = SbfBlock::parse(&raw).unwrap();
        let SbfBlock::Meas3Ranges(ranges) = block else {
            panic!("expected Meas3Ranges");
        };

        let mut decoder = Meas3Decoder::default();
        let epoch = decoder.decode(&ranges, None, None, None, None).unwrap();
        assert_eq!(epoch.antenna_id, 0);
        assert!(epoch.is_reference_epoch);
        assert_eq!(epoch.num_satellites(), 1);
        assert_eq!(epoch.num_measurements(), 1);
        let sat = &epoch.satellites[0];
        assert_eq!(sat.sat_id.to_string(), "G01");
        let meas = &sat.measurements[0];
        assert_eq!(meas.signal_type, SignalType::L1CA);
        assert!((meas.cn0_dbhz().unwrap() - 34.0).abs() < 1e-6);
        assert_eq!(meas.lock_time_ms(), Some(60_000));
        assert!(meas.pseudorange_m().unwrap() > 19_000_000.0);
    }

    #[test]
    fn meas3_decoder_decodes_reference_epoch_with_slave_signal() {
        let constellation_header = [0x01u8, 0x01];
        let master_bf1 = 1u32 | (1000u32 << 1) | (1u32 << 20) | (10u32 << 23) | (1u32 << 28);
        let mut master = Vec::new();
        master.extend_from_slice(&master_bf1.to_le_bytes());
        master.extend_from_slice(&10_000u32.to_le_bytes());

        let slave_bf1 = 1u32 | (1000u32 << 1);
        let slave_bf2 = 1u8 | (10u8 << 3);
        let mut slave = Vec::new();
        slave.extend_from_slice(&slave_bf1.to_le_bytes());
        slave.push(slave_bf2);

        let mut body = vec![0u8; 6];
        body[2..4].copy_from_slice(&(1u16).to_le_bytes());
        body.extend_from_slice(&constellation_header);
        body.extend_from_slice(&master);
        body.extend_from_slice(&slave);

        let raw = build_sbf_block(block_ids::MEAS3_RANGES, &body);
        let (block, _) = SbfBlock::parse(&raw).unwrap();
        let SbfBlock::Meas3Ranges(ranges) = block else {
            panic!("expected Meas3Ranges");
        };

        let mut decoder = Meas3Decoder::new();
        let epoch = decoder.decode(&ranges, None, None, None, None).unwrap();
        assert!(epoch.is_reference_epoch);
        assert_eq!(epoch.num_satellites(), 1);
        assert_eq!(epoch.num_measurements(), 2);

        let sat = &epoch.satellites[0];
        assert_eq!(sat.measurements.len(), 2);
        assert_eq!(sat.measurements[0].signal_type, SignalType::L1CA);
        assert_eq!(sat.measurements[1].signal_type, SignalType::L2C);
        assert!(sat.measurements[1].pseudorange_m().is_some());
    }

    #[test]
    fn decode_master_long_reads_pr_rate_after_continuation_byte() {
        let signal_table = prepare_signal_table(Meas3SatSystem::Gps, 0);
        let reference_sat = ReferenceSatellite::default();
        let bf1 = (1u32 << 6) | (1u32 << 28);
        let pr_rate_64mm_s = 0x1234i16;

        let mut buf = Vec::new();
        buf.extend_from_slice(&bf1.to_le_bytes());
        buf.extend_from_slice(&10_000u32.to_le_bytes());
        buf.extend_from_slice(&((1u16 << 6) | (20u16) | (1u16 << 15)).to_le_bytes());
        buf.push(0x55);
        buf.extend_from_slice(&pr_rate_64mm_s.to_le_bytes());

        let decoded = decode_master(
            &buf,
            MasterDecodeContext {
                signal_table: &signal_table,
                glonass_fn: None,
                short_pr_base_m: PR_BASE_M[Meas3SatSystem::Gps as usize],
                sig_idx_master_short: 0,
                reference_sat: &reference_sat,
                time_since_ref_epoch_ms: 0,
                pr_rate_available: true,
            },
        )
        .unwrap();

        assert_eq!(decoded.pr_rate_64mm_s, pr_rate_64mm_s);
        assert_eq!(decoded.consumed, 13);
    }

    #[test]
    fn decode_master_long_with_cont_requires_full_pr_rate_field() {
        let signal_table = prepare_signal_table(Meas3SatSystem::Gps, 0);
        let reference_sat = ReferenceSatellite::default();
        let bf1 = (1u32 << 6) | (1u32 << 28);

        let mut buf = Vec::new();
        buf.extend_from_slice(&bf1.to_le_bytes());
        buf.extend_from_slice(&10_000u32.to_le_bytes());
        buf.extend_from_slice(&((1u16 << 6) | (20u16) | (1u16 << 15)).to_le_bytes());
        buf.push(0x55);
        buf.push(0x34);

        let err = decode_master(
            &buf,
            MasterDecodeContext {
                signal_table: &signal_table,
                glonass_fn: None,
                short_pr_base_m: PR_BASE_M[Meas3SatSystem::Gps as usize],
                sig_idx_master_short: 0,
                reference_sat: &reference_sat,
                time_since_ref_epoch_ms: 0,
                pr_rate_available: true,
            },
        )
        .unwrap_err();

        assert!(err.to_string().contains("Meas3 master-long is truncated"));
    }

    #[test]
    fn master_doppler_marks_four_byte_dnu_as_invalid() {
        let doppler = parse_doppler_block(&encode_pr_rate((1 << 28) - 1, 4, true));
        let mut meas = InternalMeasurement::default();
        let mut idx = 0usize;

        add_master_doppler(
            &mut meas,
            Some(&doppler),
            wavelength_for_signal(SignalType::L1CA, None),
            0,
            &mut idx,
        )
        .unwrap();

        assert_eq!(idx, 4);
        assert_eq!(meas.doppler_hz, None);
    }

    #[test]
    fn slave_doppler_marks_three_byte_dnu_as_invalid() {
        let doppler = parse_doppler_block(&encode_pr_rate((1 << 20) - 1, 3, true));
        let master = InternalMeasurement {
            doppler_hz: Some(125.0),
            ..Default::default()
        };
        let mut meas = InternalMeasurement::default();
        let mut idx = 0usize;

        add_slave_doppler(
            &mut meas,
            &master,
            Some(&doppler),
            wavelength_for_signal(SignalType::L1CA, None),
            wavelength_for_signal(SignalType::L2C, None),
            &mut idx,
        )
        .unwrap();

        assert_eq!(idx, 3);
        assert_eq!(meas.doppler_hz, None);
    }

    #[test]
    fn short_negative_extrema_are_valid_doppler_rates() {
        for (width, magnitude) in [(1, 63), (2, 8191)] {
            let d = parse_doppler_block(&encode_pr_rate(magnitude, width, true));
            let mut master = InternalMeasurement::default();
            add_master_doppler(
                &mut master,
                Some(&d),
                wavelength_for_signal(SignalType::L1CA, None),
                0,
                &mut 0,
            )
            .unwrap();
            assert_eq!(
                master.doppler_hz,
                Some((magnitude as f64 * 0.001 / (SPEED_OF_LIGHT_M_S / 1_575.42e6)) as f32)
            );
            let mut slave = InternalMeasurement::default();
            add_slave_doppler(
                &mut slave,
                &master,
                Some(&d),
                wavelength_for_signal(SignalType::L1CA, None),
                wavelength_for_signal(SignalType::L2C, None),
                &mut 0,
            )
            .unwrap();
            assert_ne!(slave.doppler_hz, None);
        }
    }

    #[test]
    fn optional_pp_cn0_end_does_not_lose_lock_information() {
        let mut set = Meas3BlockSet::default();
        let raw = build_sbf_block(block_ids::MEAS3_PP, &[0, 1, 0x13, 0, 0, 0, 0, 0, 0, 0]);
        set.insert_owned(SbfBlock::parse(&raw).unwrap().0);
        let mut m = InternalMeasurement::default();
        add_pp_info(&mut m, set.pp.as_ref(), &mut 0, &mut 16).unwrap();
        assert_eq!(m.lock_count, 9);
        assert_eq!(m.raw_cn0_dbhz, None);
        assert!(add_pp_info(&mut m, set.pp.as_ref(), &mut 30, &mut 0).is_err());
    }

    #[test]
    fn meas3_block_set_collects_blocks() {
        let mut set = Meas3BlockSet::default();
        let body = [0u8; 6];
        let raw = build_sbf_block(block_ids::MEAS3_RANGES, &body);
        let (block, _) = SbfBlock::parse(&raw).unwrap();
        assert!(set.insert_block(&block));
        assert_eq!(set.tow_ms(), Some(1000));
    }

    #[test]
    fn meas3_pp_keeps_section2_offset_in_payload() {
        let body = [
            0x05u8, // Flags
            0x01,   // Section-2 offset in 4-byte units
            0x13,   // APMEInSync=1, LockCount=9
            0x00, 0x00, 0x00, 0x00, // start2 marker low nibble == 0
            0x00, 0x21, // section-2 present, raw CN0 field = 16 -> 32 + 10 offset
            0x00,
        ];
        let raw = build_sbf_block(block_ids::MEAS3_PP, &body);
        let (block, _) = SbfBlock::parse(&raw).unwrap();
        let SbfBlock::Meas3Pp(pp) = block else {
            panic!("expected Meas3Pp");
        };

        let mut meas = InternalMeasurement {
            cn0_dbhz: 34.0,
            signal_type: SignalType::L1CA,
            ..Default::default()
        };
        let mut pp1_idx = 0usize;
        let mut pp2_idx = 0usize;

        add_pp_info(&mut meas, Some(&pp), &mut pp1_idx, &mut pp2_idx).unwrap();

        assert_eq!(pp.flags, 0x05);
        assert_eq!(pp.antenna_id(), 0x05);
        assert_eq!(meas.lock_count, 9);
        assert_eq!(meas.raw_cn0_dbhz, Some(42));
        assert_ne!(meas.flags & MEASFLAG_APMEINSYNC, 0);
        assert_eq!(pp1_idx, 5);
        assert_eq!(pp2_idx, 6);
    }

    #[test]
    fn doppler_final_value_uses_only_its_encoded_width() {
        for width in 1..=4 {
            let payload = encode_pr_rate(17, width, true);
            let mut block = parse_doppler_block(&payload);
            block.data.truncate(width + 1);
            let mut cursor = 0;
            assert_eq!(
                get_pr_rate_mm_s(Some(&block), &mut cursor).unwrap(),
                Some(-17)
            );
            assert_eq!(cursor, width);
            block.data.pop();
            assert!(get_pr_rate_mm_s(Some(&block), &mut 0).is_err());
        }
    }

    fn ranges(week: u16, tow: u32, antenna: u8) -> SbfBlock {
        let mut frame = build_sbf_block(block_ids::MEAS3_RANGES, &[0, 0, 0, 0, 0x50 | antenna, 0]);
        frame[8..12].copy_from_slice(&tow.to_le_bytes());
        frame[12..14].copy_from_slice(&week.to_le_bytes());
        SbfBlock::parse(&frame).unwrap().0
    }

    #[test]
    fn reuse_clears_disappearing_satellites_and_failed_epochs() {
        let mut reusable = Meas3Decoder::new();
        let mut owned = Meas3Decoder::new();
        let mut set = Meas3BlockSet::default();
        set.insert_owned(ranges(2415, 0, 0));
        for mask in [3u8, 1, 0, 4, 7] {
            let b = set.ranges.as_mut().unwrap();
            b.constellations = 1;
            b.data = vec![1, mask];
            for _ in 0..mask.count_ones() {
                b.data
                    .extend_from_slice(&(1u32 | (1000 << 1) | (10 << 23)).to_le_bytes());
                b.data.extend_from_slice(&10000u32.to_le_bytes());
            }
            let expected = owned.decode_block_set(&set).unwrap();
            let actual = reusable.decode_reusing(&set).unwrap();
            assert_eq!(actual.num_measurements(), mask.count_ones() as usize);
            assert_eq!(format!("{actual:?}"), format!("{expected:?}"));
        }
        set.ranges.as_mut().unwrap().data.pop();
        assert!(reusable.decode_reusing(&set).is_err());
        set.insert_owned(ranges(2415, 1, 0));
        assert!(reusable.decode_reusing(&set).unwrap().satellites.is_empty());
    }

    #[test]
    fn assembler_isolates_week_and_antenna() {
        let mut a = Meas3EpochAssembler::default();
        assert!(a.push(ranges(5, 0, 1)).unwrap().is_empty());
        assert!(a.push(ranges(5, 0, 0)).unwrap().is_empty());
        let sets = a.push(ranges(6, 0, 0)).unwrap();
        assert_eq!(sets.len(), 2);
        assert_eq!(sets[0].antenna_id(), Some(0));
        assert_eq!(sets[1].antenna_id(), Some(1));
        assert_eq!(a.finish()[0].wnc(), Some(6));
        assert!(a.finish().is_empty());
    }

    #[test]
    fn malformed_reference_does_not_poison_decoder() {
        let mut decoder = Meas3Decoder::default();
        let mut set = Meas3BlockSet::default();
        set.insert_owned(ranges(5, 0, 0));
        let epoch = decoder.decode_block_set(&set).unwrap();
        #[cfg(feature = "serde")]
        {
            let json = serde_json::to_string(&epoch).unwrap();
            let back: Meas3DecodedEpoch = serde_json::from_str(&json).unwrap();
            assert_eq!(back.wnc(), 5);
        }
        assert!(epoch.is_reference_epoch);
        set.insert_owned(ranges(6, 0, 0));
        set.ranges.as_mut().unwrap().constellations = 1;
        assert!(decoder.decode_block_set(&set).is_err());
        set.insert_owned(ranges(6, 1, 0));
        assert!(decoder.decode_block_set(&set).is_err());
        set.insert_owned(ranges(5, 1, 0));
        assert!(decoder.decode_block_set(&set).is_ok());
        decoder.reset();
        assert!(decoder.decode_block_set(&set).is_err());
    }
}
