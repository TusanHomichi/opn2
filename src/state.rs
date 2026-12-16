//! Deterministic, dependency-free binary state snapshots for save states.
//!
//! Snapshots capture the complete chip state—registers, internal pipeline
//! latches, key-edge queues, envelopes, phase counters, LFO, timers, busy
//! counter, master-clock accumulator, host mute mask and resampler state—so
//! loading a snapshot resumes synthesis bit-for-bit identically.

use core::fmt;

use crate::channel::{Channel, OPERATORS, Panned, SETTLE_SAMPLES, key_delay};
use crate::envelope::{Envelope, EnvelopeRegisters, Phase};
use crate::filter::{FilterState, OutputFilter};
use crate::key::{AttackWrite, Edges, KeyLine, KeyState, Written};
use crate::lfo::{Lfo, LfoOutput};
use crate::operator::{
    ControlRegisters, OpCache, Operator, OperatorRegisters, RateLine, ScaleRegisters,
};
use crate::phase::Pitch;
use crate::registers::{PitchRegisters, SpecialPitches};
use crate::resample::{ResampleMode, Resampler};
use crate::resample_sinc::SINC_TAPS;
use crate::slot::PartialSample;
use crate::tables::{EG_COUNTER_MASK, MAX_ATTENUATION};
use crate::timer::{Timer, Timers};
use crate::timing::{CHANNEL_TIMING, Delay, MAX_FM_LATCH, MAX_KEY_DELAY, MAX_OUTPUT_DELAY};
use crate::{Address, CHANNELS, ChipVariant, Core, MASTER_CLOCKS_PER_SAMPLE, Opn2};

const MAGIC: [u8; 4] = *b"OPN2";
const VERSION: u16 = 4;

/// Exact byte length of a serialized [`Opn2`] snapshot.
pub const STATE_SIZE: usize = 2505;

/// Error returned when saving to a wrong-sized slice or loading a corrupt
/// snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StateError {
    /// The supplied buffer length did not equal [`STATE_SIZE`].
    InvalidLength { expected: usize, actual: usize },
    /// The snapshot did not start with the `"OPN2"` header magic.
    InvalidMagic,
    /// The snapshot version is not supported by this crate.
    UnsupportedVersion(u16),
    /// A serialized field failed validation (out of range or invalid enum tag).
    InvalidData(&'static str),
}

impl fmt::Display for StateError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            StateError::InvalidLength { expected, actual } => {
                write!(
                    f,
                    "invalid state length: expected {expected} bytes, got {actual}"
                )
            }
            StateError::InvalidMagic => write!(f, "invalid OPN2 state header magic"),
            StateError::UnsupportedVersion(v) => write!(f, "unsupported OPN2 state version {v}"),
            StateError::InvalidData(msg) => write!(f, "invalid OPN2 state data: {msg}"),
        }
    }
}

impl core::error::Error for StateError {}

struct Writer<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> Writer<'a> {
    fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    fn u8(&mut self, value: u8) {
        self.buf[self.pos] = value;
        self.pos += 1;
    }

    fn bool(&mut self, value: bool) {
        self.u8(u8::from(value));
    }

    fn u16(&mut self, value: u16) {
        let bytes = value.to_le_bytes();
        self.buf[self.pos..self.pos + 2].copy_from_slice(&bytes);
        self.pos += 2;
    }

    fn u32(&mut self, value: u32) {
        let bytes = value.to_le_bytes();
        self.buf[self.pos..self.pos + 4].copy_from_slice(&bytes);
        self.pos += 4;
    }

    fn i32(&mut self, value: i32) {
        self.u32(value as u32);
    }

    fn u64(&mut self, value: u64) {
        let bytes = value.to_le_bytes();
        self.buf[self.pos..self.pos + 8].copy_from_slice(&bytes);
        self.pos += 8;
    }

    fn f64(&mut self, value: f64) {
        self.u64(value.to_bits());
    }

    fn bytes(&mut self, slice: &[u8]) {
        let end = self.pos + slice.len();
        self.buf[self.pos..end].copy_from_slice(slice);
        self.pos = end;
    }
}

struct Reader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    fn u8(&mut self) -> u8 {
        let value = self.buf[self.pos];
        self.pos += 1;
        value
    }

    fn bool(&mut self, field: &'static str) -> Result<bool, StateError> {
        match self.u8() {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(StateError::InvalidData(field)),
        }
    }

    fn u16(&mut self) -> u16 {
        let bytes = [self.buf[self.pos], self.buf[self.pos + 1]];
        self.pos += 2;
        u16::from_le_bytes(bytes)
    }

    fn u32(&mut self) -> u32 {
        let bytes = [
            self.buf[self.pos],
            self.buf[self.pos + 1],
            self.buf[self.pos + 2],
            self.buf[self.pos + 3],
        ];
        self.pos += 4;
        u32::from_le_bytes(bytes)
    }

    fn i32(&mut self) -> i32 {
        self.u32() as i32
    }

    fn u64(&mut self) -> u64 {
        let mut bytes = [0u8; 8];
        bytes.copy_from_slice(&self.buf[self.pos..self.pos + 8]);
        self.pos += 8;
        u64::from_le_bytes(bytes)
    }

    fn f64(&mut self, field: &'static str) -> Result<f64, StateError> {
        let val = f64::from_bits(self.u64());
        if !val.is_finite() {
            return Err(StateError::InvalidData(field));
        }
        Ok(val)
    }

    fn magic(&mut self) -> [u8; 4] {
        let bytes = [
            self.buf[self.pos],
            self.buf[self.pos + 1],
            self.buf[self.pos + 2],
            self.buf[self.pos + 3],
        ];
        self.pos += 4;
        bytes
    }
}

fn write_pitch_registers(w: &mut Writer<'_>, pr: PitchRegisters) {
    w.u8(pr.latch);
    w.bool(pr.latched_on_boundary);
    w.u16(pr.pitch.fnum);
    w.u8(pr.pitch.block);
    w.bool(pr.paired_on_boundary);
}

fn read_pitch_registers(r: &mut Reader<'_>) -> Result<PitchRegisters, StateError> {
    let latch = r.u8();
    let latched_on_boundary = r.bool("latched_on_boundary")?;
    let fnum = r.u16();
    let block = r.u8();
    let paired_on_boundary = r.bool("paired_on_boundary")?;
    if fnum > 0x7FF || block > 7 {
        return Err(StateError::InvalidData("pitch out of range"));
    }
    Ok(PitchRegisters {
        latch,
        latched_on_boundary,
        pitch: Pitch { fnum, block },
        paired_on_boundary,
    })
}

fn write_written(w: &mut Writer<'_>, wr: Written) {
    let edge_tag = match wr.edges {
        Edges::None => 0,
        Edges::One(false) => 1,
        Edges::One(true) => 2,
        Edges::Pair(false) => 3,
        Edges::Pair(true) => 4,
    };
    w.u8(edge_tag);
    match wr.attack {
        None => {
            w.u8(0);
            w.u8(0);
            w.u8(0);
        }
        Some(a) => {
            w.u8(1);
            w.u8(a.key_scale);
            w.u8(a.attack_rate);
        }
    }
    match wr.key_code {
        None => {
            w.u8(0);
            w.u8(0);
        }
        Some(kc) => {
            w.u8(1);
            w.u8(kc);
        }
    }
}

fn read_written(r: &mut Reader<'_>) -> Result<Written, StateError> {
    let edges = match r.u8() {
        0 => Edges::None,
        1 => Edges::One(false),
        2 => Edges::One(true),
        3 => Edges::Pair(false),
        4 => Edges::Pair(true),
        _ => return Err(StateError::InvalidData("key edge tag")),
    };
    let attack_present = r.bool("attack_present")?;
    let key_scale = r.u8();
    let attack_rate = r.u8();
    let attack = if attack_present {
        if key_scale > 3 || attack_rate > 31 {
            return Err(StateError::InvalidData("carried attack write"));
        }
        Some(AttackWrite {
            key_scale,
            attack_rate,
        })
    } else {
        None
    };
    let kc_present = r.bool("key_code_present")?;
    let kc = r.u8();
    let key_code = if kc_present {
        if kc > 31 {
            return Err(StateError::InvalidData("carried key code"));
        }
        Some(kc)
    } else {
        None
    };
    Ok(Written {
        edges,
        attack,
        key_code,
    })
}

fn write_op_regs(w: &mut Writer<'_>, regs: OperatorRegisters) {
    w.u8(regs.scale.detune);
    w.u8(regs.scale.multiple);
    w.u8(regs.scale.total_level);
    w.bool(regs.scale.am_enabled);
    let e = regs.control.envelope;
    w.u8(e.key_scale);
    w.u8(e.attack_rate);
    w.u8(e.decay_rate);
    w.u8(e.sustain_rate);
    w.u8(e.sustain_level);
    w.u8(e.release_rate);
    w.u8(e.ssg);
}

fn read_op_regs(r: &mut Reader<'_>) -> Result<OperatorRegisters, StateError> {
    let detune = r.u8();
    let multiple = r.u8();
    let total_level = r.u8();
    let am_enabled = r.bool("am_enabled")?;
    let key_scale = r.u8();
    let attack_rate = r.u8();
    let decay_rate = r.u8();
    let sustain_rate = r.u8();
    let sustain_level = r.u8();
    let release_rate = r.u8();
    let ssg = r.u8();
    if detune > 7
        || multiple > 15
        || total_level > 0x7F
        || key_scale > 3
        || attack_rate > 31
        || decay_rate > 31
        || sustain_rate > 31
        || sustain_level > 15
        || release_rate > 15
        || ssg > 15
    {
        return Err(StateError::InvalidData("operator register out of range"));
    }
    Ok(OperatorRegisters {
        scale: ScaleRegisters {
            detune,
            multiple,
            total_level,
            am_enabled,
        },
        control: ControlRegisters {
            envelope: EnvelopeRegisters {
                key_scale,
                attack_rate,
                decay_rate,
                sustain_rate,
                sustain_level,
                release_rate,
                ssg,
            },
        },
    })
}

fn write_operator(w: &mut Writer<'_>, op: &Operator) {
    write_op_regs(w, op.written);
    write_op_regs(w, op.registers);
    let phase_tag = match op.envelope.phase {
        Phase::Attack => 0,
        Phase::Decay => 1,
        Phase::Sustain => 2,
        Phase::Release => 3,
    };
    w.u8(phase_tag);
    w.u16(op.envelope.attenuation);
    w.bool(op.envelope.ssg_toggled);
    w.u8(op.rate_line.key_scale);
    w.u8(op.rate_line.attack_rate);
    w.u8(op.rate_line.decay_rate);
    w.u8(op.rate_line.sustain_rate);
    w.u8(op.rate_line.sustain_level);
    w.u8(op.rate_line.release_rate);
    w.u32(op.phase);
    let key_tag = match op.key {
        KeyState::Off => 0,
        KeyState::On => 1,
        KeyState::PendingRelease => 2,
    };
    w.u8(key_tag);
}

fn read_operator(r: &mut Reader<'_>) -> Result<Operator, StateError> {
    let written = read_op_regs(r)?;
    let registers = read_op_regs(r)?;
    let env_phase = match r.u8() {
        0 => Phase::Attack,
        1 => Phase::Decay,
        2 => Phase::Sustain,
        3 => Phase::Release,
        _ => return Err(StateError::InvalidData("envelope phase")),
    };
    let attenuation = r.u16();
    if attenuation > MAX_ATTENUATION {
        return Err(StateError::InvalidData("envelope attenuation"));
    }
    let ssg_toggled = r.bool("ssg_toggled")?;
    let rate_line = RateLine {
        key_scale: r.u8(),
        attack_rate: r.u8(),
        decay_rate: r.u8(),
        sustain_rate: r.u8(),
        sustain_level: r.u8(),
        release_rate: r.u8(),
    };
    if rate_line.key_scale > 3
        || rate_line.attack_rate > 31
        || rate_line.decay_rate > 31
        || rate_line.sustain_rate > 31
        || rate_line.sustain_level > 15
        || rate_line.release_rate > 15
    {
        return Err(StateError::InvalidData("rate_line out of range"));
    }
    let phase = r.u32();
    if phase > 0xF_FFFF {
        return Err(StateError::InvalidData("phase counter out of range"));
    }
    let key = match r.u8() {
        0 => KeyState::Off,
        1 => KeyState::On,
        2 => KeyState::PendingRelease,
        _ => return Err(StateError::InvalidData("key state")),
    };
    Ok(Operator {
        written,
        registers,
        envelope: Envelope {
            phase: env_phase,
            attenuation,
            ssg_toggled,
        },
        rate_line,
        phase,
        key,
    })
}

fn write_channel(w: &mut Writer<'_>, ch: &Channel) {
    write_pitch_registers(w, ch.pitch);
    w.u8(ch.algorithm);
    w.u8(ch.previous_algorithm);
    w.u8(ch.feedback);
    w.u8(ch.previous_feedback);
    w.bool(ch.left);
    w.bool(ch.right);
    w.u8(ch.ams);
    w.u8(ch.previous_ams);
    w.u8(ch.pms);
    w.u8(ch.previous_pms);
    w.bool(ch.previous_extra_key);
    w.u8(ch.boundary_slot);
    for &sample in &ch.feedback_history {
        w.i32(sample);
    }
    for &sample in &ch.previous {
        w.i32(sample);
    }
    for &pitch in &ch.previous_pitches {
        w.u16(pitch.fnum);
        w.u8(pitch.block);
    }
    for &kc in &ch.envelope_key_codes {
        w.u8(kc);
    }
    for &sample in ch.latch.held() {
        w.i32(sample);
    }
    let panned = ch.panned.held()[0];
    w.i32(panned.level);
    w.bool(panned.left);
    w.bool(panned.right);
    for line in &ch.keys {
        w.bool(line.register);
        w.bool(line.delivered);
        write_written(w, line.written);
        for &slot in line.line.held() {
            write_written(w, slot);
        }
    }
    for op in &ch.operators {
        write_operator(w, op);
    }
}

fn read_channel(r: &mut Reader<'_>, index: usize) -> Result<Channel, StateError> {
    let pitch = read_pitch_registers(r)?;
    let algorithm = r.u8();
    let previous_algorithm = r.u8();
    let feedback = r.u8();
    let previous_feedback = r.u8();
    let left = r.bool("left")?;
    let right = r.bool("right")?;
    let ams = r.u8();
    let previous_ams = r.u8();
    let pms = r.u8();
    let previous_pms = r.u8();
    let previous_extra_key = r.bool("previous_extra_key")?;
    let boundary_slot = r.u8();
    if boundary_slot >= crate::SLOTS_PER_SAMPLE {
        return Err(StateError::InvalidData(
            "channel boundary slot out of range",
        ));
    }
    if algorithm > 7
        || previous_algorithm > 7
        || feedback > 7
        || previous_feedback > 7
        || ams > 3
        || previous_ams > 3
        || pms > 7
        || previous_pms > 7
    {
        return Err(StateError::InvalidData("channel register out of range"));
    }
    let feedback_history = [r.i32(), r.i32()];
    let previous = [r.i32(), r.i32(), r.i32(), r.i32()];
    let mut previous_pitches = [Pitch::default(); OPERATORS];
    for slot in &mut previous_pitches {
        let fnum = r.u16();
        let block = r.u8();
        if fnum > 0x7FF || block > 7 {
            return Err(StateError::InvalidData("previous pitch out of range"));
        }
        *slot = Pitch { fnum, block };
    }
    let mut envelope_key_codes = [0u8; OPERATORS];
    for kc in &mut envelope_key_codes {
        let v = r.u8();
        if v > 31 {
            return Err(StateError::InvalidData("envelope key code out of range"));
        }
        *kc = v;
    }
    let latch_held = [r.i32(), r.i32()];
    let panned_slot = Panned {
        level: r.i32(),
        left: r.bool("panned.left")?,
        right: r.bool("panned.right")?,
    };
    let mut keys = [KeyLine::new(0); OPERATORS];
    for (op_idx, slot) in keys.iter_mut().enumerate() {
        let register = r.bool("key.register")?;
        let delivered = r.bool("key.delivered")?;
        let written = read_written(r)?;
        let mut held = [Written::default(); MAX_KEY_DELAY];
        for h in &mut held {
            *h = read_written(r)?;
        }
        *slot = KeyLine {
            register,
            delivered,
            written,
            line: Delay::from_held(key_delay(index, op_idx), held),
        };
    }
    let mut operators = [Operator::default(); OPERATORS];
    for op in &mut operators {
        *op = read_operator(r)?;
    }
    let timing = CHANNEL_TIMING[index];
    Ok(Channel {
        index,
        operators,
        pitch,
        algorithm,
        previous_algorithm,
        feedback,
        left,
        right,
        ams,
        previous_ams,
        pms,
        previous_pms,
        keys,
        previous_pitches,
        envelope_key_codes,
        previous_feedback,
        previous_extra_key,
        feedback_history,
        previous,
        latch: Delay::<i32, MAX_FM_LATCH>::from_held(timing.fm_latch, latch_held),
        panned: Delay::<Panned, MAX_OUTPUT_DELAY>::from_held(timing.output_delay, [panned_slot]),
        settle_remaining: SETTLE_SAMPLES,
        cached_pm_step: u8::MAX,
        cached_inc: [0; OPERATORS],
        op_cache: [OpCache::default(); OPERATORS],
        ssg_mask: 0,
        env_watch_mask: 0x0F,
        boundary_slot,
    })
}

fn write_timer(w: &mut Writer<'_>, timer: Timer) {
    w.u16(timer.reload);
    w.u16(timer.counter);
    w.bool(timer.running);
    w.bool(timer.flag_enabled);
}

fn read_timer(r: &mut Reader<'_>, limit: u16) -> Result<Timer, StateError> {
    let reload = r.u16();
    let counter = r.u16();
    let running = r.bool("timer.running")?;
    let flag_enabled = r.bool("timer.flag_enabled")?;
    if reload >= limit || counter >= limit {
        return Err(StateError::InvalidData("timer counter out of range"));
    }
    Ok(Timer {
        reload,
        counter,
        running,
        flag_enabled,
    })
}

pub(crate) fn save_into(chip: &Opn2, out: &mut [u8]) -> Result<(), StateError> {
    if out.len() != STATE_SIZE {
        return Err(StateError::InvalidLength {
            expected: STATE_SIZE,
            actual: out.len(),
        });
    }
    let mut w = Writer::new(out);
    w.bytes(&MAGIC);
    w.u16(VERSION);
    let core = &chip.core;
    let variant_tag = match core.variant {
        ChipVariant::Ym2612Discrete => 0,
        ChipVariant::Ym3438Cmos => 1,
        ChipVariant::Ym3438Asic => 2,
    };
    w.u8(variant_tag);
    w.u8(0);

    w.u32(core.master_clock_hz);
    w.u8(core.channel3_mode);
    w.bool(core.dac_enabled);
    w.u8(core.dac_sample);
    w.u8(core.address.bank);
    w.u8(core.address.register);
    w.u32(core.busy_clocks);
    w.u32(core.master_clock_remainder);
    w.u8(core.eg_divider);
    w.u16(core.eg_counter);
    w.u8(core.channel_mute_mask);
    w.bool(core.drop_writes_while_busy);
    w.u8(core.test_21);
    w.u8(core.test_2c);

    w.bool(core.lfo.enabled);
    w.u8(core.lfo.frequency);
    w.u8(core.lfo.divider);
    w.u8(core.lfo.counter);

    write_timer(&mut w, core.timers.a);
    write_timer(&mut w, core.timers.b);
    w.u8(core.timers.b_prescaler);
    w.u8(core.timers.flags);

    for &pr in &core.special.0 {
        write_pitch_registers(&mut w, pr);
    }
    for ch in &core.channels {
        write_channel(&mut w, ch);
    }

    let mode_tag = match chip.resampler.mode {
        ResampleMode::Linear => 0,
        ResampleMode::BandLimited => 1,
    };
    w.u8(mode_tag);
    w.u32(chip.resampler.rate_hz);
    w.u64(chip.resampler.fraction);
    for [left, right] in chip.resampler.ordered_history() {
        w.i32(left);
        w.i32(right);
    }

    let (filter_tag, filter_cutoff) = match chip.output_filter.kind {
        OutputFilter::None => (0u8, 0u32),
        OutputFilter::MegaDriveModel1 => (1, 0),
        OutputFilter::MegaDriveModel1Va3 => (2, 0),
        OutputFilter::MegaDriveModel2 => (3, 0),
        OutputFilter::LowPass { cutoff_hz } => (4, cutoff_hz),
        OutputFilter::DcBlock => (5, 0),
    };
    w.u8(filter_tag);
    w.u32(filter_cutoff);
    w.u32(chip.output_filter.rate_hz);
    for &z in &chip.output_filter.z1 {
        w.f64(z);
    }
    for &z in &chip.output_filter.z2 {
        w.f64(z);
    }

    // Partial intra-sample 24-slot state: 183 bytes
    let p = &core.partial;
    w.u8(p.cursor);
    w.bool(p.csm_key);
    w.u8(p.lfo.am);
    w.u8(p.lfo.pm_step);
    w.bool(p.eg_counter_present);
    w.u16(p.eg_counter);
    for ch_cur in &p.current {
        for &v in ch_cur {
            w.i32(v);
        }
    }
    for ch_heard in &p.heard {
        for &pitch in ch_heard {
            w.u16(pitch.fnum);
            w.u8(pitch.block);
        }
    }
    for &c in &p.carriers {
        w.u8(c);
    }
    w.u16(p.last_slot_output as u16);

    debug_assert_eq!(w.pos, STATE_SIZE);
    Ok(())
}

pub(crate) fn load(data: &[u8]) -> Result<Opn2, StateError> {
    if data.len() != STATE_SIZE {
        return Err(StateError::InvalidLength {
            expected: STATE_SIZE,
            actual: data.len(),
        });
    }
    let mut r = Reader::new(data);
    if r.magic() != MAGIC {
        return Err(StateError::InvalidMagic);
    }
    let version = r.u16();
    if version != VERSION {
        return Err(StateError::UnsupportedVersion(version));
    }
    let variant = match r.u8() {
        0 => ChipVariant::Ym2612Discrete,
        1 => ChipVariant::Ym3438Cmos,
        2 => ChipVariant::Ym3438Asic,
        _ => return Err(StateError::InvalidData("chip variant")),
    };
    let _flags = r.u8();

    let master_clock_hz = r.u32();
    if master_clock_hz == 0 {
        return Err(StateError::InvalidData("master_clock_hz must be positive"));
    }
    let channel3_mode = r.u8();
    if channel3_mode > 3 {
        return Err(StateError::InvalidData("channel3_mode"));
    }
    let dac_enabled = r.bool("dac_enabled")?;
    let dac_sample = r.u8();
    let bank = r.u8();
    if bank > 1 {
        return Err(StateError::InvalidData("address.bank"));
    }
    let register = r.u8();
    let busy_clocks = r.u32();
    let master_clock_remainder = r.u32();
    if master_clock_remainder >= MASTER_CLOCKS_PER_SAMPLE {
        return Err(StateError::InvalidData("master_clock_remainder"));
    }
    let eg_divider = r.u8();
    if eg_divider >= crate::EG_DIVIDER {
        return Err(StateError::InvalidData("eg_divider"));
    }
    let eg_counter = r.u16();
    if eg_counter > EG_COUNTER_MASK {
        return Err(StateError::InvalidData("eg_counter"));
    }
    let channel_mute_mask = r.u8();
    if channel_mute_mask > crate::ALL_CHANNELS_MASK {
        return Err(StateError::InvalidData("channel_mute_mask"));
    }
    let drop_writes_while_busy = r.bool("drop_writes_while_busy")?;
    let test_21 = r.u8();
    let test_2c = r.u8();

    let lfo = Lfo {
        enabled: r.bool("lfo.enabled")?,
        frequency: r.u8(),
        divider: r.u8(),
        counter: r.u8(),
    };
    if lfo.frequency > 7 || lfo.counter > 0x7F {
        return Err(StateError::InvalidData("lfo state"));
    }

    let timer_a = read_timer(&mut r, 1024)?;
    let timer_b = read_timer(&mut r, 256)?;
    let b_prescaler = r.u8();
    let flags = r.u8();
    if b_prescaler > 15 || flags > 3 {
        return Err(StateError::InvalidData("timer flags or prescaler"));
    }
    let timers = Timers {
        a: timer_a,
        b: timer_b,
        b_prescaler,
        flags,
    };

    let special = SpecialPitches([
        read_pitch_registers(&mut r)?,
        read_pitch_registers(&mut r)?,
        read_pitch_registers(&mut r)?,
    ]);

    let mut channels = core::array::from_fn(Channel::new);
    for (index, slot) in channels.iter_mut().enumerate() {
        *slot = read_channel(&mut r, index)?;
    }

    let mode = match r.u8() {
        0 => ResampleMode::Linear,
        1 => ResampleMode::BandLimited,
        _ => return Err(StateError::InvalidData("resample mode")),
    };
    let rate_hz = r.u32();
    let fraction = r.u64();
    if rate_hz > 0 {
        let denom = u64::from(MASTER_CLOCKS_PER_SAMPLE) * u64::from(rate_hz);
        if fraction >= denom {
            return Err(StateError::InvalidData("resampler fraction"));
        }
    } else if fraction != 0 {
        return Err(StateError::InvalidData("unprimed resampler fraction"));
    }
    let mut history = [[0i32; 2]; SINC_TAPS];
    for slot in &mut history {
        *slot = [r.i32(), r.i32()];
    }
    let resampler = Resampler::from_state(mode, rate_hz, fraction, history);

    let filter_tag = r.u8();
    let filter_cutoff = r.u32();
    let filter_kind = match filter_tag {
        0 => OutputFilter::None,
        1 => OutputFilter::MegaDriveModel1,
        2 => OutputFilter::MegaDriveModel1Va3,
        3 => OutputFilter::MegaDriveModel2,
        4 => OutputFilter::LowPass {
            cutoff_hz: filter_cutoff,
        },
        5 => OutputFilter::DcBlock,
        _ => return Err(StateError::InvalidData("output filter kind")),
    };
    let filter_rate = r.u32();
    let z1 = [r.f64("filter.z1[0]")?, r.f64("filter.z1[1]")?];
    let z2 = [r.f64("filter.z2[0]")?, r.f64("filter.z2[1]")?];
    let mut output_filter = FilterState::new(filter_kind);
    output_filter.rate_hz = filter_rate;
    output_filter.z1 = z1;
    output_filter.z2 = z2;
    output_filter.recompute_coefficients();

    let p_cursor = r.u8();
    let p_csm_key = r.bool("partial.csm_key")?;
    let p_lfo_am = r.u8();
    let p_lfo_pm_step = r.u8();
    let p_eg_present = r.bool("partial.eg_counter_present")?;
    let p_eg_counter = r.u16();
    if p_cursor >= crate::SLOTS_PER_SAMPLE
        || p_lfo_am > 126
        || p_lfo_pm_step > 31
        || p_eg_counter > EG_COUNTER_MASK
    {
        return Err(StateError::InvalidData("partial slot state out of range"));
    }
    let mut p_current = [[0i32; OPERATORS]; CHANNELS];
    for ch_cur in &mut p_current {
        for v in ch_cur {
            *v = r.i32();
        }
    }
    let mut p_heard = [[Pitch::default(); OPERATORS]; CHANNELS];
    for ch_heard in &mut p_heard {
        for slot_pitch in ch_heard {
            let fnum = r.u16();
            let block = r.u8();
            if fnum > 0x7FF || block > 7 {
                return Err(StateError::InvalidData("partial heard pitch out of range"));
            }
            *slot_pitch = Pitch { fnum, block };
        }
    }
    let mut p_carriers = [0u8; CHANNELS];
    for c in &mut p_carriers {
        let v = r.u8();
        if v > 0x0F {
            return Err(StateError::InvalidData("partial carriers out of range"));
        }
        *c = v;
    }
    let p_last_slot_output = r.u16() as i16;
    let partial = PartialSample {
        cursor: p_cursor,
        csm_key: p_csm_key,
        lfo: LfoOutput {
            am: p_lfo_am,
            pm_step: p_lfo_pm_step,
        },
        eg_counter_present: p_eg_present,
        eg_counter: p_eg_counter,
        current: p_current,
        heard: p_heard,
        carriers: p_carriers,
        last_slot_output: p_last_slot_output,
    };

    debug_assert_eq!(r.pos, STATE_SIZE);
    Ok(Opn2 {
        core: Core {
            variant,
            master_clock_hz,
            channels,
            special,
            channel3_mode,
            lfo,
            timers,
            dac_enabled,
            dac_sample,
            address: Address { bank, register },
            busy_clocks,
            master_clock_remainder,
            eg_divider,
            eg_counter,
            channel_mute_mask,
            drop_writes_while_busy,
            test_21,
            test_2c,
            partial,
        },
        resampler,
        output_filter,
    })
}
