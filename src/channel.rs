//! A channel: four operators joined by one of eight algorithms, operator 1's
//! self-feedback, the channel's pan, AMS and PMS, and its output latch.
//!
//! Operators are indexed 0..4 for the manual's slots S1..S4. Their registers
//! sit at offsets +0 (S1), +4 (S3), +8 (S2) and +C (S4). That interleaving
//! is also the order the chip computes them in. The chip runs 24 operator
//! slots per sample: all six channels' S1, then S3, S2 and S4. A channel's
//! operators therefore sit 0, 6, 12 and 18 slots apart, in the order
//! S1, S3, S2, S4. Within each group the channels run in order, channel 1
//! first: the write latencies measured on every slot fix that (see
//! [`crate::timing`]).
//!
//! **Algorithms** come from the manual's Figure 2-3. The connection table
//! lists each operator's modulators. Carriers are the operators that
//! modulate nothing, and their outputs are summed.
//!
//! **Pipeline (an assumption, not a documented fact).** This model assumes
//! an operator's result reaches another operator's phase input only after
//! 12 slots, half a sample. A link is then heard within the same sample only
//! when the target comes at least 12 slots after the source. That makes
//! S1→S2, S1→S4 and S3→S4 same-sample links. S1→S3, S2→S3 and S2→S4 use the
//! source's output from the previous sample.
//!
//! No public source fixes this split or the 12-slot figure. Nemesis's notes
//! doubted any cross-sample delay and never published a test of it. The
//! alternative is no delay at all: every link heard in the same sample, with
//! the operators computed S1, S2, S3, S4. Only a black-box comparison can
//! choose between the two. The output tests here measure spectra, which
//! cannot tell the two apart.
//!
//! **Feedback.** S1 modulates itself with the sum of its last two outputs,
//! shifted right by `9 - FB`. The operator's own halving then gives the
//! manual's Table 2-3: π/16 at FB 1 up to 4π at FB 7. FB 0 is off.
//!
//! **Sum (black-box measurement).** Each carrier's signed 14-bit output is
//! cut to its signed 9-bit level, an arithmetic shift right by 5, before the
//! channel adds it. The levels are added in compute order, S1, S3, S2, S4,
//! and the running sum is clipped to the 9-bit range, -256..=255, after
//! every addition. Modulation between operators keeps the full 14 bits.
//! Measured against the soloed carriers, a multi-carrier channel's output is
//! their exact sum: cutting the sum instead would read up to one 9-bit step
//! per extra carrier higher. Nemesis's notes report that a loud
//! multi-carrier channel clips rather than wraps, and the measurement places
//! the clip after each carrier rather than once on the total, so two
//! carriers that clip together can be pulled back by a third.
//!
//! **Write latency (black-box measurement).** Register writes landing on a
//! sample boundary were timed to the first native sample they change (see
//! [Timing](crate#timing) for the numbers). These pieces of state give them:
//!
//! - The channel's 9-bit level goes through the FM output latch: a level
//!   computed now is heard a sample later, two on channel 4 (see
//!   [`crate::timing`]). TL, AM enable and AMS, read as the operators
//!   compute, are heard on the latch's first sample. DT, MUL and the
//!   F-number change the phase step taken at the end of a sample, so they
//!   are heard a sample after TL. The
//!   F-number takes effect with its `$A0` low byte, as Nemesis's notes
//!   found, so an `$A4` high byte written a sample before its `$A0` is heard
//!   a sample later than both written together. A writer that waits out the
//!   busy flag cannot put both on one boundary: the forum thread's die-shot
//!   reading and a hardware test give the flag 32 internal ticks, 192 master
//!   clocks, after any data write, more than a sample's 144.
//! - Each operator takes up each input within the sample its write lands
//!   before or a sample later, by its slot (see [`crate::timing`]), and a
//!   late one computes with the value from the sample before. S1 takes
//!   every input late: its registers, its pitch, AMS, the feedback depth from
//!   `$B0`, which only S1 takes, its `$28` key edges, key-on and key-off
//!   alike, and the CSM key. S4 takes every input at once. S2 and S3 take
//!   the key edges and most registers at once, and TL, DT, MUL, AM enable,
//!   AMS and the F-number late on some channels. The envelope generator
//!   reads each operator's key code one sample after the phase generator
//!   hears its pitch. Rate settings (including KS) and SL reach each
//!   slot a sample behind TL. If the key edge arrives first, a `$28` written
//!   after `$50` or a paired pitch write at the same sample boundary carries
//!   KS, AR and key code to its key-ons. No measurement covers the CSM key.
//!   The model applies it with the key edges so a CSM key-on sees the
//!   same registers as a manual key-on.
//! - Operators sample the algorithm in `$B0` at two points. Modulation
//!   uses TL's slot rule (first slot 14). S3 on every channel and S2 on
//!   channels 1 and 2 still use the previous modulators for one sample.
//!   The carrier decision uses the same rule when the operator reaches
//!   the accumulator 12 slots later. Only S1 on channels 1 and 2 reaches it
//!   before slot 14. It keeps its previous carrier bit for one sample when
//!   switching into or out of algorithm 7. S4 is always a carrier.
//!   Black-box runs covered all 64 algorithm pairs on all six channels
//!   with feedback 0 and 7 in both chip modes. Additional switches with
//!   S1 muted removed the difference. Soloing it preserved the timing.
//! - `$28` key edges reach the envelopes through [`crate::key`]. A key-on
//!   restarts the phase at 0, where the sine unit's output is below one 9-bit
//!   step. That is why the first audible sample after a key-on is one later
//!   than the key edge.
//!
//! The DAC and pan bypass the latch (see [`crate::Opn2`]). Channels 2 and 6
//! then hold the panned level a sample more (see [`crate::timing`]).

use crate::CHANNELS;
use crate::key::{KeyLine, KeyState};
use crate::lfo::{LfoOutput, am_attenuation, vibrato};
use crate::operator::{OpCache, Operator};
use crate::phase::Pitch;
use crate::registers::PitchRegisters;
use crate::timing::{CHANNEL_TIMING, Delay, Input, MAX_FM_LATCH, MAX_OUTPUT_DELAY};

/// Samples after any register write or CSM trigger before a channel's write
/// latency pipelines are guaranteed fully drained and settled.
pub(crate) const SETTLE_SAMPLES: u8 = 5;

/// The four operators, indexed S1..S4.
pub(crate) const OPERATORS: usize = 4;

/// The order the chip computes a channel's operators in: S1, S3, S2, S4.
pub(crate) const COMPUTE_ORDER: [usize; OPERATORS] = [0, 2, 1, 3];

/// Each operator's group of six slots, S1..S4: its place in
/// [`COMPUTE_ORDER`].
const GROUP: [usize; OPERATORS] = [0, 2, 1, 3];

/// How many slots after its source an operator must come to hear that
/// source's output from the same sample.
pub(crate) const PIPELINE_SLOTS: usize = 12;

const S1: u8 = 1;
const S2: u8 = 2;
const S3: u8 = 4;
const S4: u8 = 8;

/// For each algorithm, each operator's modulators as a bit set (bit n is
/// operator n), from the manual's Figure 2-3.
pub(crate) const MODULATORS: [[u8; OPERATORS]; 8] = [
    // 0: S1 → S2 → S3 → S4.
    [0, S1, S2, S3],
    // 1: (S1 + S2) → S3 → S4.
    [0, 0, S1 | S2, S3],
    // 2: (S1 + (S2 → S3)) → S4.
    [0, 0, S2, S1 | S3],
    // 3: ((S1 → S2) + S3) → S4.
    [0, S1, 0, S2 | S3],
    // 4: (S1 → S2) + (S3 → S4).
    [0, S1, 0, S3],
    // 5: S1 → each of S2, S3 and S4.
    [0, S1, S1, S1],
    // 6: (S1 → S2) + S3 + S4.
    [0, S1, 0, 0],
    // 7: S1 + S2 + S3 + S4.
    [0, 0, 0, 0],
];

/// For each algorithm, the carriers as a bit set, from Figure 2-3.
pub(crate) const CARRIERS: [u8; 8] = [
    S4,
    S4,
    S4,
    S4,
    S2 | S4,
    S2 | S3 | S4,
    S2 | S3 | S4,
    S1 | S2 | S3 | S4,
];

/// Bits a carrier's signed 14-bit output drops to become a 9-bit level.
const CARRIER_SHIFT: u32 = 5;
/// The 9-bit range the channel's sum is clipped to.
pub(crate) const LEVEL_MIN: i32 = -256;
pub(crate) const LEVEL_MAX: i32 = 255;

/// The carriers' outputs cut to 9 bits and summed in compute order, clipped
/// after each.
pub(crate) fn mix(outputs: [i32; OPERATORS], carriers: u8) -> i32 {
    COMPUTE_ORDER
        .into_iter()
        .filter(|&index| carriers & (1 << index) != 0)
        .fold(0, |sum, index| {
            (sum + (outputs[index] >> CARRIER_SHIFT)).clamp(LEVEL_MIN, LEVEL_MAX)
        })
}

/// The slot (0..24) the chip computes `operator` of `channel` in.
pub(crate) fn slot(channel: usize, operator: usize) -> usize {
    GROUP[operator] * CHANNELS + channel
}

/// Samples from a `$28` write to `operator`'s envelope on `channel`: the
/// channel's key path, and a sample more for the slots that take control
/// inputs late.
pub(crate) fn key_delay(channel: usize, operator: usize) -> usize {
    CHANNEL_TIMING[channel].key_delay + Input::Control.delay(slot(channel, operator))
}

/// Whether a target operator hears its source's output from this sample
/// rather than the previous one.
pub(crate) fn same_sample(source: usize, target: usize) -> bool {
    slot(0, target) >= slot(0, source) + PIPELINE_SLOTS
}

/// A channel's 9-bit level and pan bits, as they reach the DAC.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Panned {
    pub(crate) level: i32,
    pub(crate) left: bool,
    pub(crate) right: bool,
}

/// One channel's registers and running state.
///
/// Hot steady-state synthesis fields sit at the front of the struct for cache
/// locality; cold write-latency pipeline fields follow.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Channel {
    /// Operators S1..S4.
    pub(crate) operators: [Operator; OPERATORS],
    /// Precomputed per-operator steady-state constants (`tl_shifted`, `am_mask`,
    /// `sustain_cmp`, effective rates). Cache-only; rebuilt when settling.
    pub(crate) op_cache: [OpCache; OPERATORS],
    /// Precomputed 20-bit phase increments for settled operators.
    pub(crate) cached_inc: [u32; OPERATORS],
    /// Every operator's output from the previous sample.
    pub(crate) previous: [i32; OPERATORS],
    /// S1's last two outputs, newest first.
    pub(crate) feedback_history: [i32; 2],
    /// The FM output latch: 9-bit levels on their way to the pan stage.
    pub(crate) latch: Delay<i32, MAX_FM_LATCH>,
    /// The panned level on its way to the DAC, holding a silent level with
    /// the power-on pan bits from power-on.
    pub(crate) panned: Delay<Panned, MAX_OUTPUT_DELAY>,
    /// Which channel this is, 0..6, which fixes its operators' slots.
    pub(crate) index: usize,
    pub(crate) algorithm: u8,
    /// FB as `$B0` last set it.
    pub(crate) feedback: u8,
    pub(crate) left: bool,
    pub(crate) right: bool,
    pub(crate) ams: u8,
    pub(crate) pms: u8,
    /// Samples remaining until all write-latency pipelines are guaranteed
    /// settled (0 enables the steady-state fast path; cache-only).
    pub(crate) settle_remaining: u8,
    /// `lfo.pm_step` for which `cached_inc` was computed (`u8::MAX` when
    /// invalidated; cache-only).
    pub(crate) cached_pm_step: u8,
    /// Bitmask of operators with SSG-EG enabled (`registers.ssg & 8 != 0`).
    pub(crate) ssg_mask: u8,
    /// Bitmask of operators needing envelope checks on non-update samples.
    pub(crate) env_watch_mask: u8,
    /// Each operator's key code from the previous sample's heard pitch:
    /// the envelope generator sees key code one sample after the phase
    /// generator does (black-box measurement on all 24 slots).
    pub(crate) envelope_key_codes: [u8; OPERATORS],
    /// Each operator's pitch a sample ago, for the slots that take it late.
    pub(crate) previous_pitches: [Pitch; OPERATORS],
    // --- Cold write-latency pipeline state (touched only while settling) ---
    /// The pitch from `$A0`/`$A4`.
    pub(crate) pitch: PitchRegisters,
    /// `$B0`'s algorithm a sample ago, used for modulators and carrier bits
    /// whose slots are still before [`Input::Scale`]'s first slot.
    pub(crate) previous_algorithm: u8,
    /// `$B4`'s AMS a sample ago, for slots before [`Input::Pitch`] (slot 8).
    pub(crate) previous_ams: u8,
    /// `$B4`'s PMS a sample ago, aligned with AMS and pitch on [`Input::Pitch`] (slot 8).
    pub(crate) previous_pms: u8,
    /// `$B0`'s FB a sample ago.
    pub(crate) previous_feedback: u8,
    /// The CSM key a sample ago.
    pub(crate) previous_extra_key: bool,
    /// Each operator's `$28` key bit and the edges on their way to it.
    pub(crate) keys: [KeyLine; OPERATORS],
    /// TDM slot (0..24) at which the latest mid-sample register write landed
    /// on this channel (0 for sample-boundary writes; reset at end of sample).
    pub(crate) boundary_slot: u8,
}

/// `$B4` as reset leaves it: every register clears except the pan bits,
/// which come up set, so a channel sounds on both sides until `$B4` is
/// written.
const RESET_OUTPUT: u8 = 0xC0;

impl Default for Channel {
    /// Channel 1.
    fn default() -> Self {
        Channel::new(0)
    }
}

impl Channel {
    /// Channel `index` (0..6) in its power-on state.
    pub(crate) fn new(index: usize) -> Self {
        let timing = CHANNEL_TIMING[index];
        let mut channel = Channel {
            index,
            operators: [Operator::default(); OPERATORS],
            pitch: PitchRegisters::default(),
            algorithm: 0,
            previous_algorithm: 0,
            feedback: 0,
            left: false,
            right: false,
            ams: 0,
            previous_ams: 0,
            pms: 0,
            previous_pms: 0,
            keys: core::array::from_fn(|operator| KeyLine::new(key_delay(index, operator))),
            previous_pitches: [Pitch::default(); OPERATORS],
            envelope_key_codes: [0; OPERATORS],
            previous_feedback: 0,
            previous_extra_key: false,
            feedback_history: [0; 2],
            previous: [0; OPERATORS],
            latch: Delay::new(timing.fm_latch),
            panned: Delay::new(timing.output_delay),
            settle_remaining: SETTLE_SAMPLES,
            cached_pm_step: u8::MAX,
            cached_inc: [0; OPERATORS],
            op_cache: [OpCache::default(); OPERATORS],
            ssg_mask: 0,
            env_watch_mask: 0x0F,
            boundary_slot: 0,
        };
        channel.write_output(RESET_OUTPUT);
        channel.panned = Delay::filled(timing.output_delay, channel.pan(0));
        channel
    }

    /// Rebuilds per-operator steady-state caches when a channel finishes settling.
    pub(crate) fn refresh_settled_cache(&mut self) {
        let mut ssg_mask = 0u8;
        let mut watch_mask = 0u8;
        for i in 0..OPERATORS {
            let op = &self.operators[i];
            self.op_cache[i] = op.build_cache(self.envelope_key_codes[i]);
            let has_ssg = op.registers.control.envelope.ssg & 8 != 0;
            if has_ssg {
                ssg_mask |= 1u8 << i;
                watch_mask |= 1u8 << i;
            } else if op.envelope.needs_non_update_check() {
                watch_mask |= 1u8 << i;
            }
        }
        self.ssg_mask = ssg_mask;
        self.env_watch_mask = watch_mask;
    }

    /// Marks this channel's write-latency pipelines as active after any
    /// register change affecting it.
    #[inline]
    pub(crate) fn mark_unsettled(&mut self) {
        self.settle_remaining = SETTLE_SAMPLES;
        self.cached_pm_step = u8::MAX;
    }

    /// Marks this channel unsettled with a mid-sample TDM write slot (`0..24`).
    #[inline]
    pub(crate) fn mark_unsettled_at_slot(&mut self, slot: u8) {
        self.mark_unsettled();
        self.boundary_slot = self.boundary_slot.max(slot);
    }

    /// Holds all four operators' phase counters at 0 (`$21` bit 3 test mode).
    #[inline]
    pub(crate) fn freeze_phase_zero(&mut self) {
        for op in &mut self.operators {
            op.phase = 0;
        }
    }

    /// Forces non-attack envelopes back toward attack cycling (`$21` bit 5 test mode).
    #[inline]
    pub(crate) fn clamp_eg_test(&mut self) {
        use crate::envelope::Phase;
        for op in &mut self.operators {
            if matches!(op.envelope.phase, Phase::Sustain | Phase::Release) {
                op.envelope.phase = Phase::Attack;
                op.envelope.attenuation = 0;
            }
        }
        self.env_watch_mask = 0x0F;
    }

    /// Whether every write-latency pipeline on this channel has drained.
    #[inline]
    pub(crate) fn is_settled(&self) -> bool {
        self.settle_remaining == 0
    }

    /// `$B0`: feedback (bits 5-3) and algorithm (bits 2-0).
    pub(crate) fn write_algorithm(&mut self, value: u8) {
        self.feedback = (value >> 3) & 7;
        self.algorithm = value & 7;
        self.mark_unsettled();
    }

    /// `$28`'s slot bits for this channel: bits 4-7 key S1-S4. An operator
    /// whose key edge would arrive before a `$50` KS/AR or paired pitch
    /// written right before this `$28` gets those values with its key-on
    /// (see [`crate::timing`]).
    pub(crate) fn write_keys(&mut self, value: u8, pitches: [PitchRegisters; OPERATORS]) {
        for (index, line) in self.keys.iter_mut().enumerate() {
            let slot = slot(self.index, index);
            let delay = key_delay(self.index, index);
            let attack = self.operators[index]
                .attack_written_on_boundary()
                .filter(|_| delay < Input::Rates.delay(slot));
            let pitch = pitches[index];
            let key_code =
                (delay < 1 + pitch.input().delay(slot)).then_some(pitch.pitch().key_code());
            line.write(value & (0x10 << index) != 0, attack, key_code);
        }
        self.mark_unsettled();
    }

    /// Each operator's `$28` bit as last written.
    #[cfg(test)]
    pub(crate) fn key_registers(&self) -> [bool; OPERATORS] {
        self.keys.map(|line| line.register())
    }

    /// `$B4`: left (bit 7), right (bit 6), AMS (bits 5-4), PMS (bits 2-0).
    pub(crate) fn write_output(&mut self, value: u8) {
        self.left = value & 0x80 != 0;
        self.right = value & 0x40 != 0;
        self.ams = (value >> 4) & 3;
        self.pms = value & 7;
        self.mark_unsettled();
    }

    /// Runs one native sample with each operator's pitch registers, and
    /// returns the channel's signed 9-bit level with its pan bits as they
    /// reach the DAC: the level computed one sample ago (two on channel 4),
    /// panned, and held a sample more on channels 2 and 6. `extra_key` keys
    /// every operator on for this sample in addition to `$28`; CSM mode uses
    /// it.
    #[inline(never)]
    pub(crate) fn clock(
        &mut self,
        pitches: [PitchRegisters; OPERATORS],
        lfo: LfoOutput,
        eg_counter: Option<u16>,
        extra_key: bool,
    ) -> Panned {
        // Each operator computes with the inputs that reach it this sample,
        // and with the rest as they stood a sample ago. Mid-sample writes
        // shift the slot cutoff forward by `boundary_slot`.
        let channel = self.index;
        let skew = usize::from(self.boundary_slot);
        let at_once =
            |operator, input: Input| slot(channel, operator) >= input.first_slot_index() + skew;
        for (index, operator) in self.operators.iter_mut().enumerate() {
            operator.take_up(|input| at_once(index, input));
        }
        let heard: [Pitch; OPERATORS] = core::array::from_fn(|index| {
            let registers = pitches[index];
            if at_once(index, registers.input()) {
                registers.pitch()
            } else {
                self.previous_pitches[index]
            }
        });
        for (index, operator) in self.operators.iter_mut().enumerate() {
            let keys = self.keys[index].clock();
            let extra_key = if at_once(index, Input::Control) {
                extra_key
            } else {
                self.previous_extra_key
            };
            operator.clock_envelope(keys, extra_key, self.envelope_key_codes[index], eg_counter);
        }

        let modulators = self.modulators();
        let carriers = self.carriers();
        let feedback = if at_once(0, Input::Control) {
            self.feedback
        } else {
            self.previous_feedback
        };
        let mut current = [0; OPERATORS];
        for target in COMPUTE_ORDER {
            let ams = if at_once(target, Input::Pitch) {
                self.ams
            } else {
                self.previous_ams
            };
            let am = am_attenuation(lfo, ams);
            let modulation = if target == 0 {
                self.feedback_input(feedback)
            } else {
                (0..OPERATORS)
                    .filter(|&source| modulators[target] & (1 << source) != 0)
                    .map(|source| {
                        if same_sample(source, target) {
                            current[source]
                        } else {
                            self.previous[source]
                        }
                    })
                    .sum()
            };
            current[target] = self.operators[target].output(modulation, am);
        }
        self.feedback_history = [current[0], self.feedback_history[0]];
        self.previous = current;

        for (index, operator) in self.operators.iter_mut().enumerate() {
            let pitch = heard[index];
            let pms = if at_once(index, Input::Pitch) {
                self.pms
            } else {
                self.previous_pms
            };
            operator.advance(pitch, vibrato(pitch.fnum, pms, lfo.pm_step));
        }

        for operator in &mut self.operators {
            operator.end_sample();
        }
        self.previous_pitches = pitches.map(|registers| registers.pitch());
        self.envelope_key_codes = heard.map(Pitch::key_code);
        self.previous_feedback = self.feedback;
        self.previous_algorithm = self.algorithm;
        self.previous_ams = self.ams;
        self.previous_pms = self.pms;
        self.previous_extra_key = extra_key;
        self.pitch.end_boundary();
        self.boundary_slot = 0;
        if extra_key
            || self
                .operators
                .iter()
                .any(|op| op.key == KeyState::PendingRelease)
        {
            self.settle_remaining = self.settle_remaining.max(2);
        } else {
            self.settle_remaining = self.settle_remaining.saturating_sub(1);
            if self.settle_remaining == 0 {
                self.refresh_settled_cache();
            }
        }
        self.cached_pm_step = u8::MAX;
        let computed = mix(current, carriers);
        let level = self.latch.push(computed);
        self.panned.push(self.pan(level))
    }

    /// Steady-state fast path when all write-latency pipelines have drained
    /// and no CSM key trigger is active. Bit-for-bit identical to [`Self::clock`].
    #[inline]
    pub(crate) fn clock_settled(&mut self, lfo: LfoOutput, eg_counter: Option<u16>) -> Panned {
        let ssg_mask = self.ssg_mask;
        if eg_counter.is_some() {
            let mut watch = ssg_mask;
            for index in 0..OPERATORS {
                let bit = 1u8 << index;
                if ssg_mask & bit == 0 {
                    let cache = self.op_cache[index];
                    if self.operators[index].envelope.clock_settled_no_ssg_cached(
                        cache.rates,
                        cache.sustain_cmp,
                        eg_counter,
                    ) {
                        watch |= bit;
                    }
                } else {
                    self.operators[index]
                        .clock_envelope_settled_ssg(self.envelope_key_codes[index], eg_counter);
                }
            }
            self.env_watch_mask = watch;
        } else if self.env_watch_mask != 0 {
            let mut watch = self.env_watch_mask;
            for index in 0..OPERATORS {
                let bit = 1u8 << index;
                if watch & bit == 0 {
                    continue;
                }
                if ssg_mask & bit == 0 {
                    let cache = self.op_cache[index];
                    if !self.operators[index].envelope.clock_settled_no_ssg_cached(
                        cache.rates,
                        cache.sustain_cmp,
                        None,
                    ) {
                        watch &= !bit;
                    }
                } else {
                    self.operators[index]
                        .clock_envelope_settled_ssg(self.envelope_key_codes[index], None);
                }
            }
            self.env_watch_mask = watch;
        }

        let am = if self.ams == 0 {
            0
        } else {
            am_attenuation(lfo, self.ams)
        };
        let [p0, p1, _, _] = self.previous;
        let fb = self.feedback_input(self.feedback);
        let c0 = self.operators[0].output_cached(fb, am, &self.op_cache[0], ssg_mask & 1 != 0);

        #[inline]
        fn clip_add(sum: i32, out: i32) -> i32 {
            (sum + (out >> CARRIER_SHIFT)).clamp(LEVEL_MIN, LEVEL_MAX)
        }

        let s1_ssg = ssg_mask & 2 != 0;
        let s2_ssg = ssg_mask & 4 != 0;
        let s3_ssg = ssg_mask & 8 != 0;
        let (c1, c2, c3, computed) = match self.algorithm {
            0 => {
                let c2 = self.operators[2].output_cached(p1, am, &self.op_cache[2], s2_ssg);
                let c1 = self.operators[1].output_cached(c0, am, &self.op_cache[1], s1_ssg);
                let c3 = self.operators[3].output_cached(c2, am, &self.op_cache[3], s3_ssg);
                (c1, c2, c3, clip_add(0, c3))
            }
            1 => {
                let c2 = self.operators[2].output_cached(p0 + p1, am, &self.op_cache[2], s2_ssg);
                let c1 = self.operators[1].output_cached(0, am, &self.op_cache[1], s1_ssg);
                let c3 = self.operators[3].output_cached(c2, am, &self.op_cache[3], s3_ssg);
                (c1, c2, c3, clip_add(0, c3))
            }
            2 => {
                let c2 = self.operators[2].output_cached(p1, am, &self.op_cache[2], s2_ssg);
                let c1 = self.operators[1].output_cached(0, am, &self.op_cache[1], s1_ssg);
                let c3 = self.operators[3].output_cached(c0 + c2, am, &self.op_cache[3], s3_ssg);
                (c1, c2, c3, clip_add(0, c3))
            }
            3 => {
                let c2 = self.operators[2].output_cached(0, am, &self.op_cache[2], s2_ssg);
                let c1 = self.operators[1].output_cached(c0, am, &self.op_cache[1], s1_ssg);
                let c3 = self.operators[3].output_cached(p1 + c2, am, &self.op_cache[3], s3_ssg);
                (c1, c2, c3, clip_add(0, c3))
            }
            4 => {
                let c2 = self.operators[2].output_cached(0, am, &self.op_cache[2], s2_ssg);
                let c1 = self.operators[1].output_cached(c0, am, &self.op_cache[1], s1_ssg);
                let c3 = self.operators[3].output_cached(c2, am, &self.op_cache[3], s3_ssg);
                (c1, c2, c3, clip_add(clip_add(0, c1), c3))
            }
            5 => {
                let c2 = self.operators[2].output_cached(p0, am, &self.op_cache[2], s2_ssg);
                let c1 = self.operators[1].output_cached(c0, am, &self.op_cache[1], s1_ssg);
                let c3 = self.operators[3].output_cached(c0, am, &self.op_cache[3], s3_ssg);
                let sum = clip_add(clip_add(clip_add(0, c2), c1), c3);
                (c1, c2, c3, sum)
            }
            6 => {
                let c2 = self.operators[2].output_cached(0, am, &self.op_cache[2], s2_ssg);
                let c1 = self.operators[1].output_cached(c0, am, &self.op_cache[1], s1_ssg);
                let c3 = self.operators[3].output_cached(0, am, &self.op_cache[3], s3_ssg);
                let sum = clip_add(clip_add(clip_add(0, c2), c1), c3);
                (c1, c2, c3, sum)
            }
            _ => {
                let c2 = self.operators[2].output_cached(0, am, &self.op_cache[2], s2_ssg);
                let c1 = self.operators[1].output_cached(0, am, &self.op_cache[1], s1_ssg);
                let c3 = self.operators[3].output_cached(0, am, &self.op_cache[3], s3_ssg);
                let sum = clip_add(clip_add(clip_add(clip_add(0, c0), c2), c1), c3);
                (c1, c2, c3, sum)
            }
        };

        self.feedback_history = [c0, self.feedback_history[0]];
        self.previous = [c0, c1, c2, c3];

        let pm_key = if self.pms == 0 { 0 } else { lfo.pm_step };
        if self.cached_pm_step != pm_key {
            self.cached_pm_step = pm_key;
            for i in 0..OPERATORS {
                let pitch = self.previous_pitches[i];
                let vib = if self.pms == 0 {
                    0
                } else {
                    vibrato(pitch.fnum, self.pms, pm_key)
                };
                let scale = &self.operators[i].registers.scale;
                self.cached_inc[i] =
                    crate::phase::increment(pitch, vib, scale.detune, scale.multiple);
            }
        }
        for i in 0..OPERATORS {
            self.operators[i].advance_by(self.cached_inc[i]);
        }

        let level = self.latch.push(computed);
        self.panned.push(self.pan(level))
    }

    /// Before a second write arrives mid-sample at `target_slot`, lock in any
    /// earlier write from this sample for not-yet-executed operators that
    /// already qualified under the previous `boundary_slot`.
    pub(crate) fn commit_qualified_before_overwrite(&mut self, target_slot: u8) {
        let old_skew = usize::from(self.boundary_slot);
        let ch = self.index;
        for (op_idx, op) in self.operators.iter_mut().enumerate() {
            let op_slot = slot(ch, op_idx);
            if op_slot >= usize::from(target_slot) {
                op.take_up(|input| op_slot >= input.first_slot_index() + old_skew);
            }
        }
        let target = usize::from(target_slot);
        if target >= Input::Scale.first_slot_index() + old_skew {
            self.previous_algorithm = self.algorithm;
        }
        if target >= Input::Pitch.first_slot_index() + old_skew {
            self.previous_ams = self.ams;
            self.previous_pms = self.pms;
        }
        if target >= Input::Control.first_slot_index() + old_skew {
            self.previous_feedback = self.feedback;
        }
    }

    /// Sample the routing register when the signal reaches a pipeline
    /// stage. A slot past the end of this sample already sees the write.
    pub(crate) fn algorithm_at(&self, slot: usize) -> usize {
        let cutoff = Input::Scale.first_slot_index() + usize::from(self.boundary_slot);
        usize::from(if slot >= cutoff {
            self.algorithm
        } else {
            self.previous_algorithm
        })
    }

    fn modulators(&self) -> [u8; OPERATORS] {
        core::array::from_fn(|target| {
            MODULATORS[self.algorithm_at(slot(self.index, target))][target]
        })
    }

    fn carriers(&self) -> u8 {
        (0..OPERATORS).fold(0, |carriers, op| {
            let at_mixer = slot(self.index, op) + PIPELINE_SLOTS;
            carriers | (CARRIERS[self.algorithm_at(at_mixer)] & (1 << op))
        })
    }

    /// A level with this channel's pan bits as they stand.
    pub(crate) fn pan(&self, level: i32) -> Panned {
        Panned {
            level,
            left: self.left,
            right: self.right,
        }
    }

    /// Read-only snapshot of this channel's registers and four operators.
    pub(crate) fn state(&self) -> crate::inspect::ChannelState {
        let pitch = self.pitch.pitch();
        crate::inspect::ChannelState {
            fnum: pitch.fnum,
            block: pitch.block,
            algorithm: self.algorithm,
            feedback: self.feedback,
            left: self.left,
            right: self.right,
            ams: self.ams,
            pms: self.pms,
            operators: core::array::from_fn(|i| self.operators[i].state(self.keys[i].register())),
        }
    }

    /// S1's feedback modulation input at a feedback depth.
    pub(crate) fn feedback_input(&self, feedback: u8) -> i32 {
        match feedback {
            0 => 0,
            feedback => (self.feedback_history[0] + self.feedback_history[1]) >> (9 - feedback),
        }
    }
}

#[cfg(test)]
mod tests;
