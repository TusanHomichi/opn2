//! Lazy-triggered 24-slot intra-sample TDM execution engine.
//!
//! Normally the chip evaluates whole 144-clock native samples in one pass
//! (and settled channels take the fast path). When a host drives the chip at
//! sub-sample resolution via [`crate::Opn2::advance_master_clocks`] and writes
//! registers mid-sample (at `master_clock_remainder >= 6`), or polls `$21`
//! serial output readback mid-sample, this module steps the 24 individual
//! 6-clock operator TDM slots (`0..24`: all six channels' S1, then S3, S2, S4)
//! up to the exact landing slot before applying each write.
//!
//! Stepping all 24 slots with no mid-sample writes is bit-for-bit identical to
//! [`crate::Opn2::clock_native_sample`].

use crate::channel::{
    CARRIERS, COMPUTE_ORDER, MODULATORS, OPERATORS, PIPELINE_SLOTS, mix, same_sample, slot,
};
use crate::envelope::Phase;
use crate::key::KeyState;
use crate::lfo::{LfoOutput, am_attenuation, vibrato};
use crate::phase::Pitch;
use crate::timing::Input;
use crate::{
    CHANNEL_3, CHANNEL_6, CHANNELS, Core, DAC_LEVEL_SHIFT, DAC_MIDPOINT, SLOTS_PER_SAMPLE,
};

/// In-progress state of a partially executed 24-slot native sample.
///
/// Kept cold (`cursor == 0`) during normal sample-boundary execution so the
/// settled fast path incurs zero overhead.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct PartialSample {
    /// Next TDM slot to execute (`0` = no partial sample active; `1..24` =
    /// slots `0..cursor` have already executed for the current sample).
    pub(crate) cursor: u8,
    /// Sample-start globals latched when slot 0 executed.
    pub(crate) csm_key: bool,
    pub(crate) lfo: LfoOutput,
    pub(crate) eg_counter_present: bool,
    pub(crate) eg_counter: u16,
    /// Per-channel operator outputs computed so far in this sample (S1..S4).
    pub(crate) current: [[i32; OPERATORS]; CHANNELS],
    /// Per-channel pitch heard by each operator when its slot ran.
    pub(crate) heard: [[Pitch; OPERATORS]; CHANNELS],
    /// Per-channel carrier bitmask sampled at each operator's accumulator slot.
    pub(crate) carriers: [u8; CHANNELS],
    /// Signed 14-bit operator sample emitted by the most recently executed
    /// slot, exposed when `$21` bit 6 serial test readback is active.
    pub(crate) last_slot_output: i16,
}

impl Core {
    /// Whether a partial 24-slot sample is currently in progress.
    #[inline]
    pub(crate) fn has_partial_sample(&self) -> bool {
        self.partial.cursor > 0
    }

    /// Advances the intra-sample 24-slot TDM engine from `partial.cursor` up to
    /// `target_slot` (`1..=23`), executing every intervening operator slot with
    /// the registers active at that moment.
    #[cold]
    #[inline(never)]
    pub(crate) fn advance_slots_to(&mut self, target_slot: u8) {
        let target = target_slot.min(SLOTS_PER_SAMPLE - 1);
        if self.partial.cursor >= target {
            return;
        }
        if self.partial.cursor == 0 {
            self.begin_partial_sample();
        }
        while self.partial.cursor < target {
            let s = self.partial.cursor;
            self.execute_slot(s);
            self.partial.cursor = s + 1;
        }
    }

    /// Executes any remaining slots (`partial.cursor..24`) and finalizes the
    /// native sample, returning per-channel `[left, right]` 9-bit DAC outputs.
    #[cold]
    #[inline(never)]
    pub(crate) fn finish_partial_sample_channels(&mut self) -> [[i32; 2]; CHANNELS] {
        if self.partial.cursor == 0 {
            self.begin_partial_sample();
        }
        while self.partial.cursor < SLOTS_PER_SAMPLE {
            let s = self.partial.cursor;
            self.execute_slot(s);
            self.partial.cursor = s + 1;
        }

        let mut output = [[0; 2]; CHANNELS];
        let dac_all = self.dac_enabled && (self.test_2c & 0x20 != 0);
        let dac_level = (i32::from(self.dac_sample) - i32::from(DAC_MIDPOINT)) << DAC_LEVEL_SHIFT;

        for (ch_idx, out_slot) in output.iter_mut().enumerate() {
            let pitches = self.channel_pitches(ch_idx);
            let ch = &mut self.channels[ch_idx];
            // Sample carrier bits for S2 (op 1) and S4 (op 3) at their
            // accumulator slots (`slot + 12`, which fall in 24..36).
            let mut carriers = self.partial.carriers[ch_idx];
            for acc_op in [1usize, 3usize] {
                let acc_slot = slot(ch_idx, acc_op) + PIPELINE_SLOTS;
                let alg = ch.algorithm_at(acc_slot);
                carriers |= CARRIERS[alg] & (1 << acc_op);
            }

            let cur = self.partial.current[ch_idx];
            ch.feedback_history = [cur[0], ch.feedback_history[0]];
            ch.previous = cur;

            for op in &mut ch.operators {
                op.end_sample();
            }
            let extra_key = self.partial.csm_key && ch_idx == CHANNEL_3;
            ch.previous_pitches = pitches.map(|r| r.pitch());
            ch.envelope_key_codes = self.partial.heard[ch_idx].map(Pitch::key_code);
            ch.previous_feedback = ch.feedback;
            ch.previous_algorithm = ch.algorithm;
            ch.previous_ams = ch.ams;
            ch.previous_pms = ch.pms;
            ch.previous_extra_key = extra_key;
            ch.pitch.end_boundary();
            ch.boundary_slot = 0;

            if extra_key
                || ch
                    .operators
                    .iter()
                    .any(|op| op.key == KeyState::PendingRelease)
            {
                ch.settle_remaining = ch.settle_remaining.max(2);
            } else {
                ch.settle_remaining = ch.settle_remaining.saturating_sub(1);
                if ch.settle_remaining == 0 {
                    ch.refresh_settled_cache();
                }
            }
            ch.cached_pm_step = u8::MAX;

            let computed = mix(cur, carriers);
            let level = ch.latch.push(computed);
            let mut panned = ch.panned.push(ch.pan(level));
            if dac_all || (ch_idx == CHANNEL_6 && self.dac_enabled) {
                panned.level = dac_level;
            }
            if self.channel_mute_mask & (1u8 << ch_idx) == 0 {
                *out_slot = [
                    self.variant.dac_output(panned.level, panned.left),
                    self.variant.dac_output(panned.level, panned.right),
                ];
            }
        }

        self.special.end_boundary();
        self.partial.cursor = 0;
        output
    }

    /// Finalizes the active partial sample and returns its summed stereo output.
    #[cold]
    #[inline(never)]
    pub(crate) fn finish_partial_sample(&mut self) -> [i32; 2] {
        let channels = self.finish_partial_sample_channels();
        let mut sum = [0; 2];
        for [left, right] in channels {
            sum[0] += left;
            sum[1] += right;
        }
        sum
    }

    fn begin_partial_sample(&mut self) {
        let (csm_key, lfo, eg_counter) = self.step_globals();
        self.partial.csm_key = csm_key;
        self.partial.lfo = lfo;
        self.partial.eg_counter_present = eg_counter.is_some();
        self.partial.eg_counter = eg_counter.unwrap_or(0);
        self.partial.current = [[0; OPERATORS]; CHANNELS];
        self.partial.heard = [[Pitch::default(); OPERATORS]; CHANNELS];
        self.partial.carriers = [0; CHANNELS];
    }

    fn execute_slot(&mut self, s: u8) {
        let s_usize = usize::from(s);
        let group = s_usize / CHANNELS;
        let ch_idx = s_usize % CHANNELS;
        let op_idx = COMPUTE_ORDER[group];

        // If s >= 12, the operator from slot (s - 12) reaches the accumulator now.
        if s_usize >= PIPELINE_SLOTS {
            let src_slot = s_usize - PIPELINE_SLOTS;
            let acc_ch = src_slot % CHANNELS;
            let acc_op = COMPUTE_ORDER[src_slot / CHANNELS];
            let alg = self.channels[acc_ch].algorithm_at(s_usize);
            self.partial.carriers[acc_ch] |= CARRIERS[alg] & (1 << acc_op);
        }

        let pitch_regs = self.channel_pitches(ch_idx)[op_idx];
        let ch_csm_key = self.partial.csm_key && ch_idx == CHANNEL_3;
        let lfo = self.partial.lfo;
        let eg_counter = self
            .partial
            .eg_counter_present
            .then_some(self.partial.eg_counter);
        let test_21 = self.test_21;

        let ch = &mut self.channels[ch_idx];
        let skew = usize::from(ch.boundary_slot);
        let at_once = |input: Input| s_usize >= input.first_slot_index() + skew;

        ch.operators[op_idx].take_up(at_once);

        let heard_pitch = if at_once(pitch_regs.input()) {
            pitch_regs.pitch()
        } else {
            ch.previous_pitches[op_idx]
        };
        self.partial.heard[ch_idx][op_idx] = heard_pitch;

        let keys = ch.keys[op_idx].clock();
        let extra_key = if at_once(Input::Control) {
            ch_csm_key
        } else {
            ch.previous_extra_key
        };
        ch.operators[op_idx].clock_envelope(
            keys,
            extra_key,
            ch.envelope_key_codes[op_idx],
            eg_counter,
        );

        let ams = if at_once(Input::Pitch) {
            ch.ams
        } else {
            ch.previous_ams
        };
        let am = am_attenuation(lfo, ams);

        let modulation = if op_idx == 0 {
            let feedback = if at_once(Input::Control) {
                ch.feedback
            } else {
                ch.previous_feedback
            };
            ch.feedback_input(feedback)
        } else {
            let alg = ch.algorithm_at(s_usize);
            let mods = MODULATORS[alg][op_idx];
            let mut sum = 0;
            for src in 0..OPERATORS {
                if mods & (1 << src) != 0 {
                    sum += if same_sample(src, op_idx) {
                        self.partial.current[ch_idx][src]
                    } else {
                        ch.previous[src]
                    };
                }
            }
            sum
        };

        let out = ch.operators[op_idx].output(modulation, am);
        self.partial.current[ch_idx][op_idx] = out;
        self.partial.last_slot_output = out as i16;

        let pms = if at_once(Input::Pitch) {
            ch.pms
        } else {
            ch.previous_pms
        };
        ch.operators[op_idx].advance(heard_pitch, vibrato(heard_pitch.fnum, pms, lfo.pm_step));

        if test_21 != 0 {
            if test_21 & 0x08 != 0 {
                ch.operators[op_idx].phase = 0;
            }
            if test_21 & 0x20 != 0 {
                let env = &mut ch.operators[op_idx].envelope;
                if matches!(env.phase, Phase::Sustain | Phase::Release) {
                    env.phase = Phase::Attack;
                    env.attenuation = 0;
                }
            }
        }
    }
}
