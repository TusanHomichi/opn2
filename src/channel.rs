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
//!   AMS and the F-number late on some channels. Envelope rate registers
//!   (AR, KS, D1R, D2R and
//!   RR) reach every slot a sample after TL's slot rule says, from the
//!   values written a sample before, while a `$28` written right after
//!   `$50` on its boundary carries KS and AR to that `$28`'s key-ons on
//!   every slot. No measurement covers the CSM key: this model
//!   takes it with the key edges, so a CSM key-on never meets registers S1
//!   has not taken up yet.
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
use crate::key::KeyLine;
use crate::lfo::{LfoOutput, am_attenuation, vibrato};
use crate::operator::Operator;
use crate::phase::Pitch;
use crate::registers::PitchRegisters;
use crate::timing::{CHANNEL_TIMING, Delay, Input, MAX_FM_LATCH, MAX_OUTPUT_DELAY};

/// The four operators, indexed S1..S4.
pub(crate) const OPERATORS: usize = 4;

/// The order the chip computes a channel's operators in: S1, S3, S2, S4.
const COMPUTE_ORDER: [usize; OPERATORS] = [0, 2, 1, 3];

/// Each operator's group of six slots, S1..S4: its place in
/// [`COMPUTE_ORDER`].
const GROUP: [usize; OPERATORS] = [0, 2, 1, 3];

/// How many slots after its source an operator must come to hear that
/// source's output from the same sample.
const PIPELINE_SLOTS: usize = 12;

const S1: u8 = 1;
const S2: u8 = 2;
const S3: u8 = 4;
const S4: u8 = 8;

/// For each algorithm, each operator's modulators as a bit set (bit n is
/// operator n), from the manual's Figure 2-3.
const MODULATORS: [[u8; OPERATORS]; 8] = [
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
const CARRIERS: [u8; 8] = [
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
fn mix(outputs: [i32; OPERATORS], carriers: u8) -> i32 {
    COMPUTE_ORDER
        .into_iter()
        .filter(|&index| carriers & (1 << index) != 0)
        .fold(0, |sum, index| {
            (sum + (outputs[index] >> CARRIER_SHIFT)).clamp(LEVEL_MIN, LEVEL_MAX)
        })
}

/// The slot (0..24) the chip computes `operator` of `channel` in.
fn slot(channel: usize, operator: usize) -> usize {
    GROUP[operator] * CHANNELS + channel
}

/// Samples from a `$28` write to `operator`'s envelope on `channel`: the
/// channel's key path, and a sample more for the slots that take control
/// inputs late.
fn key_delay(channel: usize, operator: usize) -> usize {
    CHANNEL_TIMING[channel].key_delay + Input::Control.delay(slot(channel, operator))
}

/// Whether a target operator hears its source's output from this sample
/// rather than the previous one.
fn same_sample(source: usize, target: usize) -> bool {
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
#[derive(Clone, Copy, Debug)]
pub(crate) struct Channel {
    /// Which channel this is, 0..6, which fixes its operators' slots.
    index: usize,
    pub(crate) operators: [Operator; OPERATORS],
    /// The pitch from `$A0`/`$A4`.
    pub(crate) pitch: PitchRegisters,
    algorithm: u8,
    /// `$B0`'s algorithm a sample ago, used for modulators and carrier bits
    /// whose slots are still before [`Input::Scale`]'s first slot.
    previous_algorithm: u8,
    /// FB as `$B0` last set it.
    feedback: u8,
    pub(crate) left: bool,
    pub(crate) right: bool,
    ams: u8,
    /// `$B4`'s AMS a sample ago, for slots before [`Input::Pitch`] (slot 8).
    previous_ams: u8,
    pms: u8,
    /// Each operator's `$28` key bit and the edges on their way to it.
    keys: [KeyLine; OPERATORS],
    /// Each operator's pitch a sample ago, for the slots that take it late.
    previous_pitches: [Pitch; OPERATORS],
    /// `$B0`'s FB a sample ago.
    previous_feedback: u8,
    /// The CSM key a sample ago.
    previous_extra_key: bool,
    /// S1's last two outputs, newest first.
    feedback_history: [i32; 2],
    /// Every operator's output from the previous sample.
    previous: [i32; OPERATORS],
    /// The FM output latch: 9-bit levels on their way to the pan stage.
    latch: Delay<i32, MAX_FM_LATCH>,
    /// The panned level on its way to the DAC, holding a silent level with
    /// the power-on pan bits from power-on.
    panned: Delay<Panned, MAX_OUTPUT_DELAY>,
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
            keys: std::array::from_fn(|operator| KeyLine::new(key_delay(index, operator))),
            previous_pitches: [Pitch::default(); OPERATORS],
            previous_feedback: 0,
            previous_extra_key: false,
            feedback_history: [0; 2],
            previous: [0; OPERATORS],
            latch: Delay::new(timing.fm_latch),
            panned: Delay::new(timing.output_delay),
        };
        channel.write_output(RESET_OUTPUT);
        channel.panned = Delay::filled(timing.output_delay, channel.pan(0));
        channel
    }

    /// `$B0`: feedback (bits 5-3) and algorithm (bits 2-0).
    pub(crate) fn write_algorithm(&mut self, value: u8) {
        self.feedback = (value >> 3) & 7;
        self.algorithm = value & 7;
    }

    /// `$28`'s slot bits for this channel: bits 4-7 key S1-S4. An operator
    /// whose key edge would arrive before a `$50` KS/AR written right before
    /// this `$28` gets that KS/AR with its key-on (see [`crate::timing`]).
    pub(crate) fn write_keys(&mut self, value: u8) {
        for (index, line) in self.keys.iter_mut().enumerate() {
            let outruns =
                key_delay(self.index, index) < Input::Rates.delay(slot(self.index, index));
            let attack = self.operators[index]
                .attack_written_on_boundary()
                .filter(|_| outruns);
            line.write(value & (0x10 << index) != 0, attack);
        }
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
    }

    /// Runs one native sample with each operator's pitch registers, and
    /// returns the channel's signed 9-bit level with its pan bits as they
    /// reach the DAC: the level computed one sample ago (two on channel 4),
    /// panned, and held a sample more on channels 2 and 6. `extra_key` keys
    /// every operator on for this sample in addition to `$28`; CSM mode uses
    /// it.
    pub(crate) fn clock(
        &mut self,
        pitches: [PitchRegisters; OPERATORS],
        lfo: LfoOutput,
        eg_counter: Option<u16>,
        extra_key: bool,
    ) -> Panned {
        // Each operator computes with the inputs that reach it this sample,
        // and with the rest as they stood a sample ago.
        let channel = self.index;
        let at_once = |operator, input: Input| input.reaches_at_once(slot(channel, operator));
        for (index, operator) in self.operators.iter_mut().enumerate() {
            operator.take_up(|input| at_once(index, input));
        }
        let heard: [Pitch; OPERATORS] = std::array::from_fn(|index| {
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
            operator.clock_envelope(keys, extra_key, heard[index].key_code(), eg_counter);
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
            operator.advance(pitch, vibrato(pitch.fnum, self.pms, lfo.pm_step));
        }

        for operator in &mut self.operators {
            operator.end_sample();
        }
        self.previous_pitches = pitches.map(|registers| registers.pitch());
        self.previous_feedback = self.feedback;
        self.previous_algorithm = self.algorithm;
        self.previous_ams = self.ams;
        self.previous_extra_key = extra_key;
        self.pitch.end_boundary();
        let computed = mix(current, carriers);
        let level = self.latch.push(computed);
        self.panned.push(self.pan(level))
    }

    /// Sample the routing register when the signal reaches a pipeline
    /// stage. A slot past the end of this sample already sees the write.
    fn algorithm_at(&self, slot: usize) -> usize {
        usize::from(if Input::Scale.reaches_at_once(slot) {
            self.algorithm
        } else {
            self.previous_algorithm
        })
    }

    fn modulators(&self) -> [u8; OPERATORS] {
        std::array::from_fn(|target| {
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
    fn pan(&self, level: i32) -> Panned {
        Panned {
            level,
            left: self.left,
            right: self.right,
        }
    }

    /// S1's feedback modulation input at a feedback depth.
    fn feedback_input(&self, feedback: u8) -> i32 {
        match feedback {
            0 => 0,
            feedback => (self.feedback_history[0] + self.feedback_history[1]) >> (9 - feedback),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compute_order_follows_the_slots() {
        let mut slots: Vec<usize> = COMPUTE_ORDER.iter().map(|&index| slot(0, index)).collect();
        let sorted = {
            let mut sorted = slots.clone();
            sorted.sort_unstable();
            sorted
        };
        assert_eq!(slots, sorted);
        slots.dedup();
        assert_eq!(slots.len(), OPERATORS);
    }

    #[test]
    fn same_sample_sources_are_computed_before_their_targets() {
        let position = |operator| COMPUTE_ORDER.iter().position(|&o| o == operator);
        for (algorithm, modulators) in MODULATORS.iter().enumerate() {
            for (target, sources) in modulators.iter().enumerate() {
                for source in 0..OPERATORS {
                    if sources & (1 << source) != 0 && same_sample(source, target) {
                        assert!(
                            position(source) < position(target),
                            "algorithm {algorithm}: S{} → S{}",
                            source + 1,
                            target + 1
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn only_links_back_in_compute_order_are_delayed() {
        let links = [
            (0, 1, true),
            (0, 3, true),
            (2, 3, true),
            (0, 2, false),
            (1, 2, false),
            (1, 3, false),
        ];
        for (source, target, expected) in links {
            assert_eq!(
                same_sample(source, target),
                expected,
                "S{} → S{}",
                source + 1,
                target + 1
            );
        }
    }

    #[test]
    fn carriers_are_the_operators_that_modulate_nothing() {
        for algorithm in 0..8 {
            let sources = MODULATORS[algorithm].iter().fold(0, |all, &set| all | set);
            assert_eq!(CARRIERS[algorithm], !sources & 0xF, "algorithm {algorithm}");
            assert_ne!(CARRIERS[algorithm] & S4, 0, "S4 always sounds");
        }
        let counts: Vec<u32> = CARRIERS.iter().map(|set| set.count_ones()).collect();
        assert_eq!(counts, [1, 1, 1, 1, 2, 3, 3, 4]);
    }

    #[test]
    fn feedback_depth_doubles_per_step() {
        let channel = Channel {
            feedback_history: [8000, 8000],
            ..Channel::default()
        };
        let inputs: Vec<i32> = (1..8)
            .map(|feedback| channel.feedback_input(feedback))
            .collect();
        assert_eq!(inputs, [62, 125, 250, 500, 1000, 2000, 4000]);
        assert_eq!(channel.feedback_input(0), 0);
    }

    #[test]
    fn carriers_clip_after_each_addition_in_compute_order() {
        // S1 and S3 overflow together and clip at 255 before S2 pulls the
        // sum back: 255 - 250. Clipping only the total would give 250, and
        // adding in slot-number order (S1, S2, S3) would never clip.
        let outputs = [8000, -8000, 8000, 0];
        let all = S1 | S2 | S3 | S4;
        assert_eq!(mix(outputs, all), 5);
        let total: i32 = outputs.iter().map(|output| output >> 5).sum();
        assert_eq!(total.clamp(LEVEL_MIN, LEVEL_MAX), 250);
        // The negative rail clips the same way.
        assert_eq!(mix([-8000, 8000, -8000, 0], all), -6);
        // Only carriers count, and one carrier never clips.
        assert_eq!(mix(outputs, S2 | S4), -250);
        assert_eq!(mix([8168, 8168, 8168, 8168], all), LEVEL_MAX);
        assert_eq!(mix([-8168, -8168, -8168, -8168], all), LEVEL_MIN);
    }

    #[test]
    fn each_carrier_is_cut_to_nine_bits_before_the_sum() {
        // Four carriers just under one 9-bit step each sum to nothing, and
        // four just under zero to four steps down: cutting the 14-bit sum
        // would give 3 and -1.
        let all = S1 | S2 | S3 | S4;
        assert_eq!(mix([31; OPERATORS], all), 0);
        assert_eq!(mix([-1; OPERATORS], all), -4);
        // Unclipped, every algorithm's sum is its soloed carriers' sum.
        let outputs = [1000, -2017, 3001, -95];
        for (algorithm, &carriers) in CARRIERS.iter().enumerate() {
            let soloed: i32 = (0..OPERATORS)
                .filter(|&index| carriers & (1 << index) != 0)
                .map(|index| mix(outputs, 1 << index))
                .sum();
            assert_eq!(mix(outputs, carriers), soloed, "algorithm {algorithm}");
        }
    }

    /// Clocks a channel keyed on S4 alone and returns its latched output and
    /// the level each sample computed.
    fn latched_and_computed(mut channel: Channel) -> (Vec<i32>, Vec<i32>) {
        channel.write_algorithm(7);
        channel.operators[3].write(0x5, 0x1F);
        channel.operators[3].write(0x3, 0x01);
        channel.write_keys(0x80);
        let pitch = PitchRegisters::holding(Pitch {
            fnum: 0x400,
            block: 5,
        });
        (0..40)
            .map(|_| {
                let output = channel.clock([pitch; OPERATORS], LfoOutput::default(), None, false);
                (output.level, mix(channel.previous, CARRIERS[7]))
            })
            .unzip()
    }

    #[test]
    fn the_output_latch_delays_the_fm_level_by_one() {
        let (latched, computed) = latched_and_computed(Channel::default());
        assert_eq!(latched[0], 0);
        assert_eq!(latched[1..], computed[..39]);
        assert!(latched.iter().any(|&level| level > 30));
    }

    #[test]
    fn channel_4_latches_its_fm_level_for_two_samples() {
        let (latched, computed) = latched_and_computed(Channel::new(3));
        assert_eq!(latched[..2], [0, 0]);
        assert_eq!(latched[2..], computed[..38]);
        assert!(latched.iter().any(|&level| level > 30));
    }

    #[test]
    fn s1_takes_every_input_a_sample_late_and_s4_none() {
        let inputs = [
            Input::Control,
            Input::Rates,
            Input::Scale,
            Input::Pitch,
            Input::PairedPitch,
        ];
        for channel in 0..CHANNELS {
            for input in inputs {
                assert!(!input.reaches_at_once(slot(channel, 0)), "{input:?}");
                assert!(input.reaches_at_once(slot(channel, 3)), "{input:?}");
            }
        }
    }

    #[test]
    fn ar_reaches_slots_14_and_on_a_sample_after_its_write_and_the_others_two() {
        // AR 31 written before sample 0, then a key-on edge delivered
        // straight to each operator's envelope on sample `at`: the key-on
        // is instant once the operator has taken AR up.
        for index in 0..CHANNELS {
            for operator in 0..OPERATORS {
                let instant_from = if slot(index, operator) >= 14 { 1 } else { 2 };
                for at in 0..4 {
                    let mut channel = Channel::new(index);
                    channel.operators[operator].write(0x5, 0x1F);
                    for _ in 0..at {
                        channel.clock(
                            [PitchRegisters::default(); OPERATORS],
                            LfoOutput::default(),
                            None,
                            false,
                        );
                    }
                    let mut operator_now = channel.operators[operator];
                    operator_now.take_up(|input| input.reaches_at_once(slot(index, operator)));
                    operator_now.clock_envelope(
                        crate::key::KeyInput::edges(crate::key::Edges::One(true), true),
                        false,
                        0,
                        None,
                    );
                    assert_eq!(
                        operator_now.envelope.attenuation == 0,
                        at >= instant_from,
                        "channel {} S{}, key-on on sample {at}",
                        index + 1,
                        operator + 1
                    );
                }
            }
        }
    }

    #[test]
    fn the_key_path_outruns_ar_on_s3_of_channels_3_to_6_alone() {
        for index in 0..CHANNELS {
            for operator in 0..OPERATORS {
                let slot = slot(index, operator);
                let outruns = key_delay(index, operator) < Input::Rates.delay(slot);
                assert_eq!(outruns, (8..12).contains(&slot), "slot {slot}");
            }
        }
    }

    #[test]
    fn a_key_on_written_right_after_ar_carries_it_where_it_outruns_ar() {
        // AR 31 written before `$28` on one boundary reaches every key-on
        // instantly: S3 of channels 3-6 through the key line, the rest by
        // taking AR up first. Written after the `$28`, it misses S3 there.
        for index in 0..CHANNELS {
            for operator in 0..OPERATORS {
                for ar_first in [true, false] {
                    let mut channel = Channel::new(index);
                    if ar_first {
                        channel.operators[operator].write(0x5, 0x1F);
                        channel.write_keys(0x10 << operator);
                    } else {
                        channel.write_keys(0x10 << operator);
                        channel.operators[operator].write(0x5, 0x1F);
                    }
                    let mut attack = Vec::new();
                    for _ in 0..4 {
                        channel.clock(
                            [PitchRegisters::default(); OPERATORS],
                            LfoOutput::default(),
                            None,
                            false,
                        );
                        let envelope = channel.operators[operator].envelope;
                        attack.push((envelope.phase, envelope.attenuation));
                    }
                    let keyed = attack
                        .iter()
                        .position(|&(phase, _)| phase != crate::envelope::Phase::Release)
                        .expect("keyed on");
                    let stalls = !ar_first && (8..12).contains(&slot(index, operator));
                    assert_eq!(
                        attack[keyed].1 == 0,
                        !stalls,
                        "channel {} S{}, AR first: {ar_first}",
                        index + 1,
                        operator + 1
                    );
                }
            }
        }
    }

    #[test]
    fn ks_d2r_and_rr_reach_slots_14_and_on_a_sample_after_write_and_the_others_two() {
        use crate::envelope::Phase;
        let high = Pitch { fnum: 0, block: 7 }; // key_code 28
        for index in 0..CHANNELS {
            for operator in 0..OPERATORS {
                let expected = if slot(index, operator) >= 14 { 1 } else { 2 };
                // KS 0 -> 3 across all four phases (counter 1: rate <= 37 steps 0, rate >= 60 steps 8)
                for phase in [Phase::Attack, Phase::Decay, Phase::Sustain, Phase::Release] {
                    for at in 0..4usize {
                        let mut channel = Channel::new(index);
                        let op = &mut channel.operators[operator];
                        op.write(0x5, 16); // KS 0, AR 16
                        op.write(0x6, 16); // D1R 16
                        op.write(0x7, 16); // D2R 16
                        op.write(0x8, 0xF8); // SL 15, RR 8
                        op.take_up_all();
                        op.envelope.phase = phase;
                        op.envelope.attenuation = if phase == Phase::Attack { 0x200 } else { 0 };
                        channel.previous_pitches = [high; OPERATORS];
                        channel.operators[operator].write(0x5, (3 << 6) | 16);
                        for sample in 0..=at {
                            let eg = (sample == at).then_some(1u16);
                            channel.clock(
                                [PitchRegisters::holding(high); OPERATORS],
                                LfoOutput::default(),
                                eg,
                                false,
                            );
                        }
                        let start = if phase == Phase::Attack { 0x200 } else { 0 };
                        let stepped = channel.operators[operator].envelope.attenuation != start;
                        assert_eq!(
                            stepped,
                            at >= expected,
                            "KS {phase:?} ch{} S{} (slot {}) at {at}",
                            index + 1,
                            operator + 1,
                            slot(index, operator)
                        );
                    }
                }
                // D2R 0 -> 31 in Sustain, RR 0 -> 15 in Release
                for (phase, reg, val) in
                    [(Phase::Sustain, 0x7u8, 31u8), (Phase::Release, 0x8, 0xFF)]
                {
                    for at in 0..4usize {
                        let mut channel = Channel::new(index);
                        let op = &mut channel.operators[operator];
                        op.write(0x5, 31);
                        op.write(0x7, 0);
                        op.write(0x8, 0xF0);
                        op.take_up_all();
                        op.envelope.phase = phase;
                        op.envelope.attenuation = 0;
                        channel.operators[operator].write(reg, val);
                        for sample in 0..=at {
                            let eg = (sample == at).then_some(1u16);
                            channel.clock(
                                [PitchRegisters::default(); OPERATORS],
                                LfoOutput::default(),
                                eg,
                                false,
                            );
                        }
                        let stepped = channel.operators[operator].envelope.attenuation == 8;
                        assert_eq!(
                            stepped,
                            at >= expected,
                            "{phase:?} reg ${reg:X}0 ch{} S{} (slot {}) at {at}",
                            index + 1,
                            operator + 1,
                            slot(index, operator)
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn a_key_on_written_right_after_ks_carries_it_where_it_outruns_rates() {
        // AR 17 at key_code 30 (block 7, fnum 0x400): KS 0 gives rate 37 (slow),
        // KS 3 gives rate 63 (instant). Changing only KS right before `$28`
        // reaches every slot's key-on; after `$28` it misses slots 8-11.
        let high = Pitch {
            fnum: 0x400,
            block: 7,
        };
        for index in 0..CHANNELS {
            for operator in 0..OPERATORS {
                for ks_first in [true, false] {
                    let mut channel = Channel::new(index);
                    channel.operators[operator].write(0x5, 17); // KS 0, AR 17
                    channel.operators[operator].take_up_all();
                    // Settle heard pitch to `high`.
                    for _ in 0..2 {
                        channel.clock(
                            [PitchRegisters::holding(high); OPERATORS],
                            LfoOutput::default(),
                            None,
                            false,
                        );
                    }
                    if ks_first {
                        channel.operators[operator].write(0x5, (3 << 6) | 17);
                        channel.write_keys(0x10 << operator);
                    } else {
                        channel.write_keys(0x10 << operator);
                        channel.operators[operator].write(0x5, (3 << 6) | 17);
                    }
                    let mut attack = Vec::new();
                    for _ in 0..4 {
                        channel.clock(
                            [PitchRegisters::holding(high); OPERATORS],
                            LfoOutput::default(),
                            None,
                            false,
                        );
                        let envelope = channel.operators[operator].envelope;
                        attack.push((envelope.phase, envelope.attenuation));
                    }
                    let keyed = attack
                        .iter()
                        .position(|&(phase, _)| phase != crate::envelope::Phase::Release)
                        .expect("keyed on");
                    let missed = !ks_first && (8..12).contains(&slot(index, operator));
                    assert_eq!(
                        attack[keyed].1 == 0,
                        !missed,
                        "ch{} S{}, KS first: {ks_first}",
                        index + 1,
                        operator + 1
                    );
                }
            }
        }
    }

    #[test]
    fn an_algorithms_modulators_reach_s3_a_sample_late_and_its_carriers_at_once() {
        for index in 0..CHANNELS {
            let mut channel = Channel::new(index);
            channel.write_algorithm(5);
            channel.clock(
                [PitchRegisters::default(); OPERATORS],
                LfoOutput::default(),
                None,
                false,
            );
            channel.write_algorithm(1);
            let s2_late = index < 2;
            let s2 = if s2_late { S1 } else { 0 };
            assert_eq!(
                channel.modulators(),
                [0, s2, S1, S3],
                "channel {}",
                index + 1
            );
            assert_eq!(channel.carriers(), S4, "channel {}", index + 1);
            channel.clock(
                [PitchRegisters::default(); OPERATORS],
                LfoOutput::default(),
                None,
                false,
            );
            assert_eq!(channel.modulators(), MODULATORS[1], "a sample on");
            assert_eq!(channel.carriers(), CARRIERS[1], "a sample on");
        }
    }

    #[test]
    fn s1_carrier_bit_is_late_on_channels_1_and_2_alone() {
        for index in 0..CHANNELS {
            let s1_late = index < 2;
            for (from, to, expected_now) in [
                (0, 7, if s1_late { S2 | S3 | S4 } else { CARRIERS[7] }),
                (7, 0, if s1_late { S1 | S4 } else { CARRIERS[0] }),
            ] {
                let mut channel = Channel::new(index);
                channel.write_algorithm(from);
                channel.clock(
                    [PitchRegisters::default(); OPERATORS],
                    LfoOutput::default(),
                    None,
                    false,
                );
                channel.write_algorithm(to);
                assert_eq!(
                    channel.carriers(),
                    expected_now,
                    "channel {} {from}->{to}",
                    index + 1
                );
                channel.clock(
                    [PitchRegisters::default(); OPERATORS],
                    LfoOutput::default(),
                    None,
                    false,
                );
                assert_eq!(
                    channel.carriers(),
                    CARRIERS[usize::from(to)],
                    "channel {} {from}->{to} a sample on",
                    index + 1
                );
            }
        }
    }

    #[test]
    fn feedback_reaches_s1_a_sample_after_its_write() {
        let mut channel = Channel::default();
        channel.write_algorithm(7 << 3);
        assert_eq!(channel.previous_feedback, 0, "not yet");
        channel.clock(
            [PitchRegisters::default(); OPERATORS],
            LfoOutput::default(),
            None,
            false,
        );
        assert_eq!(channel.previous_feedback, 7);
        channel.write_algorithm(0);
        assert_eq!(channel.previous_feedback, 7, "still the old depth");
    }

    #[test]
    fn four_full_carriers_clip_instead_of_wrapping() {
        let mut channel = Channel::default();
        channel.write_algorithm(7);
        for operator in &mut channel.operators {
            operator.write(0x5, 0x1F);
            operator.write(0x3, 0x01);
        }
        channel.write_keys(0xF0);
        let pitch = PitchRegisters::holding(Pitch {
            fnum: 0x400,
            block: 3,
        });
        let peak = (0..2000)
            .map(|_| channel.clock([pitch; OPERATORS], LfoOutput::default(), None, false))
            .fold(0, |peak: i32, output| peak.max(output.level.abs()));
        assert_eq!(peak, 256);
    }
}
