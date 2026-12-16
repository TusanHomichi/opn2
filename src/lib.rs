//! A clean-room model of the Yamaha YM2612 and YM3438 (OPN2) FM synthesizer.
//!
//! The chip has six 4-operator FM channels. Channel 6 can play 8-bit PCM
//! through its DAC instead. This crate models it one native sample at a time:
//! 144 master clocks, about 53.27 kHz on an NTSC Mega Drive.
//!
//! # First sound
//!
//! This example uses channel 6's PCM input to play a steady level. The
//! [tone example](https://github.com/TusanHomichi/opn2/blob/main/examples/tone.rs)
//! programs two FM operators and writes a stereo WAV file.
//!
//! ```
//! use opn2::{ChipVariant, Opn2};
//!
//! let mut chip = Opn2::new(ChipVariant::Ym3438Cmos);
//! chip.write_register(1, 0xB6, 0xC0); // channel 6, both speakers
//! chip.write_register(0, 0x2A, 0xC0); // unsigned PCM, midpoint 0x80
//! chip.write_register(0, 0x2B, 0x80); // enable the DAC
//! let mut frames = [[0.0; 2]; 128];
//! chip.render_stereo_f32(48_000, &mut frames);
//! assert_eq!(frames[127], [0.0625, 0.0625]);
//! ```
//!
//! # Sources
//!
//! Every formula, table and bit width comes from public hardware
//! documentation or black-box measurement:
//!
//! - The YM2608 (OPNA) Application Manual, whose FM section the YM2612
//!   shares: register map, algorithms, feedback depths, detune and key-code
//!   tables, LFO rates and depths, timer periods, SSG-EG shapes.
//! - Nemesis's YM2612 hardware notes from tests on real chips and die
//!   analysis (SpritesMind forum, 2008-2009): the log-sin and exp ROM
//!   arithmetic, the phase generator's widths and order, the envelope
//!   counter and its 3-sample divider, SSG-EG internals, the register
//!   latches and the output clipping.
//! - Sauraen's YM2612 die-shot reading (same forum thread, 2017): the
//!   vibrato multiplier's inputs and width.
//! - Mega Drive hardware notes: the clock dividers, the DAC registers and the
//!   port layout.
//! - Black-box tests applied synthetic register writes to the Nuked OPN2
//!   reference emulator and compared its output samples. They measured
//!   write latencies on every channel (see [Timing](#timing)), the envelope
//!   update's order within a sample, its step patterns' phase and its
//!   counter's overflow, the sustain level's equality test, the discrete
//!   DAC ladder's step sizes, and the 9-bit cut and clipping order of the
//!   carriers' sum.
//!
//! Where none of these settles a detail, the model's choice is named where
//! it is made, such as the vibrato steps between zero and full depth. Each
//! module names the facts it takes from which source. No emulator source
//! code was consulted.
//!
//! # Output
//!
//! [`Opn2::clock_native_sample`] returns `[left, right]` as the sum of
//! the six channels' 9-bit DAC levels. The range is ±1554.
//! [`Opn2::clock_sample_i16`] scales that by 16, and
//! [`Opn2::render_stereo_f32`] by 1/2048, so `i16 = f32 × 32768`.
//!
//! The [`ChipVariant`]s differ in the DAC and bus status mirroring:
//!
//! - [`ChipVariant::Ym2612Discrete`] outputs each channel through a 9-bit
//!   sign-magnitude ladder that adds a fixed step on the side of zero the
//!   level is on: a signed level `L` sounds as `L + 4` when `L >= 0` and
//!   `L - 3` when `L < 0`. That leaves a 7-step gap between -1 and 0, the
//!   well-known crossover distortion, and a silent chip outputs `+4` per
//!   channel, `+24` in all. A side whose pan bit is clear still carries the
//!   ladder's sign rail, `+4` or `-4` by the sign of `L`. The public
//!   hardware notes describe this distortion, with scope captures, but give
//!   no levels. These step sizes come from black-box measurement: a single
//!   full-scale sine panned away leaks at ±4 steps, -47.9 dBFS. All four bus
//!   ports mirror status on read.
//! - [`ChipVariant::Ym3438Cmos`] (standalone CMOS) has a linear DAC (`L` on a
//!   panned side and 0 on a muted one) and returns status only on port 0.
//! - [`ChipVariant::Ym3438Asic`] (Mega Drive / Genesis Model 2 integrated
//!   ASIC OPN2C) combines the linear CMOS DAC with 4-port status mirroring.
//!
//! # Timing
//!
//! The model runs on a fast whole-sample path when writes land on sample
//! boundaries (slot 0 of the 24 operator slots). When stepped via
//! [`Opn2::advance_master_clocks`], register writes that land mid-sample
//! (`current_slot() > 0`) lazily step the 24-slot TDM pipeline up to the
//! exact 6-clock slot where each write lands, so even multiple writes to the
//! same register within one 144-clock sample each take effect at their own
//! slot. Black-box measurement timed writes on a boundary, on all six
//! channels and every operator, to the first native sample they change, and
//! the model keeps those latencies. On channel 1:
//!
//! | write | S1 | S2 | S3 | S4 | path |
//! |---|---|---|---|---|---|
//! | pan `$B4` | 0 | 0 | 0 | 0 | the output stage, past the FM latch |
//! | AMS `$B4` | 2 | 1 | 2 | 1 | the operator computation, then the FM output latch |
//! | TL `$40`, AM `$60` | 2 | 2 | 2 | 1 | the operator computation, then the FM output latch |
//! | DT/MUL `$30`, or `$A4` and `$A0` together | 3 | 3 | 3 | 2 | the phase step at the end of the sample, then the latch |
//! | `$A4`, then `$A0` a sample later | 4 | 3 | 4 | 3 | the same from `$A4`, for a lone `$A0` |
//! | S1 carrier switched by `$B0` | 2 | - | - | - | the accumulator, then the latch |
//! | FB `$B0` | 2 | - | - | - | S1's one-sample delay, then the latch |
//! | key-on `$28` | 5 | 4 | 4 | 4 | the key path, phase 0, then the latch |
//! | key-off `$28` at RR 15 | 5, 7, 6 | 5, 4, 6 | 5, 4, 6 | 5, 4, 6 | the key path, the next envelope update, the latch |
//!
//! Channel 6's DAC level, `$2A` and `$2B`, is heard at once, and its pan bits
//! as channel 6's FM pan bits are, a sample later.
//!
//! Each operator reads its inputs at a particular slot. For DT, MUL, TL,
//! AM enable (`$60` bit 7) and modulator selection, slots 0–13 use the
//! previous value and slots 14–23 use the new one. Carrier selection also
//! changes at slot 14, but the channel accumulator reads it twelve slots
//! after the operator starts. Only S1 on channels 1 and 2 reaches the
//! accumulator before slot 14. When switching to or from algorithm 7, the
//! first changed sample from S1 alone is therefore **2, 3, 1, 2, 1, 2** for
//! channels 1 through 6, counting the first sample after the write as
//! sample 0.
//!
//! AM sensitivity (`$B4` bits 5–4) uses slot 8, like the F-number when
//! `$A0` lands without `$A4`. Slots 0–7 (S1 on every channel and S3 on
//! channels 1 and 2) use the previous value. Slots 8–23 use the new one.
//! The envelope generator sees the pitch's key code one sample after the
//! phase generator hears the pitch.
//!
//! Envelope rates (AR, KS, D1R, D2R and RR) and sustain level (SL) follow
//! TL's slot rule with values written a sample earlier. A key-on that
//! reaches the envelope when `$50` or a paired pitch is written still finds
//! the old KS, AR and key code on every slot, unless the write immediately
//! preceded that key-on's `$28` on the same boundary. Then `$28` carries
//! the new KS, AR and key code to every slot.
//!
//! For the other rows in the table, compare S1 and S4 with channel 1.
//! Channel 2 hears each write one sample later. Channels 3 and 5 hear a
//! key-on one sample sooner and the other writes at the same time.
//! Channel 4 hears a key-on and pan at the same time, and TL, AM, AMS, DT,
//! MUL, the F-number, FB and envelope steps one sample later. Channel 6
//! follows channel 4 with one extra sample of pan delay.
//!
//! Envelope steps land on updates, every third sample: samples 2, 5, 8 and
//! on, counted from reset. Within a sample the envelope's phase turn (attack
//! at 0 to decay, or decay at SL to sustain) and any rate update come before
//! the key edges arriving that sample; turns run on non-update samples too,
//! do not chain within one sample, and replace a rate update when they land
//! on an update sample (see the `envelope` module). The key-off row was
//! measured with writes before samples 4000, 4001 and 4002 from reset, one
//! sample past a multiple of 3 and the two after, and its three latencies on
//! S2-S4 fix both the cycle's place after reset and that order: no other
//! place or order gives all three. The same cycle and order give every other
//! key-off measured, on S1 and on the other channels' types, and the slow
//! rates' first steps fall on the measured updates of the global counter:
//! D1R 16 heard 11, 10 and 9 samples after those three writes, D1R 13 83, 82
//! and 81, RR 7 11, 10 and 9, and RR 3 227, 226 and 225. After an AR 31
//! key-on, the envelope turns to decay on the sample after the key edge
//! (never on the key-on sample itself), so the first decay step comes with
//! the first update at least two samples after the key-on reaches the
//! envelope. The counter's overflow, which skips 0, brings every slow step 3
//! samples sooner each 12,285 samples from the first, 12,288 samples after
//! reset (see the `tables` module). At D1R 24 on key code 16 that step is
//! heard 6, 7 and 7 samples after a key-on written before those three
//! samples, which also fixes the phase of the fast rates' step patterns (see
//! the `tables` module). An AR 20 key-on's attack likewise starts at the
//! first update after the key edge, and is first heard 66, 66 and 67 samples
//! after the same three writes at F-number 0x430.
//!
//! More measurements settle the rest of that order. An AR 30 or 31 key-on
//! reaching the envelope on sample `K` leaves attack at 0 on `K`, turns
//! attack to decay on `K + 1`, and at SL 0 turns decay to sustain on
//! `K + 2`, replacing any update on `K + 1` or `K + 2`. At SL 0 it therefore
//! holds full level at every D1R at all three cycle places, and its first
//! D2R step comes with the second update from the key edge, counting one on
//! `K` itself: at D2R 28 or 31 on channel 1's S4, it is heard 7, 6 and 8
//! samples after key-ons written before samples 200, 201 and 202, and on
//! channel 4's S2 and channel 6's S3 8, 7 and 6. Sweeping mid-decay and
//! near-key-on SL writes across all 24 slots fixes both SL's buffered
//! slot-14 uptake and non-chained pre-key turns on non-update samples (see
//! the `envelope` and `timing` modules). And a key-on edge takes the place
//! of its sample's update: an RR 15 note keyed off, then on again at AR 0
//! 2, 3, 4, 5, 8 or 12 samples later, so that the new attack stands still,
//! keeps exactly the release steps of the updates strictly between the two
//! edges. That holds on S1 and S4 of channel 1, S2 of channel 4 and S3 of
//! channel 6, at all three places. A key-off edge reaching an attack drops
//! its sample's update too, while one reaching a decay or sustain keeps it
//! (see the `envelope` module).
//!
//! When stepping with [`Opn2::advance_master_clocks`], writes landing at
//! mid-sample slots `1..=23` advance the 24-slot TDM pipeline to the landing
//! slot first, locking in earlier writes for any operator whose uptake
//! boundary already qualified before applying the new write. Writes that
//! land on the same boundary (`slot == 0`) with no intervening clocks fold
//! into one boundary update, except the measured `$A0` behind its `$A4` and
//! `$28` behind `$50` (KS/AR) or a paired pitch write.
//!
//! # Optional & unmodeled behaviors
//!
//! - Dropping data writes while busy and console analog low-pass filtering
//!   are off by default; opt in with [`Opn2::with_drop_writes_while_busy`]
//!   and [`Opn2::with_output_filter`].
//! - Documented LSI test register modes on `$21` (bit 1 fast LFO clock,
//!   bit 3 PG phase freeze, bit 5 EG test clamp, bits 6–7 serial slot output
//!   readback via status) and `$2C` (bit 5 DAC override on all channels) are
//!   modeled; undocumented factory-test pin bits remain no-ops.
//! - The model choices public documentation leaves open are listed where they
//!   are made—notably the intermediate vibrato table steps between zero and
//!   full depth (`tables::PM_STEPS`), the pipeline delays between operators
//!   (see the `channel` module), and the order of events within a sample
//!   (see [`Opn2::clock_native_sample`]).

#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]

// Exercise the getting-started code in the README alongside the API examples.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
mod readme {}

mod channel;
mod envelope;
mod filter;
mod inspect;
mod key;
mod lfo;
mod operator;
mod phase;
mod registers;
mod resample;
mod resample_sinc;
mod slot;
mod ssg;
mod state;
mod tables;
mod timer;
mod timing;

pub use filter::{
    DC_BLOCK_CUTOFF_HZ, MODEL1_VA0_CUTOFF_HZ, MODEL1_VA3_CUTOFF_HZ, MODEL2_CUTOFF_HZ, OutputFilter,
};
pub use inspect::{ChannelState, EnvelopePhase, LfoState, OperatorState, TimerState};
pub use resample::ResampleMode;
pub use state::{STATE_SIZE, StateError};

use channel::Channel;
use filter::FilterState;
use lfo::Lfo;
use registers::SpecialPitches;
use resample::Resampler;
use slot::PartialSample;
use tables::next_eg_counter;
use timer::Timers;

/// The NTSC Mega Drive's FM clock: 53.693175 MHz divided by 7.
pub const NTSC_MASTER_CLOCK_HZ: u32 = 7_670_454;

/// The PAL Mega Drive's FM clock: 53.203424 MHz divided by 7.
pub const PAL_MASTER_CLOCK_HZ: u32 = 7_600_489;

/// Master clocks per internal operator TDM slot (24 slots per native sample).
pub const MASTER_CLOCKS_PER_SLOT: u32 = 6;

/// Number of internal operator TDM slots per native sample.
pub const SLOTS_PER_SAMPLE: u8 = 24;

/// Master clocks per native sample: 24 operator slots of 6 clocks each.
pub const MASTER_CLOCKS_PER_SAMPLE: u32 = 144;

/// Master clocks the status busy flag (bit 7) stays asserted after a data
/// port write: 32 internal ticks of 6 master clocks each, from the die-shot
/// reading and hardware tests.
pub const BUSY_MASTER_CLOCKS: u32 = 192;

/// Status register bit 7: the chip is busy after a data write.
const STATUS_BUSY: u8 = 0x80;

/// Number of FM channels on the chip (0..6; channel 5 is channel 6 / DAC).
pub const CHANNEL_COUNT: usize = 6;

/// Number of FM operators per channel (S1..=S4).
pub const OPERATORS_PER_CHANNEL: usize = 4;

const CHANNELS: usize = CHANNEL_COUNT;
/// Bitmask covering all six channels.
const ALL_CHANNELS_MASK: u8 = (1 << CHANNELS) - 1;
/// Channel 3, the one with special and CSM modes.
const CHANNEL_3: usize = 2;
/// Channel 6, the one the DAC replaces.
const CHANNEL_6: usize = 5;
/// `$27` bits 7-6 value that enables CSM (with special mode).
const MODE_CSM: u8 = 0b10;
/// Native samples per envelope update.
const EG_DIVIDER: u8 = 3;
/// Native samples from reset to the first envelope update, so the updates
/// fall on samples 2, 5, 8 and on, counted from 0. No source consulted fixes
/// this phase. Black-box measurement does, through the key-off latencies
/// (see [Timing](crate#timing)).
const EG_RESET_DIVIDER: u8 = 2;
/// The DAC's 8-bit sample fills the top 8 bits of channel 6's 9-bit level.
const DAC_LEVEL_SHIFT: u32 = 1;
/// The `$2A` value at the DAC's level 0: the sample is offset binary. It is
/// also `$2A`'s power-on value: measured, enabling the DAC before any `$2A`
/// write adds nothing, as `$2A = 0x80` does.
const DAC_MIDPOINT: u8 = 0x80;
/// The native-to-i16 scale: ±1554 to ±24864.
const I16_SCALE: i32 = 16;
/// The discrete ladder's step on the non-negative side of zero.
const LADDER_POSITIVE_STEP: i32 = 4;
/// The discrete ladder's step on the negative side of zero.
const LADDER_NEGATIVE_STEP: i32 = 3;
/// The discrete ladder's sign rail on a side whose pan bit is clear.
const LADDER_MUTED_RAIL: i32 = 4;

/// Which OPN2 silicon variant the model follows.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ChipVariant {
    /// The original discrete YM2612 (Mega Drive Model 1): discrete 9-bit DAC
    /// ladder with crossover distortion, and status mirrored across ports 0–3.
    Ym2612Discrete,
    /// Standalone CMOS YM3438: linear 9-bit DAC without crossover distortion,
    /// and status readable only on port 0 (ports 1–3 return 0).
    Ym3438Cmos,
    /// Integrated ASIC OPN2C (Mega Drive / Genesis Model 2): linear CMOS 9-bit
    /// DAC like [`ChipVariant::Ym3438Cmos`], with status mirrored across ports
    /// 0–3 like [`ChipVariant::Ym2612Discrete`].
    Ym3438Asic,
}

impl ChipVariant {
    /// Whether this variant uses the discrete YM2612 ladder DAC.
    #[inline]
    pub(crate) const fn is_discrete_dac(self) -> bool {
        matches!(self, ChipVariant::Ym2612Discrete)
    }

    /// The DAC output for a channel's signed 9-bit level on one side,
    /// `panned` when that side's pan bit is set.
    #[inline]
    fn dac_output(self, level: i32, panned: bool) -> i32 {
        let non_negative = level >= 0;
        match (self, panned) {
            (ChipVariant::Ym3438Cmos | ChipVariant::Ym3438Asic, true) => level,
            (ChipVariant::Ym3438Cmos | ChipVariant::Ym3438Asic, false) => 0,
            (ChipVariant::Ym2612Discrete, true) if non_negative => level + LADDER_POSITIVE_STEP,
            (ChipVariant::Ym2612Discrete, true) => level - LADDER_NEGATIVE_STEP,
            (ChipVariant::Ym2612Discrete, false) if non_negative => LADDER_MUTED_RAIL,
            (ChipVariant::Ym2612Discrete, false) => -LADDER_MUTED_RAIL,
        }
    }
}

/// The chip's address latch: the bank and register the next data write
/// goes to.
#[derive(Clone, Copy, Debug, Default)]
struct Address {
    bank: u8,
    register: u8,
}

/// Internal synthesis core separated from the resampler and output filter so
/// `render_*` and `mix_*` can split-borrow without copying filter buffers.
#[derive(Clone, Debug)]
pub(crate) struct Core {
    pub(crate) variant: ChipVariant,
    pub(crate) master_clock_hz: u32,
    pub(crate) channels: [Channel; CHANNELS],
    pub(crate) special: SpecialPitches,
    /// `$27` bits 7-6.
    pub(crate) channel3_mode: u8,
    pub(crate) lfo: Lfo,
    pub(crate) timers: Timers,
    pub(crate) dac_enabled: bool,
    pub(crate) dac_sample: u8,
    pub(crate) address: Address,
    /// Remaining master clocks the status busy flag stays asserted.
    pub(crate) busy_clocks: u32,
    /// Master clocks accumulated toward the next 144-clock native sample.
    pub(crate) master_clock_remainder: u32,
    /// Native samples until the next envelope update.
    pub(crate) eg_divider: u8,
    /// The 12-bit envelope update counter, which skips 0 on overflow.
    pub(crate) eg_counter: u16,
    /// Host mixer mute mask (bits 0..=5 mute channels 1..=6 in the output).
    pub(crate) channel_mute_mask: u8,
    /// When true, data port writes arriving while the busy flag is high are ignored.
    pub(crate) drop_writes_while_busy: bool,
    /// Undocumented LSI FM test register (`$21`, bank 0).
    pub(crate) test_21: u8,
    /// Undocumented LSI DAC test register (`$2C`, bank 0).
    pub(crate) test_2c: u8,
    /// Cold in-progress state when mid-sample writes trigger 24-slot execution.
    pub(crate) partial: PartialSample,
}

impl Core {
    fn power_on(variant: ChipVariant, master_clock_hz: u32) -> Self {
        Core {
            variant,
            master_clock_hz,
            channels: core::array::from_fn(Channel::new),
            special: SpecialPitches::default(),
            channel3_mode: 0,
            lfo: Lfo::default(),
            timers: Timers::default(),
            dac_enabled: false,
            dac_sample: DAC_MIDPOINT,
            address: Address::default(),
            busy_clocks: 0,
            master_clock_remainder: 0,
            eg_divider: EG_RESET_DIVIDER,
            eg_counter: 0,
            channel_mute_mask: 0,
            drop_writes_while_busy: false,
            test_21: 0,
            test_2c: 0,
            partial: PartialSample::default(),
        }
    }

    /// Each operator's active pitch register pair on channel `index`.
    pub(crate) fn channel_pitches(
        &self,
        index: usize,
    ) -> [registers::PitchRegisters; channel::OPERATORS] {
        let pitch = self.channels[index].pitch;
        if index == CHANNEL_3 && self.channel3_mode != 0 {
            self.special.with_channel_pitch(pitch)
        } else {
            [pitch; channel::OPERATORS]
        }
    }

    #[inline]
    fn clock_native_sample(&mut self) -> [i32; 2] {
        if self.busy_clocks != 0 {
            self.busy_clocks = self.busy_clocks.saturating_sub(MASTER_CLOCKS_PER_SAMPLE);
        }
        if self.has_partial_sample() {
            return self.finish_partial_sample();
        }
        self.clock_native_sample_inner()
    }

    #[inline]
    pub(crate) fn step_globals(&mut self) -> (bool, lfo::LfoOutput, Option<u16>) {
        let timer_a_overflow = self.timers.clock();
        let csm_key = timer_a_overflow && self.channel3_mode == MODE_CSM;
        let lfo = self.lfo.output();
        if self.test_21 & 0x02 != 0 {
            self.lfo.clock_fast_test();
        } else {
            self.lfo.clock();
        }
        let eg_counter = (self.eg_divider == 0).then_some(self.eg_counter);
        if eg_counter.is_some() {
            self.eg_counter = next_eg_counter(self.eg_counter);
            self.eg_divider = EG_DIVIDER - 1;
        } else {
            self.eg_divider -= 1;
        }
        (csm_key, lfo, eg_counter)
    }

    #[inline]
    fn clock_native_sample_inner(&mut self) -> [i32; 2] {
        if self.variant.is_discrete_dac() {
            self.clock_native_sample_specialized::<true>()
        } else {
            self.clock_native_sample_specialized::<false>()
        }
    }

    #[inline]
    fn clock_native_sample_specialized<const DISCRETE_DAC: bool>(&mut self) -> [i32; 2] {
        if self.test_21 != 0 || self.test_2c != 0 {
            return self.clock_native_sample_test_mode();
        }

        let timer_a_overflow = self.timers.clock();
        let csm_key = timer_a_overflow && self.channel3_mode == MODE_CSM;
        let lfo = self.lfo.output();
        self.lfo.clock();
        let eg_counter = (self.eg_divider == 0).then_some(self.eg_counter);
        if eg_counter.is_some() {
            self.eg_counter = next_eg_counter(self.eg_counter);
            self.eg_divider = EG_DIVIDER - 1;
        } else {
            self.eg_divider -= 1;
        }

        let mut left_sum = 0;
        let mut right_sum = 0;
        let mut ch3_unsettled = false;
        let mute_mask = self.channel_mute_mask;
        let variant = if DISCRETE_DAC {
            ChipVariant::Ym2612Discrete
        } else {
            ChipVariant::Ym3438Cmos
        };

        for index in 0..CHANNELS {
            let extra_key = csm_key && index == CHANNEL_3;
            let mut panned = if !extra_key && self.channels[index].is_settled() {
                self.channels[index].clock_settled(lfo, eg_counter)
            } else {
                if index == CHANNEL_3 {
                    ch3_unsettled = true;
                }
                let pitches = self.channel_pitches(index);
                self.channels[index].clock(pitches, lfo, eg_counter, extra_key)
            };
            if index == CHANNEL_6 && self.dac_enabled {
                let offset = i32::from(self.dac_sample) - i32::from(DAC_MIDPOINT);
                panned.level = offset << DAC_LEVEL_SHIFT;
            }
            if mute_mask & (1u8 << index) == 0 {
                left_sum += variant.dac_output(panned.level, panned.left);
                right_sum += variant.dac_output(panned.level, panned.right);
            }
        }
        if ch3_unsettled {
            self.special.end_boundary();
        }
        [left_sum, right_sum]
    }

    #[cold]
    #[inline(never)]
    fn clock_native_sample_test_mode(&mut self) -> [i32; 2] {
        if self.test_21 & 0x40 != 0 {
            return self.finish_partial_sample();
        }
        let channels = self.clock_native_channels_inner();
        let mut output = [0; 2];
        for [left, right] in channels {
            output[0] += left;
            output[1] += right;
        }
        output
    }

    fn clock_native_batch(&mut self, mut out: &mut [[i32; 2]]) {
        if out.is_empty() {
            return;
        }
        if self.busy_clocks != 0 {
            let clocks = (out.len() as u64).saturating_mul(u64::from(MASTER_CLOCKS_PER_SAMPLE));
            self.busy_clocks = self
                .busy_clocks
                .saturating_sub(clocks.min(u64::from(u32::MAX)) as u32);
        }
        if self.has_partial_sample() {
            out[0] = self.finish_partial_sample();
            out = &mut out[1..];
        }
        if self.variant.is_discrete_dac() {
            for frame in out {
                *frame = self.clock_native_sample_specialized::<true>();
            }
        } else {
            for frame in out {
                *frame = self.clock_native_sample_specialized::<false>();
            }
        }
    }

    fn clock_native_channels_inner(&mut self) -> [[i32; 2]; CHANNELS] {
        let (csm_key, lfo, eg_counter) = self.step_globals();

        let mut output = [[0; 2]; CHANNELS];
        let mut ch3_unsettled = false;
        let test_21 = self.test_21;
        let dac_all = self.dac_enabled && (self.test_2c & 0x20 != 0);
        let dac_level = (i32::from(self.dac_sample) - i32::from(DAC_MIDPOINT)) << DAC_LEVEL_SHIFT;

        for (index, slot) in output.iter_mut().enumerate() {
            let extra_key = csm_key && index == CHANNEL_3;
            let mut panned = if !extra_key && self.channels[index].is_settled() {
                self.channels[index].clock_settled(lfo, eg_counter)
            } else {
                if index == CHANNEL_3 {
                    ch3_unsettled = true;
                }
                let pitches = self.channel_pitches(index);
                self.channels[index].clock(pitches, lfo, eg_counter, extra_key)
            };
            if test_21 != 0 {
                if test_21 & 0x08 != 0 {
                    self.channels[index].freeze_phase_zero();
                }
                if test_21 & 0x20 != 0 {
                    self.channels[index].clamp_eg_test();
                }
            }
            if dac_all || (index == CHANNEL_6 && self.dac_enabled) {
                panned.level = dac_level;
            }
            if self.channel_mute_mask & (1u8 << index) == 0 {
                *slot = [
                    self.variant.dac_output(panned.level, panned.left),
                    self.variant.dac_output(panned.level, panned.right),
                ];
            }
        }
        if ch3_unsettled {
            self.special.end_boundary();
        }
        output
    }
}

/// One YM2612 or YM3438.
#[derive(Clone, Debug)]
pub struct Opn2 {
    pub(crate) core: Core,
    pub(crate) resampler: Resampler,
    pub(crate) output_filter: FilterState,
}

impl Opn2 {
    /// A chip at the NTSC clock in its power-on state.
    pub fn new(variant: ChipVariant) -> Self {
        Self::power_on(variant, NTSC_MASTER_CLOCK_HZ)
    }

    /// The same chip driven by a different master clock, in hertz. This
    /// changes [`Opn2::native_sample_rate_hz`] and restarts the resampler.
    ///
    /// # Panics
    ///
    /// Panics when `master_clock_hz` is 0.
    #[must_use]
    pub fn with_master_clock(mut self, master_clock_hz: u32) -> Self {
        assert!(master_clock_hz > 0, "the master clock must be positive");
        self.core.master_clock_hz = master_clock_hz;
        self.resampler = Resampler::new(self.resampler.mode);
        self
    }

    /// Selects the resampling filter used by [`Opn2::render_stereo_f32`] and
    /// [`Opn2::render_stereo_i16`], restarting the resampler.
    #[must_use]
    pub fn with_resample_mode(mut self, mode: ResampleMode) -> Self {
        self.set_resample_mode(mode);
        self
    }

    /// Changes the resampling filter used by [`Opn2::render_stereo_f32`] and
    /// [`Opn2::render_stereo_i16`]. Changing modes restarts the resampler.
    pub fn set_resample_mode(&mut self, mode: ResampleMode) {
        if self.resampler.mode != mode {
            self.resampler = Resampler::new(mode);
        }
    }

    /// The active resampling filter mode.
    pub fn resample_mode(&self) -> ResampleMode {
        self.resampler.mode
    }

    /// Selects an optional console analog output low-pass filter applied by
    /// [`Opn2::render_stereo_f32`] and [`Opn2::render_stereo_i16`].
    #[must_use]
    pub fn with_output_filter(mut self, filter: OutputFilter) -> Self {
        self.set_output_filter(filter);
        self
    }

    /// Changes the optional console analog output low-pass filter, resetting
    /// the filter's internal state if the filter changed.
    pub fn set_output_filter(&mut self, filter: OutputFilter) {
        if self.output_filter.kind != filter {
            self.output_filter = FilterState::new(filter);
        }
    }

    /// The active optional output filter.
    pub fn output_filter(&self) -> OutputFilter {
        self.output_filter.kind
    }

    /// Configures whether data port writes arriving while [`Opn2::is_busy`]
    /// is true are dropped (strict hardware bus mode) rather than applied.
    /// Defaults to `false`.
    #[must_use]
    pub fn with_drop_writes_while_busy(mut self, drop: bool) -> Self {
        self.core.drop_writes_while_busy = drop;
        self
    }

    /// Sets whether data port writes arriving while [`Opn2::is_busy`] is true
    /// are dropped. Defaults to `false`.
    pub fn set_drop_writes_while_busy(&mut self, drop: bool) {
        self.core.drop_writes_while_busy = drop;
    }

    /// Whether data port writes arriving while [`Opn2::is_busy`] is true are
    /// dropped.
    pub fn drop_writes_while_busy(&self) -> bool {
        self.core.drop_writes_while_busy
    }

    fn power_on(variant: ChipVariant, master_clock_hz: u32) -> Self {
        Opn2 {
            core: Core::power_on(variant, master_clock_hz),
            resampler: Resampler::default(),
            output_filter: FilterState::default(),
        }
    }

    /// Returns the chip to its power-on state: every register, envelope,
    /// phase, timer, the resampler and filter delay state. The variant, clock,
    /// resample mode, output filter selection, busy-drop setting and host
    /// channel mute mask stay.
    pub fn reset(&mut self) {
        let mute_mask = self.core.channel_mute_mask;
        let drop_busy = self.core.drop_writes_while_busy;
        let resample_mode = self.resampler.mode;
        let output_filter = self.output_filter.kind;
        *self = Self::power_on(self.core.variant, self.core.master_clock_hz);
        self.core.channel_mute_mask = mute_mask;
        self.core.drop_writes_while_busy = drop_busy;
        self.resampler = Resampler::new(resample_mode);
        self.output_filter = FilterState::new(output_filter);
    }

    /// Serializes the complete chip state into a deterministic [`STATE_SIZE`]-byte
    /// snapshot that can be restored with [`Opn2::load_state`].
    pub fn save_state(&self) -> [u8; STATE_SIZE] {
        let mut out = [0u8; STATE_SIZE];
        state::save_into(self, &mut out).expect("fixed array matches STATE_SIZE");
        out
    }

    /// Writes the complete chip state into `out` (which must have length
    /// [`STATE_SIZE`]).
    pub fn save_state_into(&self, out: &mut [u8]) -> Result<(), StateError> {
        state::save_into(self, out)
    }

    /// Restores the complete chip state from a snapshot produced by
    /// [`Opn2::save_state`] or [`Opn2::save_state_into`].
    ///
    /// On error, `self` is left unchanged.
    pub fn load_state(&mut self, data: &[u8]) -> Result<(), StateError> {
        *self = state::load(data)?;
        Ok(())
    }

    /// The DAC variant.
    pub fn variant(&self) -> ChipVariant {
        self.core.variant
    }

    /// The master clock in hertz.
    pub fn master_clock_hz(&self) -> u32 {
        self.core.master_clock_hz
    }

    /// The native sample rate: the master clock over 144.
    pub fn native_sample_rate_hz(&self) -> f64 {
        f64::from(self.core.master_clock_hz) / f64::from(MASTER_CLOCKS_PER_SAMPLE)
    }

    /// A write through the chip's four bus ports. Port 0 latches a bank 0
    /// register address and port 2 a bank 1 address. Ports 1 and 3 both
    /// write data to whichever bank and register the latch holds, as
    /// Nemesis's notes found, and assert the status busy flag for
    /// [`BUSY_MASTER_CLOCKS`] (192) master clocks. Writes arriving while
    /// busy are still applied rather than dropped unless
    /// [`Opn2::with_drop_writes_while_busy`] is enabled. The chip decodes
    /// only address lines A1-A0, so `port` is taken modulo 4.
    pub fn write_port(&mut self, port: u8, value: u8) {
        match port & 3 {
            0 => {
                self.core.address = Address {
                    bank: 0,
                    register: value,
                }
            }
            2 => {
                self.core.address = Address {
                    bank: 1,
                    register: value,
                }
            }
            _ => {
                if self.core.drop_writes_while_busy && self.core.busy_clocks > 0 {
                    return;
                }
                self.core.busy_clocks = BUSY_MASTER_CLOCKS;
                self.apply_register(self.core.address.bank, self.core.address.register, value);
            }
        }
    }

    /// Writes `value` to register `reg` of bank `port` (0 or 1). This is the
    /// same as an address write and a data write through
    /// [`Opn2::write_port`], so it leaves the address latch pointing at
    /// `reg` and asserts the status busy flag. Any other `port` names no
    /// bank, and the write is ignored.
    pub fn write_register(&mut self, port: u8, reg: u8, value: u8) {
        if port > 1 {
            return;
        }
        self.write_port(port * 2, reg);
        self.write_port(port * 2 + 1, value);
    }

    /// The status byte: bit 0 is timer A's flag, bit 1 is timer B's flag,
    /// and bit 7 is the busy flag (asserted for [`BUSY_MASTER_CLOCKS`]
    /// master clocks after a data write). Unused bits 6-2 read as 0.
    ///
    /// When LSI test register `$21` bit 6 is set, returns the low byte (bit 7
    /// clear) or high byte (bit 7 set) of the latest 14-bit operator slot
    /// output word instead.
    pub fn read_status(&self) -> u8 {
        if self.core.test_21 & 0x40 != 0 {
            let word = self.core.partial.last_slot_output as u16;
            return if self.core.test_21 & 0x80 == 0 {
                (word & 0xFF) as u8
            } else {
                ((word >> 8) & 0xFF) as u8
            };
        }
        let busy = if self.core.busy_clocks > 0 {
            STATUS_BUSY
        } else {
            0
        };
        self.core.timers.status() | busy
    }

    /// Whether the status busy flag (bit 7) is currently asserted.
    pub fn is_busy(&self) -> bool {
        self.core.busy_clocks > 0
    }

    /// Remaining master clocks until the status busy flag clears (0 when ready).
    pub fn busy_master_clocks_remaining(&self) -> u32 {
        self.core.busy_clocks
    }

    /// A read through the chip's four bus ports (`port` taken modulo 4).
    ///
    /// Port 0 returns [`Opn2::read_status`] on all variants. On
    /// [`ChipVariant::Ym2612Discrete`] and [`ChipVariant::Ym3438Asic`],
    /// address lines A1-A0 are ignored on reads, so ports 1-3 return the same
    /// status byte. On standalone [`ChipVariant::Ym3438Cmos`], only port 0
    /// returns status and ports 1-3 return 0.
    pub fn read_port(&self, port: u8) -> u8 {
        match (self.core.variant, port & 3) {
            (ChipVariant::Ym2612Discrete | ChipVariant::Ym3438Asic, _)
            | (ChipVariant::Ym3438Cmos, 0) => self.read_status(),
            (ChipVariant::Ym3438Cmos, _) => 0,
        }
    }

    /// Master clocks accumulated toward the next native sample via
    /// [`Opn2::advance_master_clocks`], always less than
    /// [`MASTER_CLOCKS_PER_SAMPLE`].
    pub fn pending_master_clocks(&self) -> u32 {
        self.core.master_clock_remainder
    }

    /// Current internal operator TDM slot (`0..24`) within the active
    /// 144-clock native sample (`pending_master_clocks() / 6`).
    pub fn current_slot(&self) -> u8 {
        (self.core.master_clock_remainder / MASTER_CLOCKS_PER_SLOT) as u8
    }

    /// Current value of LSI FM test register `$21` (bank 0).
    pub fn test_register_21(&self) -> u8 {
        self.core.test_21
    }

    /// Current value of LSI DAC test register `$2C` (bank 0).
    pub fn test_register_2c(&self) -> u8 {
        self.core.test_2c
    }

    /// Advances the chip by `clocks` master clock cycles, updating the busy
    /// flag at master-clock resolution and calling `on_sample` with each
    /// native stereo sample produced whenever [`MASTER_CLOCKS_PER_SAMPLE`]
    /// (144) master clocks elapse.
    ///
    /// When register writes arrive mid-sample (`pending_master_clocks() >= 6`),
    /// the chip steps the 24 individual 6-clock operator TDM slots up to the
    /// exact landing slot before applying each write so multiple writes within
    /// a single sample each take effect at their exact hardware slot.
    pub fn advance_master_clocks(&mut self, clocks: u32, mut on_sample: impl FnMut([i32; 2])) {
        self.core.busy_clocks = self.core.busy_clocks.saturating_sub(clocks);
        let total = u64::from(self.core.master_clock_remainder) + u64::from(clocks);
        let mut samples = total / u64::from(MASTER_CLOCKS_PER_SAMPLE);
        let rem = (total % u64::from(MASTER_CLOCKS_PER_SAMPLE)) as u32;
        self.core.master_clock_remainder = rem;

        if samples == 0 {
            if self.core.has_partial_sample()
                || (self.core.test_21 & 0x40 != 0 && rem >= MASTER_CLOCKS_PER_SLOT)
            {
                let target = (rem / MASTER_CLOCKS_PER_SLOT) as u8;
                if target > 0 {
                    self.core.advance_slots_to(target);
                }
            }
            return;
        }

        if self.core.has_partial_sample() {
            on_sample(self.core.finish_partial_sample());
            samples -= 1;
        }
        for _ in 0..samples {
            on_sample(self.core.clock_native_sample_inner());
        }
        if self.core.test_21 & 0x40 != 0 && rem >= MASTER_CLOCKS_PER_SLOT {
            let target = (rem / MASTER_CLOCKS_PER_SLOT) as u8;
            if target > 0 {
                self.core.advance_slots_to(target);
            }
        }
    }

    /// Sets the host channel mute bitmask (bits 0..=5 correspond to channels
    /// 1..=6; higher bits are ignored).
    ///
    /// Muted channels continue running internally (envelopes, phase, timers
    /// and DAC state advance normally) and contribute `[0, 0]` to the output
    /// without altering synthesis state. Unlike clearing `$B4` pan bits on a
    /// discrete YM2612, host muting omits the ladder's DC rail leak as well.
    /// Host mutes persist across [`Opn2::reset`].
    pub fn set_channel_mute_mask(&mut self, mask: u8) {
        self.core.channel_mute_mask = mask & ALL_CHANNELS_MASK;
    }

    /// The host channel mute bitmask (bits 0..=5 for channels 1..=6).
    pub fn channel_mute_mask(&self) -> u8 {
        self.core.channel_mute_mask
    }

    /// Mutes or unmutes one channel (`0..6`) in the host mix.
    ///
    /// # Panics
    ///
    /// Panics when `channel >= CHANNEL_COUNT`.
    pub fn set_channel_muted(&mut self, channel: usize, muted: bool) {
        assert!(channel < CHANNELS, "channel index {channel} out of range");
        let bit = 1u8 << channel;
        if muted {
            self.core.channel_mute_mask |= bit;
        } else {
            self.core.channel_mute_mask &= !bit;
        }
    }

    /// Whether channel `channel` (`0..6`) is muted in the host mix.
    ///
    /// # Panics
    ///
    /// Panics when `channel >= CHANNEL_COUNT`.
    pub fn is_channel_muted(&self, channel: usize) -> bool {
        assert!(channel < CHANNELS, "channel index {channel} out of range");
        self.core.channel_mute_mask & (1u8 << channel) != 0
    }

    /// Read-only snapshot of one channel (`0..6`) and its four operators.
    ///
    /// # Panics
    ///
    /// Panics when `channel >= CHANNEL_COUNT`.
    pub fn channel_state(&self, channel: usize) -> ChannelState {
        assert!(channel < CHANNELS, "channel index {channel} out of range");
        self.core.channels[channel].state()
    }

    /// Read-only snapshot of the global LFO (`$22`).
    pub fn lfo_state(&self) -> LfoState {
        self.core.lfo.state()
    }

    /// Read-only snapshot of Timers A and B (`$24`..=`$27`).
    pub fn timer_state(&self) -> TimerState {
        self.core.timers.state()
    }

    /// Whether channel 6's 8-bit PCM DAC (`$2B` bit 7) is enabled.
    pub fn dac_enabled(&self) -> bool {
        self.core.dac_enabled
    }

    /// The current 8-bit unsigned PCM sample latched in `$2A`.
    pub fn dac_sample(&self) -> u8 {
        self.core.dac_sample
    }

    /// Channel 3's mode bits (`$27` bits 7-6: 0 normal, 1 or 3 special, 2 CSM).
    pub fn channel3_mode(&self) -> u8 {
        self.core.channel3_mode
    }

    /// Channel 3's special-mode pitches (`$A8`..=`$AE`) as `(fnum, block)`
    /// for S1, S2 and S3. S4 uses channel 3's main pitch in [`Opn2::channel_state`].
    pub fn special_pitches(&self) -> [(u16, u8); 3] {
        self.core.special.pitches()
    }

    /// Runs one native sample (144 master clocks) and returns each channel's
    /// individual `[left, right]` 9-bit DAC output. Muted channels return
    /// `[0, 0]`. Summing the six pairs equals [`Opn2::clock_native_sample`].
    pub fn clock_native_channels(&mut self) -> [[i32; 2]; CHANNEL_COUNT] {
        self.core.busy_clocks = self
            .core
            .busy_clocks
            .saturating_sub(MASTER_CLOCKS_PER_SAMPLE);
        if self.core.has_partial_sample() {
            return self.core.finish_partial_sample_channels();
        }
        self.core.clock_native_channels_inner()
    }

    /// Runs one native sample (144 master clocks) and returns its
    /// `[left, right]` output, each the sum of the six channels' 9-bit DAC
    /// levels.
    pub fn clock_native_sample(&mut self) -> [i32; 2] {
        self.core.clock_native_sample()
    }

    /// Fills `out` with native stereo samples (`144` master clocks per frame),
    /// specializing the DAC loop once across the entire batch.
    pub fn clock_native_samples(&mut self, out: &mut [[i32; 2]]) {
        self.core.clock_native_batch(out);
    }

    /// One native sample scaled to 16 bits: [`Opn2::clock_native_sample`]
    /// times 16.
    pub fn clock_sample_i16(&mut self) -> [i16; 2] {
        self.clock_native_sample().map(|side| {
            i16::try_from(side * I16_SCALE).expect("six ladder levels times 16 fit 16 bits")
        })
    }

    /// Fills `out` with native 16-bit PCM stereo frames (`native × 16`),
    /// specializing the DAC loop once across the entire batch.
    pub fn clock_samples_i16(&mut self, mut out: &mut [[i16; 2]]) {
        if out.is_empty() {
            return;
        }
        if self.core.busy_clocks != 0 {
            let clocks = (out.len() as u64).saturating_mul(u64::from(MASTER_CLOCKS_PER_SAMPLE));
            self.core.busy_clocks = self
                .core
                .busy_clocks
                .saturating_sub(clocks.min(u64::from(u32::MAX)) as u32);
        }
        if self.core.has_partial_sample() {
            let [l, r] = self.core.finish_partial_sample();
            out[0] = [(l * I16_SCALE) as i16, (r * I16_SCALE) as i16];
            out = &mut out[1..];
        }
        if self.core.variant.is_discrete_dac() {
            for frame in out {
                let [l, r] = self.core.clock_native_sample_specialized::<true>();
                *frame = [(l * I16_SCALE) as i16, (r * I16_SCALE) as i16];
            }
        } else {
            for frame in out {
                let [l, r] = self.core.clock_native_sample_specialized::<false>();
                *frame = [(l * I16_SCALE) as i16, (r * I16_SCALE) as i16];
            }
        }
    }

    /// Fills `out` with `[left, right]` frames at `sample_rate_hz`, resampled
    /// using the active [`ResampleMode`] and scaled so ±2048 native is ±1.0.
    /// Calls continue exactly where the last one stopped, so splitting a
    /// render into chunks changes nothing.
    ///
    /// The resampler buffers native samples ahead of its output (two in
    /// [`ResampleMode::Linear`], seventeen in [`ResampleMode::BandLimited`]).
    /// Mixing this with direct [`Opn2::clock_native_sample`] calls skips
    /// those samples from the resampled stream.
    ///
    /// # Panics
    ///
    /// Panics when `sample_rate_hz` is 0.
    pub fn render_stereo_f32(&mut self, sample_rate_hz: u32, out: &mut [[f32; 2]]) {
        let master = self.core.master_clock_hz;
        let core = &mut self.core;
        if core.variant.is_discrete_dac() {
            self.resampler.render(master, sample_rate_hz, out, || {
                if core.busy_clocks != 0 {
                    core.busy_clocks = core.busy_clocks.saturating_sub(MASTER_CLOCKS_PER_SAMPLE);
                }
                if core.has_partial_sample() {
                    return core.finish_partial_sample();
                }
                core.clock_native_sample_specialized::<true>()
            });
        } else {
            self.resampler.render(master, sample_rate_hz, out, || {
                if core.busy_clocks != 0 {
                    core.busy_clocks = core.busy_clocks.saturating_sub(MASTER_CLOCKS_PER_SAMPLE);
                }
                if core.has_partial_sample() {
                    return core.finish_partial_sample();
                }
                core.clock_native_sample_specialized::<false>()
            });
        }
        self.output_filter.prepare(sample_rate_hz);
        if !matches!(
            self.output_filter.kind,
            OutputFilter::None | OutputFilter::LowPass { cutoff_hz: 0 }
        ) {
            for frame in out {
                *frame = self.output_filter.process(*frame);
            }
        }
    }

    /// Adds `gain`-scaled `[left, right]` frames at `sample_rate_hz` into
    /// `out` without allocating a temporary buffer.
    ///
    /// # Panics
    ///
    /// Panics when `sample_rate_hz` is 0.
    pub fn mix_stereo_f32(&mut self, sample_rate_hz: u32, gain: f32, out: &mut [[f32; 2]]) {
        let master = self.core.master_clock_hz;
        let core = &mut self.core;
        let filter = &mut self.output_filter;
        filter.prepare(sample_rate_hz);
        self.resampler.mix_f32(
            master,
            sample_rate_hz,
            gain,
            out,
            || core.clock_native_sample(),
            |frame| filter.process(frame),
        );
    }

    /// Fills `out` with 16-bit PCM `[left, right]` frames at `sample_rate_hz`,
    /// resampled using the active [`ResampleMode`], passed through the active
    /// [`OutputFilter`], and scaled so ±1.0 maps to ±32768 (rounded and
    /// clamped to `i16::MIN..=i16::MAX`).
    ///
    /// # Panics
    ///
    /// Panics when `sample_rate_hz` is 0.
    pub fn render_stereo_i16(&mut self, sample_rate_hz: u32, out: &mut [[i16; 2]]) {
        let master = self.core.master_clock_hz;
        let core = &mut self.core;
        let filter = &mut self.output_filter;
        filter.prepare(sample_rate_hz);
        self.resampler.render_i16(
            master,
            sample_rate_hz,
            out,
            || core.clock_native_sample(),
            |frame| filter.process(frame),
        );
    }

    /// Saturatingly adds `gain`-scaled 16-bit PCM frames at `sample_rate_hz`
    /// into `out` without allocating a temporary buffer.
    ///
    /// # Panics
    ///
    /// Panics when `sample_rate_hz` is 0.
    pub fn mix_stereo_i16(&mut self, sample_rate_hz: u32, gain: f32, out: &mut [[i16; 2]]) {
        let master = self.core.master_clock_hz;
        let core = &mut self.core;
        let filter = &mut self.output_filter;
        filter.prepare(sample_rate_hz);
        self.resampler.mix_i16(
            master,
            sample_rate_hz,
            gain,
            out,
            || core.clock_native_sample(),
            |frame| filter.process(frame),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_discrete_ladder_steps_away_from_zero() {
        let discrete = |level, panned| ChipVariant::Ym2612Discrete.dac_output(level, panned);
        let levels: Vec<i32> = [-256, -2, -1, 0, 1, 255]
            .into_iter()
            .map(|level| discrete(level, true))
            .collect();
        assert_eq!(levels, [-259, -5, -4, 4, 5, 259]);
        assert_eq!(discrete(0, true) - discrete(-1, true), 8, "a 7-step gap");
        for level in -256..256 {
            let expected = if level >= 0 { level + 4 } else { level - 3 };
            assert_eq!(discrete(level, true), expected);
            let rail = if level >= 0 { 4 } else { -4 };
            assert_eq!(discrete(level, false), rail, "a muted side leaks the rail");
            assert_eq!(ChipVariant::Ym3438Cmos.dac_output(level, true), level);
            assert_eq!(ChipVariant::Ym3438Cmos.dac_output(level, false), 0);
        }
    }

    #[test]
    fn six_full_scale_ladders_fit_16_bits() {
        let loudest = 6 * ChipVariant::Ym2612Discrete.dac_output(-256, true);
        assert_eq!(loudest, -1554);
        assert_eq!(6 * ChipVariant::Ym2612Discrete.dac_output(255, true), 1554);
        assert!(i16::try_from(loudest * I16_SCALE).is_ok());
    }

    #[test]
    fn a_silent_chip_outputs_the_ladder_offset() {
        let mut discrete = Opn2::new(ChipVariant::Ym2612Discrete);
        let mut cmos = Opn2::new(ChipVariant::Ym3438Cmos);
        for _ in 0..100 {
            assert_eq!(discrete.clock_native_sample(), [24, 24]);
            assert_eq!(cmos.clock_native_sample(), [0, 0]);
        }
        for bank in 0..2 {
            for offset in 0..3 {
                discrete.write_register(bank, 0xB4 + offset, 0x00);
            }
        }
        assert_eq!(
            discrete.clock_native_sample(),
            [24, 24],
            "muted sides leak the rail"
        );
    }

    #[test]
    fn invalid_banks_are_ignored() {
        let mut chip = Opn2::new(ChipVariant::Ym3438Cmos);
        chip.write_register(2, 0x2B, 0x80);
        chip.write_register(255, 0x2B, 0x80);
        assert!(!chip.core.dac_enabled);
    }

    #[test]
    fn data_ports_follow_the_latched_bank() {
        let mut chip = Opn2::new(ChipVariant::Ym3438Cmos);
        chip.write_port(2, 0xB4);
        chip.write_port(1, 0x00);
        assert!(
            !chip.core.channels[3].left,
            "port 1 wrote to the latched bank 1"
        );
        chip.write_port(0, 0x2B);
        chip.write_port(3, 0x80);
        assert!(chip.core.dac_enabled, "port 3 wrote to the latched bank 0");
        chip.write_port(4, 0x2B);
        chip.write_port(7, 0x00);
        assert!(!chip.core.dac_enabled, "ports 4 and 7 are ports 0 and 3");
    }

    #[test]
    fn envelopes_update_on_every_third_sample() {
        // S4 with AR 31 and D1R 31: rate 62 or more, 8 steps per update.
        // The updates fall on every third sample from the third: 2, 5, 8
        // and on. The key-on reaches the envelope on sample 2, after that
        // sample's update, where AR 31 attacks at once. The first decay step
        // comes with the next update, on sample 5.
        let mut chip = Opn2::new(ChipVariant::Ym3438Cmos);
        chip.write_register(0, 0x5C, 0x1F);
        chip.write_register(0, 0x6C, 0x1F);
        chip.write_register(0, 0x8C, 0xF0);
        chip.write_register(0, 0x28, 0x80);
        let levels: Vec<u16> = (0..30)
            .map(|_| {
                chip.clock_native_sample();
                chip.core.channels[0].operators[3].envelope.attenuation
            })
            .collect();
        let expected: Vec<u16> = (0..30)
            .map(|sample| match sample {
                0..=1 => 0x3FF,
                sample => 8 * ((sample + 1) / 3 - 1),
            })
            .collect();
        assert_eq!(levels, expected);
    }

    #[test]
    fn settled_fast_path_is_bit_exact_across_all_algorithms_and_features() {
        // Compare normal Opn2 (which switches to clock_settled after 5 quiet
        // samples) against an identical Opn2 whose channels are forced through
        // the full write-latency pipeline on every single sample.
        let mut fast = Opn2::new(ChipVariant::Ym2612Discrete);
        let mut full = Opn2::new(ChipVariant::Ym2612Discrete);

        let mut seed = 0x5EED_F00Du32;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed
        };

        // Program diverse voices (all algorithms, feedback, SSG-EG, LFO, ch3
        // special & CSM) and interleave random writes with quiet settled spans.
        for block in 0..80 {
            for _ in 0..12 {
                let bank = (next() & 1) as u8;
                let reg = match next() % 11 {
                    0 => 0x22,                       // LFO
                    1 => 0x24 + (next() % 4) as u8,  // timers + ch3 mode / CSM
                    2 => 0x28,                       // key on/off
                    3 => 0x2A + (next() & 1) as u8,  // DAC
                    4 => 0x30 + (next() % 16) as u8, // DT/MUL
                    5 => 0x40 + (next() % 16) as u8, // TL
                    6 => 0x50 + (next() % 16) as u8, // KS/AR
                    7 => 0x60 + (next() % 16) as u8, // AM/D1R
                    8 => 0x70 + (next() % 16) as u8, // D2R
                    9 => 0x80 + (next() % 16) as u8, // SL/RR
                    _ => {
                        let pick = next() % 4;
                        match pick {
                            0 => 0x90 + (next() % 16) as u8, // SSG-EG
                            1 => 0xA0 + (next() % 15) as u8, // pitch + special
                            2 => 0xB0 + (next() % 3) as u8,  // FB/ALG
                            _ => 0xB4 + (next() % 3) as u8,  // pan/AMS/PMS
                        }
                    }
                };
                let val = (next() & 0xFF) as u8;
                fast.write_register(bank, reg, val);
                full.write_register(bank, reg, val);
                if next() & 3 == 0 {
                    for ch in &mut full.core.channels {
                        ch.mark_unsettled();
                    }
                    assert_eq!(fast.clock_native_sample(), full.clock_native_sample());
                }
            }
            // Let channels settle well past SETTLE_SAMPLES and verify every sample.
            for sample in 0..200 {
                for ch in &mut full.core.channels {
                    ch.mark_unsettled();
                }
                let got = fast.clock_native_sample();
                let want = full.clock_native_sample();
                assert_eq!(got, want, "block {block} sample {sample}");
            }
        }
    }

    #[test]
    fn slot_by_slot_24_step_execution_matches_whole_sample_bit_for_bit() {
        let mut whole = Opn2::new(ChipVariant::Ym2612Discrete);
        let mut slotted = Opn2::new(ChipVariant::Ym2612Discrete);

        let mut seed = 0xA11C_E501u32;
        let mut next = || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed
        };

        for block in 0..40 {
            for _ in 0..10 {
                let bank = (next() & 1) as u8;
                let reg = match next() % 11 {
                    0 => 0x22,
                    1 => 0x24 + (next() % 4) as u8,
                    2 => 0x28,
                    3 => 0x2A + (next() & 1) as u8,
                    4 => 0x30 + (next() % 16) as u8,
                    5 => 0x40 + (next() % 16) as u8,
                    6 => 0x50 + (next() % 16) as u8,
                    7 => 0x60 + (next() % 16) as u8,
                    8 => 0x70 + (next() % 16) as u8,
                    9 => 0x80 + (next() % 16) as u8,
                    _ => match next() % 4 {
                        0 => 0x90 + (next() % 16) as u8,
                        1 => 0xA0 + (next() % 15) as u8,
                        2 => 0xB0 + (next() % 3) as u8,
                        _ => 0xB4 + (next() % 3) as u8,
                    },
                };
                let val = (next() & 0xFF) as u8;
                whole.write_register(bank, reg, val);
                slotted.write_register(bank, reg, val);
            }
            for sample in 0..40 {
                let want = whole.clock_native_sample();
                for s in 1..SLOTS_PER_SAMPLE {
                    slotted.core.advance_slots_to(s);
                }
                let got = slotted.clock_native_sample();
                assert_eq!(got, want, "block {block} sample {sample}");
            }
        }
    }
}
