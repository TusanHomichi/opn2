//! Each channel's write timing, each operator slot's, and the fixed delay
//! lines that carry them.
//!
//! **Channel types (black-box measurement).** Writes timed on all six
//! channels (see [Timing](crate#timing) for the table) differ by whole
//! samples, and three numbers per channel account for every difference:
//!
//! - the `$28` key path: 2 samples to the envelopes on channels 1 and 2, 1
//!   on channels 3-6, and a sample more for the slots that take it up late
//!   (below);
//! - the FM output latch before the pan stage: 1 sample, 2 on channel 4;
//! - a delay after the pan stage: 1 sample on channels 2 and 6, none
//!   elsewhere.
//!
//! Channel 6's DAC level (`$2A`, `$2B`) takes neither the latch nor the delay
//! after the pan stage: measured on channel 6, it changes the very next
//! sample. Its pan bits do take the delay after the pan stage, as FM's do:
//! measured, a `$B6` write with the DAC on is heard a sample later, the DAC
//! alone or over FM. Which of the chip's circuits make these types is not
//! known; the measurement fixes only the samples.
//!
//! **Slots (black-box measurement).** On top of its channel's type, each
//! operator takes up some inputs a sample late. Timed on every channel and
//! slot, with the setup long drained, the late ones fit one rule. Number the
//! 24 slots in the order the chip computes them, all six channels' S1, then
//! their S3, S2 and S4 (see [`crate::channel`]), with the channels in order
//! within each group, so channel `c`'s S3 is slot `6 + c`. Each input has a
//! first slot: a write landing on a sample boundary reaches the slots from
//! there on within the sample, and the ones before it a sample later. The
//! first slot for key edges and most registers is 6, so S1 alone is late.
//! DT, MUL, TL, AM enable (`$60` bit 7) and the algorithm's modulator and
//! carrier choices use slot 14. Modulator selection uses the operator slot.
//! Carrier selection uses the accumulator slot, twelve slots later (see
//! [`crate::channel`]). AMS (`$B4` bits 5-4) and the F-number from a lone
//! `$A0` use slot 8, and an `$A0` written right after its `$A4` uses slot
//! 16. That an `$A0` lands later behind its `$A4` reads as the chip taking
//! the two writes in turn, but only that pair was measured. This model
//! gives every other write the first slot of its input whatever else was
//! written with it. DT shares MUL's slot-14 timing (measured across all 24
//! slots with detune overflow and normal-pitch writes; an earlier small
//! detune write at MUL 1 took many samples to cross a phase step and hid
//! the split). SSG remains on slot 6.
//!
//! All five envelope rate registers (AR, KS, D1R, D2R and RR) and the
//! sustain level (SL, `$80` bits 7–4) share a delay. Swept across all 24
//! slots, active-note changes to AR, KS (in attack, decay, sustain and
//! release), D1R, D2R, SL and RR all cross the same 1-sample buffered
//! slot-14 line: slots 14 and on take a write up on the sample after the
//! boundary it lands on, and slots 0–13 a sample later still. Writes to
//! `$60` leave AM enable on the scale timing (slot 14), while both nibbles
//! of `$80` (SL and RR) share the buffered rate line. Unlike `$50` (KS/AR),
//! `$80` does not ride a same-boundary `$28` key-on; because phase turns do
//! not chain (see [`crate::envelope`]), a fresh instant-attack key-on does
//! not test SL until two samples after the key edge reaches the envelope
//! (at least three samples after `$28`), past the buffered line's delay on
//! every slot.
//!
//! The envelope generator's key code also lags the phase generator's pitch
//! by one sample on every slot: one sample after [`Input::Pitch`] for a lone
//! `$A0` (2 samples on slots 0-7, 1 on slots 8-23), and one sample after
//! [`Input::PairedPitch`] for a same-boundary `$A4+$A0` pair (2 samples on
//! slots 0-15, 1 on slots 16-23). The same 1-sample lag applies to channel 3
//! special-mode pitch writes and `$27` mode switches.
//!
//! Writes of AR 24, 26 or 28 timed during an AR 14 attack at
//! key code 18, landing on each of 240 consecutive samples, fit TL's
//! slot rule applied to the value written a sample earlier: slots 14 and on
//! take a write up on the sample after the boundary it lands on, and the
//! others a sample later still. A write shows that delay where it holds
//! back an update the write would otherwise reach: on slots 14 and on when
//! it lands on an update sample, on slots 0-5 the sample before one, and on
//! slots 6-13 on either. So a key-on that reaches the envelope on the
//! sample an AR write lands on finds the old AR on every slot, as measured
//! with the key-on written two samples before the AR on channels 1 and 2,
//! whose key path takes those two samples.
//!
//! On S3 of channels 3-6 (slots 8-11) a key edge comes a sample before an
//! AR written on its own boundary, so the slot rule alone has their key-on
//! find the old AR. Black-box measurement of AR and `$28` on one boundary,
//! with no sample between them, shows that write order decides it. Written
//! after the `$28`, the AR misses those key-ons, as the rule says: with an
//! old AR of 0 or 10 and a new one of 30 or 31, they stay silent from rest
//! and from a finished release, and start low from a release under way.
//! Written before the `$28`, the AR reaches every slot's key-on, those
//! four included, with the slot fresh from power-on, fully released or
//! still releasing. The same boundary ordering holds for a paired pitch
//! write (`$A4+$A0`, or a channel 3 special-mode pair) and `$28`: on slots
//! 8-11 and 14-15 the key path is shorter than `1 + Input::PairedPitch.delay`,
//! so a paired pitch written before `$28` rides the key-on edge while one
//! written after `$28` misses it. So a `$28` right after a `$50` (KS/AR) or
//! paired pitch write on one boundary carries the KS/AR and key code it
//! finds to each key-on edge it makes ([`crate::key`]), and the slots whose
//! key path is shorter than their rate or envelope key-code path start their
//! attack with them. The other slots have taken those writes up by their key
//! edge anyway, and a later write from the boundaries since stands. That a
//! `$28` lands behind an earlier write reads, as with `$A0` behind `$A4`, as
//! the chip taking the writes in turn; no measurement covers `$50` or pitch
//! written between two `$28` writes on one boundary, and this model gives
//! the key-on the values the `$28` found. Written a sample or more before
//! the `$28`, `$50` and pitch reach every slot by its key edge.

/// The inputs an operator takes up, by the first slot that hears a write
/// within the sample it lands before (see the module notes).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Input {
    /// `$28` key edges, the CSM key, FB and SSG. These control inputs
    /// start at slot 6.
    Control,
    /// AR, KS, D1R, D2R, SL and RR start at slot 14, a sample behind TL. A
    /// key-on immediately following a `$50` write can carry KS and AR sooner.
    Rates,
    /// DT, MUL, TL, AM enable (`$60` bit 7) and algorithm routing change at
    /// slot 14. Check modulators at the operator slot and carriers at the
    /// accumulator slot.
    Scale,
    /// AMS (`$B4` bits 5-4), PMS (`$B4` bits 2-0), and the F-number and block
    /// from an `$A0` written without its `$A4`: slot 8.
    Pitch,
    /// The F-number and block from an `$A0` written right after its `$A4`
    /// on the same boundary: slot 16.
    PairedPitch,
}

impl Input {
    /// The first slot that takes up a write within the sample it lands
    /// before.
    pub(crate) const fn first_slot_index(self) -> usize {
        match self {
            Input::Control => 6,
            Input::Pitch => 8,
            Input::Rates | Input::Scale => 14,
            Input::PairedPitch => 16,
        }
    }

    /// Whether the operator in `slot` takes this input up within the sample
    /// it lands before, rather than a sample later.
    pub(crate) const fn reaches_at_once(self, slot: usize) -> bool {
        slot >= self.first_slot_index()
    }

    /// Samples from the boundary a write lands on to the first sample the
    /// operator in `slot` computes with it: none or one by the slot rule,
    /// and one more for the sample envelope rates spend waiting.
    pub(crate) const fn delay(self, slot: usize) -> usize {
        let behind = matches!(self, Input::Rates) as usize;
        behind + !self.reaches_at_once(slot) as usize
    }
}

/// How a channel's writes reach the output, in native samples.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ChannelTiming {
    /// Samples from a `$28` write to the envelopes of the slots that take
    /// control inputs at once. The others take one more.
    pub(crate) key_delay: usize,
    /// Samples the FM output latch holds a computed sample before the pan
    /// stage.
    pub(crate) fm_latch: usize,
    /// Samples the panned output waits before the DAC sum.
    pub(crate) output_delay: usize,
}

/// The longest `$28` key path: S1 on channels 1 and 2.
pub(crate) const MAX_KEY_DELAY: usize = 3;
/// The deepest FM output latch: channel 4's.
pub(crate) const MAX_FM_LATCH: usize = 2;
/// The longest delay after the pan stage: channels 2 and 6.
pub(crate) const MAX_OUTPUT_DELAY: usize = 1;

/// Channels 1..6 in order.
pub(crate) const CHANNEL_TIMING: [ChannelTiming; 6] = [
    ChannelTiming {
        key_delay: 2,
        fm_latch: 1,
        output_delay: 0,
    },
    ChannelTiming {
        key_delay: 2,
        fm_latch: 1,
        output_delay: 1,
    },
    ChannelTiming {
        key_delay: 1,
        fm_latch: 1,
        output_delay: 0,
    },
    ChannelTiming {
        key_delay: 1,
        fm_latch: 2,
        output_delay: 0,
    },
    ChannelTiming {
        key_delay: 1,
        fm_latch: 1,
        output_delay: 0,
    },
    ChannelTiming {
        key_delay: 1,
        fm_latch: 1,
        output_delay: 1,
    },
];

/// A fixed delay of up to `N` samples: each sample's value comes back out
/// `samples` samples later. A delay of 0 passes values straight through.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Delay<T, const N: usize> {
    samples: u8,
    /// The values on their way, newest first.
    held: [T; N],
}

impl<T: Copy + Default, const N: usize> Delay<T, N> {
    /// A delay of `samples`, holding defaults until real values arrive.
    ///
    /// # Panics
    ///
    /// Panics when `samples` exceeds `N`.
    pub(crate) fn new(samples: usize) -> Self {
        Self::filled(samples, T::default())
    }

    /// A delay of `samples`, holding `value` until real values arrive.
    ///
    /// # Panics
    ///
    /// Panics when `samples` exceeds `N`.
    pub(crate) fn filled(samples: usize, value: T) -> Self {
        assert!(samples <= N, "a delay of {samples} exceeds its {N} slots");
        Delay {
            samples: samples as u8,
            held: [value; N],
        }
    }

    /// The internal delay slots, newest first, for state snapshots.
    pub(crate) fn held(&self) -> &[T; N] {
        &self.held
    }

    /// Reconstructs a delay of `samples` with explicit slot contents.
    pub(crate) fn from_held(samples: usize, held: [T; N]) -> Self {
        assert!(samples <= N, "a delay of {samples} exceeds its {N} slots");
        Delay {
            samples: samples as u8,
            held,
        }
    }

    /// Takes this sample's value and returns the one from `samples` samples
    /// ago.
    #[inline]
    pub(crate) fn push(&mut self, value: T) -> T {
        match self.samples {
            0 => value,
            1 => core::mem::replace(&mut self.held[0], value),
            2 => {
                let out = self.held[1];
                self.held[1] = self.held[0];
                self.held[0] = value;
                out
            }
            n => {
                let oldest = usize::from(n - 1);
                let out = self.held[oldest];
                self.held.copy_within(..oldest, 1);
                self.held[0] = value;
                out
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_delay_returns_each_value_after_its_samples() {
        for samples in 0..=3 {
            let mut delay = Delay::<u32, 3>::new(samples);
            let out: Vec<u32> = (1..=8).map(|value| delay.push(value)).collect();
            let expected: Vec<u32> = (1..=8u32)
                .map(|value| value.saturating_sub(samples as u32))
                .collect();
            assert_eq!(out, expected, "{samples} samples");
        }
    }

    #[test]
    #[should_panic(expected = "exceeds")]
    fn a_delay_longer_than_its_slots_is_rejected() {
        Delay::<u32, 1>::new(2);
    }

    #[test]
    fn a_filled_delay_holds_its_fill_until_real_values_arrive() {
        let mut delay = Delay::<u32, 2>::filled(2, 7);
        let out: Vec<u32> = (1..=4).map(|value| delay.push(value)).collect();
        assert_eq!(out, [7, 7, 1, 2]);
    }

    #[test]
    fn ar_waits_a_sample_more_than_tls_slot_rule() {
        for slot in 0..24 {
            let late = usize::from(slot < 14);
            assert_eq!(Input::Scale.delay(slot), late, "slot {slot}");
            assert_eq!(Input::Rates.delay(slot), 1 + late, "slot {slot}");
            assert_eq!(Input::Pitch.delay(slot), usize::from(slot < 8));
            assert_eq!(Input::Control.delay(slot), usize::from(slot < 6));
        }
    }

    #[test]
    fn the_channel_types_fit_their_lines() {
        for timing in CHANNEL_TIMING {
            assert!(timing.key_delay < MAX_KEY_DELAY);
            assert!((1..=MAX_FM_LATCH).contains(&timing.fm_latch));
            assert!(timing.output_delay <= MAX_OUTPUT_DELAY);
        }
    }
}
