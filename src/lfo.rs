//! The global low-frequency oscillator (`$22`): tremolo (AM) and vibrato (PM).
//!
//! A 7-bit counter advances once every `LFO_PERIODS[freq] + 1` native
//! samples, so one LFO cycle is 128 steps. Its two outputs:
//!
//! - **AM**: a triangle from 0 to 126 attenuation steps, deepest when the
//!   counter is 0. Each channel's AMS shifts it down, and only operators with
//!   their AM bit (`$60` bit 7) set receive it.
//! - **PM**: the counter's top 5 bits as 32 steps of a mirrored triangle
//!   (0..=7, 7..=0, then the same negated). Each step reads the PMS row of
//!   [`crate::tables::PM_STEPS`], which scales the F-number's top 7 bits.
//!   The offset is added, in half F-number steps, to the F-number before
//!   the block shift (see [`crate::phase`]). The magnitude is computed
//!   first and then negated, so the negative half mirrors the positive one,
//!   and the peak reaches the manual's full PMS depth.
//!
//! Clearing `$22` bit 3 holds the counter at 0 instead of freezing the
//! output. Nemesis's notes report that a disabled LFO still applies AM at a
//! fixed, deep level. At counter 0 that level is the full depth, and the
//! vibrato offset is zero.

use crate::tables::{AM_SHIFT, LFO_PERIODS, PM_STEP_SHIFT, PM_STEPS};

/// The LFO's state and its `$22` register.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Lfo {
    pub(crate) enabled: bool,
    pub(crate) frequency: u8,
    pub(crate) divider: u8,
    pub(crate) counter: u8,
}

/// The LFO outputs one native sample sees.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct LfoOutput {
    /// The AM triangle, 0..=126 attenuation steps.
    pub(crate) am: u8,
    /// The PM step, 0..=31.
    pub(crate) pm_step: u8,
}

impl Lfo {
    /// Applies a `$22` write: bit 3 enables, bits 2-0 pick the rate.
    pub(crate) fn write(&mut self, value: u8) {
        self.enabled = value & 8 != 0;
        self.frequency = value & 7;
        if !self.enabled {
            self.divider = 0;
            self.counter = 0;
        }
    }

    /// Advances the LFO by one native sample.
    #[inline]
    pub(crate) fn clock(&mut self) {
        if !self.enabled {
            return;
        }
        if self.divider >= LFO_PERIODS[usize::from(self.frequency)] {
            self.divider = 0;
            self.counter = (self.counter + 1) & 0x7F;
        } else {
            self.divider += 1;
        }
    }

    /// Advances the LFO directly by one counter step (`$21` bit 1 test mode).
    #[inline]
    pub(crate) fn clock_fast_test(&mut self) {
        if !self.enabled {
            return;
        }
        self.divider = 0;
        self.counter = (self.counter + 1) & 0x7F;
    }

    /// The outputs for the current counter value.
    #[inline]
    pub(crate) fn output(&self) -> LfoOutput {
        let am = if self.counter < 64 {
            63 - self.counter
        } else {
            self.counter - 64
        };
        LfoOutput {
            am: am << 1,
            pm_step: self.counter >> 2,
        }
    }

    /// Read-only snapshot of the LFO state.
    pub(crate) fn state(&self) -> crate::inspect::LfoState {
        let output = self.output();
        crate::inspect::LfoState {
            enabled: self.enabled,
            frequency: self.frequency,
            counter: self.counter,
            am: output.am,
            pm_step: output.pm_step,
        }
    }
}

/// The AM attenuation a channel with the given AMS applies to its
/// AM-enabled operators.
pub(crate) fn am_attenuation(lfo: LfoOutput, ams: u8) -> u16 {
    AM_SHIFT[usize::from(ams & 3)].map_or(0, |shift| u16::from(lfo.am >> shift))
}

/// The vibrato offset, in half F-number steps, for an F-number at a PM step
/// and PMS: the top 7 F-number bits times the PMS row's entry for the
/// step's place on the quarter wave. The negative half negates that
/// magnitude, so the offset is an odd function of the step.
pub(crate) fn vibrato(fnum: u16, pms: u8, pm_step: u8) -> i32 {
    let index = pm_step & 7;
    let quarter = if pm_step & 8 == 0 { index } else { 7 - index };
    let scale = PM_STEPS[usize::from(pms & 7)][usize::from(quarter)];
    let magnitude = (i32::from(fnum >> 4) * i32::from(scale)) >> PM_STEP_SHIFT;
    if pm_step & 16 == 0 {
        magnitude
    } else {
        -magnitude
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn enabled(frequency: u8) -> Lfo {
        let mut lfo = Lfo::default();
        lfo.write(8 | frequency);
        lfo
    }

    #[test]
    fn one_cycle_takes_128_steps_of_the_period() {
        for frequency in 0..8u8 {
            let mut lfo = enabled(frequency);
            let divide = u32::from(LFO_PERIODS[usize::from(frequency)]) + 1;
            let mut steps_at = Vec::new();
            for sample in 1..=128 * divide {
                let before = lfo.counter;
                lfo.clock();
                if lfo.counter != before {
                    steps_at.push(sample);
                }
            }
            let expected: Vec<u32> = (1..=128).map(|step| step * divide).collect();
            assert_eq!(steps_at, expected, "frequency {frequency}");
            assert_eq!(lfo.counter, 0, "a full cycle wraps the counter");
        }
    }

    #[test]
    fn am_triangle_is_deepest_at_counter_zero() {
        let mut lfo = Lfo::default();
        assert_eq!(lfo.output().am, 126);
        let mut values = Vec::new();
        for counter in 0..128u8 {
            lfo.counter = counter;
            values.push(lfo.output().am);
        }
        assert_eq!(values.iter().copied().max(), Some(126));
        assert_eq!(values.iter().copied().min(), Some(0));
        assert_eq!(values[63], 0);
        assert_eq!(values[64], 0);
        assert!(values[..64].windows(2).all(|pair| pair[0] > pair[1]));
        assert!(values[64..].windows(2).all(|pair| pair[0] < pair[1]));
    }

    #[test]
    fn disabling_holds_the_counter_at_zero() {
        let mut lfo = enabled(7);
        for _ in 0..1000 {
            lfo.clock();
        }
        assert_ne!(lfo.counter, 0);
        lfo.write(7);
        let held = lfo.output();
        for _ in 0..1000 {
            lfo.clock();
        }
        assert_eq!(lfo.output(), held);
        assert_eq!(
            held,
            LfoOutput {
                am: 126,
                pm_step: 0
            }
        );
    }

    #[test]
    fn ams_scales_the_triangle() {
        let deepest = LfoOutput {
            am: 126,
            pm_step: 0,
        };
        let depths: Vec<u16> = (0..4).map(|ams| am_attenuation(deepest, ams)).collect();
        assert_eq!(depths, [0, 15, 63, 126]);
    }

    #[test]
    fn vibrato_is_an_odd_symmetric_triangle() {
        for pms in 0..8u8 {
            let offsets: Vec<i32> = (0..32).map(|step| vibrato(0x7FF, pms, step)).collect();
            let quarter = [0, 1, 2, 3, 4, 5, 6, 7, 7, 6, 5, 4, 3, 2, 1, 0];
            for (step, place) in quarter.into_iter().enumerate() {
                let scale = i32::from(PM_STEPS[usize::from(pms)][place]);
                let magnitude = (127 * scale) >> PM_STEP_SHIFT;
                assert_eq!(offsets[step], magnitude, "PMS {pms} step {step}");
                assert_eq!(offsets[step + 16], -magnitude, "PMS {pms} step {step}");
            }
        }
    }

    #[test]
    fn vibrato_peaks_at_the_full_depth() {
        // PMS 7 at F-number 0x400: 24/512 of 2048 half steps is ±96, and
        // PMS 4 at 0x100: 4/512 of 512 is ±4.
        for step in [7, 8] {
            assert_eq!(vibrato(0x400, 7, step), 96);
            assert_eq!(vibrato(0x400, 7, step + 16), -96);
            assert_eq!(vibrato(0x100, 4, step), 4);
            assert_eq!(vibrato(0x100, 4, step + 16), -4);
        }
    }

    #[test]
    fn vibrato_scales_with_the_fnum_top_bits() {
        assert_eq!(
            vibrato(0x00F, 7, 7),
            0,
            "the low four bits never contribute"
        );
        assert_eq!(vibrato(0x00F, 7, 23), 0);
        assert_eq!(
            vibrato(0x010, 7, 23),
            -1,
            "the negative half mirrors the positive"
        );
        assert_eq!(vibrato(0x010, 7, 7), 1);
        assert_eq!(vibrato(0x7FF, 0, 7), 0, "PMS 0 disables vibrato");
        assert_eq!(vibrato(0x7FF, 7, 0), 0, "step 0 adds nothing");
    }
}
