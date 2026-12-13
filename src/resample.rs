//! Linear resampling from the native sample rate to a host rate.
//!
//! The chip makes one native sample every 144 master clocks. Output frame
//! `k` at host rate `R` falls at native time `k × master / (144 × R)`. The
//! resampler keeps the position between two native samples as an exact
//! integer fraction over `144 × R` and adds `master` per output frame. No
//! rounding accumulates, so any split of a render into chunks gives the
//! same samples, bit for bit, as one long render.
//!
//! The resampler reads two native samples ahead of the one it is
//! interpolating from. Changing the host rate keeps the current position,
//! rescaled to the new denominator and rounded down.

/// Full scale of the native output: a sum of six 9-bit channel levels.
pub(crate) const NATIVE_FULL_SCALE: f64 = 2048.0;

/// The resampler's position and the two native samples around it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Resampler {
    /// The host rate the fraction is counted for, or 0 before the first
    /// render.
    rate_hz: u32,
    previous: [i32; 2],
    next: [i32; 2],
    /// The position past `previous`, in units of `1 / (144 × rate_hz)`
    /// native samples.
    fraction: u64,
}

impl Resampler {
    /// Fills `out` with frames at `rate_hz`, pulling native samples from
    /// `native` as the position passes them.
    pub(crate) fn render(
        &mut self,
        master_clock_hz: u32,
        rate_hz: u32,
        out: &mut [[f32; 2]],
        mut native: impl FnMut() -> [i32; 2],
    ) {
        assert!(rate_hz > 0, "the output sample rate must be positive");
        let denominator = denominator_for(rate_hz);
        if self.rate_hz == 0 {
            self.previous = native();
            self.next = native();
            self.fraction = 0;
        } else if self.rate_hz != rate_hz {
            let rescaled = u128::from(self.fraction) * u128::from(denominator)
                / u128::from(denominator_for(self.rate_hz));
            self.fraction = u64::try_from(rescaled).expect("a fraction below its denominator fits");
        }
        self.rate_hz = rate_hz;
        for frame in out {
            *frame = self.interpolate(denominator);
            self.fraction += u64::from(master_clock_hz);
            while self.fraction >= denominator {
                self.fraction -= denominator;
                self.previous = self.next;
                self.next = native();
            }
        }
    }

    fn interpolate(&self, denominator: u64) -> [f32; 2] {
        let position = self.fraction as f64 / denominator as f64;
        let mut frame = [0.0; 2];
        for (side, value) in frame.iter_mut().enumerate() {
            let from = f64::from(self.previous[side]);
            let to = f64::from(self.next[side]);
            *value = ((to - from).mul_add(position, from) / NATIVE_FULL_SCALE) as f32;
        }
        frame
    }
}

/// The fraction denominator for a host rate: `144 × rate`.
fn denominator_for(rate_hz: u32) -> u64 {
    u64::from(crate::MASTER_CLOCKS_PER_SAMPLE) * u64::from(rate_hz)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A native source counting up by one per sample on both sides.
    fn ramp() -> impl FnMut() -> [i32; 2] {
        let mut value = 0;
        move || {
            value += 1;
            [value, -value]
        }
    }

    #[test]
    fn matching_rates_pass_native_samples_through() {
        let mut resampler = Resampler::default();
        let mut out = [[0.0; 2]; 4];
        resampler.render(144 * 1000, 1000, &mut out, ramp());
        let expected: Vec<[f32; 2]> = (1..=4)
            .map(|n| [n as f32 / 2048.0, -n as f32 / 2048.0])
            .collect();
        assert_eq!(out.to_vec(), expected);
    }

    #[test]
    fn half_rate_output_interpolates_midpoints() {
        let mut resampler = Resampler::default();
        let mut out = [[0.0; 2]; 3];
        resampler.render(144 * 1000, 2000, &mut out, ramp());
        let left: Vec<f32> = out.iter().map(|frame| frame[0] * 2048.0).collect();
        assert_eq!(left, [1.0, 1.5, 2.0]);
    }

    #[test]
    fn a_rate_change_keeps_the_position() {
        let mut resampler = Resampler::default();
        let mut source = ramp();
        let mut out = [[0.0; 2]; 1];
        resampler.render(144 * 1000, 2000, &mut out, &mut source);
        let mut out = [[0.0; 2]; 2];
        resampler.render(144 * 1000, 4000, &mut out, &mut source);
        let left: Vec<f32> = out.iter().map(|frame| frame[0] * 2048.0).collect();
        assert_eq!(left, [1.5, 1.75]);
    }

    #[test]
    #[should_panic(expected = "must be positive")]
    fn a_zero_rate_is_rejected() {
        Resampler::default().render(144, 0, &mut [[0.0; 2]; 1], ramp());
    }
}
