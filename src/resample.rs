//! Resampling from the native sample rate to a host rate.
//!
//! The chip makes one native sample every 144 master clocks. Output frame
//! `k` at host rate `R` falls at native time `k × master / (144 × R)`. The
//! resampler keeps the position between two native samples as an exact
//! integer fraction over `144 × R` and adds `master` per output frame. No
//! rounding accumulates, so any split of a render into chunks gives the
//! same samples, bit for bit, as one long render.
//!
//! Two modes are provided via [`ResampleMode`]:
//!
//! - [`ResampleMode::Linear`] (default): linear interpolation between two
//!   native samples of lookahead. Fast and exact pass-through when the host
//!   rate equals the native rate.
//! - [`ResampleMode::BandLimited`]: 32-tap Blackman-windowed sinc polyphase
//!   FIR filter (cutoff 0.40 native cycles/sample, ~21.3 kHz at the NTSC
//!   rate) to suppress aliasing on bright FM spectra and PCM streams.
//!
//! Changing the host rate keeps the current position, rescaled to the new
//! denominator and rounded down.

use crate::resample_sinc::{SINC_PHASES, SINC_TABLE, SINC_TAPS};

/// Full scale of the native output: a sum of six 9-bit channel levels.
pub(crate) const NATIVE_FULL_SCALE: f64 = 2048.0;

/// Resampling filter used by [`crate::Opn2::render_stereo_f32`] and
/// [`crate::Opn2::render_stereo_i16`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ResampleMode {
    /// Linear interpolation with two native samples of lookahead (default).
    #[default]
    Linear,
    /// 32-tap Blackman-windowed sinc polyphase filter with 64 interpolated
    /// phases, attenuating energy near native Nyquist before resampling.
    BandLimited,
}

/// The resampler's filter mode, fractional position, and native sample window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Resampler {
    pub(crate) mode: ResampleMode,
    /// The host rate the fraction is counted for, or 0 before the first
    /// render.
    pub(crate) rate_hz: u32,
    /// Sliding window of native samples.
    /// - In `Linear` mode: `history[0]` is `previous`, `history[1]` is `next`.
    /// - In `BandLimited` mode: all `SINC_TAPS` entries hold the FIR window,
    ///   centered between indices 15 and 16.
    pub(crate) history: [[i32; 2]; SINC_TAPS],
    /// The position past the current sample, in units of `1 / (144 × rate_hz)`
    /// native samples.
    pub(crate) fraction: u64,
}

impl Default for Resampler {
    fn default() -> Self {
        Self::new(ResampleMode::Linear)
    }
}

impl Resampler {
    /// A freshly primed resampler in `mode`.
    pub(crate) fn new(mode: ResampleMode) -> Self {
        Resampler {
            mode,
            rate_hz: 0,
            history: [[0; 2]; SINC_TAPS],
            fraction: 0,
        }
    }

    /// Fills `out` with `f32` frames at `rate_hz`, pulling native samples from
    /// `native` as the position passes them.
    pub(crate) fn render(
        &mut self,
        master_clock_hz: u32,
        rate_hz: u32,
        out: &mut [[f32; 2]],
        mut native: impl FnMut() -> [i32; 2],
    ) {
        self.prepare(rate_hz, &mut native);
        let denominator = denominator_for(rate_hz);
        for frame in out {
            *frame = self.sample(denominator);
            self.step(master_clock_hz, denominator, &mut native);
        }
    }

    /// Fills `out` with 16-bit PCM frames at `rate_hz` (`f32 × 32768`,
    /// rounded to nearest and clamped to `i16::MIN..=i16::MAX`), applying
    /// `post` to each `f32` frame before quantization.
    pub(crate) fn render_i16(
        &mut self,
        master_clock_hz: u32,
        rate_hz: u32,
        out: &mut [[i16; 2]],
        mut native: impl FnMut() -> [i32; 2],
        mut post: impl FnMut([f32; 2]) -> [f32; 2],
    ) {
        self.prepare(rate_hz, &mut native);
        let denominator = denominator_for(rate_hz);
        for frame in out {
            let [left, right] = post(self.sample(denominator));
            *frame = [f32_to_i16(left), f32_to_i16(right)];
            self.step(master_clock_hz, denominator, &mut native);
        }
    }

    fn prepare(&mut self, rate_hz: u32, native: &mut impl FnMut() -> [i32; 2]) {
        assert!(rate_hz > 0, "the output sample rate must be positive");
        let denominator = denominator_for(rate_hz);
        if self.rate_hz == 0 {
            self.history = [[0; 2]; SINC_TAPS];
            match self.mode {
                ResampleMode::Linear => {
                    self.history[0] = native();
                    self.history[1] = native();
                }
                ResampleMode::BandLimited => {
                    // Fill the upper half of the FIR window with the first
                    // native samples so output starts immediately at sample 0
                    // (centered at index 15).
                    let first = native();
                    for slot in &mut self.history[..SINC_TAPS / 2] {
                        *slot = first;
                    }
                    for slot in &mut self.history[SINC_TAPS / 2..] {
                        *slot = native();
                    }
                }
            }
            self.fraction = 0;
        } else if self.rate_hz != rate_hz {
            let rescaled = u128::from(self.fraction) * u128::from(denominator)
                / u128::from(denominator_for(self.rate_hz));
            self.fraction = u64::try_from(rescaled).expect("a fraction below its denominator fits");
        }
        self.rate_hz = rate_hz;
    }

    fn step(
        &mut self,
        master_clock_hz: u32,
        denominator: u64,
        native: &mut impl FnMut() -> [i32; 2],
    ) {
        self.fraction += u64::from(master_clock_hz);
        while self.fraction >= denominator {
            self.fraction -= denominator;
            match self.mode {
                ResampleMode::Linear => {
                    self.history[0] = self.history[1];
                    self.history[1] = native();
                }
                ResampleMode::BandLimited => {
                    self.history.copy_within(1.., 0);
                    self.history[SINC_TAPS - 1] = native();
                }
            }
        }
    }

    fn sample(&self, denominator: u64) -> [f32; 2] {
        let position = self.fraction as f64 / denominator as f64;
        match self.mode {
            ResampleMode::Linear => self.interpolate_linear(position),
            ResampleMode::BandLimited => self.interpolate_sinc(position),
        }
    }

    fn interpolate_linear(&self, position: f64) -> [f32; 2] {
        let mut frame = [0.0; 2];
        for (side, value) in frame.iter_mut().enumerate() {
            let from = f64::from(self.history[0][side]);
            let to = f64::from(self.history[1][side]);
            *value = ((from + (to - from) * position) / NATIVE_FULL_SCALE) as f32;
        }
        frame
    }

    fn interpolate_sinc(&self, position: f64) -> [f32; 2] {
        let scaled = position * SINC_PHASES as f64;
        let index = (scaled as usize).min(SINC_PHASES - 1);
        let alpha = scaled - index as f64;
        let row0 = &SINC_TABLE[index];
        let row1 = &SINC_TABLE[index + 1];

        let mut left = 0.0_f64;
        let mut right = 0.0_f64;
        for tap in 0..SINC_TAPS {
            let c0 = f64::from(row0[tap]);
            let c1 = f64::from(row1[tap]);
            let weight = c0 + (c1 - c0) * alpha;
            left += f64::from(self.history[tap][0]) * weight;
            right += f64::from(self.history[tap][1]) * weight;
        }
        [
            (left / NATIVE_FULL_SCALE) as f32,
            (right / NATIVE_FULL_SCALE) as f32,
        ]
    }
}

/// Converts a normalized `f32` sample (`±1.0` = `±32768`) to clamped `i16`
/// without `std::f32::round`.
fn f32_to_i16(sample: f32) -> i16 {
    let scaled = f64::from(sample) * 32768.0;
    let rounded = if scaled >= 0.0 {
        scaled + 0.5
    } else {
        scaled - 0.5
    };
    let clamped = rounded.clamp(f64::from(i16::MIN), f64::from(i16::MAX));
    clamped as i16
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
    fn band_limited_preserves_dc_and_attenuates_nyquist() {
        let mut dc = Resampler::new(ResampleMode::BandLimited);
        let mut out = [[0.0; 2]; 64];
        dc.render(7_670_454, 48_000, &mut out, || [128, -256]);
        for frame in out {
            assert!((frame[0] - 128.0 / 2048.0).abs() < 1e-6);
            assert!((frame[1] + 256.0 / 2048.0).abs() < 1e-6);
        }

        // Native Nyquist alternating +1024 / -1024 should be strongly attenuated
        // by the sinc filter compared to linear interpolation.
        let mut phase = false;
        let mut nyquist_src = || {
            phase = !phase;
            let v = if phase { 1024 } else { -1024 };
            [v, v]
        };
        let mut sinc = Resampler::new(ResampleMode::BandLimited);
        let mut sinc_out = [[0.0; 2]; 256];
        sinc.render(7_670_454, 44_100, &mut sinc_out, &mut nyquist_src);
        let sinc_peak = sinc_out[32..]
            .iter()
            .map(|f| f[0].abs())
            .fold(0.0_f32, f32::max);

        let mut phase2 = false;
        let mut lin_src = || {
            phase2 = !phase2;
            let v = if phase2 { 1024 } else { -1024 };
            [v, v]
        };
        let mut linear = Resampler::new(ResampleMode::Linear);
        let mut lin_out = [[0.0; 2]; 256];
        linear.render(7_670_454, 44_100, &mut lin_out, &mut lin_src);
        let lin_peak = lin_out[32..]
            .iter()
            .map(|f| f[0].abs())
            .fold(0.0_f32, f32::max);

        assert!(
            sinc_peak < 0.001 && lin_peak > 0.4,
            "sinc {sinc_peak} vs linear {lin_peak}"
        );
    }

    #[test]
    #[should_panic(expected = "must be positive")]
    fn a_zero_rate_is_rejected() {
        Resampler::default().render(144, 0, &mut [[0.0; 2]; 1], ramp());
    }
}
