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
const INV_NATIVE_FULL_SCALE_F64: f64 = 1.0 / NATIVE_FULL_SCALE;
const INV_NATIVE_FULL_SCALE_F32: f32 = 1.0 / 2048.0;
const SINC_MASK: usize = SINC_TAPS - 1;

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
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Resampler {
    pub(crate) mode: ResampleMode,
    /// The host rate the fraction is counted for, or 0 before the first
    /// render.
    pub(crate) rate_hz: u32,
    /// Ring-buffer cursor (0..SINC_TAPS) pointing at the oldest sample in
    /// `BandLimited` mode; always 0 in `Linear` mode.
    head: u8,
    /// Native sample window (ring-indexed in `BandLimited`, `[prev, next]` in
    /// `Linear`) kept exact in `i16` (`±1554` fits easily) for state snapshots
    /// and linear interpolation.
    history: [[i16; 2]; SINC_TAPS],
    /// Doubled SoA `f32` ring buffers for branch-free, vectorizable 32-tap
    /// sinc convolution without `memmove`.
    ring_l: [f32; SINC_TAPS * 2],
    ring_r: [f32; SINC_TAPS * 2],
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
            head: 0,
            history: [[0; 2]; SINC_TAPS],
            ring_l: [0.0; SINC_TAPS * 2],
            ring_r: [0.0; SINC_TAPS * 2],
            fraction: 0,
        }
    }

    /// Reconstructs a resampler from a serialized snapshot's ordered history.
    pub(crate) fn from_state(
        mode: ResampleMode,
        rate_hz: u32,
        fraction: u64,
        history: [[i32; 2]; SINC_TAPS],
    ) -> Self {
        let mut ring_l = [0.0_f32; SINC_TAPS * 2];
        let mut ring_r = [0.0_f32; SINC_TAPS * 2];
        let mut compact = [[0i16; 2]; SINC_TAPS];
        for (i, &[l, r]) in history.iter().enumerate() {
            compact[i] = [
                l.clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16,
                r.clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16,
            ];
            let lf = compact[i][0] as f32;
            let rf = compact[i][1] as f32;
            ring_l[i] = lf;
            ring_l[i + SINC_TAPS] = lf;
            ring_r[i] = rf;
            ring_r[i + SINC_TAPS] = rf;
        }
        Resampler {
            mode,
            rate_hz,
            head: 0,
            history: compact,
            ring_l,
            ring_r,
            fraction,
        }
    }

    /// Returns the history window in chronological (oldest-first) order for
    /// state snapshots.
    pub(crate) fn ordered_history(&self) -> [[i32; 2]; SINC_TAPS] {
        match self.mode {
            ResampleMode::Linear => self.history.map(|[l, r]| [i32::from(l), i32::from(r)]),
            ResampleMode::BandLimited => {
                let head = usize::from(self.head);
                core::array::from_fn(|i| {
                    let [l, r] = self.history[(head + i) & SINC_MASK];
                    [i32::from(l), i32::from(r)]
                })
            }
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
        let inv_denom = 1.0 / denominator as f64;
        match self.mode {
            ResampleMode::Linear => {
                for frame in out {
                    let position = self.fraction as f64 * inv_denom;
                    *frame = self.interpolate_linear(position);
                    self.step_linear(master_clock_hz, denominator, &mut native);
                }
            }
            ResampleMode::BandLimited => {
                for frame in out {
                    let position = self.fraction as f64 * inv_denom;
                    *frame = self.interpolate_sinc(position);
                    self.step_sinc(master_clock_hz, denominator, &mut native);
                }
            }
        }
    }

    /// Adds `gain`-scaled resampled `f32` frames (post-processed by `post`)
    /// into `out`.
    pub(crate) fn mix_f32(
        &mut self,
        master_clock_hz: u32,
        rate_hz: u32,
        gain: f32,
        out: &mut [[f32; 2]],
        mut native: impl FnMut() -> [i32; 2],
        mut post: impl FnMut([f32; 2]) -> [f32; 2],
    ) {
        self.prepare(rate_hz, &mut native);
        let denominator = denominator_for(rate_hz);
        let inv_denom = 1.0 / denominator as f64;
        match self.mode {
            ResampleMode::Linear => {
                for frame in out {
                    let position = self.fraction as f64 * inv_denom;
                    let [l, r] = post(self.interpolate_linear(position));
                    frame[0] += l * gain;
                    frame[1] += r * gain;
                    self.step_linear(master_clock_hz, denominator, &mut native);
                }
            }
            ResampleMode::BandLimited => {
                for frame in out {
                    let position = self.fraction as f64 * inv_denom;
                    let [l, r] = post(self.interpolate_sinc(position));
                    frame[0] += l * gain;
                    frame[1] += r * gain;
                    self.step_sinc(master_clock_hz, denominator, &mut native);
                }
            }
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
        let inv_denom = 1.0 / denominator as f64;
        match self.mode {
            ResampleMode::Linear => {
                for frame in out {
                    let position = self.fraction as f64 * inv_denom;
                    let [left, right] = post(self.interpolate_linear(position));
                    *frame = [f32_to_i16(left), f32_to_i16(right)];
                    self.step_linear(master_clock_hz, denominator, &mut native);
                }
            }
            ResampleMode::BandLimited => {
                for frame in out {
                    let position = self.fraction as f64 * inv_denom;
                    let [left, right] = post(self.interpolate_sinc(position));
                    *frame = [f32_to_i16(left), f32_to_i16(right)];
                    self.step_sinc(master_clock_hz, denominator, &mut native);
                }
            }
        }
    }

    /// Saturatingly adds `gain`-scaled 16-bit PCM frames into `out`.
    pub(crate) fn mix_i16(
        &mut self,
        master_clock_hz: u32,
        rate_hz: u32,
        gain: f32,
        out: &mut [[i16; 2]],
        mut native: impl FnMut() -> [i32; 2],
        mut post: impl FnMut([f32; 2]) -> [f32; 2],
    ) {
        self.prepare(rate_hz, &mut native);
        let denominator = denominator_for(rate_hz);
        let inv_denom = 1.0 / denominator as f64;
        match self.mode {
            ResampleMode::Linear => {
                for frame in out {
                    let position = self.fraction as f64 * inv_denom;
                    let [left, right] = post(self.interpolate_linear(position));
                    frame[0] = frame[0].saturating_add(f32_to_i16(left * gain));
                    frame[1] = frame[1].saturating_add(f32_to_i16(right * gain));
                    self.step_linear(master_clock_hz, denominator, &mut native);
                }
            }
            ResampleMode::BandLimited => {
                for frame in out {
                    let position = self.fraction as f64 * inv_denom;
                    let [left, right] = post(self.interpolate_sinc(position));
                    frame[0] = frame[0].saturating_add(f32_to_i16(left * gain));
                    frame[1] = frame[1].saturating_add(f32_to_i16(right * gain));
                    self.step_sinc(master_clock_hz, denominator, &mut native);
                }
            }
        }
    }

    fn prepare(&mut self, rate_hz: u32, native: &mut impl FnMut() -> [i32; 2]) {
        assert!(rate_hz > 0, "the output sample rate must be positive");
        let denominator = denominator_for(rate_hz);
        if self.rate_hz == 0 {
            self.head = 0;
            self.history = [[0; 2]; SINC_TAPS];
            self.ring_l = [0.0; SINC_TAPS * 2];
            self.ring_r = [0.0; SINC_TAPS * 2];
            match self.mode {
                ResampleMode::Linear => {
                    let s0 = native();
                    let s1 = native();
                    self.history[0] = [s0[0] as i16, s0[1] as i16];
                    self.history[1] = [s1[0] as i16, s1[1] as i16];
                }
                ResampleMode::BandLimited => {
                    // Fill the upper half of the FIR window with the first
                    // native samples so output starts immediately at sample 0
                    // (centered at index 15).
                    let first = native();
                    for i in 0..SINC_TAPS / 2 {
                        self.set_tap(i, first);
                    }
                    for i in SINC_TAPS / 2..SINC_TAPS {
                        let sample = native();
                        self.set_tap(i, sample);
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

    #[inline]
    fn set_tap(&mut self, index: usize, sample: [i32; 2]) {
        self.history[index] = [sample[0] as i16, sample[1] as i16];
        let l = sample[0] as f32;
        let r = sample[1] as f32;
        self.ring_l[index] = l;
        self.ring_l[index + SINC_TAPS] = l;
        self.ring_r[index] = r;
        self.ring_r[index + SINC_TAPS] = r;
    }

    #[inline]
    fn step_linear(
        &mut self,
        master_clock_hz: u32,
        denominator: u64,
        native: &mut impl FnMut() -> [i32; 2],
    ) {
        self.fraction += u64::from(master_clock_hz);
        while self.fraction >= denominator {
            self.fraction -= denominator;
            let s = native();
            self.history[0] = self.history[1];
            self.history[1] = [s[0] as i16, s[1] as i16];
        }
    }

    #[inline]
    fn step_sinc(
        &mut self,
        master_clock_hz: u32,
        denominator: u64,
        native: &mut impl FnMut() -> [i32; 2],
    ) {
        self.fraction += u64::from(master_clock_hz);
        while self.fraction >= denominator {
            self.fraction -= denominator;
            let sample = native();
            let pos = usize::from(self.head);
            self.set_tap(pos, sample);
            self.head = ((pos + 1) & SINC_MASK) as u8;
        }
    }

    #[inline]
    fn interpolate_linear(&self, position: f64) -> [f32; 2] {
        let from_l = f64::from(self.history[0][0]);
        let to_l = f64::from(self.history[1][0]);
        let from_r = f64::from(self.history[0][1]);
        let to_r = f64::from(self.history[1][1]);
        [
            ((from_l + (to_l - from_l) * position) * INV_NATIVE_FULL_SCALE_F64) as f32,
            ((from_r + (to_r - from_r) * position) * INV_NATIVE_FULL_SCALE_F64) as f32,
        ]
    }

    #[inline]
    fn interpolate_sinc(&self, position: f64) -> [f32; 2] {
        let scaled = position * SINC_PHASES as f64;
        let index = (scaled as usize).min(SINC_PHASES - 1);
        let alpha = (scaled - index as f64) as f32;
        let row0 = &SINC_TABLE[index];
        let row1 = &SINC_TABLE[index + 1];

        let start = usize::from(self.head);
        let ring_l = &self.ring_l[start..start + SINC_TAPS];
        let ring_r = &self.ring_r[start..start + SINC_TAPS];

        let mut left = 0.0_f32;
        let mut right = 0.0_f32;
        for tap in 0..SINC_TAPS {
            let c0 = row0[tap];
            let weight = c0 + (row1[tap] - c0) * alpha;
            left += ring_l[tap] * weight;
            right += ring_r[tap] * weight;
        }
        [
            left * INV_NATIVE_FULL_SCALE_F32,
            right * INV_NATIVE_FULL_SCALE_F32,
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
