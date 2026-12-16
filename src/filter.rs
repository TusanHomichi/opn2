//! Optional console analog output low-pass filters (`#![no_std]`).
//!
//! Real Mega Drive / Genesis consoles route the OPN2's DAC output through an
//! analog low-pass filter before the audio jack. Public board schematics and
//! hardware measurements give:
//!
//! - Model 1 (VA0–VA2): 1st-order RC low-pass around **3.39 kHz** (6 dB/oct).
//! - Model 1 (VA3–VA6): 1st-order RC low-pass around **2.84 kHz** (6 dB/oct).
//! - Model 2: steeper 2nd-order low-pass (12 dB/oct), modeled here as a
//!   2nd-order Butterworth filter at **3.39 kHz**.
//!
//! Filtering is disabled by default ([`OutputFilter::None`]) so the crate's
//! digital output remains bit-exact unless a host opts in.

use core::f64::consts::{FRAC_PI_2, PI, SQRT_2};

/// Cutoff frequency of the Mega Drive Model 1 (VA0–VA2) analog low-pass filter.
pub const MODEL1_VA0_CUTOFF_HZ: u32 = 3_390;

/// Cutoff frequency of the Mega Drive Model 1 (VA3–VA6) analog low-pass filter.
pub const MODEL1_VA3_CUTOFF_HZ: u32 = 2_840;

/// Cutoff frequency used for the 2nd-order Mega Drive Model 2 low-pass filter.
pub const MODEL2_CUTOFF_HZ: u32 = 3_390;

/// Cutoff frequency of [`OutputFilter::DcBlock`] (1st-order AC-coupling high-pass).
pub const DC_BLOCK_CUTOFF_HZ: u32 = 5;

/// Optional analog post-filter applied by [`crate::Opn2::render_stereo_f32`]
/// and [`crate::Opn2::render_stereo_i16`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum OutputFilter {
    /// Unfiltered digital output (default).
    #[default]
    None,
    /// Mega Drive Model 1 (VA0–VA2) 1st-order low-pass filter (~3.39 kHz).
    MegaDriveModel1,
    /// Mega Drive Model 1 (VA3–VA6) 1st-order low-pass filter (~2.84 kHz).
    MegaDriveModel1Va3,
    /// Mega Drive Model 2 2nd-order Butterworth low-pass filter (~3.39 kHz).
    MegaDriveModel2,
    /// Custom 1st-order RC low-pass filter at `cutoff_hz` (0 disables filtering).
    LowPass {
        /// -3 dB cutoff frequency in hertz.
        cutoff_hz: u32,
    },
    /// 1st-order AC-coupling DC blocker (~5 Hz high-pass), removing the
    /// discrete YM2612's idle `+24` ladder DC offset without coloring bass.
    DcBlock,
}

/// Stereo IIR filter state (Direct Form II transposed biquad, supporting both
/// 1st-order and 2nd-order responses without `std`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct FilterState {
    pub(crate) kind: OutputFilter,
    /// Sample rate the current filter coefficients were computed for (0 if uninitialized).
    pub(crate) rate_hz: u32,
    /// Transposed Direct Form II delay registers `[left, right]` × 2 stages.
    pub(crate) z1: [f64; 2],
    pub(crate) z2: [f64; 2],
    // Cached biquad coefficients (recomputed on rate or kind change).
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
}

impl Default for FilterState {
    fn default() -> Self {
        Self::new(OutputFilter::None)
    }
}

impl FilterState {
    pub(crate) fn new(kind: OutputFilter) -> Self {
        Self {
            kind,
            rate_hz: 0,
            z1: [0.0; 2],
            z2: [0.0; 2],
            b0: 1.0,
            b1: 0.0,
            b2: 0.0,
            a1: 0.0,
            a2: 0.0,
        }
    }

    /// Recomputes cached biquad coefficients when `rate_hz` changes.
    pub(crate) fn prepare(&mut self, rate_hz: u32) {
        if self.rate_hz == rate_hz {
            return;
        }
        self.rate_hz = rate_hz;
        self.recompute_coefficients();
    }

    pub(crate) fn recompute_coefficients(&mut self) {
        if self.rate_hz == 0 {
            self.set_bypass();
            return;
        }
        let fs = f64::from(self.rate_hz);
        match self.kind {
            OutputFilter::None | OutputFilter::LowPass { cutoff_hz: 0 } => self.set_bypass(),
            OutputFilter::MegaDriveModel1 => {
                self.set_first_order(f64::from(MODEL1_VA0_CUTOFF_HZ), fs)
            }
            OutputFilter::MegaDriveModel1Va3 => {
                self.set_first_order(f64::from(MODEL1_VA3_CUTOFF_HZ), fs)
            }
            OutputFilter::LowPass { cutoff_hz } => self.set_first_order(f64::from(cutoff_hz), fs),
            OutputFilter::MegaDriveModel2 => {
                self.set_second_order_butterworth(f64::from(MODEL2_CUTOFF_HZ), fs)
            }
            OutputFilter::DcBlock => {
                self.set_first_order_highpass(f64::from(DC_BLOCK_CUTOFF_HZ), fs)
            }
        }
    }

    fn set_bypass(&mut self) {
        self.b0 = 1.0;
        self.b1 = 0.0;
        self.b2 = 0.0;
        self.a1 = 0.0;
        self.a2 = 0.0;
    }

    /// Bilinear-transformed 1st-order RC high-pass filter (`H(s) = (s/wc) / (1 + s/wc)`).
    fn set_first_order_highpass(&mut self, cutoff_hz: f64, sample_rate_hz: f64) {
        let ratio = (cutoff_hz / sample_rate_hz).clamp(1e-6, 0.49);
        let k = tan_approx(PI * ratio);
        let norm = 1.0 / (1.0 + k);
        self.b0 = norm;
        self.b1 = -norm;
        self.b2 = 0.0;
        self.a1 = (k - 1.0) * norm;
        self.a2 = 0.0;
    }

    /// Bilinear-transformed 1st-order RC low-pass filter (`H(s) = 1 / (1 + s/wc)`).
    fn set_first_order(&mut self, cutoff_hz: f64, sample_rate_hz: f64) {
        let ratio = (cutoff_hz / sample_rate_hz).clamp(1e-6, 0.49);
        let k = tan_approx(PI * ratio);
        let norm = 1.0 / (1.0 + k);
        self.b0 = k * norm;
        self.b1 = k * norm;
        self.b2 = 0.0;
        self.a1 = (k - 1.0) * norm;
        self.a2 = 0.0;
    }

    /// Bilinear-transformed 2nd-order Butterworth low-pass (`Q = 1/sqrt(2)`).
    fn set_second_order_butterworth(&mut self, cutoff_hz: f64, sample_rate_hz: f64) {
        let ratio = (cutoff_hz / sample_rate_hz).clamp(1e-6, 0.49);
        let k = tan_approx(PI * ratio);
        let k2 = k * k;
        let norm = 1.0 / (1.0 + SQRT_2 * k + k2);
        self.b0 = k2 * norm;
        self.b1 = 2.0 * self.b0;
        self.b2 = self.b0;
        self.a1 = 2.0 * (k2 - 1.0) * norm;
        self.a2 = (1.0 - SQRT_2 * k + k2) * norm;
    }

    /// Processes one stereo frame in place.
    #[inline]
    pub(crate) fn process(&mut self, frame: [f32; 2]) -> [f32; 2] {
        if matches!(
            self.kind,
            OutputFilter::None | OutputFilter::LowPass { cutoff_hz: 0 }
        ) {
            return frame;
        }
        let mut out = [0.0_f32; 2];
        for side in 0..2 {
            let x = f64::from(frame[side]);
            let y = self.b0 * x + self.z1[side];
            self.z1[side] = self.b1 * x - self.a1 * y + self.z2[side];
            self.z2[side] = self.b2 * x - self.a2 * y;
            out[side] = y as f32;
        }
        out
    }
}

/// `#![no_std]` approximation of `tan(x)` for `x in [0, pi/2)` using
/// range reduction to `[0, pi/4]` and a [5/4] Pade continued fraction
/// (accurate to `< 1e-10` across the entire audio cutoff range).
fn tan_approx(x: f64) -> f64 {
    if x > PI * 0.25 {
        return 1.0 / tan_approx(FRAC_PI_2 - x);
    }
    let x2 = x * x;
    // Continued fraction: x / (1 - x^2 / (3 - x^2 / (5 - x^2 / (7 - x^2 / 9))))
    let d = 9.0 - x2 / 11.0;
    let d = 7.0 - x2 / d;
    let d = 5.0 - x2 / d;
    let d = 3.0 - x2 / d;
    x / (1.0 - x2 / d)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tan_approx_matches_std_tan_across_audio_range() {
        for step in 1..490 {
            let x = PI * (f64::from(step) / 1000.0);
            let approx = tan_approx(x);
            let exact = x.tan();
            let rel = (approx - exact).abs() / exact.abs().max(1.0);
            assert!(rel < 1e-9, "x={x}: approx={approx} exact={exact} rel={rel}");
        }
    }

    #[test]
    fn model1_and_model2_attenuate_at_cutoff_and_above() {
        let rate = 48_000u32;
        let measure_db = |kind: OutputFilter, freq_hz: f64| -> f64 {
            let mut filter = FilterState::new(kind);
            filter.prepare(rate);
            let mut peak = 0.0_f64;
            for n in 0..4000 {
                let x = (2.0 * PI * freq_hz * f64::from(n) / f64::from(rate)).sin() as f32;
                let [y, _] = filter.process([x, x]);
                if n >= 2000 {
                    peak = peak.max(f64::from(y.abs()));
                }
            }
            20.0 * peak.log10()
        };

        // Passband (100 Hz) stays near 0 dB.
        assert!(measure_db(OutputFilter::MegaDriveModel1, 100.0).abs() < 0.05);
        assert!(measure_db(OutputFilter::MegaDriveModel2, 100.0).abs() < 0.05);

        // At cutoff (3390 Hz), both 1st- and 2nd-order Butterworth sit at -3.01 dB.
        let m1_fc = measure_db(OutputFilter::MegaDriveModel1, 3390.0);
        let m2_fc = measure_db(OutputFilter::MegaDriveModel2, 3390.0);
        assert!((m1_fc + 3.01).abs() < 0.15, "Model 1 at fc: {m1_fc:.2} dB");
        assert!((m2_fc + 3.01).abs() < 0.15, "Model 2 at fc: {m2_fc:.2} dB");

        // Well above cutoff (13.56 kHz, 2 octaves up): Model 2 rolls off ~2x steeper than Model 1.
        let m1_hi = measure_db(OutputFilter::MegaDriveModel1, 13_560.0);
        let m2_hi = measure_db(OutputFilter::MegaDriveModel2, 13_560.0);
        assert!(
            m2_hi < m1_hi - 8.0,
            "Model 2 ({m2_hi:.2} dB) must be steeper than Model 1 ({m1_hi:.2} dB)"
        );
    }
}
