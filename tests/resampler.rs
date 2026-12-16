//! `render_stereo_f32`: chunk-independent output, exact pass-through at the
//! native rate, and pitch preserved at host rates.

mod common;

use common::{crossing_frequency, expected_frequency, program_voice, sine, sine_operators};
use opn2::{ChipVariant, MASTER_CLOCKS_PER_SAMPLE, Opn2, OutputFilter, ResampleMode};

fn rendered(chip: &mut Opn2, rate: u32, chunks: &[usize]) -> Vec<[f32; 2]> {
    let mut out = Vec::new();
    for &chunk in chunks {
        let mut buffer = vec![[0.0; 2]; chunk];
        chip.render_stereo_f32(rate, &mut buffer);
        out.extend(buffer);
    }
    out
}

#[test]
fn chunk_boundaries_change_nothing() {
    for rate in [44_100, 48_000, 32_000, 96_000, 22_050] {
        let whole = rendered(&mut sine(4, 0x2B3, 3), rate, &[20_000]);
        let sizes = [
            1, 2, 3, 5, 8, 13, 21, 34, 55, 89, 144, 233, 377, 610, 987, 1597, 2584, 4181,
        ];
        let mut chunks: Vec<usize> = sizes.to_vec();
        chunks.push(20_000 - sizes.iter().sum::<usize>());
        let pieces = rendered(&mut sine(4, 0x2B3, 3), rate, &chunks);
        assert_eq!(pieces, whole, "{rate} Hz");
    }
}

#[test]
fn the_native_rate_passes_samples_through_exactly() {
    // A master clock of 144 × 48000 puts the native rate at 48000 Hz.
    let master = MASTER_CLOCKS_PER_SAMPLE * 48_000;
    let mut resampled = sine(4, 640, 1).with_master_clock(master);
    let mut native = resampled.clone();
    let out = rendered(&mut resampled, 48_000, &[5000]);
    for frame in out {
        let expected = native
            .clock_native_sample()
            .map(|side| side as f32 / 2048.0);
        assert_eq!(frame, expected);
    }
}

#[test]
fn f32_output_is_i16_output_over_32768() {
    let master = MASTER_CLOCKS_PER_SAMPLE * 48_000;
    let mut resampled = sine(4, 640, 1).with_master_clock(master);
    let mut wide = resampled.clone();
    for frame in rendered(&mut resampled, 48_000, &[3000]) {
        let expected = wide
            .clock_sample_i16()
            .map(|side| f32::from(side) / 32768.0);
        assert_eq!(frame, expected);
    }
}

#[test]
fn host_rates_keep_the_pitch() {
    let expected = expected_frequency(4, 0x2B3, 3);
    for rate in [44_100, 48_000, 32_000, 96_000] {
        let out = rendered(&mut sine(4, 0x2B3, 3), rate, &[rate as usize]);
        let left: Vec<f64> = out.iter().map(|frame| f64::from(frame[0])).collect();
        let measured = crossing_frequency(&left, f64::from(rate));
        assert!(
            (measured / expected - 1.0).abs() < 0.0005,
            "{rate} Hz: {measured:.3} vs {expected:.3}"
        );
    }
}

#[test]
fn a_rate_change_continues_from_the_same_point() {
    let mut chip = sine(4, 0x2B3, 3);
    rendered(&mut chip, 44_100, &[1234]);
    let out = rendered(&mut chip, 48_000, &[48_000]);
    let left: Vec<f64> = out.iter().map(|frame| f64::from(frame[0])).collect();
    let measured = crossing_frequency(&left, 48_000.0);
    let expected = expected_frequency(4, 0x2B3, 3);
    assert!(
        (measured / expected - 1.0).abs() < 0.0005,
        "{measured:.3} vs {expected:.3}"
    );
}

#[test]
fn reset_restarts_the_resampler() {
    let mut chip = sine(4, 0x2B3, 3);
    let first = rendered(&mut chip, 44_100, &[777]);
    chip.reset();
    assert!(
        rendered(&mut chip, 44_100, &[100])
            .iter()
            .all(|frame| *frame == [0.0, 0.0])
    );
    chip.reset();
    program_voice(&mut chip, 7, 0, sine_operators(3), 4, 0x2B3);
    assert_eq!(rendered(&mut chip, 44_100, &[777]), first);
}

#[test]
#[should_panic(expected = "must be positive")]
fn a_zero_output_rate_is_rejected() {
    sine(4, 640, 1).render_stereo_f32(0, &mut [[0.0; 2]; 4]);
}

#[test]
#[should_panic(expected = "must be positive")]
fn a_zero_master_clock_is_rejected() {
    let _ = Opn2::new(ChipVariant::Ym3438Cmos).with_master_clock(0);
}

#[test]
fn band_limited_chunk_boundaries_change_nothing_and_keep_pitch() {
    let expected = expected_frequency(4, 0x2B3, 3);
    for rate in [44_100, 48_000, 32_000, 96_000] {
        let mut whole_chip = sine(4, 0x2B3, 3).with_resample_mode(ResampleMode::BandLimited);
        let whole = rendered(&mut whole_chip, rate, &[20_000]);

        let mut piece_chip = sine(4, 0x2B3, 3).with_resample_mode(ResampleMode::BandLimited);
        let sizes = [1, 2, 3, 5, 8, 13, 21, 34, 55, 89, 144, 233, 377, 610, 987];
        let mut chunks: Vec<usize> = sizes.to_vec();
        chunks.push(20_000 - sizes.iter().sum::<usize>());
        let pieces = rendered(&mut piece_chip, rate, &chunks);
        assert_eq!(
            pieces, whole,
            "band-limited chunk independence at {rate} Hz"
        );

        let left: Vec<f64> = whole[256..]
            .iter()
            .map(|frame| f64::from(frame[0]))
            .collect();
        let measured = crossing_frequency(&left, f64::from(rate));
        assert!(
            (measured / expected - 1.0).abs() < 0.001,
            "band-limited {rate} Hz: {measured:.3} vs {expected:.3}"
        );
    }
}

#[test]
fn render_stereo_i16_matches_f32_scaled_for_both_modes() {
    for mode in [ResampleMode::Linear, ResampleMode::BandLimited] {
        let mut f32_chip = sine(4, 640, 2).with_resample_mode(mode);
        let mut i16_chip = f32_chip.clone();
        let mut f32_buf = vec![[0.0_f32; 2]; 2048];
        let mut i16_buf = vec![[0_i16; 2]; 2048];
        f32_chip.render_stereo_f32(48_000, &mut f32_buf);
        i16_chip.render_stereo_i16(48_000, &mut i16_buf);
        for (i, (&f, &s)) in f32_buf.iter().zip(&i16_buf).enumerate() {
            for side in 0..2 {
                let expected = (f64::from(f[side]) * 32768.0)
                    .round()
                    .clamp(f64::from(i16::MIN), f64::from(i16::MAX))
                    as i16;
                assert!(
                    s[side].abs_diff(expected) <= 1,
                    "{mode:?} frame {i} side {side}: got {}, expected {expected}",
                    s[side]
                );
            }
        }
    }
}

#[test]
fn output_filters_are_chunk_independent_and_attenuate_high_frequencies() {
    // High-frequency sine (~8.3 kHz: block 7, fnum 0x500, MUL 2) is well above
    // the 3.39 kHz Model 1 / Model 2 cutoff.
    let peak_of = |filter: OutputFilter| {
        let mut whole = sine(7, 0x500, 2)
            .with_resample_mode(ResampleMode::BandLimited)
            .with_output_filter(filter);
        let frames = rendered(&mut whole, 48_000, &[4096]);

        let mut split = sine(7, 0x500, 2)
            .with_resample_mode(ResampleMode::BandLimited)
            .with_output_filter(filter);
        let chunks = rendered(&mut split, 48_000, &[13, 37, 251, 799, 2996]);
        assert_eq!(chunks, frames, "{filter:?} chunk independence");

        frames[1024..]
            .iter()
            .map(|f| f[0].abs())
            .fold(0.0_f32, f32::max)
    };

    let unfiltered = peak_of(OutputFilter::None);
    let md1 = peak_of(OutputFilter::MegaDriveModel1);
    let md1_va3 = peak_of(OutputFilter::MegaDriveModel1Va3);
    let md2 = peak_of(OutputFilter::MegaDriveModel2);

    assert!(
        md1 < unfiltered * 0.5,
        "MD1 ({md1}) < unfiltered ({unfiltered})"
    );
    assert!(md1_va3 < md1, "MD1 VA3 ({md1_va3}) < MD1 ({md1})");
    assert!(
        md2 < md1 * 0.5,
        "2nd-order MD2 ({md2}) < 1st-order MD1 ({md1})"
    );
}

#[test]
fn dc_block_removes_discrete_ym2612_idle_offset_and_preserves_audio() {
    let mut idle = Opn2::new(ChipVariant::Ym2612Discrete).with_output_filter(OutputFilter::DcBlock);
    let frames = rendered(&mut idle, 48_000, &[24_000]);
    let tail = frames[20_000..]
        .iter()
        .map(|f| f[0].abs().max(f[1].abs()))
        .fold(0.0_f32, f32::max);
    assert!(tail < 1e-4, "idle DC offset should settle near 0: {tail}");

    // Audio passband (~440 Hz) passes at essentially unity gain and is chunk-independent.
    let mut whole = sine(4, 0x2B3, 1).with_output_filter(OutputFilter::DcBlock);
    let mut split = sine(4, 0x2B3, 1).with_output_filter(OutputFilter::DcBlock);
    let full = rendered(&mut whole, 48_000, &[4096]);
    let pieces = rendered(&mut split, 48_000, &[7, 61, 509, 1021, 2498]);
    assert_eq!(pieces, full);

    let mut dry = sine(4, 0x2B3, 1);
    let dry_frames = rendered(&mut dry, 48_000, &[4096]);
    let dc_peak = full[2048..]
        .iter()
        .map(|f| f[0].abs())
        .fold(0.0_f32, f32::max);
    let dry_peak = dry_frames[2048..]
        .iter()
        .map(|f| f[0].abs())
        .fold(0.0_f32, f32::max);
    assert!(
        (dc_peak / dry_peak - 1.0).abs() < 0.02,
        "passband gain {dc_peak} vs {dry_peak}"
    );
}

#[test]
fn mix_stereo_f32_and_i16_add_into_existing_buffers() {
    for mode in [ResampleMode::Linear, ResampleMode::BandLimited] {
        let mut ref_chip = sine(4, 0x2B3, 2)
            .with_resample_mode(mode)
            .with_output_filter(OutputFilter::MegaDriveModel1);
        let mut mix_chip = ref_chip.clone();
        let mut ref_f32 = vec![[0.0_f32; 2]; 512];
        ref_chip.render_stereo_f32(48_000, &mut ref_f32);

        let mut mix_f32 = vec![[0.25_f32, -0.5_f32]; 512];
        mix_chip.mix_stereo_f32(48_000, 0.5, &mut mix_f32[..123]);
        mix_chip.mix_stereo_f32(48_000, 0.5, &mut mix_f32[123..]);
        for (i, (&base, &mixed)) in ref_f32.iter().zip(&mix_f32).enumerate() {
            assert!(
                (mixed[0] - (0.25 + base[0] * 0.5)).abs() < 1e-6,
                "{mode:?} f32 left frame {i}"
            );
            assert!(
                (mixed[1] - (-0.5 + base[1] * 0.5)).abs() < 1e-6,
                "{mode:?} f32 right frame {i}"
            );
        }

        // i16 mixing saturates cleanly without wrapping.
        let mut sat_chip = sine(4, 0x2B3, 2).with_resample_mode(mode);
        let mut mix_i16 = vec![[i16::MAX - 10, i16::MIN + 10]; 256];
        sat_chip.mix_stereo_i16(48_000, 1.0, &mut mix_i16);
        assert!(mix_i16.iter().any(|&[l, _]| l == i16::MAX));
        assert!(mix_i16.iter().any(|&[_, r]| r == i16::MIN));
    }
}
