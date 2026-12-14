//! The eight SSG-EG shapes of the manual, heard at the output with AR 31 as
//! the manual requires, plus slow attacks and key edges at cycle boundaries.

mod common;

#[path = "ssg_eg/release.rs"]
mod release;

#[path = "ssg_eg/slow_attack.rs"]
mod slow_attack;

#[path = "ssg_eg/turnaround.rs"]
mod turnaround;

use common::{Operator, render_left, voice, window_peaks};

/// Block 5, F-number 0x400: 64 samples a cycle, so each 64-sample window
/// holds one full cycle and its peak is the envelope level.
const BLOCK: u8 = 5;
const FNUM: u16 = 0x400;
const WINDOW: usize = 64;
const WINDOWS: usize = 160;

/// The per-window envelope of S4 under an SSG-EG mode. D1R 21 at key code
/// 22 is rate 44: steps of 4 under SSG-EG, which land exactly on 0x200,
/// one decay pass in 768 samples (12 windows).
fn shape(ssg: u8) -> Vec<f64> {
    shape_with(ssg, 31, WINDOWS)
}

/// [`shape`] with an attack rate, over `windows` windows.
fn shape_with(ssg: u8, attack_rate: u8, windows: usize) -> Vec<f64> {
    let s4 = Operator {
        key_scale_attack: attack_rate,
        am_decay: 21,
        sustain_release: 0xFF,
        ssg,
        ..Operator::SINE
    };
    let mut chip = voice(
        7,
        0,
        [Operator::SILENT, Operator::SILENT, Operator::SILENT, s4],
        BLOCK,
        FNUM,
    );
    window_peaks(&render_left(&mut chip, WINDOW * windows), WINDOW)
}

/// The number of window-to-window rises (or falls) of more than 12 dB.
fn jumps(peaks: &[f64], up: bool) -> usize {
    peaks
        .windows(2)
        .filter(|pair| {
            let (from, to) = (pair[0] + 1.0, pair[1] + 1.0);
            if up { to > 4.0 * from } else { from > 4.0 * to }
        })
        .count()
}

/// The number of times the envelope climbs through half level.
fn climbs(peaks: &[f64]) -> usize {
    peaks
        .windows(2)
        .filter(|pair| pair[0] < 128.0 && pair[1] >= 128.0)
        .count()
}

#[test]
fn mode_08_repeats_the_falling_saw() {
    let peaks = shape(0x08);
    assert!(peaks[0] >= 200.0);
    assert!(jumps(&peaks, true) >= 10, "{peaks:?}");
    assert_eq!(jumps(&peaks, false), 0, "{peaks:?}");
}

#[test]
fn mode_09_falls_once_then_stays_silent() {
    let peaks = shape(0x09);
    assert!(peaks[0] >= 200.0);
    let end = peaks
        .iter()
        .position(|&peak| peak == 0.0)
        .expect("falls silent");
    assert!((8..16).contains(&end), "silent from window {end}");
    assert!(peaks[end..].iter().all(|&peak| peak == 0.0));
}

/// A rise over 12 dB at the turnaround must fall back by the next
/// window. A sawtooth instead stays loud after each large rise.
fn assert_turnaround_pulses(peaks: &[f64]) {
    let rises = jumps(peaks, true);
    assert!(rises > 0, "missing turnaround pulse: {peaks:?}");
    assert_eq!(rises, jumps(peaks, false), "{peaks:?}");
    let pulses = peaks
        .windows(3)
        .filter(|w| {
            let peak = w[1] + 1.0;
            peak > 4.0 * (w[0] + 1.0) && peak > 4.0 * (w[2] + 1.0)
        })
        .count();
    assert_eq!(rises, pulses, "unpaired turnaround pulse: {peaks:?}");
}

#[test]
fn mode_0a_alternates_falling_and_rising() {
    let peaks = shape(0x0A);
    assert_turnaround_pulses(&peaks);
    let saw = climbs(&shape(0x08));
    let triangle = climbs(&peaks);
    assert!(triangle >= 5, "{peaks:?}");
    assert!(
        saw.abs_diff(2 * triangle) <= 1,
        "a triangle period is two saw periods: {saw} vs {triangle}"
    );
}

#[test]
fn mode_0b_falls_once_then_holds_full_level() {
    let peaks = shape(0x0B);
    assert!(peaks[0] >= 200.0);
    let quiet = peaks.iter().position(|&peak| peak < 4.0).expect("falls");
    let held = peaks
        .iter()
        .position(|&peak| peak >= 254.0)
        .expect("returns to full level");
    assert!(quiet < held && held < 16, "{peaks:?}");
    assert!(peaks[held..].iter().all(|&peak| peak >= 254.0), "{peaks:?}");
}

#[test]
fn mode_0c_repeats_the_rising_saw() {
    let peaks = shape(0x0C);
    assert!(peaks[0] < 4.0, "inverted: starts quiet");
    assert!(jumps(&peaks, false) >= 10, "{peaks:?}");
    assert_eq!(jumps(&peaks, true), 0, "{peaks:?}");
}

#[test]
fn mode_0d_rises_once_then_holds_full_level() {
    let peaks = shape(0x0D);
    assert!(peaks[0] < 4.0);
    let top = peaks.iter().position(|&peak| peak >= 254.0).expect("rises");
    assert!(peaks[top..].iter().all(|&peak| peak >= 254.0), "{peaks:?}");
}

#[test]
fn mode_0e_alternates_rising_and_falling() {
    let peaks = shape(0x0E);
    assert!(peaks[0] < 4.0);
    assert_turnaround_pulses(&peaks);
    assert!(climbs(&peaks) >= 5, "{peaks:?}");
}

#[test]
fn mode_0f_rises_once_then_stays_silent() {
    let peaks = shape(0x0F);
    assert!(peaks[0] < 4.0);
    let top = peaks
        .windows(2)
        .position(|pair| pair[1] < pair[0])
        .expect("the rise ends");
    assert!(peaks[top] > 150.0, "{peaks:?}");
    assert!(
        peaks[top + 2..].iter().all(|&peak| peak == 0.0),
        "{peaks:?}"
    );
}

/// Milliseconds at the native rate for a window count.
fn milliseconds(windows: usize) -> f64 {
    (windows * WINDOW) as f64 * 1000.0 / common::native_rate()
}

#[test]
fn hold_to_silence_shapes_attack_first_with_a_slow_attack() {
    // A key-on from silence starts at 0x3FF, past the cycle end. With AR 20
    // (rate 42 here) the attack is heard rising to the peak, then the decay
    // falls to silence and stays there, for `$0F` as for `$09`. Holding
    // during the attack froze both silent.
    for ssg in [0x09, 0x0F] {
        let peaks = shape_with(ssg, 20, 400);
        let loudest = peaks.iter().copied().fold(0.0, f64::max);
        assert!(loudest > 240.0, "${ssg:02X} attacks to the peak: {peaks:?}");
        let top = peaks
            .iter()
            .position(|&peak| peak == loudest)
            .expect("the loudest window");
        assert!(
            (5.0..20.0).contains(&milliseconds(top)),
            "${ssg:02X} peaks after {:.1} ms",
            milliseconds(top)
        );
        assert!(
            peaks[..=top].windows(2).all(|pair| pair[1] >= pair[0]),
            "${ssg:02X} rises smoothly: {peaks:?}"
        );
        let silent = peaks
            .iter()
            .position(|&peak| peak == 0.0)
            .unwrap_or_else(|| panic!("${ssg:02X} falls silent: {peaks:?}"));
        assert!(
            milliseconds(silent) < 100.0,
            "${ssg:02X} silent after {:.1} ms",
            milliseconds(silent)
        );
        assert!(
            peaks[top..silent].windows(2).all(|pair| pair[1] <= pair[0]),
            "${ssg:02X} only falls after the peak: {peaks:?}"
        );
        assert!(peaks[silent..].iter().all(|&peak| peak == 0.0));
    }
}

#[test]
fn ar_31_shapes_are_unchanged_by_the_attack_rule() {
    // AR 31 ends the attack on the sample it starts, so every shape is the
    // same whichever phase the hold and loop rules wait for.
    let (falling, rising) = (shape(0x09), shape(0x0F));
    assert!(falling[0] >= 200.0 && rising[0] < 4.0);
}

/// The 16-sample windows whose peak stands more than 4 times above the
/// windows 64 samples before and after it: a transient of up to about 64
/// samples. The shapes themselves change by less than 2 times over 64
/// samples.
fn spikes(ssg: u8) -> usize {
    let s4 = Operator {
        am_decay: 21,
        sustain_release: 0xFF,
        ssg,
        ..Operator::SINE
    };
    let mut chip = voice(
        7,
        0,
        [Operator::SILENT, Operator::SILENT, Operator::SILENT, s4],
        BLOCK,
        FNUM,
    );
    let peaks = window_peaks(&render_left(&mut chip, WINDOW * WINDOWS), 16);
    peaks
        .windows(9)
        .filter(|span| span[4] > 4.0 * (span[0] + 1.0) && span[4] > 4.0 * (span[8] + 1.0))
        .count()
}

#[test]
fn alternating_shapes_emit_turnaround_transient_and_hold_shapes_do_not() {
    // At AR 31, the ALT inversion toggle flips on the update sample reaching
    // 0x200 before the loop restarts on the next sample, producing a 1-sample
    // full-level pulse at each bottom turnaround of `$0A` and `$0E` (and none
    // in the hold shapes `$0B` and `$0D`).
    for ssg in [0x0A, 0x0E] {
        assert!(spikes(ssg) >= 5, "${ssg:02X} turnaround spikes");
    }
    for ssg in [0x0B, 0x0D] {
        assert_eq!(spikes(ssg), 0, "${ssg:02X} hold has no isolated spikes");
    }
}
