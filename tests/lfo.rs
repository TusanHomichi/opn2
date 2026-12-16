//! The LFO heard at the output: AM depth per AMS, PM depth per PMS, and
//! both switched off.

mod common;

use common::{
    Operator, crossing_frequency, decibels, native_rate, render_left, voice, window_peaks,
    write_channel_register,
};
use opn2::Opn2;

/// LFO rate 0: one counter step every 109 samples, 128 steps a cycle.
const STEP: usize = 109;
const CYCLE: usize = 128 * STEP;

/// S4 alone on channel 0 with the LFO set by `$22` and the channel's
/// AMS/PMS by `$B4`.
fn lfo_voice(lfo: u8, ams_pms: u8, s4: Operator, block: u8, fnum: u16) -> Opn2 {
    let mut chip = voice(
        7,
        0,
        [Operator::SILENT, Operator::SILENT, Operator::SILENT, s4],
        block,
        fnum,
    );
    write_channel_register(&mut chip, 0, 0xB4, 0xC0 | ams_pms);
    chip.write_register(0, 0x22, lfo);
    chip
}

/// The peak-to-trough AM depth in dB over one LFO cycle, with S4 at a
/// 64-sample cycle so each window peak is the level.
fn am_depth(lfo: u8, ams: u8, am_enabled: bool) -> f64 {
    let s4 = Operator {
        am_decay: if am_enabled { 0x80 } else { 0 },
        ..Operator::SINE
    };
    let mut chip = lfo_voice(lfo, ams << 4, s4, 5, 0x400);
    let peaks = window_peaks(&render_left(&mut chip, CYCLE), 64);
    let loudest = peaks.iter().copied().fold(0.0, f64::max);
    let quietest = peaks.iter().copied().fold(f64::MAX, f64::min);
    decibels(loudest / quietest)
}

#[test]
fn ams_gives_the_manuals_tremolo_depths() {
    // 126, 63 and 15 attenuation steps of 3/32 dB: the manual's 11.8, 5.9
    // and 1.4 dB.
    for (ams, expected) in [(1u8, 1.41), (2, 5.91), (3, 11.81)] {
        let depth = am_depth(0x08, ams, true);
        assert!((depth - expected).abs() < 0.15, "AMS {ams}: {depth:.3} dB");
    }
}

#[test]
fn am_needs_both_ams_and_the_operator_am_bit() {
    assert!(am_depth(0x08, 0, true) < 0.01);
    assert!(am_depth(0x08, 3, false) < 0.01);
}

#[test]
fn a_disabled_lfo_holds_am_at_full_depth() {
    // Nemesis's notes: with the LFO off, AM-enabled operators still sit at
    // a fixed deep attenuation.
    assert!(am_depth(0x00, 3, true) < 0.01, "no tremolo");
    let level = |am_enabled: bool| {
        let s4 = Operator {
            am_decay: if am_enabled { 0x80 } else { 0 },
            ..Operator::SINE
        };
        let mut chip = lfo_voice(0x00, 0x30, s4, 5, 0x400);
        window_peaks(&render_left(&mut chip, 64 * 10), 64)[5]
    };
    let drop = decibels(level(false) / level(true));
    assert!((drop - 11.81).abs() < 0.15, "{drop:.3} dB");
}

/// F-number 0x780 at block 5: a 34-sample cycle, so the two PM steps at
/// the triangle's peak hold about 25 cycles to time. The F-number is low
/// enough that the deepest vibrato stays inside 11 bits.
const PM_BLOCK: u8 = 5;
const PM_FNUM: u16 = 0x780;

/// The tone's frequency during PM step `first_step` and the one after it,
/// which share the triangle's peak magnitude.
fn frequency_during(pms: u8, lfo: u8, first_step: usize) -> f64 {
    frequency_at(PM_BLOCK, PM_FNUM, pms, lfo, first_step)
}

fn frequency_at(block: u8, fnum: u16, pms: u8, lfo: u8, first_step: usize) -> f64 {
    let mut chip = lfo_voice(lfo, pms, Operator::SINE, block, fnum);
    let signal = render_left(&mut chip, CYCLE);
    // A PM step lasts 4 LFO counter steps.
    let start = first_step * 4 * STEP + 8;
    let end = (first_step + 2) * 4 * STEP - 8;
    crossing_frequency(&signal[start..end], native_rate())
}

/// The manual's PMS depths in 1/512ths of the F-number at the triangle's
/// peak: 3.4, 6.7, 10, 14, 20, 40 and 80 cents.
const PEAK_DEPTH: [i32; 8] = [0, 1, 2, 3, 4, 6, 12, 24];

#[test]
fn pms_gives_vibrato_proportional_to_the_fnum() {
    // At the peak the offset is the top 7 F-number bits times the depth,
    // in half F-number steps: the full depth, the same both ways.
    let plain = common::expected_frequency(PM_BLOCK, PM_FNUM, 1);
    let halves = 2.0 * f64::from(PM_FNUM);
    for (pms, depth) in PEAK_DEPTH.into_iter().enumerate() {
        let offset = (i32::from(PM_FNUM >> 4) * depth) >> 4;
        let pms = u8::try_from(pms).expect("PMS");
        let high = frequency_during(pms, 0x08, 7);
        let low = frequency_during(pms, 0x08, 23);
        for (measured, offset) in [(high, offset), (low, -offset)] {
            let expected = plain * (halves + f64::from(offset)) / halves;
            assert!(
                (measured / expected - 1.0).abs() < 0.0002,
                "PMS {pms} offset {offset}: {measured:.4} Hz vs {expected:.4} Hz"
            );
        }
    }
}

/// The vibrato's peak excursions above and below the plain tone, in cents.
fn peak_cents(block: u8, fnum: u16, pms: u8) -> (f64, f64) {
    let plain = common::expected_frequency(block, fnum, 1);
    let cents = |step| 1200.0 * (frequency_at(block, fnum, pms, 0x08, step) / plain).log2();
    (cents(7), cents(23))
}

#[test]
fn pms_7_reaches_the_manuals_80_cents() {
    // F-number 0x400 moves ±96 of its 2048 half steps: +79.3 and -83.1
    // cents, the same offset each way.
    let (up, down) = peak_cents(7, 0x400, 7);
    assert!((79.2..79.9).contains(&up), "{up:.2} cents");
    assert!((-83.2..-82.9).contains(&down), "{down:.2} cents");
}

#[test]
fn pms_4_is_symmetric_at_a_low_fnum() {
    // F-number 0x100 moves ±4 of its 512 half steps: ±13.5 cents.
    let (up, down) = peak_cents(7, 0x100, 4);
    assert!((13.4..13.7).contains(&up), "{up:.2} cents");
    assert!((-13.7..-13.4).contains(&down), "{down:.2} cents");
}

#[test]
fn every_pms_swings_equally_both_ways_at_its_manual_depth() {
    let manual = [3.4, 6.7, 10.0, 14.0, 20.0, 40.0, 80.0];
    for (pms, cents) in (1..8u8).zip(manual) {
        let (up, down) = peak_cents(7, 0x400, pms);
        // Equal F-number offsets: the up and down frequency ratios are
        // 1 + r and 1 - r.
        let ratio_up = 2f64.powf(up / 1200.0) - 1.0;
        let ratio_down = 1.0 - 2f64.powf(down / 1200.0);
        assert!(
            (ratio_up - ratio_down).abs() < 2e-4,
            "PMS {pms}: +{up:.2} / {down:.2} cents"
        );
        assert!(
            (up / cents - 1.0).abs() < 0.06,
            "PMS {pms}: {up:.2} cents vs the manual's {cents}"
        );
    }
}

#[test]
fn vibrato_past_the_top_fnum_wraps_to_a_low_tone() {
    // The vibrato sum wraps at 12 bits, half F-number steps: 0x7F0 plus the
    // PMS 7 peak of 190 half steps wraps to 158, F-number 79.
    let measured = frequency_at(7, 0x7F0, 7, 0x08, 7);
    let expected = common::expected_frequency(7, 79, 1);
    assert!(
        (measured / expected - 1.0).abs() < 0.001,
        "{measured:.3} Hz vs {expected:.3} Hz"
    );
}

#[test]
fn a_disabled_lfo_leaves_the_pitch_alone() {
    let plain = common::expected_frequency(PM_BLOCK, PM_FNUM, 1);
    for step in [7, 23] {
        let measured = frequency_during(7, 0x00, step);
        assert!((measured / plain - 1.0).abs() < 0.0002, "{measured:.4} Hz");
    }
}

#[test]
fn changing_lfo_rate_mid_cycle_and_reenabling_updates_modulation() {
    // Start at the slowest LFO rate (0: 109 samples/step), advance partway
    // into a cycle, then switch to the fastest rate (7: 6 samples/step).
    let s4 = Operator {
        am_decay: 0x80,
        ..Operator::SINE
    };
    let mut chip = lfo_voice(0x08, 0x30, s4, 5, 0x400);
    render_left(&mut chip, 300);
    chip.write_register(0, 0x22, 0x0F); // keep enabled, switch to fastest rate
    let fast_cycle = 128 * 6;
    let peaks = window_peaks(&render_left(&mut chip, fast_cycle * 2), 64);
    let loudest = peaks.iter().copied().fold(0.0, f64::max);
    let quietest = peaks.iter().copied().fold(f64::MAX, f64::min);
    assert!(
        decibels(loudest / quietest) > 10.0,
        "fast LFO sweeps full AM depth"
    );

    // Disabling holds AM deep; re-enabling resumes sweeping from step 0.
    chip.write_register(0, 0x22, 0x07);
    let held = window_peaks(&render_left(&mut chip, 64 * 8), 64);
    let held_span = decibels(
        held.iter().copied().fold(0.0, f64::max) / held.iter().copied().fold(f64::MAX, f64::min),
    );
    assert!(held_span < 0.05, "disabled LFO holds steady: {held_span}");

    chip.write_register(0, 0x22, 0x0F);
    let resumed = window_peaks(&render_left(&mut chip, fast_cycle * 2), 64);
    let resumed_span = decibels(
        resumed.iter().copied().fold(0.0, f64::max)
            / resumed.iter().copied().fold(f64::MAX, f64::min),
    );
    assert!(resumed_span > 10.0, "re-enabled LFO sweeps again");
}
