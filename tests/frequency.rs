//! Pitch: the manual's frequency formula, MUL, detune and detune overflow.

mod common;

use common::{
    Operator, crossing_frequency, expected_frequency, native_rate, render_left, sine, voice,
};

/// One second of native output.
const SECOND: usize = 53_267;

fn measured(block: u8, fnum: u16, multiple: u8) -> f64 {
    let mut chip = sine(block, fnum, multiple);
    crossing_frequency(&render_left(&mut chip, SECOND), native_rate())
}

#[test]
fn tones_follow_the_manuals_formula_within_a_fifth_of_a_percent() {
    let cases = [
        (0, 0x200, 1),
        (1, 0x26A, 1),
        (3, 0x400, 1),
        (4, 0x400, 1),
        (4, 0x28F, 2),
        (5, 0x300, 0),
        (5, 0x7FF, 1),
        (6, 0x500, 3),
        (2, 0x1C5, 15),
        (7, 0x100, 1),
    ];
    for (block, fnum, multiple) in cases {
        let expected = expected_frequency(block, fnum, multiple);
        let measured = measured(block, fnum, multiple);
        let error = (measured / expected - 1.0).abs();
        assert!(
            error < 0.002,
            "block {block} fnum {fnum:#x} MUL {multiple}: {measured:.3} Hz vs {expected:.3} Hz"
        );
    }
}

#[test]
fn each_block_doubles_the_frequency() {
    let base = measured(1, 0x400, 1);
    for block in 2..=6u8 {
        let ratio = measured(block, 0x400, 1) / base;
        let expected = f64::from(1u32 << (block - 1));
        assert!(
            (ratio / expected - 1.0).abs() < 0.001,
            "block {block}: ×{ratio:.4}"
        );
    }
}

#[test]
fn multiple_scales_by_its_value_and_zero_halves() {
    let base = measured(3, 0x300, 1);
    for multiple in 0..=15u8 {
        let expected = if multiple == 0 {
            0.5
        } else {
            f64::from(multiple)
        };
        let ratio = measured(3, 0x300, multiple) / base;
        assert!(
            (ratio / expected - 1.0).abs() < 0.001,
            "MUL {multiple}: ×{ratio:.4}"
        );
    }
}

/// A sine on S4 with a detune setting.
fn detuned(block: u8, fnum: u16, detune: u8) -> f64 {
    let s4 = Operator {
        detune_multiple: (detune << 4) | 1,
        ..Operator::SINE
    };
    let mut chip = voice(
        7,
        0,
        [Operator::SILENT, Operator::SILENT, Operator::SILENT, s4],
        block,
        fnum,
    );
    crossing_frequency(&render_left(&mut chip, SECOND), native_rate())
}

#[test]
fn detune_shifts_up_and_down_by_the_manuals_steps() {
    // Block 7, F-number 0x7FF: key code 31, where the manual's Table 2-6
    // gives the largest detunes (DT 1, 2, 3 = 0.424, 0.847, 1.165 Hz at
    // 8 MHz). In phase-increment steps of `rate / 2^20` those are 8, 16 and
    // 22.
    let (block, fnum) = (7u8, 0x7FF);
    let plain = detuned(block, fnum, 0);
    let step = native_rate() / f64::from(1u32 << 20);
    for (detune, steps) in [(1u8, 8.0), (2, 16.0), (3, 22.0)] {
        let up = detuned(block, fnum, detune) - plain;
        let down = plain - detuned(block, fnum, detune + 4);
        for shift in [up, down] {
            assert!(
                (shift / step - steps).abs() < 0.5,
                "DT {detune}: {shift:.4} Hz"
            );
        }
    }
    assert!((detuned(block, fnum, 4) - plain).abs() < 0.01, "DT 4 is -0");
}

#[test]
fn negative_detune_below_zero_wraps_to_a_high_tone() {
    // F-number 0 at block 0 is key code 0. DT 7 (-3) subtracts 2 steps
    // there, and the 17-bit frequency wraps to 0x1FFFE: a tone near
    // 6658 Hz instead of silence.
    let frequency = detuned(0, 0, 7);
    let expected = native_rate() * f64::from(0x1_FFFE) / f64::from(1u32 << 20);
    assert!((expected - 6658.0).abs() < 1.0);
    assert!(
        (frequency / expected - 1.0).abs() < 0.002,
        "{frequency:.2} Hz"
    );
}
