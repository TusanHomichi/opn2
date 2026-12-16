//! Channel 3's special mode (a pitch per operator) and CSM key-on from
//! timer A.

mod common;

use common::{
    Operator, bin_amplitude, key, latencies_of, render, render_left, set_algorithm, set_operator,
    set_pitch, settle,
};
use opn2::Opn2;

/// At block 4 an F-number `f` completes `f / 4` cycles in 32768 samples.
const WINDOW: usize = 32_768;
const BLOCK: u8 = 4;

/// Each operator's total level: S1 -12 dB, S2 -18, S3 -24 and S4 -6, so
/// every operator is told apart by its level and the four sum without
/// clipping.
const LEVELS: [u8; 4] = [16, 24, 32, 8];

/// Each operator's amplitude in 9-bit output levels: the full-level peak,
/// 8168 / 32, halved for every 8 TL steps.
fn amplitude(operator: usize) -> f64 {
    255.25 / f64::from(1u32 << (LEVELS[operator] / 8))
}

/// Channel 3 with four carriers at [`LEVELS`] and its own pitch at
/// F-number 1000. The special registers give S1 400, S2 600 and S3 800,
/// following the manual's Table 2-2. The registers have settled, so a
/// key-on written next finds AR 31 on every operator.
fn channel3(mode: u8) -> Opn2 {
    let mut chip = common::chip();
    set_algorithm(&mut chip, 2, 7, 0);
    for (operator, &level) in LEVELS.iter().enumerate() {
        set_operator(
            &mut chip,
            2,
            operator,
            Operator::SINE.with_total_level(level),
        );
    }
    set_pitch(&mut chip, 2, BLOCK, 1000);
    // `$AD`/`$A9` is S1, `$AE`/`$AA` S2 and `$AC`/`$A8` S3.
    for (high, low, fnum) in [(0xAD, 0xA9, 400u16), (0xAE, 0xAA, 600), (0xAC, 0xA8, 800)] {
        let [msb, lsb] = fnum.to_be_bytes();
        chip.write_register(0, high, (BLOCK << 3) | msb);
        chip.write_register(0, low, lsb);
    }
    chip.write_register(0, 0x27, mode);
    settle(&mut chip);
    chip
}

fn spectrum(chip: &mut Opn2) -> [f64; 4] {
    let signal = render_left(chip, WINDOW);
    [100.0, 150.0, 200.0, 250.0].map(|bin| bin_amplitude(&signal, bin))
}

/// Each operator's pitch carries that operator's level.
fn assert_levels(chip: &mut Opn2) {
    for (operator, measured) in spectrum(chip).into_iter().enumerate() {
        let expected = amplitude(operator);
        assert!(
            (measured - expected).abs() < 1.0,
            "S{} at {measured:.2}, not {expected:.2}",
            operator + 1
        );
    }
}

#[test]
fn special_mode_gives_each_operator_its_own_pitch() {
    let mut chip = channel3(0x40);
    key(&mut chip, 2, 0xF);
    assert_levels(&mut chip);
}

#[test]
fn mode_3_is_special_mode_without_csm() {
    let mut chip = channel3(0xC0);
    key(&mut chip, 2, 0xF);
    assert_levels(&mut chip);
}

#[test]
fn normal_mode_plays_every_operator_at_the_channel_pitch() {
    let mut chip = channel3(0x00);
    key(&mut chip, 2, 0xF);
    let [s1, s2, s3, s4] = spectrum(&mut chip);
    assert!(s1.max(s2).max(s3) < 1.0);
    let sum: f64 = (0..4).map(amplitude).sum();
    assert!((s4 - sum).abs() < 4.0, "four in phase: {s4:.2} vs {sum:.2}");
}

#[test]
fn leaving_special_mode_restores_the_channel_pitch() {
    let mut chip = channel3(0x40);
    key(&mut chip, 2, 0xF);
    spectrum(&mut chip);
    chip.write_register(0, 0x27, 0x00);
    let [s1, _, _, s4] = spectrum(&mut chip);
    assert!(s1 < 1.0);
    assert!(s4 > 200.0, "{s4:.2}");
}

#[test]
fn only_channel_3_has_special_pitches() {
    // Channel 6 sits at the same offset in bank 1, but bank 1 has no
    // special registers and special mode leaves channel 6 alone.
    let mut chip = common::chip();
    chip.write_register(0, 0x27, 0x40);
    set_algorithm(&mut chip, 5, 7, 0);
    for operator in 0..4 {
        set_operator(&mut chip, 5, operator, Operator::SINE.with_total_level(16));
    }
    set_pitch(&mut chip, 5, BLOCK, 1000);
    chip.write_register(1, 0xAD, BLOCK << 3);
    chip.write_register(1, 0xA9, 0x90);
    settle(&mut chip);
    key(&mut chip, 5, 0xF);
    let [s1, s2, s3, s4] = spectrum(&mut chip);
    assert!(s1.max(s2).max(s3) < 1.0);
    assert!(s4 > 250.0);
}

/// Channel 3 keyed off, with timer A running at NA and `$27` mode bits.
fn csm(mode: u8, timer_a: u16) -> Opn2 {
    let mut chip = channel3(0);
    for (operator, &level) in LEVELS.iter().enumerate() {
        let fast_release = Operator {
            sustain_release: 0x0F,
            ..Operator::SINE.with_total_level(level)
        };
        set_operator(&mut chip, 2, operator, fast_release);
    }
    settle(&mut chip);
    chip.write_register(0, 0x24, u8::try_from(timer_a >> 2).expect("NA"));
    chip.write_register(0, 0x25, u8::try_from(timer_a & 3).expect("NA"));
    chip.write_register(0, 0x27, mode | 0x01);
    chip
}

#[test]
fn csm_keys_channel_3_on_at_each_timer_a_overflow() {
    // NA 24: an overflow every 1000 samples, the first at sample 999.
    // Loading timer A with CSM on keys nothing by itself: Nemesis's tests
    // found that the chip evaluates CSM only when timer A expires.
    let mut chip = csm(0x80, 24);
    let signal = render_left(&mut chip, 4000);
    assert!(
        signal[..=1000].iter().all(|&value| value == 0.0),
        "silent until the overflow is heard"
    );
    assert_ne!(signal[1001], 0.0, "heard two samples after it");
    for burst in [999, 1999, 2999] {
        let heard = signal[burst..burst + 200]
            .iter()
            .filter(|&&value| value != 0.0)
            .count();
        assert!(heard > 50, "a burst at {burst}");
        let after = &signal[burst + 600..burst + 1000];
        assert!(
            after.iter().all(|&value| value == 0.0),
            "the CSM key lasts one sample"
        );
    }
}

#[test]
fn csm_restarts_the_tone_identically_each_time() {
    // NA 25: a 999-sample period, a whole number of 3-sample envelope
    // updates, so every burst starts from the same state.
    let mut chip = csm(0x80, 25);
    let signal = render_left(&mut chip, 4000);
    assert_eq!(signal[998..1997], signal[1997..2996]);
}

#[test]
fn only_mode_2_runs_csm() {
    for mode in [0x00, 0x40, 0xC0] {
        let mut chip = csm(mode, 24);
        assert!(
            render_left(&mut chip, 4000)
                .iter()
                .all(|&value| value == 0.0),
            "mode {mode:#x}"
        );
    }
}

#[test]
fn csm_uses_the_special_pitches() {
    let mut chip = csm(0x80, 0x3FF);
    // NA 1023 overflows every sample, so the CSM key stays held.
    assert_levels(&mut chip);
}

/// Channel 3 in normal mode playing one operator alone at block 4, with the
/// special registers holding block 5, each `$A9`-style low byte written
/// `paired` right behind its high byte or a sample later. Keyed on before
/// sample 64 and run to sample 4000.
fn special_pitches_waiting(operator: usize, paired: bool) -> Opn2 {
    let mut chip = common::chip();
    set_algorithm(&mut chip, 2, 7, 0);
    for index in 0..4 {
        let patch = if index == operator {
            Operator::SINE
        } else {
            Operator::SILENT
        };
        set_operator(&mut chip, 2, index, patch);
    }
    let [msb, lsb] = 1083u16.to_be_bytes();
    set_pitch(&mut chip, 2, BLOCK, 1083);
    let mut elapsed = 0;
    for (high, low) in [(0xAD, 0xA9), (0xAE, 0xAA), (0xAC, 0xA8)] {
        chip.write_register(0, high, ((BLOCK + 1) << 3) | msb);
        if !paired {
            render(&mut chip, 1);
            elapsed += 1;
        }
        chip.write_register(0, low, lsb);
    }
    render(&mut chip, 64 - elapsed);
    key(&mut chip, 2, 0xF);
    render(&mut chip, 4000 - 64);
    chip
}

#[test]
fn a_mode_switch_is_heard_alike_however_the_special_pitches_were_written() {
    // The switch changes S1-S3's pitch with no pitch write of its own, so
    // how the special registers were written long before cannot time it.
    for operator in 0..3 {
        let [paired, split] = [true, false].map(|paired| {
            latencies_of(special_pitches_waiting(operator, paired), |chip| {
                chip.write_register(0, 0x27, 0x40);
            })
        });
        assert_eq!(paired, split, "S{}", operator + 1);
        assert!(paired[0].is_some(), "S{} hears the switch", operator + 1);
    }
}

#[test]
fn csm_holds_manual_keys_and_transitions_cleanly_between_modes() {
    // Channel 3 with S4 manually keyed on via $28 and CSM firing every 200 samples.
    // A manual key-on keeps S4 held across CSM overflows without re-triggering
    // phase or envelope; disabling CSM mid-stream drops back cleanly to normal
    // or special mode.
    let mut chip = csm(0x80, 1024 - 200);
    key(&mut chip, 2, 0x8); // manually hold S4 only
    render(&mut chip, 300);
    // S4 must stay in decay/sustain (not released by CSM ending), while S1..S3
    // burst on each Timer A overflow and release afterward.
    assert!(chip.channel_state(2).operators[3].key_on);
    let burst_phase = chip.channel_state(2).operators[3].envelope_phase;
    assert_ne!(burst_phase, opn2::EnvelopePhase::Release);

    // Switch from CSM (0x80) to special mode without CSM (0x40) while Timer A
    // keeps running: S1..S3 must fall silent and stop re-keying, while S4 stays on.
    chip.write_register(0, 0x27, 0x41);
    render(&mut chip, 1000);
    let state = chip.channel_state(2);
    for op in state.operators.iter().take(3) {
        assert_eq!(op.envelope_phase, opn2::EnvelopePhase::Release);
        assert_eq!(op.attenuation, 0x3FF);
    }
    assert_ne!(
        state.operators[3].envelope_phase,
        opn2::EnvelopePhase::Release
    );
}
