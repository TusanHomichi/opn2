//! The envelope generator heard from outside: TL and SL steps, attack,
//! decay, sustain, release and key scaling.

mod common;

use common::{
    Operator, bin_amplitude, chip, decibels, key, render, render_left, set_algorithm, set_operator,
    set_pitch, sine, voice, window_peaks, write_operator_register,
};
use opn2::Opn2;

/// Block 4, F-number 640: 40 whole cycles per 8192 samples, key code 16.
const BLOCK: u8 = 4;
const FNUM: u16 = 640;
const WINDOW: usize = 8192;

fn s4_voice(s4: Operator) -> Opn2 {
    voice(
        7,
        0,
        [Operator::SILENT, Operator::SILENT, Operator::SILENT, s4],
        BLOCK,
        FNUM,
    )
}

/// The tone's level in dB against the full-level sine, after `settle`
/// samples.
fn level(s4: Operator, settle: usize) -> f64 {
    let amplitude = |patch| {
        let mut chip = s4_voice(patch);
        let signal = render_left(&mut chip, settle + WINDOW).split_off(settle);
        bin_amplitude(&signal, 40.0)
    };
    decibels(amplitude(s4) / amplitude(Operator::SINE))
}

/// Samples until the output falls silent for good, out of `limit`.
fn time_to_silence(chip: &mut Opn2, limit: usize) -> usize {
    let signal = render_left(chip, limit);
    let last = signal
        .iter()
        .rposition(|&value| value != 0.0)
        .expect("it sounded");
    assert!(last + 1 < limit, "still sounding after {limit} samples");
    last + 1
}

#[test]
fn each_total_level_step_is_three_quarters_of_a_decibel() {
    for total_level in 0..=40u8 {
        let measured = level(Operator::SINE.with_total_level(total_level), 0);
        let expected = -0.75 * f64::from(total_level);
        // Below -24 dB the tone spans fewer than 16 of the 9-bit output's
        // levels, and quantization blurs the measurement.
        let tolerance = if total_level <= 32 { 0.15 } else { 0.3 };
        assert!(
            (measured - expected).abs() < tolerance,
            "TL {total_level}: {measured:.3} dB"
        );
    }
}

#[test]
fn sustain_level_plateaus_fall_in_3_db_steps() {
    for sustain_level in 1..=8u8 {
        let s4 = Operator {
            am_decay: 24,
            sustain_release: (sustain_level << 4) | 0xF,
            ..Operator::SINE
        };
        let measured = level(s4, 4000);
        let expected = -3.0 * f64::from(sustain_level);
        assert!(
            (measured - expected).abs() < 0.3,
            "SL {sustain_level}: {measured:.3} dB"
        );
    }
}

#[test]
fn decay_rate_zero_holds_the_peak() {
    assert!(level(Operator::SINE, 20_000).abs() < 0.01);
}

#[test]
fn sustain_level_15_decays_to_silence() {
    let s4 = Operator {
        am_decay: 24,
        sustain_release: 0xFF,
        ..Operator::SINE
    };
    let time = time_to_silence(&mut s4_voice(s4), 10_000);
    assert!((1000..4000).contains(&time), "silent after {time} samples");
}

#[test]
fn sustain_rate_carries_on_past_the_plateau() {
    let held = Operator {
        am_decay: 24,
        sustain_release: 0x4F,
        ..Operator::SINE
    };
    let falling = Operator {
        sustain_rate: 20,
        ..held
    };
    assert!((level(held, 20_000) + 12.0).abs() < 0.3);
    time_to_silence(&mut s4_voice(falling), 60_000);
}

#[test]
fn release_fades_to_silence_and_stays_there() {
    let mut chip = sine(BLOCK, FNUM, 1);
    render_left(&mut chip, 1000);
    key(&mut chip, 0, 0);
    // RR 15 reaches the silence band after 126 updates of eight.
    // Allow two further updates for the key and output pipeline.
    let time = time_to_silence(&mut chip, 2000);
    assert!(time <= 3 * 128, "silent after {time} samples");
    assert!(
        render_left(&mut chip, 20_000)
            .iter()
            .all(|&value| value == 0.0)
    );
}

/// Samples from key-off to silence for a release rate.
fn release_time(block: u8, fnum: u16, key_scale: u8, release_rate: u8) -> usize {
    let s4 = Operator {
        key_scale_attack: (key_scale << 6) | 0x1F,
        sustain_release: release_rate,
        ..Operator::SINE
    };
    let mut chip = voice(
        7,
        0,
        [Operator::SILENT, Operator::SILENT, Operator::SILENT, s4],
        block,
        fnum,
    );
    render_left(&mut chip, 100);
    key(&mut chip, 0, 0);
    time_to_silence(&mut chip, 400_000)
}

#[test]
fn two_release_rate_steps_quarter_the_release_time() {
    // RR 9 and 11 at key code 30 are rates 41 and 49: four rate steps per
    // doubling, so eight steps make the release four times faster. The
    // 16-sample cycle keeps the last audible peak close to the threshold.
    let slow = release_time(7, 0x400, 0, 9) as f64;
    let fast = release_time(7, 0x400, 0, 11) as f64;
    assert!((slow / fast - 4.0).abs() < 0.15, "{slow} vs {fast}");
}

#[test]
fn key_scaling_shortens_high_notes() {
    let times: Vec<usize> = (0..4)
        .map(|key_scale| release_time(7, 0x7FF, key_scale, 5))
        .collect();
    assert!(times.windows(2).all(|pair| pair[1] < pair[0]), "{times:?}");
    let low = release_time(0, 0x100, 3, 5);
    assert_eq!(
        low,
        release_time(0, 0x100, 0, 5),
        "key code 0 adds nothing at any KS"
    );
}

/// Window peaks of an attack from silence.
fn attack(attack_rate: u8) -> Vec<f64> {
    let s4 = Operator {
        key_scale_attack: attack_rate,
        ..Operator::SINE
    };
    // Block 5, F-number 0x400 is 64 samples a cycle, one per window.
    let mut chip = voice(
        7,
        0,
        [Operator::SILENT, Operator::SILENT, Operator::SILENT, s4],
        5,
        0x400,
    );
    window_peaks(&render_left(&mut chip, 64 * 1000), 64)
}

#[test]
fn attack_rises_to_full_level_and_each_two_rate_steps_halve_it() {
    let instant = attack(31);
    assert!(instant[0] >= 254.0, "AR 31 starts at the peak");
    let mut times = Vec::new();
    for attack_rate in [10, 12] {
        let peaks = attack(attack_rate);
        assert!(
            peaks.windows(2).all(|pair| pair[1] >= pair[0]),
            "AR {attack_rate} only rises"
        );
        let full = peaks
            .iter()
            .position(|&peak| peak >= 254.0)
            .expect("reaches full level");
        times.push(full as f64);
    }
    assert!((times[0] / times[1] - 2.0).abs() < 0.2, "{times:?}");
}

#[test]
fn attack_rate_zero_never_starts() {
    assert!(attack(0).iter().all(|&peak| peak == 0.0));
}

/// `patch` on one operator of `channel`, alone, at block 4, F-number 1083
/// (key code 18), not yet keyed on.
fn lone(channel: usize, operator: usize, patch: Operator) -> Opn2 {
    let mut chip = chip();
    set_algorithm(&mut chip, channel, 7, 0);
    for index in 0..4 {
        let patch = if index == operator {
            patch
        } else {
            Operator::SILENT
        };
        set_operator(&mut chip, channel, index, patch);
    }
    set_pitch(&mut chip, channel, 4, 1083);
    chip
}

/// A note held at full level on one operator of `channel`, alone: AR 31,
/// D1R 0, SL 0, RR 15, KS 0, keyed on before sample 64 and run to sample
/// `until`.
fn held(channel: usize, operator: usize, until: usize) -> Opn2 {
    let mut chip = lone(channel, operator, Operator::SINE);
    render(&mut chip, 64);
    key(&mut chip, channel, 0xF);
    render(&mut chip, until - 64);
    chip
}

/// [`held`] to sample 7990.
fn held_at_full_level(channel: usize, operator: usize) -> Opn2 {
    held(channel, operator, 7990)
}

/// The loudest output over a window, on the left side.
fn peak(samples: &[[i32; 2]]) -> i32 {
    samples
        .iter()
        .map(|frame| frame[0].abs())
        .max()
        .expect("samples")
}

#[test]
fn re_keying_a_full_level_note_never_undershoots_full_level() {
    // A key-off and a key-on that both reach the envelope before release's
    // first step leave an attack at attenuation 0, which has nothing left
    // to attack. Every AR, 0 to 5 samples between the key-off and the
    // key-on, the key-off before samples 8000, 8001 and 8002, on every
    // channel and slot. Release takes at most two 8-step updates first, so
    // the re-keyed note keeps sounding within 1.5 dB of full level.
    for channel in 0..6 {
        for operator in 0..4 {
            let held = held_at_full_level(channel, operator);
            for attack_rate in 0..32 {
                let mut chip = held.clone();
                write_operator_register(&mut chip, channel, operator, 0x50, attack_rate);
                render(&mut chip, 10);
                for place in 0..3 {
                    for gap in 0..=5 {
                        let mut chip = chip.clone();
                        render(&mut chip, place);
                        key(&mut chip, channel, 0);
                        render(&mut chip, gap);
                        key(&mut chip, channel, 0xF);
                        let after = render(&mut chip, 300);
                        assert!(
                            peak(&after[60..]) >= 210,
                            "channel {} S{} AR {attack_rate}, key-off at {}, key-on {gap} later",
                            channel + 1,
                            operator + 1,
                            8000 + place,
                        );
                    }
                }
            }
        }
    }
}

/// Channel 1 playing S4 alone at an attack rate with KS 3, at block 4,
/// F-number 1083, run to sample 8000.
fn key_scaled(attack_rate: u8) -> Opn2 {
    let s4 = Operator {
        key_scale_attack: 0xC0 | attack_rate,
        ..Operator::SINE
    };
    let mut chip = lone(0, 3, s4);
    render(&mut chip, 8000);
    chip
}

/// How [`an_attack_slowed_at_full_level_stays_there`] lowers the rate.
#[derive(Clone, Copy, Debug)]
enum Slowdown {
    /// AR 20, on the slowed note only.
    AttackRate,
    /// Block 0, on both notes.
    Block,
}

#[test]
fn an_attack_slowed_at_full_level_stays_there() {
    // An instant attack leaves the envelope at 0, still in attack until the
    // next sample. Lowering its rate on that sample, by AR or by key code,
    // leaves a slow attack at 0, which must hold there like the instant
    // one. The key-on reaches channel 1's S4 2 samples after its write, so
    // the slowdown lands 3 samples after it. With KS 3, AR 29 is rate 63 at
    // block 4 and 60 at block 0, while AR 31 stays instant at both.
    let (slowed, instant) = (key_scaled(29), key_scaled(31));
    for slowdown in [Slowdown::AttackRate, Slowdown::Block] {
        for place in 0..3 {
            let [mut slowed, mut instant] =
                [(&slowed, true), (&instant, false)].map(|(chip, is_slowed)| {
                    let mut chip = chip.clone();
                    render(&mut chip, place);
                    key(&mut chip, 0, 0xF);
                    render(&mut chip, 3);
                    match slowdown {
                        Slowdown::AttackRate if is_slowed => {
                            write_operator_register(&mut chip, 0, 3, 0x50, 0xC0 | 20);
                        }
                        Slowdown::AttackRate => {}
                        Slowdown::Block => set_pitch(&mut chip, 0, 0, 1083),
                    }
                    chip
                });
            assert_eq!(
                render(&mut slowed, 400),
                render(&mut instant, 400),
                "{slowdown:?} after a key-on at {}",
                8000 + place
            );
        }
    }
}

#[test]
fn an_instant_attack_at_sustain_level_0_never_takes_a_decay_step() {
    // An AR 30 or 31 key-on reaches 0 at once, and at SL 0 the attack turns
    // to decay and on to sustain in the same sample, before any update can
    // step the decay. Measured on channel 1's S4: every D1R sounds as D1R 0
    // does, keyed on before samples 1024, 1025 and 1026.
    for attack_rate in [30, 31] {
        for place in 0..3 {
            let note = |decay_rate| {
                let s4 = Operator {
                    key_scale_attack: attack_rate,
                    am_decay: decay_rate,
                    ..Operator::SINE
                };
                let mut chip = lone(0, 3, s4);
                render(&mut chip, 1024 + place);
                key(&mut chip, 0, 0xF);
                render(&mut chip, 400)
            };
            let full_level = note(0);
            for decay_rate in 1..32 {
                assert!(
                    note(decay_rate) == full_level,
                    "AR {attack_rate}, D1R {decay_rate}, key-on at {}",
                    1024 + place
                );
            }
        }
    }
}

/// The samples between a key-off and the key-on that follows it in
/// [`a_re_key_keeps_only_the_release_steps_strictly_between_its_edges`].
const RE_KEY_GAPS: [usize; 6] = [2, 3, 4, 5, 8, 12];

#[test]
fn a_re_key_keeps_only_the_release_steps_strictly_between_its_edges() {
    // A note held at full level is keyed off before sample 2048, 2049 or
    // 2050 and on again each of the gaps later, at AR 0, so the re-keyed
    // attack stands still at whatever level release left. Release at RR 15
    // takes 8 steps an update, one TL step, so the note must sound as an
    // AR 31 re-key does with TL raised by the measured count of release
    // updates. The counts are the updates strictly between the two edges'
    // arrival, at each gap and write place.
    let measured: [(usize, usize, [[u8; 3]; 6]); 4] = [
        (
            0,
            0,
            [
                [0, 0, 1],
                [0, 1, 1],
                [1, 1, 1],
                [1, 1, 2],
                [2, 2, 3],
                [3, 4, 4],
            ],
        ),
        (
            0,
            3,
            [
                [1, 0, 0],
                [1, 0, 1],
                [1, 1, 1],
                [2, 1, 1],
                [3, 2, 2],
                [4, 3, 4],
            ],
        ),
        (
            3,
            1,
            [
                [0, 1, 0],
                [1, 1, 0],
                [1, 1, 1],
                [1, 2, 1],
                [2, 3, 2],
                [4, 4, 3],
            ],
        ),
        (
            5,
            2,
            [
                [0, 1, 0],
                [1, 1, 0],
                [1, 1, 1],
                [1, 2, 1],
                [2, 3, 2],
                [4, 4, 3],
            ],
        ),
    ];
    for (channel, operator, updates) in measured {
        let instant = held(channel, operator, 2048);
        let mut standing = held(channel, operator, 2008);
        write_operator_register(&mut standing, channel, operator, 0x50, 0);
        render(&mut standing, 40);
        for (gap, updates) in RE_KEY_GAPS.into_iter().zip(updates) {
            for (place, released) in updates.into_iter().enumerate() {
                let re_key = |chip: &Opn2, total_level| {
                    let mut chip = chip.clone();
                    render(&mut chip, place);
                    key(&mut chip, channel, 0);
                    write_operator_register(&mut chip, channel, operator, 0x40, total_level);
                    render(&mut chip, gap);
                    key(&mut chip, channel, 0xF);
                    render(&mut chip, 400).split_off(100)
                };
                assert!(
                    re_key(&standing, 0) == re_key(&instant, released),
                    "channel {} S{}: key-off before {}, key-on {gap} later, {released} updates",
                    channel + 1,
                    operator + 1,
                    2048 + place
                );
            }
        }
    }
}

/// The slots the lowered-SL measurement used: channel 1's S4, channel 4's
/// S2, and channel 6's S3 and S1.
const SL_SLOTS: [(usize, usize); 4] = [(0, 3), (3, 1), (5, 2), (5, 0)];

/// One measured regime of a decay with SL lowered mid-decay.
struct LoweredSl {
    name: &'static str,
    key_scale: u8,
    /// Block 7, F-number 1024 (key code 30), or block 4, F-number 1083
    /// with the phase stopped near the crest.
    high: bool,
    decay_rate: u8,
    sustain_rate: u8,
    /// The first of the 12 samples SL 1 lands before.
    first_write: usize,
    /// Whether the note still sounds 300 samples after the write.
    sounding: bool,
}

const LOWERED_SL: [LoweredSl; 3] = [
    LoweredSl {
        name: "A",
        key_scale: 0,
        high: false,
        decay_rate: 28,
        sustain_rate: 8,
        first_write: 500,
        sounding: false,
    },
    LoweredSl {
        name: "AK",
        key_scale: 3,
        high: true,
        decay_rate: 28,
        sustain_rate: 8,
        first_write: 290,
        sounding: false,
    },
    LoweredSl {
        name: "BK",
        key_scale: 3,
        high: true,
        decay_rate: 8,
        sustain_rate: 28,
        first_write: 800,
        sounding: true,
    },
];

#[test]
fn a_sustain_level_lowered_past_the_decay_leaves_it_decaying_at_d1r() {
    // Measured: an AR 31 note at SL 15 and RR 15, keyed on before sample
    // 200, with SL 1 written at each of 12 consecutive samples once the
    // decay is past attenuation 64, SL's band 1. SL is an equality with the
    // attenuation's top five bits, which the decay has passed, so it decays
    // on at D1R exactly as if SL were never written: silent 300 samples
    // later at D1R 28, still sounding at D1R 8. Taking SL as a threshold
    // would hand it to D2R at once, holding the D1R 28 notes at D2R 8 and
    // silencing the D1R 8 note at D2R 28.
    for regime in LOWERED_SL {
        for (channel, operator) in SL_SLOTS {
            let name = format!(
                "regime {}, channel {} S{}",
                regime.name,
                channel + 1,
                operator + 1
            );
            let patch = Operator {
                key_scale_attack: (regime.key_scale << 6) | 31,
                am_decay: regime.decay_rate,
                sustain_rate: regime.sustain_rate,
                sustain_release: 0xFF,
                ..Operator::SINE
            };
            let mut keyed = lone(channel, operator, patch);
            if regime.high {
                set_pitch(&mut keyed, channel, 7, 1024);
            }
            render(&mut keyed, 200);
            key(&mut keyed, channel, 0xF);
            if !regime.high {
                // A quarter cycle at F-number 1083 is about 30 samples.
                render(&mut keyed, 34);
                set_pitch(&mut keyed, channel, 0, 0);
            }
            let now = if regime.high { 200 } else { 234 };
            render(&mut keyed, regime.first_write - now);
            for j in 0..12 {
                let mut lowered = keyed.clone();
                render(&mut lowered, j);
                let mut control = lowered.clone();
                write_operator_register(&mut lowered, channel, operator, 0x80, 0x1F);
                write_operator_register(&mut control, channel, operator, 0x80, 0xFF);
                let heard = render(&mut lowered, 600);
                assert!(
                    heard[..20].iter().any(|frame| *frame != [0, 0]),
                    "{name}: the note sounds when SL lands before {}",
                    regime.first_write + j
                );
                assert!(
                    heard == render(&mut control, 600),
                    "{name}: SL 1 before {} decays on at D1R",
                    regime.first_write + j
                );
                assert_eq!(
                    heard[300..].iter().any(|frame| *frame != [0, 0]),
                    regime.sounding,
                    "{name}: sounding 300 samples after SL 1 before {}",
                    regime.first_write + j
                );
            }
        }
    }
}

/// A note on one operator of `channel` keyed on before sample 200 at block
/// 4, F-number 1083, with RR 0, whose release holds the level a key-off
/// leaves through the window: the output from sample 200 to 800 with the
/// key-off landing before `landing`.
fn keyed_off(keyed: &Opn2, channel: usize, landing: usize) -> Vec<[i32; 2]> {
    let mut chip = keyed.clone();
    let mut output = render(&mut chip, landing - 200);
    key(&mut chip, channel, 0);
    output.extend(render(&mut chip, 800 - landing));
    output
}

#[test]
fn a_key_off_reaching_an_attack_on_an_update_sample_takes_no_step() {
    // Key-offs landing at each of 12 consecutive samples, during an AR 24
    // attack (rate 50, a step every update) and during a D1R 24 decay
    // after an AR 31 key-on: at RR 0 the level each leaves holds. A key-off
    // reaching a decay on an update sample keeps that update's D1R step,
    // as measured, so it leaves the level of the two key-offs after it. A
    // key-off reaching an attack on an update sample takes no step there,
    // so it leaves the level of the two key-offs before it. Measured on
    // channel 5's S1, whose key path is 2 samples: a key-off landing on a
    // multiple of 3 reaches it on an update sample, and only those changed
    // the output against an attack step before the release.
    let attacking = Operator {
        key_scale_attack: 24,
        sustain_release: 0x00,
        ..Operator::SINE
    };
    let decaying = Operator {
        am_decay: 24,
        sustain_release: 0xF0,
        ..Operator::SINE
    };
    let landings = 260..273;
    for channel in 0..6 {
        for operator in 0..4 {
            let name = format!("channel {} S{}", channel + 1, operator + 1);
            let outputs = |patch| {
                let mut keyed = lone(channel, operator, patch);
                render(&mut keyed, 200);
                key(&mut keyed, channel, 0xF);
                landings
                    .clone()
                    .map(|landing| keyed_off(&keyed, channel, landing))
                    .collect::<Vec<_>>()
            };
            let (attack, decay) = (outputs(attacking), outputs(decaying));
            let same_as_next = |outputs: &[Vec<[i32; 2]>]| {
                outputs
                    .windows(2)
                    .map(|pair| pair[0] == pair[1])
                    .collect::<Vec<_>>()
            };
            let (attack, decay) = (same_as_next(&attack), same_as_next(&decay));
            // The levels come in groups of three landings, one per update.
            let groups = decay[..3].iter().filter(|same| !**same).count();
            assert_eq!(groups, 1, "{name}: decay levels {decay:?}");
            assert_eq!(decay[3..], decay[..decay.len() - 3], "{name}: decay levels");
            assert_eq!(
                attack[1..],
                decay[..decay.len() - 1],
                "{name}: attack levels, a landing ahead of the decay's"
            );
            if (channel, operator) == (4, 0) {
                for (index, landing) in landings.clone().enumerate().take(attack.len()) {
                    assert_eq!(
                        attack[index],
                        landing % 3 != 0,
                        "{name}: key-off before {landing} closes its group"
                    );
                }
            }
        }
    }
}
