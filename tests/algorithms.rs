//! The eight algorithms of the manual's Figure 2-3, operator 1 feedback and
//! the channel's output clipping, all observed from the output alone.

mod common;

use common::{Operator, bin_amplitude, key, render, render_left, voice};

/// For each algorithm, the operators that modulate each operator (bit 0 is
/// S1), transcribed from the manual's Figure 2-3.
const FIGURE_2_3: [[u8; 4]; 8] = [
    [0, 0b0001, 0b0010, 0b0100],
    [0, 0, 0b0011, 0b0100],
    [0, 0, 0b0010, 0b0101],
    [0, 0b0001, 0, 0b0110],
    [0, 0b0001, 0, 0b0100],
    [0, 0b0001, 0b0001, 0b0001],
    [0, 0b0001, 0, 0],
    [0, 0, 0, 0],
];

/// Figure 2-3's carriers.
const CARRIERS: [u8; 8] = [
    0b1000, 0b1000, 0b1000, 0b1000, 0b1010, 0b1110, 0b1110, 0b1111,
];

/// Block 4, F-number 640: phase increment 5120 = 40 × 2^20 / 8192, so a
/// MUL 1 sine completes exactly 40 cycles in an 8192-sample window.
const BLOCK: u8 = 4;
const FNUM: u16 = 640;
const WINDOW: usize = 8192;
const SETTLE: usize = 64;

/// Renders channel 0 with the given operators loud (MUL from `multiples`)
/// and the rest silent, and returns one settled analysis window.
fn play(algorithm: u8, loud: u8, total_level: u8, multiples: [u8; 4]) -> Vec<f64> {
    let operators = std::array::from_fn(|index| {
        let level = if loud & (1 << index) != 0 {
            total_level
        } else {
            0x7F
        };
        Operator::SINE
            .with_multiple(multiples[index])
            .with_total_level(level)
    });
    let mut chip = voice(algorithm, 0, operators, BLOCK, FNUM);
    render_left(&mut chip, SETTLE + WINDOW).split_off(SETTLE)
}

fn is_silent(signal: &[f64]) -> bool {
    signal.iter().all(|&value| value == 0.0)
}

#[test]
fn carriers_are_the_operators_heard_alone() {
    for algorithm in 0..8u8 {
        let heard = (0..4)
            .filter(|&operator| !is_silent(&play(algorithm, 1 << operator, 0, [1; 4])))
            .fold(0u8, |set, operator| set | (1 << operator));
        assert_eq!(
            heard,
            CARRIERS[usize::from(algorithm)],
            "algorithm {algorithm}"
        );
    }
}

#[test]
fn every_algorithm_sounds_each_carrier_at_full_level() {
    // With only the carriers loud, each at its own MUL, every carrier's
    // tone appears at its full level and the silent modulators add nothing.
    for algorithm in 0..8u8 {
        let carriers = CARRIERS[usize::from(algorithm)];
        let multiples = [1, 2, 3, 4];
        let signal = play(algorithm, carriers, 16, multiples);
        for (operator, &multiple) in multiples.iter().enumerate() {
            let amplitude = bin_amplitude(&signal, 40.0 * f64::from(multiple));
            let carrier = carriers & (1 << operator) != 0;
            if carrier {
                // TL 16 is -12 dB, so four carriers cannot clip: 2042 of
                // 8168 each, 63.8 in 9-bit levels.
                assert!(
                    (amplitude - 63.8).abs() < 1.5,
                    "algorithm {algorithm} S{}: {amplitude:.2}",
                    operator + 1
                );
            } else {
                assert!(
                    amplitude < 1.0,
                    "algorithm {algorithm} S{}: {amplitude:.2}",
                    operator + 1
                );
            }
        }
    }
}

#[test]
fn direct_links_into_carriers_make_sidebands() {
    // A modulator at 4f on a carrier at f puts energy at 3f and 5f. Two
    // unlinked operators make only their own tones.
    for algorithm in 0..8u8 {
        let links = FIGURE_2_3[usize::from(algorithm)];
        let carriers = CARRIERS[usize::from(algorithm)];
        for low in 0..4 {
            for high in 0..4 {
                if low == high {
                    continue;
                }
                let mut multiples = [1; 4];
                multiples[high] = 4;
                let signal = play(algorithm, (1 << low) | (1 << high), 0x20, multiples);
                let sidebands = bin_amplitude(&signal, 120.0) + bin_amplitude(&signal, 200.0);
                let linked_into_carrier = |source: usize, target: usize| {
                    links[target] & (1 << source) != 0 && carriers & (1 << target) != 0
                };
                let expected = linked_into_carrier(low, high) || linked_into_carrier(high, low);
                assert_eq!(
                    sidebands > 2.0,
                    expected,
                    "algorithm {algorithm}, S{} and S{}: sidebands {sidebands:.2}",
                    low + 1,
                    high + 1
                );
            }
        }
    }
}

#[test]
fn modulators_are_heard_only_through_their_targets() {
    for algorithm in 0..8u8 {
        let links = FIGURE_2_3[usize::from(algorithm)];
        let carriers = CARRIERS[usize::from(algorithm)];
        for source in (0..4).filter(|&operator| carriers & (1 << operator) == 0) {
            let targets = (0..4)
                .filter(|&target| links[target] & (1 << source) != 0)
                .fold(0u8, |set, target| set | (1 << target));
            assert_ne!(
                targets,
                0,
                "algorithm {algorithm}: S{} modulates something",
                source + 1
            );
            let others = 0xF & !(1 << source);
            let multiples = [1, 2, 3, 4];
            let without = play(algorithm, others, 0x10, multiples);
            let with = play(algorithm, 0xF, 0x10, multiples);
            assert_ne!(
                with,
                without,
                "algorithm {algorithm}: S{} is heard",
                source + 1
            );
            let unreached = others & !targets;
            let without = play(algorithm, unreached, 0x10, multiples);
            let with = play(algorithm, unreached | (1 << source), 0x10, multiples);
            assert_eq!(
                with,
                without,
                "algorithm {algorithm}: S{} has no other path",
                source + 1
            );
        }
    }
}

/// A feedback-only S1 tone's spectrum: its centroid in harmonics, and the
/// share of its power that falls on harmonics at all.
fn feedback_spectrum(feedback: u8) -> (f64, f64) {
    let s1 = Operator::SINE;
    let silent = Operator::SILENT;
    let mut chip = voice(7, feedback, [s1, silent, silent, silent], BLOCK, FNUM);
    let signal = render_left(&mut chip, SETTLE + WINDOW).split_off(SETTLE);
    assert!(
        signal.iter().all(|value| value.abs() <= 256.0),
        "FB {feedback} stays in range"
    );
    let power: Vec<f64> = (1..=WINDOW / 4)
        .map(|bin| bin_amplitude(&signal, bin as f64).powi(2))
        .collect();
    let total: f64 = power.iter().sum();
    let centroid = power
        .iter()
        .enumerate()
        .map(|(index, p)| (index + 1) as f64 * p)
        .sum::<f64>()
        / total;
    let harmonic: f64 = power.iter().skip(39).step_by(40).sum();
    (centroid / 40.0, harmonic / total)
}

#[test]
fn feedback_spreads_the_spectrum_monotonically() {
    // The manual's Table 2-3 gives phase deviations from π/16 (FB 1) to 4π
    // (FB 7). Each step pushes power up the spectrum. From FB 6 the tone
    // stops being periodic, which is the noise FB 7 is used for.
    let spectra: Vec<(f64, f64)> = (0..8).map(feedback_spectrum).collect();
    let centroids: Vec<f64> = spectra.iter().map(|&(centroid, _)| centroid).collect();
    assert!(
        (centroids[0] - 1.0).abs() < 1e-3,
        "FB 0 is a pure sine: {spectra:?}"
    );
    for pair in centroids.windows(2) {
        assert!(pair[1] > pair[0], "{spectra:?}");
    }
    assert!(
        spectra[..=5].iter().all(|&(_, harmonic)| harmonic > 0.99),
        "{spectra:?}"
    );
    assert!(spectra[7].1 < 0.5, "FB 7 is mostly noise: {spectra:?}");
}

#[test]
fn feedback_1_is_a_light_touch() {
    // π/16 of phase deviation gives a second harmonic near β/2 = 10% of
    // the fundamental's amplitude.
    let s1 = Operator::SINE;
    let silent = Operator::SILENT;
    let mut chip = voice(7, 1, [s1, silent, silent, silent], BLOCK, FNUM);
    let signal = render_left(&mut chip, SETTLE + WINDOW).split_off(SETTLE);
    let ratio = bin_amplitude(&signal, 80.0) / bin_amplitude(&signal, 40.0);
    assert!(
        (0.05..0.15).contains(&ratio),
        "second harmonic at {ratio:.3}"
    );
}

#[test]
fn four_loud_carriers_clip_at_the_9_bit_limits() {
    let mut chip = voice(7, 0, [Operator::SINE; 4], BLOCK, FNUM);
    let signal = render_left(&mut chip, WINDOW);
    let peak = signal.iter().copied().fold(f64::MIN, f64::max);
    let trough = signal.iter().copied().fold(f64::MAX, f64::min);
    assert_eq!((peak, trough), (255.0, -256.0));
    let clipped = signal.iter().filter(|value| value.abs() >= 255.0).count();
    assert!(clipped > WINDOW / 4, "only {clipped} samples clipped");
}

/// Renders a window of channel 0 with `operators`, the carriers outside
/// `soloed` silenced by TL 127. A silenced carrier modulates nothing, so the
/// others sound as they do together.
fn soloing(algorithm: u8, operators: [Operator; 4], soloed: u8) -> Vec<f64> {
    let carriers = CARRIERS[usize::from(algorithm)];
    let operators = std::array::from_fn(|index| {
        let bit = 1 << index;
        if carriers & bit != 0 && soloed & bit == 0 {
            operators[index].with_total_level(0x7F)
        } else {
            operators[index]
        }
    });
    let mut chip = voice(algorithm, 0, operators, BLOCK, FNUM);
    render_left(&mut chip, SETTLE + WINDOW).split_off(SETTLE)
}

#[test]
fn a_multi_carrier_channel_is_the_sum_of_its_soloed_carriers() {
    // Each carrier is cut to its 9-bit level before the channel adds it, so
    // an unclipped channel reads the exact sum of its carriers heard alone.
    // Cutting the 14-bit sum instead reads up to one step per extra carrier
    // higher.
    let operators = [(1, 20), (2, 22), (3, 20), (5, 24)].map(|(multiple, level)| {
        Operator::SINE
            .with_multiple(multiple)
            .with_total_level(level)
    });
    for algorithm in 4..8u8 {
        let carriers = CARRIERS[usize::from(algorithm)];
        let together = soloing(algorithm, operators, carriers);
        let soloed: Vec<Vec<f64>> = (0..4)
            .filter(|&index| carriers & (1 << index) != 0)
            .map(|index| soloing(algorithm, operators, 1 << index))
            .collect();
        let sum: Vec<f64> = (0..WINDOW)
            .map(|sample| soloed.iter().map(|signal| signal[sample]).sum())
            .collect();
        assert!(
            together.iter().all(|value| value.abs() < 255.0),
            "algorithm {algorithm} stays unclipped"
        );
        assert_eq!(together, sum, "algorithm {algorithm}");
    }
}

/// Algorithm 7 with S1, S2 and S3 at full level, S2 keyed half a cycle after
/// the other two, and the carriers outside `soloed` silenced.
fn overloaded(soloed: u8) -> Vec<f64> {
    let operators = std::array::from_fn(|index| {
        if index < 3 && soloed & (1 << index) != 0 {
            Operator::SINE
        } else {
            Operator::SILENT
        }
    });
    let mut chip = common::chip();
    common::program_voice(&mut chip, 7, 0, operators, BLOCK, FNUM);
    key(&mut chip, 0, 0b0101);
    render(&mut chip, 102);
    key(&mut chip, 0, 0b0111);
    render_left(&mut chip, SETTLE + WINDOW).split_off(SETTLE)
}

#[test]
fn overloaded_carriers_clip_after_each_addition_in_compute_order() {
    // S1 and S3 in phase overload together and clip before S2, opposite
    // them, pulls the sum back toward 0. Clipping only the total would hold
    // the sum at the rail instead.
    let together = overloaded(0b0111);
    let [s1, s2, s3] = [0b001, 0b010, 0b100].map(overloaded);
    let clip = |level: f64| level.clamp(-256.0, 255.0);
    let in_order: Vec<f64> = (0..WINDOW)
        .map(|n| clip(clip(s1[n] + s3[n]) + s2[n]))
        .collect();
    let on_the_total: Vec<f64> = (0..WINDOW).map(|n| clip(s1[n] + s3[n] + s2[n])).collect();
    assert_eq!(together, in_order);
    let differing = (0..WINDOW)
        .filter(|&n| in_order[n] != on_the_total[n])
        .count();
    assert!(
        differing > WINDOW / 4,
        "only {differing} samples clip early"
    );
}

#[test]
fn each_key_bit_keys_its_own_operator() {
    // The manual's `$28` table: D4-D7 key slots 1-4. With every operator a
    // carrier at its own MUL, keying one bit sounds only that operator.
    let operators = std::array::from_fn(|index| {
        let multiple = u8::try_from(index + 1).expect("MUL");
        Operator::SINE.with_multiple(multiple).with_total_level(16)
    });
    for operator in 0..4u8 {
        let mut chip = common::chip();
        common::program_voice(&mut chip, 7, 0, operators, BLOCK, FNUM);
        common::key(&mut chip, 0, 1 << operator);
        let signal = render_left(&mut chip, SETTLE + WINDOW).split_off(SETTLE);
        let heard: Vec<bool> = (1..=4)
            .map(|multiple| bin_amplitude(&signal, 40.0 * f64::from(multiple)) > 30.0)
            .collect();
        let expected: Vec<bool> = (0..4).map(|index| index == operator).collect();
        assert_eq!(heard, expected, "`$28` bit {}", operator + 4);
    }
}

/// The output from the sample computed when a write lands, for a TL write
/// on S4 on channels 1..6, which S4 takes up at once: the FM output latch
/// and the delay after the pan stage.
const HEARD: [usize; 6] = [1, 2, 1, 2, 1, 2];

/// A four-operator note on `channel` at `from`, all four at full level,
/// with `to` written on a sounding note: the output from the sample the
/// write lands before.
fn changed_algorithm(channel: usize, from: u8, to: u8) -> Vec<[i32; 2]> {
    let mut chip = common::chip();
    common::set_algorithm(&mut chip, channel, from, 0);
    for (operator, multiple) in [1, 2, 3, 4].into_iter().enumerate() {
        common::set_operator(
            &mut chip,
            channel,
            operator,
            Operator::SINE.with_multiple(multiple),
        );
    }
    common::set_pitch(&mut chip, channel, BLOCK, FNUM);
    common::settle(&mut chip);
    key(&mut chip, channel, 0xF);
    render(&mut chip, 301);
    common::set_algorithm(&mut chip, channel, to, 0);
    render(&mut chip, 300)
}

#[test]
fn an_algorithm_reaches_s3s_modulators_a_sample_late_and_the_carriers_at_once() {
    // Algorithms 3 and 7 both leave S3 unmodulated, while S2's modulators
    // and the carriers differ. Switched to algorithm 0 or 1, whose S3
    // hears S2's output from the sample before, they sound the same from
    // the sample the write lands before: S3 keeps the old algorithm's
    // modulators for that sample, and the new carriers and the other
    // modulators, at once on channels 3-6, are the same. Taking the whole
    // algorithm at once would modulate S3 with the S2 the old algorithms
    // left apart. Channels 1 and 2 take S2's modulators late too, so their
    // S2 already differs. The measurements placed S3 of channels 4 and 5
    // late and S2 of channel 5 at once; see the channel module.
    for (channel, &heard) in HEARD.iter().enumerate().skip(2) {
        for to in [0, 1] {
            let from_3 = changed_algorithm(channel, 3, to);
            let from_7 = changed_algorithm(channel, 7, to);
            assert_ne!(from_3[..heard], from_7[..heard], "channel {}", channel + 1);
            assert!(
                from_3[heard..] == from_7[heard..],
                "channel {}, algorithm {to}",
                channel + 1
            );
        }
    }
}

/// One operator of `channel` sounding alone at `algorithm` and `feedback`,
/// settled near a positive sine crest at full scale so a carrier-bit toggle
/// always shows on the first sample it takes effect.
fn solo_ready(channel: usize, algorithm: u8, feedback: u8, operator: usize) -> opn2::Opn2 {
    let mut chip = common::chip();
    common::set_algorithm(&mut chip, channel, algorithm, feedback);
    for index in 0..4 {
        let patch = if index == operator {
            Operator::SINE
        } else {
            Operator::SILENT
        };
        common::set_operator(&mut chip, channel, index, patch);
    }
    common::set_pitch(&mut chip, channel, BLOCK, FNUM);
    common::settle(&mut chip);
    key(&mut chip, channel, 0xF);
    render(&mut chip, 50);
    chip
}

#[test]
fn s1_carrier_bit_is_a_sample_late_on_channels_1_and_2() {
    // An operator reaches the channel accumulator 12 slots after it starts,
    // so its carrier bit takes `$B0` at `slot + 12 >= 14`. That leaves S1 on
    // channels 1 and 2 (slots 0 and 1) one sample late in both directions
    // and at every feedback depth, while S1 on channels 3-6 and S2/S3 on
    // every channel switch at `HEARD[channel]`.
    for (channel, &heard) in HEARD.iter().enumerate() {
        let s1_expected = common::every_write(heard + usize::from(channel < 2));
        for feedback in [0, 7] {
            for other in 0..7u8 {
                let to_7 = common::latencies_of(solo_ready(channel, other, feedback, 0), |chip| {
                    common::set_algorithm(chip, channel, 7, feedback);
                });
                assert_eq!(
                    to_7,
                    s1_expected,
                    "channel {} S1 {other}->7 FB {feedback}",
                    channel + 1
                );

                let from_7 = common::latencies_of(solo_ready(channel, 7, feedback, 0), |chip| {
                    common::set_algorithm(chip, channel, other, feedback);
                });
                assert_eq!(
                    from_7,
                    s1_expected,
                    "channel {} S1 7->{other} FB {feedback}",
                    channel + 1
                );
            }
        }
        // Simultaneous feedback + algorithm change keeps the same carrier
        // cutoff, while a feedback-only change is late on every channel.
        for (from, fb_from, to, fb_to) in [(0, 0, 7, 7), (0, 7, 7, 0), (7, 0, 0, 7), (7, 7, 0, 0)] {
            let mixed = common::latencies_of(solo_ready(channel, from, fb_from, 0), |chip| {
                common::set_algorithm(chip, channel, to, fb_to);
            });
            assert_eq!(
                mixed,
                s1_expected,
                "channel {} S1 ({from},FB{fb_from})->({to},FB{fb_to})",
                channel + 1
            );
        }
        let fb_only = common::latencies_of(solo_ready(channel, 7, 0, 0), |chip| {
            common::set_algorithm(chip, channel, 7, 7);
        });
        assert_eq!(
            fb_only,
            common::every_write(heard + 1),
            "channel {} S1 feedback-only control",
            channel + 1
        );

        // Controls: S2 and S3 carrier bits switch at once on every channel.
        let at_once = common::every_write(heard);
        for (operator, from, to) in [(1, 0, 4), (1, 4, 0), (2, 4, 5), (2, 5, 4)] {
            let heard_ctrl = common::latencies_of(solo_ready(channel, from, 0, operator), |chip| {
                common::set_algorithm(chip, channel, to, 0);
            });
            assert_eq!(
                heard_ctrl,
                at_once,
                "channel {} S{} {from}->{to} control",
                channel + 1,
                operator + 1
            );
        }
    }
}

#[test]
fn multi_operator_switch_with_algorithm_7_keeps_s1s_old_carrier_bit_on_channels_1_and_2() {
    // Compare a four-operator voice against its S1-muted twin across `2->7`
    // and `7->0`. In both switches, S2/S3/S4 on the switch sample (`HEARD`)
    // do not depend on S1's output: in `2->7`, S1 only modulated S4 (a
    // same-sample link severed at once); in `7->0`, S3 keeps alg 7's
    // unmodulated input on that sample and S4 sees S3 alone. So any
    // difference at `HEARD` comes solely from whether S1 is a carrier on
    // that sample.
    let render_switch = |channel: usize, from: u8, to: u8, feedback: u8, mute_s1: bool| {
        let mut chip = common::chip();
        common::set_algorithm(&mut chip, channel, from, feedback);
        for (operator, (multiple, level)) in [(1, 0x18), (2, 0x18), (3, 0x18), (1, 0x10)]
            .into_iter()
            .enumerate()
        {
            let level = if operator == 0 && mute_s1 {
                0x7F
            } else {
                level
            };
            common::set_operator(
                &mut chip,
                channel,
                operator,
                Operator::SINE
                    .with_multiple(multiple)
                    .with_total_level(level),
            );
        }
        common::set_pitch(&mut chip, channel, BLOCK, FNUM);
        common::settle(&mut chip);
        key(&mut chip, channel, 0xF);
        render(&mut chip, 256);
        common::set_algorithm(&mut chip, channel, to, feedback);
        render(&mut chip, 8)
    };

    for (channel, &heard) in HEARD.iter().enumerate() {
        let s1_late = channel < 2;
        for feedback in [0, 7] {
            let full_to_7 = render_switch(channel, 2, 7, feedback, false);
            let muted_to_7 = render_switch(channel, 2, 7, feedback, true);
            assert_eq!(
                full_to_7[heard] == muted_to_7[heard],
                s1_late,
                "channel {} 2->7 FB {feedback} at switch sample",
                channel + 1
            );
            assert_ne!(
                full_to_7[heard + 1],
                muted_to_7[heard + 1],
                "channel {} 2->7 FB {feedback} a sample after switch",
                channel + 1
            );

            let full_from_7 = render_switch(channel, 7, 0, feedback, false);
            let muted_from_7 = render_switch(channel, 7, 0, feedback, true);
            assert_eq!(
                full_from_7[heard] != muted_from_7[heard],
                s1_late,
                "channel {} 7->0 FB {feedback} at switch sample",
                channel + 1
            );
        }
    }
}
