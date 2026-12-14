use super::*;

#[test]
fn compute_order_follows_the_slots() {
    let mut slots: Vec<usize> = COMPUTE_ORDER.iter().map(|&index| slot(0, index)).collect();
    let sorted = {
        let mut sorted = slots.clone();
        sorted.sort_unstable();
        sorted
    };
    assert_eq!(slots, sorted);
    slots.dedup();
    assert_eq!(slots.len(), OPERATORS);
}

#[test]
fn same_sample_sources_are_computed_before_their_targets() {
    let position = |operator| COMPUTE_ORDER.iter().position(|&o| o == operator);
    for (algorithm, modulators) in MODULATORS.iter().enumerate() {
        for (target, sources) in modulators.iter().enumerate() {
            for source in 0..OPERATORS {
                if sources & (1 << source) != 0 && same_sample(source, target) {
                    assert!(
                        position(source) < position(target),
                        "algorithm {algorithm}: S{} → S{}",
                        source + 1,
                        target + 1
                    );
                }
            }
        }
    }
}

#[test]
fn only_links_back_in_compute_order_are_delayed() {
    let links = [
        (0, 1, true),
        (0, 3, true),
        (2, 3, true),
        (0, 2, false),
        (1, 2, false),
        (1, 3, false),
    ];
    for (source, target, expected) in links {
        assert_eq!(
            same_sample(source, target),
            expected,
            "S{} → S{}",
            source + 1,
            target + 1
        );
    }
}

#[test]
fn carriers_are_the_operators_that_modulate_nothing() {
    for algorithm in 0..8 {
        let sources = MODULATORS[algorithm].iter().fold(0, |all, &set| all | set);
        assert_eq!(CARRIERS[algorithm], !sources & 0xF, "algorithm {algorithm}");
        assert_ne!(CARRIERS[algorithm] & S4, 0, "S4 always sounds");
    }
    let counts: Vec<u32> = CARRIERS.iter().map(|set| set.count_ones()).collect();
    assert_eq!(counts, [1, 1, 1, 1, 2, 3, 3, 4]);
}

#[test]
fn feedback_depth_doubles_per_step() {
    let channel = Channel {
        feedback_history: [8000, 8000],
        ..Channel::default()
    };
    let inputs: Vec<i32> = (1..8)
        .map(|feedback| channel.feedback_input(feedback))
        .collect();
    assert_eq!(inputs, [62, 125, 250, 500, 1000, 2000, 4000]);
    assert_eq!(channel.feedback_input(0), 0);
}

#[test]
fn carriers_clip_after_each_addition_in_compute_order() {
    // S1 and S3 overflow together and clip at 255 before S2 pulls the
    // sum back: 255 - 250. Clipping only the total would give 250, and
    // adding in slot-number order (S1, S2, S3) would never clip.
    let outputs = [8000, -8000, 8000, 0];
    let all = S1 | S2 | S3 | S4;
    assert_eq!(mix(outputs, all), 5);
    let total: i32 = outputs.iter().map(|output| output >> 5).sum();
    assert_eq!(total.clamp(LEVEL_MIN, LEVEL_MAX), 250);
    // The negative rail clips the same way.
    assert_eq!(mix([-8000, 8000, -8000, 0], all), -6);
    // Only carriers count, and one carrier never clips.
    assert_eq!(mix(outputs, S2 | S4), -250);
    assert_eq!(mix([8168, 8168, 8168, 8168], all), LEVEL_MAX);
    assert_eq!(mix([-8168, -8168, -8168, -8168], all), LEVEL_MIN);
}

#[test]
fn each_carrier_is_cut_to_nine_bits_before_the_sum() {
    // Four carriers just under one 9-bit step each sum to nothing, and
    // four just under zero to four steps down: cutting the 14-bit sum
    // would give 3 and -1.
    let all = S1 | S2 | S3 | S4;
    assert_eq!(mix([31; OPERATORS], all), 0);
    assert_eq!(mix([-1; OPERATORS], all), -4);
    // Unclipped, every algorithm's sum is its soloed carriers' sum.
    let outputs = [1000, -2017, 3001, -95];
    for (algorithm, &carriers) in CARRIERS.iter().enumerate() {
        let soloed: i32 = (0..OPERATORS)
            .filter(|&index| carriers & (1 << index) != 0)
            .map(|index| mix(outputs, 1 << index))
            .sum();
        assert_eq!(mix(outputs, carriers), soloed, "algorithm {algorithm}");
    }
}

/// Clocks a channel keyed on S4 alone and returns its latched output and
/// the level each sample computed.
fn latched_and_computed(mut channel: Channel) -> (Vec<i32>, Vec<i32>) {
    channel.write_algorithm(7);
    channel.operators[3].write(0x5, 0x1F);
    channel.operators[3].write(0x3, 0x01);
    channel.write_keys(0x80, [PitchRegisters::default(); OPERATORS]);
    let pitch = PitchRegisters::holding(Pitch {
        fnum: 0x400,
        block: 5,
    });
    (0..40)
        .map(|_| {
            let output = channel.clock([pitch; OPERATORS], LfoOutput::default(), None, false);
            (output.level, mix(channel.previous, CARRIERS[7]))
        })
        .unzip()
}

#[test]
fn the_output_latch_delays_the_fm_level_by_one() {
    let (latched, computed) = latched_and_computed(Channel::default());
    assert_eq!(latched[0], 0);
    assert_eq!(latched[1..], computed[..39]);
    assert!(latched.iter().any(|&level| level > 30));
}

#[test]
fn channel_4_latches_its_fm_level_for_two_samples() {
    let (latched, computed) = latched_and_computed(Channel::new(3));
    assert_eq!(latched[..2], [0, 0]);
    assert_eq!(latched[2..], computed[..38]);
    assert!(latched.iter().any(|&level| level > 30));
}

#[test]
fn s1_takes_every_input_a_sample_late_and_s4_none() {
    let inputs = [
        Input::Control,
        Input::Rates,
        Input::Scale,
        Input::Pitch,
        Input::PairedPitch,
    ];
    for channel in 0..CHANNELS {
        for input in inputs {
            assert!(!input.reaches_at_once(slot(channel, 0)), "{input:?}");
            assert!(input.reaches_at_once(slot(channel, 3)), "{input:?}");
        }
    }
}

#[test]
fn ar_reaches_slots_14_and_on_a_sample_after_its_write_and_the_others_two() {
    // AR 31 written before sample 0, then a key-on edge delivered
    // straight to each operator's envelope on sample `at`: the key-on
    // is instant once the operator has taken AR up.
    for index in 0..CHANNELS {
        for operator in 0..OPERATORS {
            let instant_from = if slot(index, operator) >= 14 { 1 } else { 2 };
            for at in 0..4 {
                let mut channel = Channel::new(index);
                channel.operators[operator].write(0x5, 0x1F);
                for _ in 0..at {
                    channel.clock(
                        [PitchRegisters::default(); OPERATORS],
                        LfoOutput::default(),
                        None,
                        false,
                    );
                }
                let mut operator_now = channel.operators[operator];
                operator_now.take_up(|input| input.reaches_at_once(slot(index, operator)));
                operator_now.clock_envelope(
                    crate::key::KeyInput::edges(crate::key::Edges::One(true), true),
                    false,
                    0,
                    None,
                );
                assert_eq!(
                    operator_now.envelope.attenuation == 0,
                    at >= instant_from,
                    "channel {} S{}, key-on on sample {at}",
                    index + 1,
                    operator + 1
                );
            }
        }
    }
}

#[test]
fn the_key_path_outruns_ar_on_s3_of_channels_3_to_6_alone() {
    for index in 0..CHANNELS {
        for operator in 0..OPERATORS {
            let slot = slot(index, operator);
            let outruns = key_delay(index, operator) < Input::Rates.delay(slot);
            assert_eq!(outruns, (8..12).contains(&slot), "slot {slot}");
        }
    }
}

#[test]
fn a_key_on_written_right_after_ar_carries_it_where_it_outruns_ar() {
    // AR 31 written before `$28` on one boundary reaches every key-on
    // instantly: S3 of channels 3-6 through the key line, the rest by
    // taking AR up first. Written after the `$28`, it misses S3 there.
    for index in 0..CHANNELS {
        for operator in 0..OPERATORS {
            for ar_first in [true, false] {
                let mut channel = Channel::new(index);
                if ar_first {
                    channel.operators[operator].write(0x5, 0x1F);
                    channel.write_keys(0x10 << operator, [PitchRegisters::default(); OPERATORS]);
                } else {
                    channel.write_keys(0x10 << operator, [PitchRegisters::default(); OPERATORS]);
                    channel.operators[operator].write(0x5, 0x1F);
                }
                let mut attack = Vec::new();
                for _ in 0..4 {
                    channel.clock(
                        [PitchRegisters::default(); OPERATORS],
                        LfoOutput::default(),
                        None,
                        false,
                    );
                    let envelope = channel.operators[operator].envelope;
                    attack.push((envelope.phase, envelope.attenuation));
                }
                let keyed = attack
                    .iter()
                    .position(|&(phase, _)| phase != crate::envelope::Phase::Release)
                    .expect("keyed on");
                let stalls = !ar_first && (8..12).contains(&slot(index, operator));
                assert_eq!(
                    attack[keyed].1 == 0,
                    !stalls,
                    "channel {} S{}, AR first: {ar_first}",
                    index + 1,
                    operator + 1
                );
            }
        }
    }
}

#[test]
fn ks_d2r_and_rr_reach_slots_14_and_on_a_sample_after_write_and_the_others_two() {
    use crate::envelope::Phase;
    let high = Pitch { fnum: 0, block: 7 }; // key_code 28
    for index in 0..CHANNELS {
        for operator in 0..OPERATORS {
            let expected = if slot(index, operator) >= 14 { 1 } else { 2 };
            // KS 0 -> 3 across all four phases (counter 1: rate <= 37 steps 0, rate >= 60 steps 8)
            for phase in [Phase::Attack, Phase::Decay, Phase::Sustain, Phase::Release] {
                for at in 0..4usize {
                    let mut channel = Channel::new(index);
                    let op = &mut channel.operators[operator];
                    op.write(0x5, 16); // KS 0, AR 16
                    op.write(0x6, 16); // D1R 16
                    op.write(0x7, 16); // D2R 16
                    op.write(0x8, 0xF8); // SL 15, RR 8
                    op.take_up_all();
                    op.envelope.phase = phase;
                    op.envelope.attenuation = if phase == Phase::Attack { 0x200 } else { 0 };
                    channel.previous_pitches = [high; OPERATORS];
                    channel.envelope_key_codes = [high.key_code(); OPERATORS];
                    channel.operators[operator].write(0x5, (3 << 6) | 16);
                    for sample in 0..=at {
                        let eg = (sample == at).then_some(1u16);
                        channel.clock(
                            [PitchRegisters::holding(high); OPERATORS],
                            LfoOutput::default(),
                            eg,
                            false,
                        );
                    }
                    let start = if phase == Phase::Attack { 0x200 } else { 0 };
                    let stepped = channel.operators[operator].envelope.attenuation != start;
                    assert_eq!(
                        stepped,
                        at >= expected,
                        "KS {phase:?} ch{} S{} (slot {}) at {at}",
                        index + 1,
                        operator + 1,
                        slot(index, operator)
                    );
                }
            }
            // D2R 0 -> 31 in Sustain, RR 0 -> 15 in Release
            for (phase, reg, val) in [(Phase::Sustain, 0x7u8, 31u8), (Phase::Release, 0x8, 0xFF)] {
                for at in 0..4usize {
                    let mut channel = Channel::new(index);
                    let op = &mut channel.operators[operator];
                    op.write(0x5, 31);
                    op.write(0x7, 0);
                    op.write(0x8, 0xF0);
                    op.take_up_all();
                    op.envelope.phase = phase;
                    op.envelope.attenuation = 0;
                    channel.operators[operator].write(reg, val);
                    for sample in 0..=at {
                        let eg = (sample == at).then_some(1u16);
                        channel.clock(
                            [PitchRegisters::default(); OPERATORS],
                            LfoOutput::default(),
                            eg,
                            false,
                        );
                    }
                    let stepped = channel.operators[operator].envelope.attenuation == 8;
                    assert_eq!(
                        stepped,
                        at >= expected,
                        "{phase:?} reg ${reg:X}0 ch{} S{} (slot {}) at {at}",
                        index + 1,
                        operator + 1,
                        slot(index, operator)
                    );
                }
            }
        }
    }
}

#[test]
fn a_key_on_written_right_after_ks_carries_it_where_it_outruns_rates() {
    // AR 17 at key_code 30 (block 7, fnum 0x400): KS 0 gives rate 37 (slow),
    // KS 3 gives rate 63 (instant). Changing only KS right before `$28`
    // reaches every slot's key-on; after `$28` it misses slots 8-11.
    let high = Pitch {
        fnum: 0x400,
        block: 7,
    };
    for index in 0..CHANNELS {
        for operator in 0..OPERATORS {
            for ks_first in [true, false] {
                let mut channel = Channel::new(index);
                channel.operators[operator].write(0x5, 17); // KS 0, AR 17
                channel.operators[operator].take_up_all();
                // Settle heard pitch to `high`.
                for _ in 0..2 {
                    channel.clock(
                        [PitchRegisters::holding(high); OPERATORS],
                        LfoOutput::default(),
                        None,
                        false,
                    );
                }
                if ks_first {
                    channel.operators[operator].write(0x5, (3 << 6) | 17);
                    channel
                        .write_keys(0x10 << operator, [PitchRegisters::holding(high); OPERATORS]);
                } else {
                    channel
                        .write_keys(0x10 << operator, [PitchRegisters::holding(high); OPERATORS]);
                    channel.operators[operator].write(0x5, (3 << 6) | 17);
                }
                let mut attack = Vec::new();
                for _ in 0..4 {
                    channel.clock(
                        [PitchRegisters::holding(high); OPERATORS],
                        LfoOutput::default(),
                        None,
                        false,
                    );
                    let envelope = channel.operators[operator].envelope;
                    attack.push((envelope.phase, envelope.attenuation));
                }
                let keyed = attack
                    .iter()
                    .position(|&(phase, _)| phase != crate::envelope::Phase::Release)
                    .expect("keyed on");
                let missed = !ks_first && (8..12).contains(&slot(index, operator));
                assert_eq!(
                    attack[keyed].1 == 0,
                    !missed,
                    "ch{} S{}, KS first: {ks_first}",
                    index + 1,
                    operator + 1
                );
            }
        }
    }
}

#[test]
fn key_path_outruns_paired_pitch_only_on_slots_8_to_11_and_14_to_15() {
    for index in 0..CHANNELS {
        for operator in 0..OPERATORS {
            let s = slot(index, operator);
            let kd = key_delay(index, operator);
            assert!(kd > Input::Pitch.delay(s), "lone $A0 never outrun: {s}");
            assert_eq!(
                kd < 1 + Input::PairedPitch.delay(s),
                (8..12).contains(&s) || (14..16).contains(&s),
                "slot {s}"
            );
        }
    }
}

#[test]
fn same_boundary_ks_paired_pitch_and_key_on_follow_all_six_orders() {
    // Start at KS 0, AR 24, kc 2 (rate 48). Raising KS to 3 and paired
    // pitch to kc 30 gives rate 63 (instant) only when every input outrun
    // by `$28` precedes it: both on slots 8-11, pitch alone on slots 14-15,
    // and neither on the rest.
    let low = Pitch {
        fnum: 0x400,
        block: 0,
    };
    #[derive(Clone, Copy)]
    enum Write {
        Ks,
        Pitch,
        Key,
    }
    let orders = [
        [Write::Ks, Write::Pitch, Write::Key],
        [Write::Pitch, Write::Ks, Write::Key],
        [Write::Ks, Write::Key, Write::Pitch],
        [Write::Pitch, Write::Key, Write::Ks],
        [Write::Key, Write::Ks, Write::Pitch],
        [Write::Key, Write::Pitch, Write::Ks],
    ];
    for order in orders {
        let ks_before_key = order.iter().position(|w| matches!(w, Write::Ks))
            < order.iter().position(|w| matches!(w, Write::Key));
        let pitch_before_key = order.iter().position(|w| matches!(w, Write::Pitch))
            < order.iter().position(|w| matches!(w, Write::Key));
        for index in 0..CHANNELS {
            for operator in 0..OPERATORS {
                let mut channel = Channel::new(index);
                channel.operators[operator].write(0x5, 24);
                channel.operators[operator].take_up_all();
                channel.pitch = PitchRegisters::holding(low);
                for _ in 0..3 {
                    channel.clock(
                        [channel.pitch; OPERATORS],
                        LfoOutput::default(),
                        None,
                        false,
                    );
                }
                for step in order {
                    match step {
                        Write::Ks => channel.operators[operator].write(0x5, (3 << 6) | 24),
                        Write::Pitch => {
                            channel.pitch.write_high((7 << 3) | 4);
                            channel.pitch.write_low(0);
                        }
                        Write::Key => {
                            channel.write_keys(0x10 << operator, [channel.pitch; OPERATORS]);
                        }
                    }
                }
                let mut keyed_att = None;
                for _ in 0..4 {
                    channel.clock(
                        [channel.pitch; OPERATORS],
                        LfoOutput::default(),
                        None,
                        false,
                    );
                    let env = channel.operators[operator].envelope;
                    if env.phase != crate::envelope::Phase::Release {
                        keyed_att = Some(env.attenuation);
                        break;
                    }
                }
                let s = slot(index, operator);
                let ks_ok = ks_before_key || !(8..12).contains(&s);
                let pitch_ok = pitch_before_key || !((8..12).contains(&s) || (14..16).contains(&s));
                assert_eq!(
                    keyed_att.expect("keyed") == 0,
                    ks_ok && pitch_ok,
                    "slot {s}, ks_before_key={ks_before_key}, pitch_before_key={pitch_before_key}"
                );
            }
        }
    }
}

#[test]
fn an_algorithms_modulators_reach_s3_a_sample_late_and_its_carriers_at_once() {
    for index in 0..CHANNELS {
        let mut channel = Channel::new(index);
        channel.write_algorithm(5);
        channel.clock(
            [PitchRegisters::default(); OPERATORS],
            LfoOutput::default(),
            None,
            false,
        );
        channel.write_algorithm(1);
        let s2_late = index < 2;
        let s2 = if s2_late { S1 } else { 0 };
        assert_eq!(
            channel.modulators(),
            [0, s2, S1, S3],
            "channel {}",
            index + 1
        );
        assert_eq!(channel.carriers(), S4, "channel {}", index + 1);
        channel.clock(
            [PitchRegisters::default(); OPERATORS],
            LfoOutput::default(),
            None,
            false,
        );
        assert_eq!(channel.modulators(), MODULATORS[1], "a sample on");
        assert_eq!(channel.carriers(), CARRIERS[1], "a sample on");
    }
}

#[test]
fn s1_carrier_bit_is_late_on_channels_1_and_2_alone() {
    for index in 0..CHANNELS {
        let s1_late = index < 2;
        for (from, to, expected_now) in [
            (0, 7, if s1_late { S2 | S3 | S4 } else { CARRIERS[7] }),
            (7, 0, if s1_late { S1 | S4 } else { CARRIERS[0] }),
        ] {
            let mut channel = Channel::new(index);
            channel.write_algorithm(from);
            channel.clock(
                [PitchRegisters::default(); OPERATORS],
                LfoOutput::default(),
                None,
                false,
            );
            channel.write_algorithm(to);
            assert_eq!(
                channel.carriers(),
                expected_now,
                "channel {} {from}->{to}",
                index + 1
            );
            channel.clock(
                [PitchRegisters::default(); OPERATORS],
                LfoOutput::default(),
                None,
                false,
            );
            assert_eq!(
                channel.carriers(),
                CARRIERS[usize::from(to)],
                "channel {} {from}->{to} a sample on",
                index + 1
            );
        }
    }
}

#[test]
fn feedback_reaches_s1_a_sample_after_its_write() {
    let mut channel = Channel::default();
    channel.write_algorithm(7 << 3);
    assert_eq!(channel.previous_feedback, 0, "not yet");
    channel.clock(
        [PitchRegisters::default(); OPERATORS],
        LfoOutput::default(),
        None,
        false,
    );
    assert_eq!(channel.previous_feedback, 7);
    channel.write_algorithm(0);
    assert_eq!(channel.previous_feedback, 7, "still the old depth");
}

#[test]
fn four_full_carriers_clip_instead_of_wrapping() {
    let mut channel = Channel::default();
    channel.write_algorithm(7);
    for operator in &mut channel.operators {
        operator.write(0x5, 0x1F);
        operator.write(0x3, 0x01);
    }
    channel.write_keys(0xF0, [PitchRegisters::default(); OPERATORS]);
    let pitch = PitchRegisters::holding(Pitch {
        fnum: 0x400,
        block: 3,
    });
    let peak = (0..2000)
        .map(|_| channel.clock([pitch; OPERATORS], LfoOutput::default(), None, false))
        .fold(0, |peak: i32, output| peak.max(output.level.abs()));
    assert_eq!(peak, 256);
}
