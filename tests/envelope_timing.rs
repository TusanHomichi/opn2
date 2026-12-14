//! When envelope steps land, against black-box measurements of a chip: the
//! update counter's overflow, the larger steps of rates 49, 53 and 57, when
//! envelope rate writes (AR, KS, D1R, D2R and RR) reach each slot, and the
//! first sustain step after an instant attack at SL 0.

mod common;

use common::{
    Operator, chip, key, render, set_algorithm, set_operator, set_pitch, write_channel_register,
    write_operator_register,
};
use opn2::Opn2;

/// A full-level sine that holds: AR 31, D1R 0, SL 15, RR 15.
const HELD: Operator = Operator {
    sustain_release: 0xFF,
    ..Operator::SINE
};

/// `patch` on one operator of `channel`, alone (algorithm 7), at a pitch,
/// not yet keyed on.
fn lone(channel: usize, operator: usize, patch: Operator, block: u8, fnum: u16) -> Opn2 {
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
    set_pitch(&mut chip, channel, block, fnum);
    chip
}

/// `patch` keyed on before sample `keyed_at`, and the `samples` from there.
fn from_key_on(mut chip: Opn2, channel: usize, keyed_at: usize, samples: usize) -> Vec<[i32; 2]> {
    render(&mut chip, keyed_at);
    key(&mut chip, channel, 0xF);
    render(&mut chip, samples)
}

/// The first sample at which two outputs differ.
fn first_difference(a: &[[i32; 2]], b: &[[i32; 2]]) -> Option<usize> {
    a.iter().zip(b).position(|(a, b)| a != b)
}

/// The slot (0..24) the chip computes an operator in: all six channels'
/// S1, then S3, S2 and S4.
fn slot(channel: usize, operator: usize) -> usize {
    [0, 12, 6, 18][operator] + channel
}

/// The writes the slow-step measurement made before sample 160.
#[derive(Clone, Copy, Debug)]
enum SlowWrite {
    DecayRate(u8),
    /// RR 5, then a key-off.
    Release5,
}

impl SlowWrite {
    fn apply(self, chip: &mut Opn2, channel: usize, operator: usize) {
        match self {
            SlowWrite::DecayRate(rate) => {
                write_operator_register(chip, channel, operator, 0x60, rate);
            }
            SlowWrite::Release5 => {
                write_operator_register(chip, channel, operator, 0x80, 0xF5);
                key(chip, channel, 0);
            }
        }
    }
}

/// The measurement's setup for slow steps: a [`HELD`] note on one operator
/// keyed on before sample 100 at block 4, F-number 1083, its phase stopped
/// near the crest by an F-number of 0 once the output reaches it, so that
/// every envelope step changes the output on the sample it is heard. `write`
/// lands before sample 160 at block 0, key code 0. Returns the samples from
/// 160 to `until` at which the output changes.
fn slow_steps(channel: usize, operator: usize, write: SlowWrite, until: usize) -> Vec<usize> {
    let mut chip = lone(channel, operator, HELD, 4, 1083);
    render(&mut chip, 100);
    key(&mut chip, channel, 0xF);
    let mut now = 100;
    while chip.clock_native_sample()[0].abs() < 250 {
        now += 1;
        assert!(now < 150, "the tone reaches its crest");
    }
    set_pitch(&mut chip, channel, 0, 0);
    render(&mut chip, 160 - now - 1);
    write.apply(&mut chip, channel, operator);
    let mut last = chip.clock_native_sample();
    let mut changed = Vec::new();
    for sample in 161..until {
        let output = chip.clock_native_sample();
        if output != last {
            changed.push(sample);
            last = output;
        }
    }
    changed
}

/// The slots the slow steps were measured on, with the samples each hears
/// them after channel 1: channel 6 has a sample's delay after its pan stage.
const SLOW_SLOTS: [(usize, usize, usize); 3] = [(0, 2, 0), (0, 3, 0), (5, 0, 1)];

#[test]
fn slow_steps_keep_their_samples_until_the_counter_first_overflows() {
    // At key code 0, D1R 8 is rate 16, a step every 256 updates, D1R 2 is
    // rate 4, and RR 5 is rate 22. Measured to sample 12,290.
    for (channel, operator, delay) in SLOW_SLOTS {
        let name = format!("channel {} S{}", channel + 1, operator + 1);
        let heard = |write| -> Vec<usize> {
            slow_steps(channel, operator, write, 12_290 + delay)
                .into_iter()
                .map(|sample| sample - delay)
                .collect()
        };
        let decay_8: Vec<usize> = (0..16).map(|step| 387 + 768 * step).collect();
        assert_eq!(heard(SlowWrite::DecayRate(8)), decay_8, "{name}: D1R 8");
        assert_eq!(
            heard(SlowWrite::DecayRate(2)),
            [3075, 9219],
            "{name}: D1R 2"
        );
        let release = heard(SlowWrite::Release5);
        assert_eq!(release[..2], [195, 387], "{name}: RR 5");
        assert_eq!(
            release[release.len() - 2..],
            [11_907, 12_099],
            "{name}: RR 5"
        );
    }
}

#[test]
fn the_counters_overflow_skips_an_update() {
    // The counter skips 0 when it overflows, so from the first overflow
    // every step comes 3 samples, one update, sooner than a 4,096-update
    // cycle would put it: the steps measured just past it.
    let measured: [(SlowWrite, &[usize]); 5] = [
        (SlowWrite::DecayRate(2), &[15_360]),
        (SlowWrite::DecayRate(4), &[13_824]),
        (SlowWrite::DecayRate(6), &[13_056, 14_592]),
        (SlowWrite::DecayRate(8), &[12_672, 13_440, 14_208]),
        (SlowWrite::Release5, &[12_480, 12_672, 12_864]),
    ];
    for (channel, operator, delay) in SLOW_SLOTS {
        for (write, expected) in measured {
            let heard: Vec<usize> = slow_steps(channel, operator, write, 15_400 + delay)
                .into_iter()
                .map(|sample| sample - delay)
                .filter(|&sample| sample > 12_290)
                .collect();
            assert_eq!(
                heard[..expected.len()],
                *expected,
                "channel {} S{}: {write:?}",
                channel + 1,
                operator + 1
            );
        }
    }
}

#[test]
fn after_the_first_overflow_every_cycle_takes_12285_samples() {
    // 4,095 updates a cycle: D1R 8's steps repeat 12,285 samples apart
    // from the first overflow on, through 80,000 samples, as measured.
    let decay_8 = slow_steps(0, 2, SlowWrite::DecayRate(8), 80_000);
    let cycle = |start: usize| -> Vec<usize> {
        decay_8
            .iter()
            .filter(|&&sample| (start..start + 12_285).contains(&sample))
            .map(|&sample| sample - start)
            .collect()
    };
    let first = cycle(12_672);
    assert_eq!(first[..3], [0, 768, 1536]);
    for repeat in 1..5 {
        assert_eq!(cycle(12_672 + 12_285 * repeat), first, "cycle {repeat}");
    }
    for measured in [24_957, 37_242, 61_812, 74_097] {
        assert!(decay_8.contains(&measured), "D1R 8 steps at {measured}");
    }
    let release = slow_steps(0, 2, SlowWrite::Release5, 25_000);
    assert!(release.contains(&24_765), "RR 5 steps at 24,765");
}

/// The attacks measured at rates 49, 53 and 57 on channel 1's S4 at
/// F-number 1083, `(AR, block, rate)` with KS 2, and their measured first
/// difference from an attack taking its larger steps on updates 2 and 6,
/// in samples after the key-on, and the largest difference.
const FAST_ATTACKS: [(u8, u8, u8, usize, i32); 9] = [
    (17, 7, 49, 32, 8),
    (18, 6, 49, 31, 7),
    (19, 5, 49, 43, 7),
    (19, 7, 53, 11, 14),
    (20, 6, 53, 19, 13),
    (21, 5, 53, 19, 15),
    (21, 7, 57, 7, 37),
    (22, 6, 57, 7, 35),
    (23, 5, 57, 7, 38),
];

#[test]
fn rates_49_53_and_57_take_their_larger_steps_on_updates_0_and_4() {
    // Keyed two updates later, an attack meets each update two places
    // further round the 8-update step pattern, so a rate whose larger steps
    // fall on updates 0 and 4 sounds as one with them on 2 and 6 keyed
    // when the first was. That gives the measured difference between the
    // two placements, keyed before sample 200, and shows which comes first:
    // the larger steps on updates 0 and 4, louder at the first difference.
    for (attack_rate, block, rate, departure, largest) in FAST_ATTACKS {
        let patch = Operator {
            key_scale_attack: 0x80 | attack_rate,
            ..HELD
        };
        let note = lone(0, 3, patch, block, 1083);
        let measured = from_key_on(note.clone(), 0, 200, 3000);
        let later = from_key_on(note, 0, 206, 3000);
        let name = format!("rate {rate}, AR {attack_rate}, block {block}");
        let first = first_difference(&measured, &later);
        assert_eq!(first, Some(departure), "{name}");
        let difference = measured
            .iter()
            .zip(&later)
            .map(|(a, b)| (a[0] - b[0]).abs())
            .max();
        assert_eq!(difference, Some(largest), "{name}");
        let at = departure;
        assert!(
            measured[at][0].abs() > later[at][0].abs(),
            "{name}: the larger steps on 0 and 4 come first"
        );
    }
}

/// Writes of AR 24, 26 and 28 into an AR 14 attack: rates 50, 54 and 58 at
/// key code 18.
const AR_WRITES: [u8; 3] = [24, 26, 28];

/// Channel `channel`'s `operator` keyed on at AR 14 before sample 200, at
/// block 4, F-number 1083, KS 0, with AR `to` landing before sample
/// `landing`: samples 200 to `landing + 300`.
fn ar_written(
    keyed: &Opn2,
    channel: usize,
    operator: usize,
    to: u8,
    landing: usize,
) -> Vec<[i32; 2]> {
    let mut chip = keyed.clone();
    let mut samples = render(&mut chip, landing - 200);
    write_operator_register(&mut chip, channel, operator, 0x50, to);
    samples.extend(render(&mut chip, 300));
    samples
}

/// Measured delay for an envelope rate write (AR, KS, D1R, D2R, RR), in
/// native samples.
fn rate_pickup(slot: usize) -> usize {
    if slot >= 14 { 1 } else { 2 }
}

/// Control timing used as the baseline for the attack sweep.
fn control_pickup(slot: usize) -> usize {
    usize::from(slot < 6)
}

#[test]
fn an_ar_write_reaches_slots_14_and_on_a_sample_after_it_lands_and_the_others_two() {
    // Measured landing before each of samples 202 to 441: against writes
    // taken up on the landing sample and on S1 a sample later,
    // the chip differs
    // on slots 0-5 only for landings one sample past a multiple of 3, on
    // slots 6-13 for those and the next, and on slots 14-23 only for the
    // next. Those are the landings for which taking the write up a sample
    // later, or on slots 6-13 two, misses an update. A write landing that
    // many samples earlier is taken up when the compared timing takes this
    // one, so the two differ where the chip and that timing do. Channels 1
    // and 2's S1 take their key-on on sample 203, whose update it drops, so
    // a landing before 202 misses nothing there. The measurement reports
    // that exception for channel 1; channel 2's S1 has the same key path.
    for channel in 0..6 {
        for operator in 0..4 {
            let slot = slot(channel, operator);
            let name = format!("channel {} S{}", channel + 1, operator + 1);
            let old_offset = rate_pickup(slot) - control_pickup(slot);
            let mut keyed = lone(
                channel,
                operator,
                Operator {
                    key_scale_attack: 14,
                    ..HELD
                },
                4,
                1083,
            );
            render(&mut keyed, 200);
            key(&mut keyed, channel, 0xF);
            for to in AR_WRITES {
                let written: Vec<Vec<[i32; 2]>> = (200..=441)
                    .map(|landing| ar_written(&keyed, channel, operator, to, landing))
                    .collect();
                let mut differing = [0; 3];
                let mut firsts = Vec::new();
                for landing in 202..=441 {
                    let new = &written[landing - 200];
                    let old = &written[landing - old_offset - 200];
                    if let Some(first) = first_difference(new, old) {
                        differing[landing % 3] += 1;
                        firsts.push((landing, 200 + first));
                    }
                }
                let expected = match slot {
                    0 | 1 => [0, 79, 0],
                    2..6 => [0, 80, 0],
                    6..14 => [0, 80, 80],
                    _ => [0, 0, 80],
                };
                assert_eq!(differing, expected, "{name}, AR 14 to {to}");
                if to == 28 {
                    let measured: &[(usize, usize)] = match (channel, operator) {
                        (5, 0) => &[(202, 209), (205, 211)],
                        (0, 2) => &[(202, 208), (203, 208), (205, 210), (206, 210)],
                        (0, 3) => &[(203, 208), (206, 210)],
                        _ => &[],
                    };
                    let early: Vec<_> = firsts
                        .iter()
                        .copied()
                        .filter(|&(landing, _)| landing <= 206)
                        .collect();
                    if !measured.is_empty() {
                        assert_eq!(early, measured, "{name}: first differences");
                    }
                }
            }
        }
    }
}

#[test]
fn a_key_on_finds_the_old_ar_when_ar_is_written_two_or_three_samples_after_it() {
    // Block 7, F-number 0x400, D1R 0, SL 0. An AR 31 key-on with AR 14
    // written 2 or 3 samples after it sounds as the AR 31 note does, and an
    // AR 14 key-on with AR 31 written then never jumps to full level as an
    // AR 31 key-on does: on every channel and slot, channels 1 and 2 as
    // channels 3-6, whose key path is a sample shorter.
    for channel in 0..6 {
        for operator in 0..4 {
            let name = format!("channel {} S{}", channel + 1, operator + 1);
            let note = |attack_rate| {
                let patch = Operator {
                    key_scale_attack: attack_rate,
                    sustain_release: 0x0F,
                    ..Operator::SINE
                };
                let mut chip = lone(channel, operator, patch, 7, 0x400);
                render(&mut chip, 200);
                key(&mut chip, channel, 0xF);
                chip
            };
            for after in [2, 3] {
                let run = |from: u8, to: Option<u8>| {
                    let mut chip = note(from);
                    let mut samples = render(&mut chip, after);
                    if let Some(to) = to {
                        write_operator_register(&mut chip, channel, operator, 0x50, to);
                    }
                    samples.extend(render(&mut chip, 400));
                    samples
                };
                assert!(
                    run(31, Some(14)) == run(31, None),
                    "{name}: AR 14 written {after} samples after an AR 31 key-on"
                );
                let instant = run(31, None);
                let slowed = run(14, Some(31));
                let first = first_difference(&slowed, &instant);
                assert!(
                    first.is_some_and(|first| first <= 6),
                    "{name}: AR 31 written {after} samples after an AR 14 key-on"
                );
            }
        }
    }
}

/// Where a slot stands when the boundary of [`keyed_with_ar`] comes.
#[derive(Clone, Copy, Debug)]
enum SlotState {
    /// Never keyed since power-on.
    Fresh,
    /// Keyed off 1,800 samples before, at RR 15: fully released.
    Released,
    /// Keyed off 1,800 samples before, at RR 4: still releasing.
    Releasing,
}

/// The order of AR and `$28` on one boundary.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Order {
    /// AR `new` written a number of samples before the key-on.
    Before(usize),
    /// AR, then `$28`, with no sample between them.
    ArThenKey,
    /// `$28`, then AR, with no sample between them.
    KeyThenAr,
}

/// The sample the key-ons land before, give or take a place in the update
/// cycle.
const KEYED_AT: usize = 2200;

/// Samples before the key-on that [`slot_in`] leaves the chip.
const LEAD: usize = 20;

/// A lone note (algorithm 7) at block 4, F-number 1083, SL 0 and D2R 0 on
/// one slot, at AR `old` and KS `key_scale`, in `state`, `LEAD` samples
/// before [`KEYED_AT`].
fn slot_in(channel: usize, operator: usize, state: SlotState, key_scale: u8, old: u8) -> Opn2 {
    let patch = |attack_rate: u8, release_rate: u8| Operator {
        key_scale_attack: (key_scale << 6) | attack_rate,
        sustain_release: release_rate,
        ..Operator::SINE
    };
    let release_rate = match state {
        SlotState::Fresh => {
            let mut chip = lone(channel, operator, patch(old, 4), 4, 1083);
            render(&mut chip, KEYED_AT - LEAD);
            return chip;
        }
        SlotState::Released => 15,
        SlotState::Releasing => 4,
    };
    let mut chip = lone(channel, operator, patch(31, release_rate), 4, 1083);
    render(&mut chip, 100);
    key(&mut chip, channel, 0xF);
    render(&mut chip, KEYED_AT - 1800 - 100);
    key(&mut chip, channel, 0);
    write_operator_register(
        &mut chip,
        channel,
        operator,
        0x50,
        patch(old, 4).key_scale_attack,
    );
    render(&mut chip, 1800 - LEAD);
    chip
}

/// [`slot_in`]'s chip keyed on `LEAD + place` samples on, with `ar`
/// written to its slot in `order`: the 400 samples from the key-on.
fn keyed_with_ar(
    chip: &Opn2,
    channel: usize,
    operator: usize,
    (ar, place): (u8, usize),
    order: Order,
) -> Vec<[i32; 2]> {
    let mut chip = chip.clone();
    render(&mut chip, place);
    let write_ar = |chip: &mut Opn2| write_operator_register(chip, channel, operator, 0x50, ar);
    match order {
        Order::Before(samples) => {
            render(&mut chip, LEAD - samples);
            write_ar(&mut chip);
            render(&mut chip, samples);
            key(&mut chip, channel, 0xF);
        }
        Order::ArThenKey => {
            render(&mut chip, LEAD);
            write_ar(&mut chip);
            key(&mut chip, channel, 0xF);
        }
        Order::KeyThenAr => {
            render(&mut chip, LEAD);
            key(&mut chip, channel, 0xF);
            write_ar(&mut chip);
        }
    }
    render(&mut chip, 400)
}

/// Whether AR attacks at once, at rate 62 or 63, at key code 18 (block 4,
/// F-number 1083): the manual's `2R + Rks`.
fn instant(key_scale: u8, attack_rate: u8) -> bool {
    attack_rate > 0 && 2 * attack_rate + (18 >> (3 - key_scale)) >= 62
}

/// Patches whose key-on AR the order of AR and `$28` decides: `(KS, old
/// AR, new AR)`. AR 30 and 31, and AR 22 at KS 3, attack at once; AR 0
/// never starts, AR 10 crawls and AR 20 rises over about 200 samples.
const AR_CHANGES: [(u8, u8, u8); 7] = [
    (0, 0, 31),
    (0, 0, 30),
    (0, 10, 31),
    (0, 10, 30),
    (3, 0, 22),
    (0, 31, 20),
    (0, 0, 20),
];

#[test]
fn an_ar_written_right_before_its_key_on_reaches_every_slots_key_on() {
    // Measured with AR and `$28` on one boundary, no sample between them,
    // with the slot fresh from power-on, fully released, or still
    // releasing: written first, the new AR starts every slot's attack, S3
    // of channels 3-6 (slots 8-11) included, whose key edge comes a sample
    // before their AR does, so the note plays as if AR were long written.
    // Written after the `$28`, the AR misses those four slots' key-ons:
    // from 0 or 10 to 30 or 31, they stay silent from rest and start low
    // from a release under way. The measured changes are the instant
    // attacks from AR 0 and 10; the KS-scaled AR 22, the instant attack
    // slowed to AR 20, and AR 0 to 20 follow from the same rule. Every
    // other slot, and every slot with AR written a sample or two before
    // its key-on, finds the new AR whichever the order.
    for channel in 0..6 {
        for operator in 0..4 {
            let late_attack = (8..12).contains(&slot(channel, operator));
            for state in [SlotState::Fresh, SlotState::Released, SlotState::Releasing] {
                for (key_scale, old, new) in AR_CHANGES {
                    let chip = slot_in(channel, operator, state, key_scale, old);
                    for place in 0..3 {
                        let name = format!(
                            "channel {} S{}, {state:?}, KS {key_scale}, AR {old} to {new}, key-on at {}",
                            channel + 1,
                            operator + 1,
                            KEYED_AT + place
                        );
                        let ar = (key_scale << 6) | new;
                        let run =
                            |order| keyed_with_ar(&chip, channel, operator, (ar, place), order);
                        let settled = run(Order::Before(9));
                        assert!(
                            settled.iter().any(|sample| *sample != settled[0]),
                            "{name}: the note sounds"
                        );
                        for samples in [1, 2] {
                            assert!(
                                run(Order::Before(samples)) == settled,
                                "{name}: AR {samples} samples before the key-on"
                            );
                        }
                        assert!(run(Order::ArThenKey) == settled, "{name}: AR, then `$28`");
                        let key_then_ar = run(Order::KeyThenAr);
                        if !late_attack {
                            assert!(key_then_ar == settled, "{name}: `$28`, then AR");
                        } else if instant(key_scale, old) != instant(key_scale, new) {
                            assert!(key_then_ar != settled, "{name}: `$28`, then AR");
                        }
                        let from_rest = !matches!(state, SlotState::Releasing);
                        if late_attack && from_rest && old == 0 && instant(key_scale, new) {
                            assert!(
                                key_then_ar.iter().all(|sample| *sample == key_then_ar[0]),
                                "{name}: `$28`, then AR, stalls"
                            );
                        }
                    }
                }
            }
        }
    }
}

/// The measured first D2R step after an AR 30 or 31 key-on at SL 0, in
/// samples after the key-on written before samples 200, 201 and 202: the
/// first sample differing from the same note at D2R 0. Block 4, F-number
/// 1083, KS 0.
const FIRST_SUSTAIN_STEP: [(u8, [usize; 3], [usize; 3]); 7] = [
    // `(D2R, channel 1's S4, channel 4's S2 and channel 6's S3)`.
    (8, [189, 189, 189], [189, 189, 189]),
    (12, [91, 90, 89], [92, 91, 90]),
    (16, [19, 18, 17], [20, 19, 18]),
    (20, [7, 7, 11], [9, 7, 7]),
    (24, [7, 6, 9], [8, 7, 6]),
    (28, [7, 6, 8], [8, 7, 6]),
    (31, [7, 6, 8], [8, 7, 6]),
];

#[test]
fn an_instant_attack_at_sl_0_takes_its_first_d2r_step_at_the_second_update() {
    // Attack turns to decay on K + 1 and decay to sustain on K + 2, replacing
    // any update on either sample, so whatever D1R, the first D2R step comes
    // with the second update from the key edge, counting one on the edge's
    // own sample.
    for (channel, operator, column) in [(0, 3, 0), (3, 1, 1), (5, 2, 1)] {
        for attack_rate in [30, 31] {
            for (sustain_rate, first_steps) in
                FIRST_SUSTAIN_STEP.map(|row| (row.0, [row.1, row.2][column]))
            {
                for (place, expected) in first_steps.into_iter().enumerate() {
                    for decay_rate in [0, 12, 24, 31] {
                        let note = |sustain_rate| {
                            let patch = Operator {
                                key_scale_attack: attack_rate,
                                am_decay: decay_rate,
                                sustain_rate,
                                sustain_release: 0x0F,
                                ..Operator::SINE
                            };
                            let chip = lone(channel, operator, patch, 4, 1083);
                            from_key_on(chip, channel, 200 + place, 600)
                        };
                        assert_eq!(
                            first_difference(&note(0), &note(sustain_rate)),
                            Some(expected),
                            "channel {} S{}, AR {attack_rate}, D1R {decay_rate}, D2R {sustain_rate}, key-on at {}",
                            channel + 1,
                            operator + 1,
                            200 + place
                        );
                    }
                }
            }
        }
    }
}

/// A second attack on the same boundary, either from the tail of a note
/// or from rest. Both runs write the attack rate at sample 400.
fn from_tail(
    channel: usize,
    operator: usize,
    sustain: u8,
    held: usize,
    gap: usize,
    from_rest: bool,
) -> Vec<[i32; 2]> {
    let patch = Operator {
        am_decay: 31,
        sustain_rate: sustain,
        ..HELD
    };
    let mut chip = lone(channel, operator, patch, 4, 1024);
    render(&mut chip, 200);
    if !from_rest {
        key(&mut chip, channel, 0xF);
    }
    render(&mut chip, 200);
    write_operator_register(&mut chip, channel, operator, 0x50, 14);
    render(&mut chip, held - 200);
    if !from_rest {
        key(&mut chip, channel, 0);
    }
    render(&mut chip, gap);
    key(&mut chip, channel, 0xF);
    render(&mut chip, 800)
}

#[test]
fn the_silence_band_changes_the_first_sample_of_a_second_attack() {
    // Measured with a lone carrier in algorithm 7. At the stated hold
    // length, the entire new attack agrees with a first key-on from
    // rest. One sample shorter, the new attack starts at a different
    // attenuation. The first audible disagreement then depends on the
    // slot and pitch. Slow and fast D2R enter the band on different ticks.
    for (channel, operator, slow, fast, slow_diff, fast_diff) in [
        (0, 3, 406, 379, 246, 222),
        (5, 0, 406, 379, 247, 223),
        (3, 1, 404, 377, 246, 222),
        (4, 2, 404, 377, 245, 221),
    ] {
        for (rate, boundary, gap, first) in [
            (24, slow, 2, slow_diff),
            (31, fast, 2, fast_diff),
            (31, fast - 2, 4, fast_diff),
        ] {
            for held in [boundary - 1, boundary] {
                let fresh = from_tail(channel, operator, rate, held, gap, true);
                let repeated = from_tail(channel, operator, rate, held, gap, false);
                let diff = first_difference(&fresh, &repeated);
                assert_eq!(
                    diff,
                    (held < boundary).then_some(first),
                    "channel {channel}, slot {operator}, D2R {rate}, hold {held}, gap {gap}"
                );
            }
        }
        // A stopped second decay never reaches the silence band here.
        let fresh = from_tail(channel, operator, 0, 380, 2, true);
        let held = from_tail(channel, operator, 0, 380, 2, false);
        assert_ne!(fresh, held);
    }
}

/// Against the aligned black-box sweep, moving the D1R change one sample
/// later is audible exactly when it moves off an update. These are native
/// sample positions from reset, with the key-on at 200 and only a single
/// carrier enabled. The write keeps AM off and leaves SL at 15.
#[test]
fn a_decay_rate_write_crosses_the_measured_update_for_each_slot() {
    for channel in 0..6 {
        for operator in 0..4 {
            let patch = Operator {
                am_decay: 28,
                sustain_rate: 28,
                ..HELD
            };
            let mut active = lone(channel, operator, patch, 4, 1024);
            render(&mut active, 200);
            key(&mut active, channel, 0xF);
            render(&mut active, 150);
            let sample = |delay| {
                let mut chip = active.clone();
                let mut wave = render(&mut chip, delay);
                write_operator_register(&mut chip, channel, operator, 0x60, 8);
                wave.extend(render(&mut chip, 96 - delay));
                wave
            };
            let mut before = sample(0);
            let mut distinct = 0;
            for delay in 0..12 {
                let after = sample(delay + 1);
                let landing = 350 + delay;
                let id = slot(channel, operator);
                let heard = first_difference(&before, &after);
                // Slots 0–13 first use D1R two samples after the write,
                // slots 14–23 one sample after it.
                let at_update = (landing + rate_pickup(id)) % 3 == 2;
                assert_eq!(
                    heard.is_some(),
                    at_update,
                    "slot {id}, landing {landing}, first difference {heard:?}"
                );
                if let Some(first) = heard {
                    assert!(first >= delay, "changed before the write");
                    distinct += 1;
                }
                before = after;
            }
            assert_eq!(distinct, 4);
        }
    }
}

/// Active-note KS, D2R and RR writes follow the same delayed slot-14 uptake as
/// AR and D1R: moving the write one sample later changes the output exactly
/// when `landing + rate_pickup(slot)` crosses an envelope update (`% 3 == 2`).
#[test]
fn ks_d2r_and_rr_writes_cross_the_measured_update_for_each_slot() {
    let cases: [(&str, Operator, u8, u8, bool, u8); 3] = [
        (
            "KS in decay",
            Operator {
                key_scale_attack: 31,
                am_decay: 16,
                sustain_rate: 0,
                ..HELD
            },
            7,
            0x50,
            false,
            (3 << 6) | 31,
        ),
        (
            "D2R in sustain",
            Operator {
                key_scale_attack: 31,
                am_decay: 0,
                sustain_rate: 0,
                sustain_release: 0x0F,
                ..HELD
            },
            4,
            0x70,
            false,
            31,
        ),
        (
            "RR in release",
            Operator {
                key_scale_attack: 31,
                am_decay: 0,
                sustain_rate: 0,
                sustain_release: 0xF0,
                ..HELD
            },
            4,
            0x80,
            true,
            0xFF,
        ),
    ];
    for (label, patch, block, reg, release_first, to) in cases {
        for channel in 0..6 {
            for operator in 0..4 {
                let mut active = lone(channel, operator, patch, block, 1024);
                render(&mut active, 200);
                key(&mut active, channel, 0xF);
                if release_first {
                    render(&mut active, 60);
                    key(&mut active, channel, 0);
                    render(&mut active, 90);
                } else {
                    render(&mut active, 150);
                }
                let sample = |delay| {
                    let mut chip = active.clone();
                    let mut wave = render(&mut chip, delay);
                    write_operator_register(&mut chip, channel, operator, reg, to);
                    wave.extend(render(&mut chip, 60 - delay));
                    wave
                };
                let mut before = sample(0);
                let mut distinct = 0;
                for delay in 0..12 {
                    let after = sample(delay + 1);
                    let landing = 350 + delay;
                    let id = slot(channel, operator);
                    let heard = first_difference(&before, &after);
                    let at_update = (landing + rate_pickup(id)) % 3 == 2;
                    assert_eq!(
                        heard.is_some(),
                        at_update,
                        "{label}: slot {id}, landing {landing}, first difference {heard:?}"
                    );
                    if let Some(first) = heard {
                        assert!(first >= delay, "{label}: changed before the write");
                        distinct += 1;
                    }
                    before = after;
                }
                assert_eq!(
                    distinct,
                    4,
                    "{label}: channel {} S{}",
                    channel + 1,
                    operator + 1
                );
            }
        }
    }
}

#[test]
fn a_key_on_finds_the_old_ks_when_ks_is_written_two_or_three_samples_after_it() {
    // Block 7, F-number 0x400 (key code 30), AR 17: KS 0 gives rate 37 (slow),
    // KS 3 gives rate 63 (instant). Writing KS 3 two or three samples after
    // `$28` misses the key-on on every slot, channels 1 and 2 included.
    for channel in 0..6 {
        for operator in 0..4 {
            let name = format!("channel {} S{}", channel + 1, operator + 1);
            let note = |ks: u8| {
                let patch = Operator {
                    key_scale_attack: (ks << 6) | 17,
                    sustain_release: 0x0F,
                    ..Operator::SINE
                };
                let mut chip = lone(channel, operator, patch, 7, 0x400);
                render(&mut chip, 200);
                key(&mut chip, channel, 0xF);
                chip
            };
            for after in [2, 3] {
                let run = |from_ks: u8, to_ks: Option<u8>| {
                    let mut chip = note(from_ks);
                    let mut samples = render(&mut chip, after);
                    if let Some(to_ks) = to_ks {
                        write_operator_register(
                            &mut chip,
                            channel,
                            operator,
                            0x50,
                            (to_ks << 6) | 17,
                        );
                    }
                    samples.extend(render(&mut chip, 400));
                    samples
                };
                assert!(
                    run(3, Some(0)) == run(3, None),
                    "{name}: KS 0 written {after} samples after a KS 3 instant key-on"
                );
                let instant = run(3, None);
                let slowed = run(0, Some(3));
                let first = first_difference(&slowed, &instant);
                assert!(
                    first.is_some_and(|first| first <= 6),
                    "{name}: KS 3 written {after} samples after a KS 0 slow key-on"
                );
            }
        }
    }
}

#[test]
fn a_ks_written_right_before_its_key_on_reaches_every_slots_key_on() {
    // Block 7, F-number 0x400 (key code 30), AR 17: KS 0 gives rate 37 (slow),
    // KS 3 gives rate 63 (instant). Changing only KS right before `$28`
    // reaches every slot's key-on; written after `$28`, it misses slots 8-11.
    for channel in 0..6 {
        for operator in 0..4 {
            let late_attack = (8..12).contains(&slot(channel, operator));
            let patch = Operator {
                key_scale_attack: 17,
                sustain_release: 0x0F,
                ..Operator::SINE
            };
            let mut base = lone(channel, operator, patch, 7, 0x400);
            render(&mut base, 200);
            let run = |order: Order| {
                let mut chip = base.clone();
                let write_ks = |chip: &mut Opn2| {
                    write_operator_register(chip, channel, operator, 0x50, 0xC0 | 17)
                };
                match order {
                    Order::Before(samples) => {
                        write_ks(&mut chip);
                        render(&mut chip, samples);
                        key(&mut chip, channel, 0xF);
                    }
                    Order::ArThenKey => {
                        render(&mut chip, 9);
                        write_ks(&mut chip);
                        key(&mut chip, channel, 0xF);
                    }
                    Order::KeyThenAr => {
                        render(&mut chip, 9);
                        key(&mut chip, channel, 0xF);
                        write_ks(&mut chip);
                    }
                }
                render(&mut chip, 400)
            };
            let settled = run(Order::Before(9));
            let name = format!("channel {} S{}", channel + 1, operator + 1);
            assert!(run(Order::ArThenKey) == settled, "{name}: KS, then `$28`");
            assert_eq!(
                run(Order::KeyThenAr) != settled,
                late_attack,
                "{name}: `$28`, then KS"
            );
        }
    }
}

#[path = "envelope_timing/key_code.rs"]
mod key_code;
