//! Every operator's write latencies on every channel, against black-box
//! measurements of a chip: the slot grid the `latency` tests' S1 and S4
//! columns are a part of.
//!
//! The measurement drains its setup first: every register is written before
//! sample 0, the operator is keyed on before sample 64, and the measured
//! write lands before sample 4000, 4001 or 4002 from reset. All three give
//! the same latency on every measured path here, and so do both chip
//! variants. The latency is the first output sample, counted from 0, that
//! the write changes.

mod common;

use common::{
    Operator, chip, every_write, key, latencies, latencies_of, render, set_algorithm, set_operator,
    set_pitch, write_channel_register, write_operator_register,
};
use opn2::Opn2;

/// Block 4, F-number 1083: about 121 samples a cycle.
const BLOCK: u8 = 4;
const FNUM: u16 = 1083;

/// The samples the key-on and the measured write land before. The setup
/// lands before sample 0.
const KEY_ON: usize = 64;
const WRITE: usize = 4000;

/// The measured operator: a full-level sine that holds (D1R 0, RR 15, DT 0,
/// MUL 1).
const SOLO: Operator = Operator {
    sustain_release: 0x0F,
    ..Operator::SINE
};

/// Latencies per channel, `[S1, S2, S3, S4]`.
type Grid = [[usize; 4]; 6];

/// TL 0 to 0x20.
const TOTAL_LEVEL: Grid = [
    [2, 2, 2, 1],
    [3, 3, 3, 2],
    [2, 1, 2, 1],
    [3, 2, 3, 2],
    [2, 1, 2, 1],
    [3, 2, 3, 2],
];

/// MUL 1 to 2: TL's grid a sample later.
const MULTIPLE: Grid = [
    [3, 3, 3, 2],
    [4, 4, 4, 3],
    [3, 2, 3, 2],
    [4, 3, 4, 3],
    [3, 2, 3, 2],
    [4, 3, 4, 3],
];

/// Block 4 to 5, `$A4` and `$A0` on one boundary.
const PITCH: Grid = [
    [3, 3, 3, 2],
    [4, 4, 4, 3],
    [3, 3, 3, 2],
    [4, 4, 4, 3],
    [3, 2, 3, 2],
    [4, 3, 4, 3],
];

/// Block 4 to 5, `$A4`, then `$A0` a sample later, counted from `$A4`.
const SPLIT_PITCH: Grid = [
    [4, 3, 4, 3],
    [5, 4, 5, 4],
    [4, 3, 3, 3],
    [5, 4, 4, 4],
    [4, 3, 3, 3],
    [5, 4, 4, 4],
];

/// DT 0 to 3, `[@4000, @4001, @4002]`: not measured values but the model's
/// own from before S2 and S3 took TL and MUL late, which the black-box
/// comparison found DT matching on this grid. Pinned so DT keeps S4's
/// timing on S2 and S3, though MUL, in the same register, does not. The
/// detune's 8 phase steps a sample take some samples to show, and when
/// depends on where the tone is.
const DETUNE: [[[usize; 3]; 2]; 6] = [
    // `[S1, S2-S4]`.
    [[12, 11, 10], [11, 10, 9]],
    [[13, 12, 11], [12, 11, 10]],
    [[11, 10, 22], [10, 9, 21]],
    [[12, 11, 23], [11, 10, 22]],
    [[11, 10, 22], [10, 9, 21]],
    [[12, 11, 23], [11, 10, 22]],
];

/// A chip playing `patches` on `channel` with an algorithm, keyed on
/// before [`KEY_ON`] and run to [`WRITE`].
fn drained(channel: usize, algorithm: u8, patches: [Operator; 4]) -> Opn2 {
    let mut chip = chip();
    set_algorithm(&mut chip, channel, algorithm, 0);
    for (operator, patch) in patches.into_iter().enumerate() {
        set_operator(&mut chip, channel, operator, patch);
    }
    set_pitch(&mut chip, channel, BLOCK, FNUM);
    write_channel_register(&mut chip, channel, 0xB4, 0xC0);
    render(&mut chip, KEY_ON);
    key(&mut chip, channel, 0xF);
    render(&mut chip, WRITE - KEY_ON);
    chip
}

/// One operator of `channel` as the only carrier sounding (algorithm 7).
fn solo(channel: usize, operator: usize) -> Opn2 {
    let mut patches = [Operator::SILENT; 4];
    patches[operator] = SOLO;
    drained(channel, 7, patches)
}

/// Runs `check` for every channel and operator, with a name for messages.
fn each_slot(mut check: impl FnMut(usize, usize, &str)) {
    for channel in 0..6 {
        for operator in 0..4 {
            let name = format!("channel {} S{}", channel + 1, operator + 1);
            check(channel, operator, &name);
        }
    }
}

#[test]
fn total_level_reaches_each_slot_at_its_measured_sample() {
    each_slot(|channel, operator, name| {
        let heard = latencies_of(solo(channel, operator), |chip| {
            write_operator_register(chip, channel, operator, 0x40, 0x20);
        });
        assert_eq!(heard, every_write(TOTAL_LEVEL[channel][operator]), "{name}");
    });
}

#[test]
fn multiple_reaches_each_slot_a_sample_after_total_level() {
    each_slot(|channel, operator, name| {
        let heard = latencies_of(solo(channel, operator), |chip| {
            write_operator_register(chip, channel, operator, 0x30, 0x02);
        });
        assert_eq!(heard, every_write(MULTIPLE[channel][operator]), "{name}");
    });
}

#[test]
fn detune_keeps_s4s_timing_on_s2_and_s3() {
    each_slot(|channel, operator, name| {
        let heard = latencies_of(solo(channel, operator), |chip| {
            write_operator_register(chip, channel, operator, 0x30, 0x31);
        });
        let expected = DETUNE[channel][usize::from(operator > 0)];
        assert_eq!(heard, expected.map(Some), "{name}");
    });
}

#[test]
fn a_pitch_on_one_boundary_reaches_each_slot_at_its_measured_sample() {
    let [high, low] = FNUM.to_be_bytes();
    each_slot(|channel, operator, name| {
        let heard = latencies_of(solo(channel, operator), |chip| {
            write_channel_register(chip, channel, 0xA4, ((BLOCK + 1) << 3) | high);
            write_channel_register(chip, channel, 0xA0, low);
        });
        assert_eq!(heard, every_write(PITCH[channel][operator]), "{name}");
    });
}

#[test]
fn a_split_pitch_reaches_each_slot_at_its_measured_sample() {
    // The lone `$A0` lands earlier in its sample than one following its
    // `$A4`, so some slots hear it no later than the pair, a sample sooner.
    let [high, low] = FNUM.to_be_bytes();
    each_slot(|channel, operator, name| {
        let heard = latencies(solo(channel, operator), |chip, sample| match sample {
            0 => write_channel_register(chip, channel, 0xA4, ((BLOCK + 1) << 3) | high),
            1 => write_channel_register(chip, channel, 0xA0, low),
            _ => {}
        });
        assert_eq!(heard, every_write(SPLIT_PITCH[channel][operator]), "{name}");
    });
}

#[test]
fn a_modulators_total_level_is_heard_through_its_carrier() {
    // Channel 1. TL 0x7F to 0x10 on a modulator under a full-level S4
    // carrier. S3 feeds S4 within the sample, so S3's own latency shows;
    // S2 feeds S4 from the sample before, a sample later still.
    let modulated = |algorithm: u8, modulator: usize| {
        let mut patches = [Operator::SILENT; 4];
        patches[modulator] = Operator {
            total_level: 0x7F,
            ..SOLO
        };
        patches[3] = SOLO;
        let heard = latencies_of(drained(0, algorithm, patches), |chip| {
            write_operator_register(chip, 0, modulator, 0x40, 0x10);
        });
        (algorithm, modulator + 1, heard)
    };
    for (algorithm, modulator, expected) in [(0, 2, 2), (1, 2, 2), (3, 1, 3)] {
        let (algorithm, slot, heard) = modulated(algorithm, modulator);
        assert_eq!(
            heard,
            every_write(expected),
            "algorithm {algorithm}, S{slot} modulating"
        );
    }
}
