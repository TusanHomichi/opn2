//! How many native samples a register write takes to reach the output, on
//! every channel and every path, against black-box measurements of a chip.
//!
//! Each write lands before sample 4000, 4001 or 4002 from reset: one sample
//! past a multiple of 3, then the next two, so the three writes meet every
//! place in the envelope's 3-sample update cycle. The latency is the first
//! output sample, counted from 0, that the write changes.

mod common;

use common::{
    LATENCY_LIMIT, Operator, at_writes, chip, every_write, first_change, first_difference, key,
    latencies, latencies_of, render, set_algorithm, set_operator, set_pitch, settle,
    write_channel_register, write_operator_register,
};
use opn2::Opn2;

/// The samples the measured writes landed before.
const WRITES: [usize; 3] = [4000, 4001, 4002];

/// Block 4, F-number 640, key code 16: about 205 samples a cycle, so the
/// tone rises through its first quarter cycle in about 51 samples.
const BLOCK: u8 = 4;
const FNUM: u16 = 640;

/// S1 and S4, the operators the measurements compared.
const S1: usize = 0;
const S4: usize = 3;

/// A steady full-level sine that holds: SL 15 keeps D1R 0 from ever giving
/// way to D2R, and RR 15 releases at once.
const HELD: Operator = Operator {
    sustain_release: 0xFF,
    ..Operator::SINE
};

/// One channel's measured latencies, `[S4, S1]` where both were measured,
/// and `[@4000, @4001, @4002]` for the paths that depend on the envelope's
/// update cycle.
struct Expected {
    key_on: [usize; 2],
    total_level: [usize; 2],
    multiple: [usize; 2],
    /// `$A4` and `$A0` on one boundary, changing the block.
    pitch: [usize; 2],
    /// `$A4`, then `$A0` a sample later.
    split_pitch: [usize; 2],
    feedback: usize,
    pan: usize,
    /// RR 15 from a held note.
    key_off: [[usize; 3]; 2],
    /// D1R 16 written on a held note on S4.
    decay_16: [usize; 3],
    /// The first D1R 24 step on S4 heard after a key-on, against D1R 0.
    decay_24: [usize; 3],
}

/// Channels 1..6. Every value is measured except those named in each
/// channel's comment, which follow from the three numbers of the channel's
/// timing type and which no measurement covers yet.
const EXPECTED: [Expected; 6] = [
    // Channel 1. Not measured: S1's split.
    Expected {
        key_on: [4, 5],
        total_level: [1, 2],
        multiple: [2, 3],
        pitch: [2, 3],
        split_pitch: [3, 4],
        feedback: 2,
        pan: 0,
        key_off: [[5, 4, 6], [5, 7, 6]],
        decay_16: [11, 10, 9],
        decay_24: [6, 7, 7],
    },
    // Channel 2: channel 1 a sample later everywhere. Not measured: S1's
    // split and the first D1R 24 step.
    Expected {
        key_on: [5, 6],
        total_level: [2, 3],
        multiple: [3, 4],
        pitch: [3, 4],
        split_pitch: [4, 5],
        feedback: 3,
        pan: 1,
        key_off: [[6, 5, 7], [6, 8, 7]],
        decay_16: [12, 11, 10],
        decay_24: [7, 8, 8],
    },
    // Channel 3. Not measured: S1's split, S4's key-off and the first D1R 24
    // step (channel 5's type).
    Expected {
        key_on: [3, 4],
        total_level: [1, 2],
        multiple: [2, 3],
        pitch: [2, 3],
        split_pitch: [3, 4],
        feedback: 2,
        pan: 0,
        key_off: [[5, 4, 3], [5, 4, 6]],
        decay_16: [11, 10, 9],
        decay_24: [5, 5, 6],
    },
    // Channel 4. Not measured: S1's split.
    Expected {
        key_on: [4, 5],
        total_level: [2, 3],
        multiple: [3, 4],
        pitch: [3, 4],
        split_pitch: [4, 5],
        feedback: 3,
        pan: 0,
        key_off: [[6, 5, 4], [6, 5, 7]],
        decay_16: [12, 11, 10],
        decay_24: [6, 6, 7],
    },
    // Channel 5. Not measured: S1's split and S4's key-off.
    Expected {
        key_on: [3, 4],
        total_level: [1, 2],
        multiple: [2, 3],
        pitch: [2, 3],
        split_pitch: [3, 4],
        feedback: 2,
        pan: 0,
        key_off: [[5, 4, 3], [5, 4, 6]],
        decay_16: [11, 10, 9],
        decay_24: [5, 5, 6],
    },
    // Channel 6. Not measured: S1's split, the key-offs and the first D1R 24
    // step.
    Expected {
        key_on: [4, 5],
        total_level: [2, 3],
        multiple: [3, 4],
        pitch: [3, 4],
        split_pitch: [4, 5],
        feedback: 3,
        pan: 1,
        key_off: [[6, 5, 4], [6, 5, 7]],
        decay_16: [12, 11, 10],
        decay_24: [6, 6, 7],
    },
];

/// A chip playing one operator of `channel` as a carrier (algorithm 7, the
/// rest silent) at `fnum`, keyed before sample `keyed_at` if given, run to
/// the first write. The other channels stay silent.
fn voice(
    channel: usize,
    operator: usize,
    patch: Operator,
    fnum: u16,
    keyed_at: Option<usize>,
) -> Opn2 {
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
    set_pitch(&mut chip, channel, BLOCK, fnum);
    let mut now = 0;
    if let Some(keyed_at) = keyed_at {
        render(&mut chip, keyed_at);
        key(&mut chip, channel, 0xF);
        now = keyed_at;
    }
    render(&mut chip, WRITES[0] - now);
    chip
}

/// The F-number of [`crest`]: a cycle every 4096 samples, at the same key
/// code as [`FNUM`].
const CREST_FNUM: u16 = 32;

/// A tone keyed 40 samples before the first write, rising toward its crest
/// as the writes land: loud enough that any level change shows, and moving
/// fast enough that any phase change does.
fn tone(channel: usize, operator: usize) -> Opn2 {
    voice(channel, operator, HELD, FNUM, Some(WRITES[0] - 40))
}

/// A tone crossing zero a few samples after the writes, where its slope is
/// steepest, so a single 10-bit phase step always changes the output.
fn crossing(channel: usize, operator: usize) -> Opn2 {
    voice(channel, operator, HELD, FNUM, Some(WRITES[0] - 100))
}

/// A held note within 5% of its crest from sample 3900 to 4300, so every
/// envelope step there changes the output on the sample it is taken.
fn crest(channel: usize, operator: usize, patch: Operator) -> Opn2 {
    voice(channel, operator, patch, CREST_FNUM, Some(3080))
}

/// Runs `check` for S4 and S1 on every channel, with the operator, its
/// column in [`Expected`]'s `[S4, S1]` pairs and a name for messages.
fn each_operator(mut check: impl FnMut(usize, usize, usize, &str)) {
    for channel in 0..6 {
        for (column, operator) in [S4, S1].into_iter().enumerate() {
            let name = format!("channel {} S{}", channel + 1, operator + 1);
            check(channel, operator, column, &name);
        }
    }
}

#[test]
fn key_on_takes_the_channels_key_path() {
    each_operator(|channel, operator, column, name| {
        let silent = voice(channel, operator, HELD, FNUM, None);
        let heard = latencies_of(silent, |chip| key(chip, channel, 0xF));
        let expected = EXPECTED[channel].key_on[column];
        assert_eq!(heard, every_write(expected), "{name}");
    });
}

#[test]
fn total_level_is_heard_through_the_output_latch() {
    each_operator(|channel, operator, column, name| {
        let heard = latencies_of(tone(channel, operator), |chip| {
            write_operator_register(chip, channel, operator, 0x40, 0x10);
        });
        let expected = EXPECTED[channel].total_level[column];
        assert_eq!(heard, every_write(expected), "{name}");
    });
}

#[test]
fn multiple_is_heard_a_sample_after_total_level() {
    each_operator(|channel, operator, column, name| {
        let heard = latencies_of(tone(channel, operator), |chip| {
            write_operator_register(chip, channel, operator, 0x30, 0x02);
        });
        let expected = EXPECTED[channel].multiple[column];
        assert_eq!(heard, every_write(expected), "{name}");
    });
}

#[test]
fn a_pitch_on_one_boundary_takes_the_multiple_path() {
    let [high, low] = FNUM.to_be_bytes();
    each_operator(|channel, operator, column, name| {
        let heard = latencies_of(tone(channel, operator), |chip| {
            write_channel_register(chip, channel, 0xA4, ((BLOCK + 1) << 3) | high);
            write_channel_register(chip, channel, 0xA0, low);
        });
        let expected = EXPECTED[channel].pitch[column];
        assert_eq!(heard, every_write(expected), "{name}");
    });
}

#[test]
fn a_split_pitch_is_heard_a_sample_after_its_low_byte() {
    // `$A4` only latches. `$A0`, a sample later, commits the F-number.
    let [high, low] = (2 * FNUM).to_be_bytes();
    each_operator(|channel, operator, column, name| {
        let tone = tone(channel, operator);
        let heard = latencies(tone.clone(), |chip, sample| match sample {
            0 => write_channel_register(chip, channel, 0xA4, (BLOCK << 3) | high),
            1 => write_channel_register(chip, channel, 0xA0, low),
            _ => {}
        });
        let expected = EXPECTED[channel].split_pitch[column];
        assert_eq!(heard, every_write(expected), "{name}");
        let latched_only = latencies_of(tone, |chip| {
            write_channel_register(chip, channel, 0xA4, (BLOCK << 3) | high);
        });
        assert_eq!(
            latched_only, [None; 3],
            "{name}: `$A4` alone changes nothing"
        );
    });
}

#[test]
fn a_small_split_pitch_change_is_heard_as_soon_as_it_lands() {
    // One F-number step down at block 4 takes the phase counter one 10-bit
    // step back on the first sample it moves, and the tone is crossing zero,
    // where one step always shows.
    let [high, low] = (FNUM - 1).to_be_bytes();
    each_operator(|channel, operator, column, name| {
        let heard = latencies(crossing(channel, operator), |chip, sample| match sample {
            0 => write_channel_register(chip, channel, 0xA4, (BLOCK << 3) | high),
            1 => write_channel_register(chip, channel, 0xA0, low),
            _ => {}
        });
        let expected = EXPECTED[channel].split_pitch[column];
        assert_eq!(heard, every_write(expected), "{name}");
    });
}

#[test]
fn feedback_reaches_s1_a_sample_late() {
    for (channel, expected) in EXPECTED.iter().enumerate() {
        let heard = latencies_of(tone(channel, S1), |chip| {
            set_algorithm(chip, channel, 7, 7);
        });
        let name = format!("channel {}", channel + 1);
        assert_eq!(heard, every_write(expected.feedback), "{name}");
    }
}

#[test]
fn pan_is_heard_after_the_channels_output_delay() {
    for (channel, expected) in EXPECTED.iter().enumerate() {
        let heard = latencies_of(tone(channel, S4), |chip| {
            write_channel_register(chip, channel, 0xB4, 0x80);
        });
        let name = format!("channel {}", channel + 1);
        assert_eq!(heard, every_write(expected.pan), "{name}");
    }
}

#[test]
fn the_dac_level_skips_channel_6s_output_delay_and_its_pan_bits_do_not() {
    // Channel 6's FM output waits a sample past the pan stage. Its DAC level
    // does not, but the pan bits still do, as they do for FM: a `$B6` write
    // is heard a sample later, the DAC alone or over a sounding FM note.
    let silent = voice(5, S4, HELD, FNUM, None);
    for (name, fm) in [("alone", silent), ("over FM", tone(5, S4))] {
        let mut dac = fm;
        dac.write_register(0, 0x2B, 0x80);
        dac.write_register(0, 0x2A, 0xC0);
        for (register, value) in [(0x2A, 0x40), (0x2B, 0x00)] {
            let heard = latencies_of(dac.clone(), |chip| chip.write_register(0, register, value));
            assert_eq!(heard, every_write(0), "{name}: `${register:02X}`");
        }
        for pan in [0x80, 0x40, 0x00] {
            let heard = latencies_of(dac.clone(), |chip| {
                write_channel_register(chip, 5, 0xB4, pan);
            });
            assert_eq!(heard, every_write(1), "{name}: `$B6` = {pan:#04x}");
        }
    }
}

#[test]
fn key_off_waits_for_the_next_envelope_update() {
    // A key-off reaching the envelope on an update sample is applied after
    // that update, so the release starts on the next one.
    each_operator(|channel, operator, column, name| {
        let held = crest(channel, operator, HELD);
        let heard = latencies_of(held, |chip| key(chip, channel, 0));
        let expected = EXPECTED[channel].key_off[column].map(Some);
        assert_eq!(heard, expected, "{name}");
    });
}

#[test]
fn a_decay_rate_write_is_heard_at_its_first_step() {
    for (channel, expected) in EXPECTED.iter().enumerate() {
        let heard = latencies_of(crest(channel, S4, HELD), |chip| {
            write_operator_register(chip, channel, S4, 0x60, 16);
        });
        let name = format!("channel {}", channel + 1);
        assert_eq!(heard, expected.decay_16.map(Some), "{name}");
    }
}

#[test]
fn slow_rates_step_on_the_global_counter() {
    // Channel 1, S4: the first step of D1R 13, RR 7 and RR 3 falls on fixed
    // envelope updates, so a later write is heard sooner.
    let decay_13 = latencies_of(crest(0, S4, HELD), |chip| {
        write_operator_register(chip, 0, S4, 0x60, 13);
    });
    assert_eq!(decay_13, [Some(83), Some(82), Some(81)], "D1R 13");
    for (release, expected) in [(7, [11, 10, 9]), (3, [227, 226, 225])] {
        let patch = Operator {
            sustain_release: 0xF0 | release,
            ..HELD
        };
        let heard = latencies_of(crest(0, S4, patch), |chip| key(chip, 0, 0));
        assert_eq!(heard, expected.map(Some), "RR {release}");
    }
}

#[test]
fn a_fast_decay_starts_two_samples_after_its_key_on_at_the_earliest() {
    // An AR 31 key-on attacks at once. The envelope turns to decay on the
    // sample after, so the first D1R 24 step comes with the first update at
    // least two samples after the key-on reaches the envelope.
    let decaying = Operator {
        am_decay: 24,
        ..HELD
    };
    for (channel, expected) in EXPECTED.iter().enumerate() {
        let silent = voice(channel, S4, HELD, FNUM, None);
        let mut onsets = Vec::new();
        let mut steps = Vec::new();
        for (held, decaying) in at_writes(silent)
            .into_iter()
            .zip(at_writes(voice(channel, S4, decaying, FNUM, None)))
        {
            let (mut keyed, mut decaying) = (held.clone(), decaying);
            key(&mut keyed, channel, 0xF);
            key(&mut decaying, channel, 0xF);
            onsets.push(first_difference(&held, &keyed).expect("keyed"));
            steps.push(first_difference(&keyed, &decaying).expect("decays"));
        }
        let name = format!("channel {}", channel + 1);
        assert_eq!(onsets, [expected.key_on[0]; 3], "{name}: the onset");
        assert_eq!(steps, expected.decay_24, "{name}: the first step");
    }
}

#[test]
fn an_attack_starts_at_the_first_update_after_its_key_on() {
    // Channel 1, S4, AR 20 at F-number 0x430: the key-on before sample 4002
    // reaches the envelope on an update sample, after its update, so the
    // attack starts three samples later than the other two writes'.
    let patch = Operator {
        key_scale_attack: 20,
        ..HELD
    };
    let silent = voice(0, S4, patch, 0x430, None);
    let heard = latencies_of(silent, |chip| key(chip, 0, 0xF));
    assert_eq!(heard, [Some(66), Some(66), Some(67)]);
}

#[test]
fn s1_modulating_s2_hears_its_total_level_a_sample_late() {
    // Algorithm 4: S1 → S2 within the sample. S1's TL is heard through S2.
    let mut chip = chip();
    set_algorithm(&mut chip, 0, 4, 0);
    for (operator, patch) in [HELD, HELD, Operator::SILENT, Operator::SILENT]
        .into_iter()
        .enumerate()
    {
        set_operator(&mut chip, 0, operator, patch);
    }
    set_pitch(&mut chip, 0, BLOCK, FNUM);
    render(&mut chip, WRITES[0] - 40);
    key(&mut chip, 0, 0xF);
    render(&mut chip, 40);
    let heard = latencies_of(chip, |chip| {
        write_operator_register(chip, 0, S1, 0x40, 0x10)
    });
    assert_eq!(heard, every_write(2));
}

/// One carrier decayed to a -12 dB plateau: D1R 20 down to SL 4, slow
/// enough that a new attack holds near full level for its first cycle.
fn plateau(operator: usize) -> Opn2 {
    let patch = Operator {
        am_decay: 20,
        sustain_release: 0x4F,
        ..Operator::SINE
    };
    voice(0, operator, patch, FNUM, Some(1000))
}

fn peak(samples: &[[i32; 2]]) -> i32 {
    samples
        .iter()
        .map(|frame| frame[0].abs())
        .max()
        .expect("samples")
}

#[test]
fn key_off_then_on_between_samples_retriggers() {
    // The edges reach S2-S4 together 2 samples on and S1 a sample later.
    // Either way the restarted phase gives one silent sample, then a new
    // attack at full level.
    for (operator, attack) in [(0, 3), (1, 2), (2, 2), (3, 2)] {
        let mut reference = plateau(operator);
        let mut retriggered = reference.clone();
        key(&mut retriggered, 0, 0);
        key(&mut retriggered, 0, 0xF);
        let before = render(&mut reference, 300);
        let after = render(&mut retriggered, 300);
        let name = format!("S{}", operator + 1);
        assert_eq!(before[..3], after[..3], "{name}: nothing before the edges");
        assert_eq!(after[attack + 1], [0, 0], "{name}: the phase restarts");
        assert_ne!(after[attack + 2], [0, 0], "{name}: heard from here");
        assert!(peak(&before) < 70, "{name}: the plateau is -12 dB");
        assert!(peak(&after[..200]) > 200, "{name}: a new attack");
    }
}

#[test]
fn key_on_then_off_between_samples_leaves_no_note() {
    for operator in 0..4 {
        let mut chip = voice(0, operator, Operator::SINE, FNUM, None);
        key(&mut chip, 0, 0xF);
        key(&mut chip, 0, 0);
        let samples = render(&mut chip, 2000);
        assert!(
            samples[1000..].iter().all(|frame| *frame == [0, 0]),
            "S{} is released",
            operator + 1
        );
    }
}

#[test]
fn csm_keys_channel_3_through_the_same_output_latch() {
    // NA 1023 overflows on the first sample; the CSM key reaches S4's
    // envelope at once, and the tone is heard two samples later, like a
    // key-on edge past the key path. The patch settles first, so the CSM
    // key-on finds AR 31.
    let mut csm = chip();
    set_algorithm(&mut csm, 2, 7, 0);
    set_operator(&mut csm, 2, S4, Operator::SINE);
    set_pitch(&mut csm, 2, BLOCK, FNUM);
    settle(&mut csm);
    csm.write_register(0, 0x24, 0xFF);
    csm.write_register(0, 0x25, 0x03);
    let heard = first_change(&csm, LATENCY_LIMIT, |chip, sample| {
        if sample == 0 {
            chip.write_register(0, 0x27, 0x81);
        }
    });
    assert_eq!(heard, Some(2));
}
