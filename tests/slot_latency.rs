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
    Operator, every_write, key, latencies, latencies_of, render, set_algorithm, set_operator,
    set_pitch, write_channel_register, write_operator_register,
};
use opn2::{ChipVariant, Opn2};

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

/// AMS (`$B4` bits 5-4): slot 8, like a lone `$A0` without the phase-step
/// sample. Slots 0-7 (every S1, and S3 on channels 1 and 2) take a write a
/// sample late; slots 8-23 take it at once.
const AMS: Grid = [
    [2, 1, 2, 1],
    [3, 2, 3, 2],
    [2, 1, 1, 1],
    [3, 2, 2, 2],
    [2, 1, 1, 1],
    [3, 2, 2, 2],
];

/// Pan (`$B4` bits 7-6): bypasses the FM latch, delayed only by the channel's
/// output delay (channels 2 and 6).
const PAN: [usize; 6] = [0, 1, 0, 0, 0, 1];

/// Block 4, F-number 32: a 4096-sample cycle, keyed 1000 samples before
/// [`WRITE`] so the sine sits on its positive crest (full 9-bit level) across
/// the measured window.
const CREST_FNUM: u16 = 32;
const CREST_KEY_ON: usize = WRITE - 1000;

/// A held sine with SL 15 so it stays in decay while D1R is 0.
const HELD: Operator = Operator {
    sustain_release: 0xFF,
    ..Operator::SINE
};

#[derive(Clone, Copy)]
struct Setup {
    variant: ChipVariant,
    block: u8,
    fnum: u16,
    output_reg: u8,
    key_on: usize,
}

impl Setup {
    const DEFAULT: Setup = Setup {
        variant: ChipVariant::Ym3438Cmos,
        block: BLOCK,
        fnum: FNUM,
        output_reg: 0xC0,
        key_on: KEY_ON,
    };

    const fn crest(variant: ChipVariant, output_reg: u8) -> Self {
        Setup {
            variant,
            block: BLOCK,
            fnum: CREST_FNUM,
            output_reg,
            key_on: CREST_KEY_ON,
        }
    }
}

/// A chip playing `patches` on `channel` with an algorithm, keyed on
/// before `setup.key_on` and run to [`WRITE`].
fn drained_at(channel: usize, algorithm: u8, patches: [Operator; 4], setup: Setup) -> Opn2 {
    let mut chip = Opn2::new(setup.variant);
    set_algorithm(&mut chip, channel, algorithm, 0);
    for (operator, patch) in patches.into_iter().enumerate() {
        set_operator(&mut chip, channel, operator, patch);
    }
    set_pitch(&mut chip, channel, setup.block, setup.fnum);
    write_channel_register(&mut chip, channel, 0xB4, setup.output_reg);
    render(&mut chip, setup.key_on);
    key(&mut chip, channel, 0xF);
    render(&mut chip, WRITE - setup.key_on);
    chip
}

/// A chip playing `patches` on `channel` with an algorithm, keyed on
/// before [`KEY_ON`] and run to [`WRITE`].
fn drained(channel: usize, algorithm: u8, patches: [Operator; 4]) -> Opn2 {
    drained_at(channel, algorithm, patches, Setup::DEFAULT)
}

/// One operator of `channel` as the only carrier sounding (algorithm 7).
fn solo_at(channel: usize, operator: usize, patch: Operator, setup: Setup) -> Opn2 {
    let mut patches = [Operator::SILENT; 4];
    patches[operator] = patch;
    drained_at(channel, 7, patches, setup)
}

/// One operator of `channel` as the only carrier sounding (algorithm 7).
fn solo(channel: usize, operator: usize) -> Opn2 {
    solo_at(channel, operator, SOLO, Setup::DEFAULT)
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
fn detune_reaches_each_slot_with_multiple_on_scale_slot_14() {
    use ChipVariant::{Ym2612Discrete, Ym3438Cmos};

    // Negative detune overflow from a stationary phase (fnum 0, MUL 15) jumps
    // the 10-bit phase on its very first step, exposing the exact slot-14 grid
    // for every channel and operator in both directions.
    let stationary = Operator {
        detune_multiple: 0x0F,
        ..SOLO
    };
    let overflowing = Operator {
        detune_multiple: 0x7F,
        ..SOLO
    };
    each_slot(|channel, operator, name| {
        let expected = every_write(MULTIPLE[channel][operator]);
        for variant in [Ym3438Cmos, Ym2612Discrete] {
            let setup = Setup {
                variant,
                block: 1,
                fnum: 0,
                ..Setup::DEFAULT
            };
            let base = solo_at(channel, operator, stationary, setup);
            for dt in [5u8, 6, 7] {
                let heard = latencies_of(base.clone(), |chip| {
                    write_operator_register(chip, channel, operator, 0x30, (dt << 4) | 0x0F);
                });
                assert_eq!(heard, expected, "{name} {variant:?} DT 0->{dt}");
            }
            // Control: DT 4 is -0 (zero detune step), so no phase advance.
            let noop = latencies_of(base, |chip| {
                write_operator_register(chip, channel, operator, 0x30, 0x4F);
            });
            assert_eq!(noop, [None; 3], "{name} {variant:?} DT 0->4");
        }
        // Reverse direction: stopping detune overflow (DT 7 -> 0, MUL 15 kept).
        let moving = solo_at(
            channel,
            operator,
            overflowing,
            Setup {
                block: 0,
                fnum: 0,
                ..Setup::DEFAULT
            },
        );
        let stopped = latencies_of(moving, |chip| {
            write_operator_register(chip, channel, operator, 0x30, 0x0F);
        });
        assert_eq!(stopped, expected, "{name} DT 7->0");
    });

    // Normal non-overflow pitch (block 5, fnum 0x400, MUL 15, positive DT 0->3):
    // S2, S3 and S4 on one channel share key-on timing and phase, so a slot-14
    // late operator matches S4 written one sample later sample-for-sample.
    let normal = Setup {
        block: 5,
        fnum: 0x400,
        ..Setup::DEFAULT
    };
    for channel in 0..6 {
        let run = |operator: usize, write_at: usize| {
            let mut chip = solo_at(channel, operator, stationary, normal);
            let mut out = Vec::with_capacity(64);
            for sample in 0..64 {
                if sample == write_at {
                    write_operator_register(&mut chip, channel, operator, 0x30, 0x3F);
                }
                out.push(chip.clock_native_sample());
            }
            out
        };
        let s4_now = run(3, 0);
        let s4_late = run(3, 1);
        assert_ne!(
            s4_now,
            s4_late,
            "ch{} S4 distinguishes 1 sample",
            channel + 1
        );
        let s2 = run(1, 0);
        let s3 = run(2, 0);
        assert_eq!(
            s2,
            if channel < 2 { &s4_late } else { &s4_now }[..],
            "ch{} S2 positive DT follows slot 14",
            channel + 1
        );
        assert_eq!(
            s3,
            s4_late,
            "ch{} S3 positive DT follows slot 14",
            channel + 1
        );
    }
}

#[test]
fn am_enable_reaches_each_slot_with_total_level_on_scale_slot_14() {
    use ChipVariant::{Ym2612Discrete, Ym3438Cmos};

    // With the LFO off ($22 = 0), AM sits at its full depth (126 steps).
    // At AMS 3 ($B4 = 0xF0), toggling $60 bit 7 changes attenuation at once
    // on slot 14 (TOTAL_LEVEL's grid), in both directions and on both DACs.
    let am_on = Operator {
        am_decay: 0x80,
        ..HELD
    };
    each_slot(|channel, operator, name| {
        let expected = every_write(TOTAL_LEVEL[channel][operator]);
        for variant in [Ym3438Cmos, Ym2612Discrete] {
            let setup = Setup::crest(variant, 0xF0);
            let off = solo_at(channel, operator, HELD, setup);
            let enabling = latencies_of(off, |chip| {
                write_operator_register(chip, channel, operator, 0x60, 0x80);
            });
            assert_eq!(enabling, expected, "{name} {variant:?} AM 0->1");

            let on = solo_at(channel, operator, am_on, setup);
            let disabling = latencies_of(on, |chip| {
                write_operator_register(chip, channel, operator, 0x60, 0x00);
            });
            assert_eq!(disabling, expected, "{name} {variant:?} AM 1->0");
        }

        // Control: with AMS 0, toggling AM enable changes nothing.
        let ams_off = solo_at(channel, operator, HELD, Setup::crest(Ym3438Cmos, 0xC0));
        let muted_am = latencies_of(ams_off.clone(), |chip| {
            write_operator_register(chip, channel, operator, 0x60, 0x80);
        });
        assert_eq!(muted_am, [None; 3], "{name} AM 0->1 with AMS 0");

        // Control: $60 splits AM enable (Scale slot 14) from D1R (buffered
        // Rates). Writing $60 = 0x9F with AMS 3 is heard at TOTAL_LEVEL; the
        // same write with AMS 0 waits strictly longer for D1R's rate update.
        let ams_on = solo_at(channel, operator, HELD, Setup::crest(Ym3438Cmos, 0xF0));
        let both_ams_on = latencies_of(ams_on, |chip| {
            write_operator_register(chip, channel, operator, 0x60, 0x9F);
        });
        assert_eq!(both_ams_on, expected, "{name} $60=0x9F AM before D1R");
        let both_ams_off = latencies_of(ams_off, |chip| {
            write_operator_register(chip, channel, operator, 0x60, 0x9F);
        });
        for (phase, sample) in both_ams_off.into_iter().enumerate() {
            let sample = sample.expect("D1R 31 eventually decays");
            assert!(
                sample > TOTAL_LEVEL[channel][operator],
                "{name} phase {phase}: D1R ({sample}) must lag AM ({})",
                TOTAL_LEVEL[channel][operator]
            );
        }
    });
}

#[test]
fn ams_reaches_each_slot_on_pitch_slot_8() {
    use ChipVariant::{Ym2612Discrete, Ym3438Cmos};

    // With AM enabled and the LFO off (depth 126), changing AMS ($B4 bits 5-4)
    // reaches slots 8..23 within the sample and slots 0..7 (every S1, plus S3
    // on channels 1-2) a sample later, while pan ($B4 bits 7-6) still bypasses
    // the FM latch.
    let am_on = Operator {
        am_decay: 0x80,
        ..HELD
    };
    each_slot(|channel, operator, name| {
        let expected = every_write(AMS[channel][operator]);
        for variant in [Ym3438Cmos, Ym2612Discrete] {
            let ams0 = solo_at(channel, operator, am_on, Setup::crest(variant, 0xC0));
            for (ams, reg) in [(1u8, 0xD0u8), (2, 0xE0), (3, 0xF0)] {
                let heard = latencies_of(ams0.clone(), |chip| {
                    write_channel_register(chip, channel, 0xB4, reg);
                });
                assert_eq!(heard, expected, "{name} {variant:?} AMS 0->{ams}");
            }
            let ams3 = solo_at(channel, operator, am_on, Setup::crest(variant, 0xF0));
            for (ams, reg) in [(2u8, 0xE0u8), (1, 0xD0), (0, 0xC0)] {
                let heard = latencies_of(ams3.clone(), |chip| {
                    write_channel_register(chip, channel, 0xB4, reg);
                });
                assert_eq!(heard, expected, "{name} {variant:?} AMS 3->{ams}");
            }
        }

        // Control: with AM disabled on the operator, AMS changes nothing.
        let am_off = solo_at(channel, operator, HELD, Setup::crest(Ym3438Cmos, 0xC0));
        let no_am = latencies_of(am_off, |chip| {
            write_channel_register(chip, channel, 0xB4, 0xF0);
        });
        assert_eq!(no_am, [None; 3], "{name} AMS with AM disabled");

        // Control: one $B4 write (0xC0 -> 0xB0) mutes right via pan at
        // output_delay while changing left via AMS at slot 8.
        let mut baseline = solo_at(channel, operator, am_on, Setup::crest(Ym3438Cmos, 0xC0));
        let mut written = baseline.clone();
        write_channel_register(&mut written, channel, 0xB4, 0xB0);
        let ref_out = render(&mut baseline, 16);
        let new_out = render(&mut written, 16);
        let left_change = (0..16).find(|&i| ref_out[i][0] != new_out[i][0]);
        let right_change = (0..16).find(|&i| ref_out[i][1] != new_out[i][1]);
        assert_eq!(
            left_change,
            Some(AMS[channel][operator]),
            "{name} $B4 left (AMS)"
        );
        assert_eq!(right_change, Some(PAN[channel]), "{name} $B4 right (pan)");
    });
}

#[test]
fn pms_reaches_each_slot_on_pitch_slot_8_a_sample_after_ams() {
    // Enable LFO at rate 7 (period 6 samples/step) so at sample WRITE (4000)
    // counter = (4000 / 6) & 0x7F = 26, pm_step = 6 (near the triangle peak).
    // PMS changes the phase step at the end of the sample, so it is heard
    // one sample after AMS (slot 8).
    each_slot(|channel, operator, name| {
        for variant in [ChipVariant::Ym3438Cmos, ChipVariant::Ym2612Discrete] {
            let mut chip = Opn2::new(variant);
            chip.write_register(0, 0x22, 0x0F); // LFO on, fastest rate
            set_algorithm(&mut chip, channel, 7, 0);
            for slot in 0..4 {
                let patch = if slot == operator {
                    SOLO
                } else {
                    Operator::SILENT
                };
                set_operator(&mut chip, channel, slot, patch);
            }
            // Use block 7 so a single sample of vibrato moves the 10-bit phase
            // by multiple sine-table entries on the very first sample it acts.
            set_pitch(&mut chip, channel, 7, 0x400);
            write_channel_register(&mut chip, channel, 0xB4, 0xC0); // PMS 0
            render(&mut chip, KEY_ON);
            key(&mut chip, channel, 0xF);
            render(&mut chip, WRITE - KEY_ON);

            let mut reference = chip.clone();
            write_channel_register(&mut chip, channel, 0xB4, 0xC7); // PMS 7
            let ref_out = render(&mut reference, 16);
            let new_out = render(&mut chip, 16);
            let change = (0..16).find(|&i| ref_out[i] != new_out[i]);
            assert_eq!(
                change,
                Some(AMS[channel][operator] + 1),
                "{name} ({variant:?}) PMS"
            );
        }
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

#[test]
fn every_direct_modulation_link_follows_the_twelve_slot_pipeline() {
    // Channel 1 (TL latencies: S1=2, S2=2, S3=2, S4=1).
    // Compute order is S1 (0), S3 (6), S2 (12), S4 (18) with PIPELINE_SLOTS=12:
    //   Same-sample (+0): S1->S2, S1->S4, S3->S4
    //   1-sample delay (+1): S1->S3, S2->S3, S2->S4
    // Check direct links into carriers (and chains where an intermediate
    // operator is held steady at TL 0 so a TL 0x7F->0x10 write on `source`
    // propagates directly into the carrier).
    let link_latency = |algorithm: u8, source: usize, active_ops: &[usize]| {
        let mut patches = [Operator::SILENT; 4];
        for &op in active_ops {
            patches[op] = SOLO;
        }
        patches[source] = Operator {
            total_level: 0x7F,
            ..SOLO
        };
        latencies_of(drained(0, algorithm, patches), |chip| {
            write_operator_register(chip, 0, source, 0x40, 0x10);
        })
    };

    // Direct links into carriers:
    //   Alg 4: S1 -> S2 (same sample => S1 TL latency 2)
    assert_eq!(link_latency(4, 0, &[1]), every_write(2), "alg 4 S1->S2");
    //   Alg 5: S1 -> S2 (same sample => 2), S1 -> S3 (delayed => 3), S1 -> S4 (same sample => 2)
    assert_eq!(link_latency(5, 0, &[1]), every_write(2), "alg 5 S1->S2");
    assert_eq!(link_latency(5, 0, &[2]), every_write(3), "alg 5 S1->S3");
    assert_eq!(link_latency(5, 0, &[3]), every_write(2), "alg 5 S1->S4");
    //   Alg 6: S1 -> S2 (same sample => 2)
    assert_eq!(link_latency(6, 0, &[1]), every_write(2), "alg 6 S1->S2");
    //   Alg 2: S1 -> S4 (same sample => 2), S3 -> S4 (same sample => 2)
    assert_eq!(link_latency(2, 0, &[3]), every_write(2), "alg 2 S1->S4");
    assert_eq!(link_latency(2, 2, &[3]), every_write(2), "alg 2 S3->S4");
    //   Alg 3: S2 -> S4 (delayed => 3), S3 -> S4 (same sample => 2)
    assert_eq!(link_latency(3, 1, &[3]), every_write(3), "alg 3 S2->S4");
    assert_eq!(link_latency(3, 2, &[3]), every_write(2), "alg 3 S3->S4");
    //   Alg 4: S3 -> S4 (same sample => 2)
    assert_eq!(link_latency(4, 2, &[3]), every_write(2), "alg 4 S3->S4");

    // Two-hop links involving S1->S3 and S2->S3 (both delayed +1, then S3->S4 same-sample +0):
    //   Alg 1: S1 -> S3 -> S4 (2 + 1 + 0 = 3), S2 -> S3 -> S4 (2 + 1 + 0 = 3)
    assert_eq!(
        link_latency(1, 0, &[2, 3]),
        every_write(3),
        "alg 1 S1->S3->S4"
    );
    assert_eq!(
        link_latency(1, 1, &[2, 3]),
        every_write(3),
        "alg 1 S2->S3->S4"
    );
    //   Alg 2: S2 -> S3 -> S4 (2 + 1 + 0 = 3)
    assert_eq!(
        link_latency(2, 1, &[2, 3]),
        every_write(3),
        "alg 2 S2->S3->S4"
    );
    //   Alg 3: S1 -> S2 -> S4 (2 + 0 + 1 = 3)
    assert_eq!(
        link_latency(3, 0, &[1, 3]),
        every_write(3),
        "alg 3 S1->S2->S4"
    );
    //   Alg 0: S1 -> S2 -> S3 -> S4 (2 + 0 + 1 + 0 = 3)
    assert_eq!(
        link_latency(0, 0, &[1, 2, 3]),
        every_write(3),
        "alg 0 S1->S2->S3->S4"
    );
}
