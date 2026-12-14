//! Sustain-level (`$80` bits 7–4) uptake, lower-half-band equality, and
//! non-chained pre-key envelope turns through the public API.
//!
//! Each test pairs the modeled behavior with a contrast that distinguishes it
//! from the older model (control-timed SL on slot 6, 5-bit full-band SL
//! equality, and chained post-key turns on update samples).
//!
//! Observation limits:
//! - SL 0..=14 were directly probed across the 16-step half-band boundary;
//!   SL 15's upper half (`0x3F0..=0x3FF`) overlaps the silence band (`0x3F0`),
//!   which already clamps non-attack levels to `0x3FF` on the next sample.
//! - Simultaneous `$80` (SL + RR) and back-to-back `$80` writes follow from
//!   both nibbles sharing the buffered slot-14 rate line.
//! - The SSG-EG fast-decay skip test exercises an inferred consequence of the
//!   6-bit comparison (`att >> 4 == sustain_band << 1`) under 4x SSG-EG steps
//!   at rates 58–59, not a directly measured SSG-EG hardware trace.

mod common;

use common::{
    Operator, key, render, set_algorithm, set_operator, set_pitch, write_operator_register,
};
use opn2::{ChipVariant, Opn2};

/// A full-level sine held in decay (`SL = 15, D1R = 0, RR = 15`).
const HELD: Operator = Operator {
    sustain_release: 0xFF,
    ..Operator::SINE
};

/// Operator slot `0..24` in compute order: S1, S3, S2, S4 across channels 1–6.
fn slot(channel: usize, operator: usize) -> usize {
    [0, 12, 6, 18][operator] + channel
}

/// Buffered slot-14 uptake delay for envelope rates and SL, in native samples.
fn rate_pickup(slot: usize) -> usize {
    if slot >= 14 { 1 } else { 2 }
}

/// `$28` key path delay from write to envelope, in native samples.
fn key_delay(channel: usize, operator: usize) -> usize {
    let channel_delay = if channel < 2 { 2 } else { 1 };
    channel_delay + usize::from(operator == 0)
}

/// One carrier in algorithm 7 on `variant`, not yet keyed on.
fn lone(
    variant: ChipVariant,
    channel: usize,
    operator: usize,
    patch: Operator,
    block: u8,
    fnum: u16,
) -> Opn2 {
    let mut chip = Opn2::new(variant);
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

/// First sample index where two stereo streams differ.
fn first_diff(a: &[[i32; 2]], b: &[[i32; 2]]) -> Option<usize> {
    a.iter().zip(b).position(|(x, y)| x != y)
}

/// Render `end` samples starting from `base` (already at `t0`), applying a
/// single `$80` write at `write_at` if given.
fn run_sl_write(
    base: &Opn2,
    t0: usize,
    channel: usize,
    operator: usize,
    write_at: Option<(usize, u8)>,
    end: usize,
) -> Vec<[i32; 2]> {
    let mut chip = base.clone();
    match write_at {
        Some((at, value)) => {
            let mut out = render(&mut chip, at - t0);
            write_operator_register(&mut chip, channel, operator, 0x80, value);
            out.extend(render(&mut chip, end - at));
            out
        }
        None => render(&mut chip, end - t0),
    }
}

#[test]
fn sustain_level_uptake_follows_buffered_rates_across_all_24_slots_and_both_models() {
    use ChipVariant::{Ym2612Discrete, Ym3438Cmos};

    for variant in [Ym3438Cmos, Ym2612Discrete] {
        for channel in 0..6 {
            for operator in 0..4 {
                let id = slot(channel, operator);
                let pickup = rate_pickup(id);
                let kd = key_delay(channel, operator);
                // With key-on at 200 and AR=31, D1R=31:
                // kd=1 -> K=201, Attack->Decay at 202, updates 203(8), 206(16), 209(24), 212(32).
                // kd=2 -> K=202, Attack->Decay at 203, updates 206(8), 209(16), 212(24), 215(32).
                // kd=3 -> K=203, Attack->Decay at 204, updates 206(8), 209(16), 212(24), 215(32).
                let hit_32 = if kd == 1 { 212 } else { 215 };
                let name = format!(
                    "{variant:?} ch{} S{} (slot {id})",
                    channel + 1,
                    operator + 1
                );

                // A: SL 15 -> 1 during fast decay (D1R=31, D2R=0). Last write
                // stopping at attenuation 32 arrives on the next update (hit_32 + 3).
                let fast_sl15 = Operator {
                    am_decay: 31,
                    sustain_rate: 0,
                    ..HELD
                };
                let mut base_a = lone(variant, channel, operator, fast_sl15, 4, 1024);
                render(&mut base_a, 200);
                key(&mut base_a, channel, 0xF);
                let ref_stop =
                    run_sl_write(&base_a, 200, channel, operator, Some((204, 0x1F)), 270);
                let last_stop = hit_32 + 3 - pickup;
                assert_eq!(
                    run_sl_write(
                        &base_a,
                        200,
                        channel,
                        operator,
                        Some((last_stop, 0x1F)),
                        270
                    ),
                    ref_stop,
                    "{name}: SL 15->1 at {last_stop} stops at 32"
                );
                assert_ne!(
                    run_sl_write(
                        &base_a,
                        200,
                        channel,
                        operator,
                        Some((last_stop + 1, 0x1F)),
                        270
                    ),
                    ref_stop,
                    "{name}: SL 15->1 at {} misses 32",
                    last_stop + 1
                );

                // B: SL 1 -> 15 during fast decay (D1R=31, D2R=0). Decay -> Sustain
                // runs on hit_32 + 1 (non-update), so SL 15 must arrive by hit_32 + 1
                // to keep decaying.
                let fast_sl1 = Operator {
                    sustain_release: 0x1F,
                    ..fast_sl15
                };
                let mut base_b = lone(variant, channel, operator, fast_sl1, 4, 1024);
                render(&mut base_b, 200);
                key(&mut base_b, channel, 0xF);
                let ref_held = run_sl_write(&base_b, 200, channel, operator, None, 270);
                let last_escape = hit_32 + 1 - pickup;
                assert_ne!(
                    run_sl_write(
                        &base_b,
                        200,
                        channel,
                        operator,
                        Some((last_escape, 0xFF)),
                        270
                    ),
                    ref_held,
                    "{name}: SL 1->15 at {last_escape} prevents Sustain"
                );
                assert_eq!(
                    run_sl_write(
                        &base_b,
                        200,
                        channel,
                        operator,
                        Some((last_escape + 1, 0xFF)),
                        270
                    ),
                    ref_held,
                    "{name}: SL 1->15 at {} is too late",
                    last_escape + 1
                );

                // C: Zero D1R (D1R=0, D2R=31, SL 15 -> 0) while held in Decay at 0.
                // Arrival on a non-update sample turns before the next update (D2R
                // steps on that update); arrival on an update sample consumes that
                // update. Moving W by +1 changes output iff (W + pickup) % 3 == 1.
                let zero_d1r = Operator {
                    am_decay: 0,
                    sustain_rate: 31,
                    ..HELD
                };
                let mut base_c = lone(variant, channel, operator, zero_d1r, 4, 1024);
                render(&mut base_c, 200);
                key(&mut base_c, channel, 0xF);
                render(&mut base_c, 150);
                let mut prev =
                    run_sl_write(&base_c, 350, channel, operator, Some((350, 0x0F)), 400);
                for delay in 0..6 {
                    let next = run_sl_write(
                        &base_c,
                        350,
                        channel,
                        operator,
                        Some((351 + delay, 0x0F)),
                        400,
                    );
                    let landing = 350 + delay;
                    let jumped = (landing + pickup) % 3 == 1;
                    assert_eq!(
                        first_diff(&prev, &next).is_some(),
                        jumped,
                        "{name}: zero-D1R SL 15->0 landing {landing}"
                    );
                    prev = next;
                }
            }
        }
    }
}

#[test]
fn sustain_level_matches_only_the_lower_16_steps_of_each_band() {
    use ChipVariant::{Ym2612Discrete, Ym3438Cmos};

    // Block 0, F-number 0x300 (key code 0), MUL 15 (~182 samples/cycle),
    // D1R 24 -> rate 48 (+1 attenuation per update), D2R 0.
    // On channel 1 S4 (slot 18: kd=2, pickup=1), key-on at 100 reaches EG at
    // 102, turns Decay at 103, and reaches attenuation `a` on update `101 + 3*a`.
    let patch = Operator {
        detune_multiple: 0x0F,
        am_decay: 24,
        sustain_rate: 0,
        ..HELD
    };
    for (variant, levels) in [
        (Ym3438Cmos, (0..15u8).collect::<Vec<_>>()),
        (Ym2612Discrete, vec![0, 1, 7, 14]),
    ] {
        let mut base = lone(variant, 0, 3, patch, 0, 0x300);
        render(&mut base, 100);
        key(&mut base, 0, 0xF);
        for sl in levels {
            let att_lo = usize::from(sl) * 32 + 15;
            let att_hi = att_lo + 1;
            // Write at `101 + 3*a` so SL arrives at `101 + 3*a + 1` (non-update
            // sample right after attenuation steps to `a`).
            let w_lo = 101 + 3 * att_lo;
            let w_hi = 101 + 3 * att_hi;
            let end = w_hi + 800;
            let sl_byte = (sl << 4) | 0x0F;

            let control = run_sl_write(&base, 100, 0, 3, None, end);
            let caught = run_sl_write(&base, 100, 0, 3, Some((w_lo, sl_byte)), end);
            let missed = run_sl_write(&base, 100, 0, 3, Some((w_hi, sl_byte)), end);

            assert_ne!(
                caught, control,
                "{variant:?} SL {sl}: att {att_lo} (lower half) must turn to Sustain"
            );
            assert_eq!(
                missed, control,
                "{variant:?} SL {sl}: att {att_hi} (upper half) must not turn to Sustain"
            );
        }
    }
}

#[test]
fn non_chained_turns_allow_sl_override_near_key_on_and_non_update_d2r_handoff() {
    use ChipVariant::{Ym2612Discrete, Ym3438Cmos};

    // Part 1: AR=31, D1R=31, D2R=0, SL=0. Key-on at k0 reaches EG at K = k0 + kd,
    // turns Attack->Decay on K+1 and checks SL on K+2 (never chaining on K or on
    // an update). SL 0->15 arriving by K+2 keeps the note decaying across all 24
    // slots and all 3 update-cycle phases.
    let sl0 = Operator {
        am_decay: 31,
        sustain_rate: 0,
        sustain_release: 0x0F,
        ..Operator::SINE
    };
    for channel in 0..6 {
        for operator in 0..4 {
            let id = slot(channel, operator);
            let pickup = rate_pickup(id);
            let kd = key_delay(channel, operator);
            for phase in 0..3 {
                let k0 = 200 + phase;
                let mut base = lone(Ym3438Cmos, channel, operator, sl0, 4, 1024);
                render(&mut base, k0);
                key(&mut base, channel, 0xF);
                let held = run_sl_write(&base, k0, channel, operator, None, k0 + 60);
                let last_override = k0 + kd + 2 - pickup;
                assert_ne!(
                    run_sl_write(
                        &base,
                        k0,
                        channel,
                        operator,
                        Some((last_override, 0xFF)),
                        k0 + 60
                    ),
                    held,
                    "slot {id} k0={k0}: SL 0->15 at {last_override} overrides Sustain"
                );
                assert_eq!(
                    run_sl_write(
                        &base,
                        k0,
                        channel,
                        operator,
                        Some((last_override + 1, 0xFF)),
                        k0 + 60
                    ),
                    held,
                    "slot {id} k0={k0}: SL 0->15 at {} misses K+2",
                    last_override + 1
                );
            }
        }
    }

    // Part 2: D1R=31, D2R=31, SL 15->1 after reaching att=32 on hit_32.
    // Arrival on non-update sample hit_32+2 turns Decay->Sustain before hit_32+3,
    // so hit_32+3 steps D2R (+8, matching SL 15). Arrival on update sample
    // hit_32+3 turns in place of the update, skipping one +8 step.
    let same_rates = Operator {
        am_decay: 31,
        sustain_rate: 31,
        ..HELD
    };
    for variant in [Ym3438Cmos, Ym2612Discrete] {
        for (channel, operator) in [(0, 0), (2, 2), (0, 3)] {
            let id = slot(channel, operator);
            let pickup = rate_pickup(id);
            let kd = key_delay(channel, operator);
            let hit_32 = if kd == 1 { 212 } else { 215 };

            let mut base = lone(variant, channel, operator, same_rates, 4, 1024);
            render(&mut base, 200);
            key(&mut base, channel, 0xF);
            let unchanged = run_sl_write(&base, 200, channel, operator, None, 260);
            let non_update = run_sl_write(
                &base,
                200,
                channel,
                operator,
                Some((hit_32 + 2 - pickup, 0x1F)),
                260,
            );
            let on_update = run_sl_write(
                &base,
                200,
                channel,
                operator,
                Some((hit_32 + 3 - pickup, 0x1F)),
                260,
            );
            assert_eq!(
                non_update, unchanged,
                "{variant:?} slot {id}: non-update turn lets next update step D2R"
            );
            assert_ne!(
                on_update, unchanged,
                "{variant:?} slot {id}: update-sample turn consumes that update"
            );
        }
    }
}

#[test]
fn simultaneous_sl_and_rr_writes_and_key_off_at_sustain_boundary() {
    use ChipVariant::{Ym2612Discrete, Ym3438Cmos};

    // Part 1: A single `$80` write changing both SL (15 -> 1) and RR (0 -> 15)
    // uses the same buffered slot-14 uptake on both paths across both models.
    let patch = Operator {
        am_decay: 31,
        sustain_rate: 0,
        sustain_release: 0xF0,
        ..Operator::SINE
    };
    for variant in [Ym3438Cmos, Ym2612Discrete] {
        for (channel, operator) in [(0, 0), (0, 2), (3, 1), (0, 3)] {
            let id = slot(channel, operator);
            let pickup = rate_pickup(id);
            let kd = key_delay(channel, operator);
            let hit_32 = if kd == 1 { 212 } else { 215 };

            let mut keyed = lone(variant, channel, operator, patch, 4, 1024);
            render(&mut keyed, 200);
            key(&mut keyed, channel, 0xF);

            // Held note: SL half of `$80 = 0x1F` stops at 32 iff W <= hit_32 + 3 - pickup.
            let ref_stop = run_sl_write(&keyed, 200, channel, operator, Some((204, 0x1F)), 270);
            let last_sl = hit_32 + 3 - pickup;
            assert_eq!(
                run_sl_write(&keyed, 200, channel, operator, Some((last_sl, 0x1F)), 270),
                ref_stop,
                "{variant:?} slot {id}: simultaneous `$80` SL stops at {last_sl}"
            );
            assert_ne!(
                run_sl_write(
                    &keyed,
                    200,
                    channel,
                    operator,
                    Some((last_sl + 1, 0x1F)),
                    270
                ),
                ref_stop,
                "{variant:?} slot {id}: simultaneous `$80` SL misses at {}",
                last_sl + 1
            );

            // Keyed-off note: RR half of the exact same `$80 = 0x1F` crosses
            // release updates at (landing + pickup) % 3 == 2.
            let mut released = keyed;
            render(&mut released, 4);
            key(&mut released, channel, 0);
            render(&mut released, 16); // now at 220, in Release at RR 0
            let mut prev = run_sl_write(&released, 220, channel, operator, Some((220, 0x1F)), 280);
            for delay in 0..6 {
                let next = run_sl_write(
                    &released,
                    220,
                    channel,
                    operator,
                    Some((221 + delay, 0x1F)),
                    280,
                );
                let landing = 220 + delay;
                assert_eq!(
                    first_diff(&prev, &next).is_some(),
                    (landing + pickup) % 3 == 2,
                    "{variant:?} slot {id}: simultaneous `$80` RR landing {landing}"
                );
                prev = next;
            }
        }
    }

    // Part 2: Key-off arriving on an update sample when Decay is in SL 1's
    // lower half (att 47) vs upper half (att 48), with RR 0 holding the level.
    // Lower half turns Decay -> Sustain instead of stepping D1R before Release,
    // so key-off on update U matches key-off on U-1. Upper half does not match
    // SL 1, so D1R steps 48 -> 49 before Release, differing from key-off on U-1.
    let slow_decay = Operator {
        detune_multiple: 0x0F,
        am_decay: 24,
        sustain_rate: 0,
        sustain_release: 0xF0,
        ..Operator::SINE
    };
    for variant in [Ym3438Cmos, Ym2612Discrete] {
        let mut base = lone(variant, 0, 3, slow_decay, 0, 0x300);
        render(&mut base, 100);
        key(&mut base, 0, 0xF);
        let run_case = |update: usize, koff_write: usize| {
            let mut chip = base.clone();
            let mut out = Vec::new();
            for sample in 100..(update + 300) {
                if sample == update - 1 {
                    write_operator_register(&mut chip, 0, 3, 0x80, 0x10);
                }
                if sample == koff_write {
                    key(&mut chip, 0, 0);
                }
                out.push(chip.clock_native_sample());
            }
            out
        };
        // Update 245 enters with att=47 (SL 1 lower half); key-off arrives on
        // 245 when written at 243, or on 244 when written at 242.
        assert_eq!(
            run_case(245, 243),
            run_case(245, 242),
            "{variant:?}: key-off on update in SL 1 lower half (att 47) skips D1R"
        );
        // Update 248 enters with att=48 (SL 1 upper half); key-off arrives on
        // 248 when written at 246 (steps 48->49), vs 247 when written at 245.
        assert_ne!(
            run_case(248, 246),
            run_case(248, 245),
            "{variant:?}: key-off on update in SL 1 upper half (att 48) keeps D1R"
        );
    }
}

#[test]
fn ssg_eg_fast_decay_side_effect_with_half_band_sustain_check() {
    // Inferred side effect of `att >> 4 == sustain_band << 1` (not directly
    // measured on hardware): D1R 29 at key code 0 is rate 58 (steps [8, 4, ...],
    // 4x SSG-EG steps [32, 16, ...]). With SSG $09 (hold silent), SL 1 and D2R 0:
    // - key-on at 198 on ch1 S4 -> first decay update is counter 67 (odd: +16),
    //   second is counter 68 (even: +32) -> 0 -> 16 -> 48 (upper half of SL 1),
    //   skipping SL 1 and holding silent after 0x200.
    // - key-on at 201 -> first decay update is counter 68 (even: +32) -> 0 -> 32
    //   (lower half of SL 1), catching SL 1 and holding audible.
    let run = |ssg: u8, key_on_at: usize| {
        let patch = Operator {
            detune_multiple: 0x0F,
            am_decay: 29,
            sustain_rate: 0,
            sustain_release: 0x1F,
            ssg,
            ..Operator::SINE
        };
        let mut chip = lone(ChipVariant::Ym3438Cmos, 0, 3, patch, 0, 0x300);
        render(&mut chip, key_on_at);
        key(&mut chip, 0, 0xF);
        render(&mut chip, 100);
        render(&mut chip, 300)
    };
    let tail_peak = |samples: &[[i32; 2]]| samples.iter().map(|f| f[0].abs()).max().unwrap_or(0);

    assert_eq!(
        tail_peak(&run(0x09, 198)),
        0,
        "SSG $09 odd-first 0->16->48 skips SL 1 lower half and holds silent"
    );
    assert!(
        tail_peak(&run(0x09, 201)) > 100,
        "SSG $09 even-first 0->32 catches SL 1 lower half and holds audible"
    );
    // Control without SSG-EG: max step is 8, so both phases catch SL 1.
    assert!(tail_peak(&run(0x00, 198)) > 100);
    assert!(tail_peak(&run(0x00, 201)) > 100);
}

/// First envelope update sample (`s % 3 == 2`) at or after `from`.
fn next_eg_update(from: usize) -> usize {
    from + (2 + 3 - from % 3) % 3
}

/// Sample `R` on which an `AR=31, SL=0, D2R=31` SSG-EG loop keyed on at `k0`
/// restarts into attack after 16 steps of +32 reach `0x200`.
fn ssg_sl0_d2r31_restart(k0: usize, kd: usize) -> usize {
    let first_update = next_eg_update(k0 + kd + 3);
    first_update + 15 * 3 + 1
}

#[test]
fn ssg_eg_restart_matches_non_chained_key_on_cadence_at_sl_0() {
    use ChipVariant::{Ym2612Discrete, Ym3438Cmos};

    // An SSG-EG loop restart (`$08`/`$0C`) reaching `0x200` on update `T`
    // enters Attack at 0 on `R = T + 1` without chaining into Decay on `R`:
    // `R + 1` turns Attack -> Decay, `R + 2` turns Decay -> Sustain (at SL 0,
    // replacing that update), and the first D2R step lands on the next update
    // (`R + 5 = T + 6`). Cycle 2 therefore matches a fresh `$28` key-on
    // arriving at the envelope on the same sample `R`.
    for variant in [Ym3438Cmos, Ym2612Discrete] {
        for (channel, operator) in [(0, 0), (0, 2), (2, 1), (0, 3), (5, 3)] {
            let kd = key_delay(channel, operator);
            for ssg in [0x08u8, 0x0C] {
                for d1r in [0u8, 28, 31] {
                    let patch = Operator {
                        detune_multiple: 0x0F,
                        am_decay: d1r,
                        sustain_rate: 31,
                        sustain_release: 0x0F, // SL 0, RR 15
                        ssg,
                        ..Operator::SINE
                    };
                    for k0 in 198..201 {
                        let restart = ssg_sl0_d2r31_restart(k0, kd);
                        let end = restart + 48;

                        let mut looped = lone(variant, channel, operator, patch, 0, 0x300);
                        render(&mut looped, k0);
                        key(&mut looped, channel, 0xF);
                        let loop_out = render(&mut looped, end - k0);

                        let k_fresh = restart - kd;
                        let mut fresh = lone(variant, channel, operator, patch, 0, 0x300);
                        render(&mut fresh, k_fresh);
                        key(&mut fresh, channel, 0xF);
                        let fresh_out = render(&mut fresh, end - k_fresh);

                        // Skip past the channel's latch/output delay (at most 3 samples)
                        // and compare the entire second cycle sample-for-sample.
                        let start = restart + 3;
                        let loop_slice = &loop_out[start - k0..];
                        let fresh_slice = &fresh_out[start - k_fresh..];
                        assert_eq!(
                            loop_slice,
                            fresh_slice,
                            "{variant:?} ch{} S{} SSG ${ssg:02X} D1R {d1r} k0={k0} R={restart}",
                            channel + 1,
                            operator + 1
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn sl_override_around_ssg_eg_restart_confirms_non_chained_r_plus_2_turn() {
    use ChipVariant::{Ym2612Discrete, Ym3438Cmos};

    // With D1R 0, D2R 31, SL 0 and SSG $08, cycle 2 turns Decay -> Sustain on
    // `R + 2`. Writing SL 0 -> 15 to arrive by `R + 2` prevents Sustain (holding
    // full level under D1R 0); arriving on `R + 3` is too late.
    let patch = Operator {
        detune_multiple: 0x0F,
        am_decay: 0,
        sustain_rate: 31,
        sustain_release: 0x0F,
        ssg: 0x08,
        ..Operator::SINE
    };
    for variant in [Ym3438Cmos, Ym2612Discrete] {
        for (channel, operator) in [(0, 0), (0, 3)] {
            let id = slot(channel, operator);
            let pickup = rate_pickup(id);
            let kd = key_delay(channel, operator);
            let restart = ssg_sl0_d2r31_restart(200, kd);
            let end = restart + 42;

            let mut base = lone(variant, channel, operator, patch, 0, 0x300);
            render(&mut base, 200);
            key(&mut base, channel, 0xF);

            let control = run_sl_write(&base, 200, channel, operator, None, end);
            let last_override = restart + 2 - pickup;
            let prevented = run_sl_write(
                &base,
                200,
                channel,
                operator,
                Some((last_override, 0xFF)),
                end,
            );
            let missed = run_sl_write(
                &base,
                200,
                channel,
                operator,
                Some((last_override + 1, 0xFF)),
                end,
            );
            assert_ne!(
                prevented, control,
                "{variant:?} slot {id}: SL 0->15 at {last_override} arrives on R+2 and prevents Sustain"
            );
            assert_eq!(
                missed,
                control,
                "{variant:?} slot {id}: SL 0->15 at {} misses R+2",
                last_override + 1
            );
        }
    }
}

#[test]
fn ssg_eg_shifted_restart_does_not_chain_across_all_three_eg_phases() {
    // Enable SSG $08 while attenuation is already past 0x200 on all three
    // phases of the 3-sample EG cycle (`R % 3 == 0, 1, 2`). Both SL=15 D1R=31
    // (Attack -> Decay on R+1) and SL=0 D2R=31 (Decay -> Sustain on R+2) must
    // match a fresh key-on arriving at the envelope on the same sample R.
    let (channel, operator) = (0, 3); // ch1 S4: kd=2, SSG control pickup=0
    let kd = key_delay(channel, operator);

    for (d1r, d2r, sl) in [(31u8, 0u8, 15u8), (0, 31, 0)] {
        for restart in 420..423 {
            let end = restart + 45;
            let init = Operator {
                detune_multiple: 0x0F,
                am_decay: 31,
                sustain_rate: d2r,
                sustain_release: 0xFF,
                ssg: 0,
                ..Operator::SINE
            };
            let mut shifted = lone(ChipVariant::Ym3438Cmos, channel, operator, init, 0, 0x300);
            render(&mut shifted, 100);
            key(&mut shifted, channel, 0xF);
            render(&mut shifted, 280); // plain decay reaches 0x3E0 >= 0x200
            write_operator_register(&mut shifted, channel, operator, 0x60, d1r);
            write_operator_register(&mut shifted, channel, operator, 0x80, (sl << 4) | 0x0F);
            render(&mut shifted, restart - 380);
            write_operator_register(&mut shifted, channel, operator, 0x90, 0x08);
            let shifted_out = render(&mut shifted, end - restart);

            let fresh_patch = Operator {
                detune_multiple: 0x0F,
                am_decay: d1r,
                sustain_rate: d2r,
                sustain_release: (sl << 4) | 0x0F,
                ssg: 0x08,
                ..Operator::SINE
            };
            let k_fresh = restart - kd;
            let mut fresh = lone(
                ChipVariant::Ym3438Cmos,
                channel,
                operator,
                fresh_patch,
                0,
                0x300,
            );
            render(&mut fresh, k_fresh);
            key(&mut fresh, channel, 0xF);
            let fresh_out = render(&mut fresh, end - k_fresh);

            assert_eq!(
                &shifted_out[2..],
                &fresh_out[restart + 2 - k_fresh..],
                "shifted SSG restart R={restart} (mod3={}) D1R={d1r} D2R={d2r} SL={sl}",
                restart % 3
            );
        }
    }
}

#[test]
fn ssg_eg_hold_modes_09_and_0d_do_not_restart_at_sl_0() {
    for (ssg, expect_silent) in [(0x09u8, true), (0x0D, false)] {
        let patch = Operator {
            detune_multiple: 0x0F,
            am_decay: 31,
            sustain_rate: 31,
            sustain_release: 0x0F, // SL 0
            ssg,
            ..Operator::SINE
        };
        let mut chip = lone(ChipVariant::Ym3438Cmos, 0, 3, patch, 0, 0x300);
        render(&mut chip, 200);
        key(&mut chip, 0, 0xF);
        render(&mut chip, 80); // past first cycle end (~52 samples)
        let tail = render(&mut chip, 200);
        let peak = tail.iter().map(|f| f[0].abs()).max().unwrap_or(0);
        if expect_silent {
            assert_eq!(peak, 0, "SSG ${ssg:02X} holds silent");
        } else {
            assert!(peak >= 250, "SSG ${ssg:02X} holds full level: peak {peak}");
        }
    }
}
