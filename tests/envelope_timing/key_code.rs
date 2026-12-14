//! Envelope key-code latency and write ordering across all operator slots.

use super::*;

/// Output latency (in native samples) from envelope calculation to the DAC sum
/// for each channel: FM output latch plus any post-pan output delay.
fn output_latency(channel: usize) -> usize {
    [1, 2, 1, 2, 1, 2][channel]
}

/// Key-path delay (in native samples) from `$28` to `slot`'s envelope.
fn key_pickup(channel: usize, operator: usize) -> usize {
    let base = if channel < 2 { 2 } else { 1 };
    base + usize::from(slot(channel, operator) < 6)
}

/// Envelope key-code pickup delay (in native samples) after a pitch commit:
/// one sample past the phase generator's slot-8 (lone `$A0`) or slot-16
/// (paired `$A4+$A0`) pickup.
fn key_code_pickup(slot: usize, paired: bool) -> usize {
    1 + usize::from(slot < if paired { 16 } else { 8 })
}

/// First envelope update (`sample % 3 == 2`) at or after `from`.
fn next_update(from: usize) -> usize {
    let rem = (from + 1) % 3;
    if rem == 0 { from } else { from + (3 - rem) }
}

/// Peak left-channel magnitude in the first 45 samples. At MUL 15, an instant
/// attack reaches >= 200 (even after ch2 S1's 6-sample onset and a block-0
/// slow phase) while a rate-50 slow attack stays < 50.
fn early_peak(wave: &[[i32; 2]]) -> i32 {
    wave.iter().take(45).map(|s| s[0].abs()).max().unwrap_or(0)
}

/// A lone carrier frozen near its crest at sample 240 in Decay (D1R 16,
/// AR 31, `ks`, `last_block`, fnum 0), optionally configured for ch3 special mode.
fn frozen_decay(
    channel: usize,
    operator: usize,
    ks: u8,
    last_block: u8,
    special_regs: Option<(u8, u8)>,
) -> Opn2 {
    let patch = Operator {
        key_scale_attack: (ks << 6) | 31,
        am_decay: 16, // kc 0 -> rate 32, kc 28 -> rate 60 at KS 3
        sustain_rate: 0,
        ..HELD
    };
    let mut chip = lone(channel, operator, patch, 4, 1024);
    if let Some((hi, lo)) = special_regs {
        chip.write_register(0, 0x27, 0x40);
        chip.write_register(0, hi, (4 << 3) | 4);
        chip.write_register(0, lo, 0);
    }
    render(&mut chip, 200);
    key(&mut chip, channel, 0xF);
    render(&mut chip, 26);
    if let Some((hi, lo)) = special_regs {
        chip.write_register(0, hi, last_block << 3);
        chip.write_register(0, lo, 0);
    } else {
        set_pitch(&mut chip, channel, last_block, 0);
    }
    render(&mut chip, 14); // sample 240
    chip
}

/// Verifies a 9-sample commit sweep starting at sample 240: first divergence
/// from `stayed` lands at `next_update(commit + eg_delay) + lat`, and shifting
/// the commit by +1 changes the wave iff `(commit + eg_delay) % 3 == 2`.
fn assert_key_code_sweep(
    base: &Opn2,
    eg_delay: usize,
    lat: usize,
    commit_offset: usize,
    mut run_at: impl FnMut(&mut Opn2, usize) -> Vec<[i32; 2]>,
    label: &str,
) {
    let stayed = render(&mut base.clone(), 72);
    let mut prev = run_at(&mut base.clone(), 0);
    let mut distinct = 0;
    for d in 0..9usize {
        let commit = 240 + d + commit_offset;
        assert_eq!(
            first_difference(&prev, &stayed).map(|off| 240 + off),
            Some(next_update(commit + eg_delay) + lat),
            "{label} commit={commit}"
        );
        let next = run_at(&mut base.clone(), d + 1);
        let at_update = (commit + eg_delay) % 3 == 2;
        assert_eq!(
            first_difference(&prev, &next).is_some(),
            at_update,
            "{label} commit={commit}"
        );
        if at_update {
            distinct += 1;
        }
        prev = next;
    }
    assert_eq!(distinct, 3, "{label}");
}

/// Active-note pitch writes (lone `$A0` and paired `$A4+$A0`, raising and
/// lowering key code) reach the envelope generator one sample after the phase
/// generator picks them up on every slot, plus latch-only and zero-Rks controls.
#[test]
fn pitch_key_code_changes_cross_envelope_updates_one_sample_after_phase_pickup() {
    for paired in [false, true] {
        for (last_block, cur_block) in [(0u8, 7u8), (7u8, 0u8)] {
            for channel in 0..6 {
                for operator in 0..4 {
                    let base = frozen_decay(channel, operator, 3, last_block, None);
                    let id = slot(channel, operator);
                    let label = format!("paired={paired} {last_block}->{cur_block} slot {id}");
                    assert_key_code_sweep(
                        &base,
                        key_code_pickup(id, paired),
                        output_latency(channel),
                        if paired { 0 } else { 2 },
                        |chip, d| {
                            let mut wave = render(chip, d);
                            write_channel_register(chip, channel, 0xA4, cur_block << 3);
                            if !paired {
                                wave.extend(render(chip, 2));
                            }
                            write_channel_register(chip, channel, 0xA0, 0);
                            wave.extend(render(chip, if paired { 72 - d } else { 70 - d }));
                            wave
                        },
                        &label,
                    );
                }
            }
        }
    }

    // Discriminating controls: latch-only `$A4` never changes EG, and at KS 0
    // block 0 (kc 0) -> block 1 (kc 4) keeps Rks=0 while KS 3 diverges.
    for (channel, operator) in [(0, 0), (2, 2), (3, 1), (5, 3)] {
        let mut latch_only = frozen_decay(channel, operator, 3, 0, None);
        let mut baseline = latch_only.clone();
        write_channel_register(&mut latch_only, channel, 0xA4, 7 << 3);
        assert_eq!(render(&mut latch_only, 72), render(&mut baseline, 72));

        let mut ks0_changed = frozen_decay(channel, operator, 0, 0, None);
        let mut ks0_held = ks0_changed.clone();
        set_pitch(&mut ks0_changed, channel, 1, 0);
        assert_eq!(render(&mut ks0_changed, 72), render(&mut ks0_held, 72));

        let mut ks3_changed = frozen_decay(channel, operator, 3, 0, None);
        let mut ks3_held = ks3_changed.clone();
        set_pitch(&mut ks3_changed, channel, 1, 0);
        assert_ne!(render(&mut ks3_changed, 72), render(&mut ks3_held, 72));
    }
}

/// Same-boundary paired pitch & `$28` key-on ordering, interleaved `$A4/$28/$A0`,
/// lone `$A0` & arrival-sample controls, and off/re-key/short-pulse cases across
/// all 24 slots.
#[test]
fn paired_pitch_and_key_events_follow_write_order_and_key_code_lag() {
    // AR 24, KS 3: block 0 fnum 0x400 (kc 2) -> rate 50 (slow),
    // block 7 fnum 0x400 (kc 30) -> rate 63 (instant).
    for (last_block, cur_block, cur_instant) in [(0u8, 7u8, true), (7u8, 0u8, false)] {
        for channel in 0..6 {
            for operator in 0..4 {
                let id = slot(channel, operator);
                let outruns = (8..12).contains(&id) || (14..16).contains(&id);
                let expected_missed = if outruns { !cur_instant } else { cur_instant };
                let patch = Operator {
                    detune_multiple: 0x0F,
                    key_scale_attack: (3 << 6) | 24,
                    sustain_release: 0x0F,
                    ..Operator::SINE
                };
                let mut base = lone(channel, operator, patch, last_block, 0x400);
                render(&mut base, 200);
                let run = |f: fn(&mut Opn2, usize, u8)| {
                    let mut chip = base.clone();
                    f(&mut chip, channel, cur_block);
                    render(&mut chip, 60)
                };

                let settled_cur = run(|c, ch, blk| {
                    set_pitch(c, ch, blk, 0x400);
                    render(c, 9);
                    key(c, ch, 0xF);
                });
                let settled_last = run(|c, ch, _| {
                    render(c, 9);
                    key(c, ch, 0xF);
                });
                let pitch_then_key = run(|c, ch, blk| {
                    render(c, 9);
                    set_pitch(c, ch, blk, 0x400);
                    key(c, ch, 0xF);
                });
                let key_then_pitch = run(|c, ch, blk| {
                    render(c, 9);
                    key(c, ch, 0xF);
                    set_pitch(c, ch, blk, 0x400);
                });
                let interleaved = run(|c, ch, blk| {
                    render(c, 9);
                    write_channel_register(c, ch, 0xA4, (blk << 3) | 4);
                    key(c, ch, 0xF);
                    write_channel_register(c, ch, 0xA0, 0);
                });
                let key_then_lone_a0 = run(|c, ch, blk| {
                    render(c, 7);
                    write_channel_register(c, ch, 0xA4, (blk << 3) | 4);
                    render(c, 2);
                    key(c, ch, 0xF);
                    write_channel_register(c, ch, 0xA0, 0);
                });
                let pitch_before_1 = run(|c, ch, blk| {
                    render(c, 8);
                    set_pitch(c, ch, blk, 0x400);
                    render(c, 1);
                    key(c, ch, 0xF);
                });
                let on_arrival = {
                    let mut c = base.clone();
                    let kd = key_pickup(channel, operator);
                    render(&mut c, 7);
                    write_channel_register(&mut c, channel, 0xA4, (cur_block << 3) | 4);
                    render(&mut c, 2);
                    key(&mut c, channel, 0xF);
                    let mut out = render(&mut c, kd);
                    write_channel_register(&mut c, channel, 0xA0, 0);
                    out.extend(render(&mut c, 60 - kd));
                    out
                };

                assert_ne!(settled_cur, settled_last);
                assert_eq!(early_peak(&settled_cur) >= 200, cur_instant);
                assert_eq!(early_peak(&settled_cur) < 50, !cur_instant);
                assert_eq!(early_peak(&settled_last) >= 200, !cur_instant);
                assert_eq!(early_peak(&settled_last) < 50, cur_instant);
                assert_eq!(early_peak(&pitch_then_key) >= 200, cur_instant, "slot {id}");
                if id >= 16 {
                    assert_eq!(pitch_then_key, settled_cur, "slot {id}");
                }
                assert_eq!(
                    early_peak(&key_then_pitch) >= 200,
                    expected_missed,
                    "$28->pitch slot {id}"
                );
                assert_eq!(
                    early_peak(&interleaved) >= 200,
                    expected_missed,
                    "$A4->$28->$A0 slot {id}"
                );
                assert_eq!(
                    early_peak(&key_then_lone_a0) >= 200,
                    cur_instant,
                    "$28->lone $A0 slot {id}"
                );
                assert_eq!(
                    early_peak(&pitch_before_1) >= 200,
                    cur_instant,
                    "pitch 1 before $28 slot {id}"
                );
                assert_eq!(
                    early_peak(&on_arrival) >= 200,
                    !cur_instant,
                    "lone $A0 on arrival slot {id}"
                );

                // Same-boundary re-key (`off -> pitch -> on` vs `off -> on -> pitch`) from a
                // keyed-on decayed note.
                let mut decayed = lone(
                    channel,
                    operator,
                    Operator {
                        key_scale_attack: (3 << 6) | 31,
                        am_decay: 31,
                        sustain_release: 0xFF,
                        ..patch
                    },
                    last_block,
                    0x400,
                );
                render(&mut decayed, 200);
                key(&mut decayed, channel, 0xF);
                render(&mut decayed, 10);
                write_operator_register(&mut decayed, channel, operator, 0x50, (3 << 6) | 24);
                render(&mut decayed, 420);
                write_operator_register(&mut decayed, channel, operator, 0x60, 0);
                render(&mut decayed, 3);
                let mut rekey_pf = decayed.clone();
                key(&mut rekey_pf, channel, 0);
                set_pitch(&mut rekey_pf, channel, cur_block, 0x400);
                key(&mut rekey_pf, channel, 0xF);
                let mut rekey_kf = decayed;
                key(&mut rekey_kf, channel, 0);
                key(&mut rekey_kf, channel, 0xF);
                set_pitch(&mut rekey_kf, channel, cur_block, 0x400);
                assert_eq!(
                    early_peak(&render(&mut rekey_pf, 60)) >= 200,
                    cur_instant,
                    "re-key off->pitch->on slot {id}"
                );
                assert_eq!(
                    early_peak(&render(&mut rekey_kf, 60)) >= 200,
                    expected_missed,
                    "re-key off->on->pitch slot {id}"
                );

                // Same-boundary short pulse (`on -> off` at RR 0): instant attack leaves an
                // audible release tail; missed instant attack stays completely silent.
                if cur_instant {
                    let mut pulse = lone(
                        channel,
                        operator,
                        Operator {
                            sustain_release: 0x00,
                            ..patch
                        },
                        last_block,
                        0x400,
                    );
                    render(&mut pulse, 200);
                    let mut pf = pulse.clone();
                    set_pitch(&mut pf, channel, cur_block, 0x400);
                    key(&mut pf, channel, 0xF);
                    key(&mut pf, channel, 0);
                    let mut kf = pulse;
                    key(&mut kf, channel, 0xF);
                    set_pitch(&mut kf, channel, cur_block, 0x400);
                    key(&mut kf, channel, 0);
                    assert!(
                        early_peak(&render(&mut pf, 60)) >= 200,
                        "pulse pf slot {id}"
                    );
                    assert_eq!(
                        early_peak(&render(&mut kf, 60)) == 0,
                        outruns,
                        "pulse kf slot {id}"
                    );
                }
            }
        }
    }

    // Control: key-off alone never carries paired pitch into its arrival-sample decay
    // update (slot 8, boundary 241 -> key-off arrives on update sample 242).
    let mut off_base = frozen_decay(2, 2, 3, 0, None);
    render(&mut off_base, 1); // sample 241
    let mut pitch_before_off = off_base.clone();
    set_pitch(&mut pitch_before_off, 2, 7, 0);
    key(&mut pitch_before_off, 2, 0);
    let mut off_before_pitch = off_base;
    key(&mut off_before_pitch, 2, 0);
    set_pitch(&mut off_before_pitch, 2, 7, 0);
    assert_eq!(
        render(&mut pitch_before_off, 30),
        render(&mut off_before_pitch, 30),
        "key-off must not carry paired pitch key code"
    );
}

/// Channel 3 special mode (`$27 = 0x40` lone/paired pitch writes, same-boundary
/// paired pitch & `$28` ordering, `$27` mode switches, and register isolation).
#[test]
fn channel_3_special_mode_and_mode_switch_follow_envelope_key_code_lag() {
    let channel = 2usize;
    let lat = output_latency(channel);
    let specs = [
        (0usize, 0xADu8, 0xA9u8, false), // S1 (slot 2)
        (2, 0xAC, 0xA8, true),           // S3 (slot 8)
        (1, 0xAE, 0xAA, true),           // S2 (slot 14)
        (3, 0xA6, 0xA2, false),          // S4 (slot 20)
    ];

    // 1. Active-note lone and paired special-mode pitch writes lag by 1 sample.
    for paired in [false, true] {
        for (operator, hi, lo, _) in specs {
            let base = frozen_decay(channel, operator, 3, 0, Some((hi, lo)));
            let label = format!("ch3 special S{} paired={paired}", operator + 1);
            assert_key_code_sweep(
                &base,
                key_code_pickup(slot(channel, operator), paired),
                lat,
                if paired { 0 } else { 2 },
                |chip, d| {
                    let mut wave = render(chip, d);
                    chip.write_register(0, hi, 7 << 3);
                    if !paired {
                        wave.extend(render(chip, 2));
                    }
                    chip.write_register(0, lo, 0);
                    wave.extend(render(chip, if paired { 72 - d } else { 70 - d }));
                    wave
                },
                &label,
            );
        }
    }

    // 2. Same-boundary special-mode paired pitch & `$28` ordering (both directions).
    for (last_block, cur_block, cur_instant) in [(0u8, 7u8, true), (7u8, 0u8, false)] {
        for (operator, hi, lo, outruns) in specs {
            let patch = Operator {
                detune_multiple: 0x0F,
                key_scale_attack: (3 << 6) | 24,
                sustain_release: 0x0F,
                ..Operator::SINE
            };
            let mut base = lone(channel, operator, patch, last_block, 0x400);
            base.write_register(0, 0x27, 0x40);
            base.write_register(0, hi, (last_block << 3) | 4);
            base.write_register(0, lo, 0);
            render(&mut base, 200);
            let mut pf = base.clone();
            pf.write_register(0, hi, (cur_block << 3) | 4);
            pf.write_register(0, lo, 0);
            key(&mut pf, channel, 0xF);
            let mut kf = base;
            key(&mut kf, channel, 0xF);
            kf.write_register(0, hi, (cur_block << 3) | 4);
            kf.write_register(0, lo, 0);
            assert_eq!(early_peak(&render(&mut pf, 60)) >= 200, cur_instant);
            assert_eq!(
                early_peak(&render(&mut kf, 60)) >= 200,
                if outruns { !cur_instant } else { cur_instant }
            );
        }
    }

    // 3. `$27` mode switch (`0x00 -> 0x40` and `0x40 -> 0x00`) lags by 1 sample past
    //    slot-8 pickup on S1-S3, and leaves S4 unchanged.
    for (start_mode, target_mode, ch_block, sp_block) in
        [(0x00u8, 0x40u8, 0u8, 7u8), (0x40, 0x00, 0, 7)]
    {
        for (operator, hi, lo, _) in specs {
            let mut base = frozen_decay(
                channel,
                operator,
                3,
                if start_mode != 0 { sp_block } else { ch_block },
                (start_mode != 0).then_some((hi, lo)),
            );
            set_pitch(&mut base, channel, ch_block, 0);
            for (shi, slo) in [(0xAD, 0xA9), (0xAC, 0xA8), (0xAE, 0xAA)] {
                base.write_register(0, shi, sp_block << 3);
                base.write_register(0, slo, 0);
            }
            render(&mut base, 6); // settle pitch writes, stay aligned at sample 246 (== 240 mod 3)
            if operator == 3 {
                let mut switched = base.clone();
                switched.write_register(0, 0x27, target_mode);
                assert_eq!(render(&mut switched, 72), render(&mut base, 72));
                continue;
            }
            let label = format!(
                "ch3 $27 {start_mode:#x}->{target_mode:#x} S{}",
                operator + 1
            );
            assert_key_code_sweep(
                &base,
                key_code_pickup(slot(channel, operator), false),
                lat,
                0,
                |chip, d| {
                    let mut wave = render(chip, d);
                    chip.write_register(0, 0x27, target_mode);
                    wave.extend(render(chip, 72 - d));
                    wave
                },
                &label,
            );
        }
    }

    // 4. Isolation control: `$AC/$A8` in normal mode and `$A6/$A2` in special mode leave S3 alone.
    for special_mode in [false, true] {
        let mut base = frozen_decay(channel, 2, 3, 0, special_mode.then_some((0xAC, 0xA8)));
        let mut untouched = base.clone();
        let (hi, lo) = if special_mode {
            (0xA6, 0xA2)
        } else {
            (0xAC, 0xA8)
        };
        base.write_register(0, hi, 7 << 3);
        base.write_register(0, lo, 0);
        assert_eq!(render(&mut base, 72), render(&mut untouched, 72));
    }
}
