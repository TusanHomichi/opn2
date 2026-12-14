//! Cycle-end inversion as heard at the output, including overshoot and release.

use crate::common::envelope::{key_delay, lone, next_eg_update, output_latency, rate_pickup, slot};
use crate::common::{
    Operator, key, render, set_algorithm, set_operator, set_pitch, write_channel_register,
    write_operator_register,
};
use opn2::{ChipVariant, Opn2};

#[test]
fn alt_modes_flip_output_inversion_on_cycle_end_update_across_all_slots_and_variants() {
    let k0 = 200usize;
    for variant in [ChipVariant::Ym3438Cmos, ChipVariant::Ym2612Discrete] {
        let mut idle = Opn2::new(variant);
        let silent = render(&mut idle, 1)[0];

        for channel in 0..6 {
            let out_lat = output_latency(channel);
            for operator in 0..4 {
                let kd = key_delay(channel, operator);
                let eg_kon = k0 + kd;
                let first_u = next_eg_update(eg_kon + 2);
                let eg_t1 = first_u + 15 * 3; // 16th D1R=31 SSG update lands on 0x200
                let out_t1 = eg_t1 + out_lat;
                let eg_r1 = eg_t1 + 1;
                let first_u2 = next_eg_update(eg_r1 + 2);
                let eg_t2 = first_u2 + 15 * 3;
                let out_t2 = eg_t2 + out_lat;
                let total = out_t2 + 10;

                let base_op = Operator {
                    detune_multiple: 0x0F,
                    key_scale_attack: 31,
                    am_decay: 31,
                    sustain_rate: 0,
                    sustain_release: 0xFF,
                    ..Operator::SINE
                };
                // Full-level (`att = 0`) and cycle-end (`att = 0x200`, via TL 64)
                // reference carriers at the exact same slot, variant, and phase.
                let full_op = Operator {
                    am_decay: 0,
                    ssg: 0,
                    ..base_op
                };
                let quiet_200_op = Operator {
                    total_level: 64, // 64 << 3 == 0x200
                    ..full_op
                };
                let mut full_chip = lone(variant, channel, operator, full_op, 0, 0x300);
                let mut quiet_chip = lone(variant, channel, operator, quiet_200_op, 0, 0x300);
                render(&mut full_chip, k0);
                render(&mut quiet_chip, k0);
                key(&mut full_chip, channel, 0xF);
                key(&mut quiet_chip, channel, 0xF);
                let full = render(&mut full_chip, total - k0);
                let quiet_200 = render(&mut quiet_chip, total - k0);
                let idx = |t: usize| t - k0;
                assert!(
                    (full[idx(out_t1)][0] - quiet_200[idx(out_t1)][0]).abs() >= 32,
                    "probe phase must separate att=0 from att=0x200 at t1"
                );
                assert!(
                    (full[idx(out_t2)][0] - quiet_200[idx(out_t2)][0]).abs() >= 32,
                    "probe phase must separate att=0 from att=0x200 at t2"
                );

                for ssg in [0x0Au8, 0x0B, 0x0E, 0x0F] {
                    let mut chip = lone(
                        variant,
                        channel,
                        operator,
                        Operator { ssg, ..base_op },
                        0,
                        0x300,
                    );
                    render(&mut chip, k0);
                    key(&mut chip, channel, 0xF);
                    let out = render(&mut chip, total - k0);

                    match ssg {
                        0x0A => {
                            // T1: flips to inverted -> invert(0x200) == 0 (full level).
                            assert_eq!(
                                out[idx(out_t1)],
                                full[idx(out_t1)],
                                "{variant:?} ch{channel} op{operator} $0A T1 spike"
                            );
                            // T1+1: restarts to att=0, still inverted -> invert(0) == 0x200.
                            assert_eq!(
                                out[idx(out_t1 + 1)],
                                quiet_200[idx(out_t1 + 1)],
                                "{variant:?} ch{channel} op{operator} $0A T1+1 restart"
                            );
                            // T2: flips back to uninverted -> plain 0x200.
                            assert_eq!(
                                out[idx(out_t2)],
                                quiet_200[idx(out_t2)],
                                "{variant:?} ch{channel} op{operator} $0A T2 uninverted drop"
                            );
                            // T2+1: restarts to att=0 uninverted -> full level.
                            assert_eq!(
                                out[idx(out_t2 + 1)],
                                full[idx(out_t2 + 1)],
                                "{variant:?} ch{channel} op{operator} $0A T2+1 restart"
                            );
                        }
                        0x0B => {
                            // T1: flips to inverted full level immediately, and holds without double-toggle.
                            assert_eq!(
                                out[idx(out_t1)],
                                full[idx(out_t1)],
                                "{variant:?} ch{channel} op{operator} $0B T1 hold start"
                            );
                            assert_eq!(
                                out[idx(out_t1 + 1)],
                                full[idx(out_t1 + 1)],
                                "{variant:?} ch{channel} op{operator} $0B T1+1 sustained hold"
                            );
                            assert_eq!(
                                out[idx(out_t1 + 4)],
                                full[idx(out_t1 + 4)],
                                "{variant:?} ch{channel} op{operator} $0B T1+4 sustained hold"
                            );
                        }
                        0x0E => {
                            // T1: flips from inverted to uninverted -> plain 0x200.
                            assert_eq!(
                                out[idx(out_t1)],
                                quiet_200[idx(out_t1)],
                                "{variant:?} ch{channel} op{operator} $0E T1 drop"
                            );
                            // T1+1: restarts to att=0 uninverted -> full level.
                            assert_eq!(
                                out[idx(out_t1 + 1)],
                                full[idx(out_t1 + 1)],
                                "{variant:?} ch{channel} op{operator} $0E T1+1 restart"
                            );
                            // T2: flips back to inverted -> invert(0x200) == 0 (full level).
                            assert_eq!(
                                out[idx(out_t2)],
                                full[idx(out_t2)],
                                "{variant:?} ch{channel} op{operator} $0E T2 spike"
                            );
                            // T2+1: restarts to att=0 inverted -> invert(0) == 0x200.
                            assert_eq!(
                                out[idx(out_t2 + 1)],
                                quiet_200[idx(out_t2 + 1)],
                                "{variant:?} ch{channel} op{operator} $0E T2+1 restart"
                            );
                        }
                        0x0F => {
                            // T1: flips from inverted to uninverted -> plain 0x200 immediately, then clamped silent.
                            assert_eq!(
                                out[idx(out_t1)],
                                quiet_200[idx(out_t1)],
                                "{variant:?} ch{channel} op{operator} $0F T1 drop"
                            );
                            assert_eq!(
                                out[idx(out_t1 + 1)],
                                silent,
                                "{variant:?} ch{channel} op{operator} $0F T1+1 held silent"
                            );
                        }
                        _ => unreachable!(),
                    }
                }
            }
        }
    }
}

#[test]
fn alt_overshoot_past_0x200_flips_modulator_output_on_update_sample() {
    // One D1R=24 SSG step (+4) followed by D1R=31 SSG steps (+32) lands on
    // att=0x204 (> 0x200). At 14-bit modulator resolution (alg 4, S3 -> S4),
    // plain 0x204 still phase-modulates S4 whereas invert(0x204) = 0x3FC is
    // zero. ALT modes must flip on that update sample even when overshooting.
    let k0 = 200usize;
    let channel = 0usize;
    let kd = key_delay(channel, 2); // S3 on ch1: kd=2
    let first_u = next_eg_update(k0 + kd + 2);
    // 1 step of +4 at first_u, then 16 steps of +32 -> lands at 0x204 on 17th update.
    let eg_t = first_u + 16 * 3;
    let out_t = eg_t + output_latency(channel);
    let total = out_t + 8;

    for variant in [ChipVariant::Ym3438Cmos, ChipVariant::Ym2612Discrete] {
        let run_mod = |ssg: u8, muted_mod: bool| -> Vec<[i32; 2]> {
            let mut chip = Opn2::new(variant);
            set_algorithm(&mut chip, channel, 4, 0);
            set_operator(&mut chip, channel, 0, Operator::SILENT);
            set_operator(&mut chip, channel, 1, Operator::SILENT);
            let m = if muted_mod {
                Operator::SILENT
            } else {
                Operator {
                    detune_multiple: 0x0F,
                    key_scale_attack: 31,
                    am_decay: 24,
                    sustain_rate: 0,
                    sustain_release: 0xFF,
                    ssg,
                    ..Operator::SINE
                }
            };
            let c = Operator {
                detune_multiple: 0x01,
                key_scale_attack: 31,
                am_decay: 0,
                sustain_rate: 0,
                sustain_release: 0xFF,
                ssg: 0,
                ..Operator::SINE
            };
            set_operator(&mut chip, channel, 2, m);
            set_operator(&mut chip, channel, 3, c);
            set_pitch(&mut chip, channel, 0, 0x300);
            write_channel_register(&mut chip, channel, 0xB4, 0xC0);

            render(&mut chip, k0);
            key(&mut chip, channel, 0xF);
            render(&mut chip, 6);
            if !muted_mod {
                write_operator_register(&mut chip, channel, 2, 0x60, 31);
            }
            render(&mut chip, total - k0 - 6)
        };

        let unmod = run_mod(0, true);
        let idx = out_t - k0 - 6;
        for ssg in [0x0Au8, 0x0B] {
            let out = run_mod(ssg, false);
            assert_eq!(
                out[idx], unmod[idx],
                "{variant:?} SSG ${ssg:02X} overshoot 0x204 flips to invert(0x204)=0x3FC (unmodulated)"
            );
        }
        for ssg in [0x0Eu8, 0x0F] {
            let out = run_mod(ssg, false);
            assert_ne!(
                out[idx], unmod[idx],
                "{variant:?} SSG ${ssg:02X} overshoot 0x204 flips to plain 0x204 (modulates S4)"
            );
        }
    }
}

#[test]
fn alt_inversion_does_not_flip_on_key_off_at_cycle_end_or_during_release() {
    let k0 = 200usize;
    for variant in [ChipVariant::Ym3438Cmos, ChipVariant::Ym2612Discrete] {
        for channel in 0..6 {
            for operator in 0..4 {
                let kd = key_delay(channel, operator);
                let eg_kon = k0 + kd;
                let first_u = next_eg_update(eg_kon + 2);
                let eg_t = first_u + 15 * 3;
                let w_t = eg_t - kd;
                let end = eg_t + 60;

                // Negative control 1: key-off arriving on the exact cycle-end
                // update sample T enters Release before update_inversion, so
                // $0A and $0B match $08 (no inversion pulse, no loud release).
                let run_koff_on_t = |ssg: u8| -> Vec<[i32; 2]> {
                    let op = Operator {
                        detune_multiple: 0x0F,
                        key_scale_attack: 31,
                        am_decay: 31,
                        sustain_rate: 0,
                        sustain_release: 0xFF,
                        ssg,
                        ..Operator::SINE
                    };
                    let mut chip = lone(variant, channel, operator, op, 0, 0x300);
                    render(&mut chip, k0);
                    key(&mut chip, channel, 0xF);
                    render(&mut chip, w_t - k0);
                    key(&mut chip, channel, 0);
                    render(&mut chip, end - w_t)
                };
                let ref_08 = run_koff_on_t(0x08);
                for ssg in [0x0Au8, 0x0B] {
                    assert_eq!(
                        run_koff_on_t(ssg),
                        ref_08,
                        "{variant:?} ch{channel} op{operator} SSG ${ssg:02X} key-off on T"
                    );
                }

                // Negative control 2: release already underway crossing 0x200
                // must never flip ALT inversion ($0A/$0B match $08 identically).
                let mut w_rel = 220usize;
                if (w_rel + kd + 1).is_multiple_of(3) {
                    w_rel += 1;
                }
                let run_release_cross = |ssg: u8| -> Vec<[i32; 2]> {
                    let op = Operator {
                        detune_multiple: 0x0F,
                        key_scale_attack: 31,
                        am_decay: 0,
                        sustain_rate: 0,
                        sustain_release: 0xFF, // RR 15 -> 4x SSG release reaches 0x200
                        ssg,
                        ..Operator::SINE
                    };
                    let mut chip = lone(variant, channel, operator, op, 0, 0x300);
                    render(&mut chip, k0);
                    key(&mut chip, channel, 0xF);
                    render(&mut chip, w_rel - k0);
                    key(&mut chip, channel, 0);
                    render(&mut chip, 120)
                };
                let rel_08 = run_release_cross(0x08);
                for ssg in [0x0Au8, 0x0B] {
                    assert_eq!(
                        run_release_cross(ssg),
                        rel_08,
                        "{variant:?} ch{channel} op{operator} SSG ${ssg:02X} release crossing 0x200"
                    );
                }

                // Negative control 3: ordinary decay with SSG enable bit clear
                // ($02/$03/$06/$07) matches $00 sample-for-sample past 0x200.
                let run_disabled = |ssg: u8| -> Vec<[i32; 2]> {
                    let op = Operator {
                        detune_multiple: 0x0F,
                        key_scale_attack: 31,
                        am_decay: 31,
                        sustain_rate: 0,
                        sustain_release: 0xFF,
                        ssg,
                        ..Operator::SINE
                    };
                    let mut chip = lone(variant, channel, operator, op, 0, 0x300);
                    render(&mut chip, k0);
                    key(&mut chip, channel, 0xF);
                    render(&mut chip, 260)
                };
                let plain = run_disabled(0x00);
                for ssg in [0x02u8, 0x03, 0x06, 0x07] {
                    assert_eq!(
                        run_disabled(ssg),
                        plain,
                        "{variant:?} ch{channel} op{operator} disabled SSG ${ssg:02X}"
                    );
                }
            }
        }
    }
}

#[test]
fn alt_loop_preserves_non_chained_restart_cadence_at_sl_0() {
    // At SL=0, D1R=0, D2R=31, an ALT loop ($0A/$0E) reaches 0x200 on T,
    // restarts into Attack(0) on R = T+1 without chaining, turns Attack->Decay
    // on R+1, and turns Decay->Sustain on R+2. An SL 0->15 write arriving on
    // R+2 must still prevent the Sustain turn, whereas arriving on R+3 misses.
    let k0 = 200usize;
    for variant in [ChipVariant::Ym3438Cmos, ChipVariant::Ym2612Discrete] {
        for (channel, operator) in [(0, 0), (0, 3)] {
            let slot = slot(channel, operator);
            let kd = key_delay(channel, operator);
            let pickup = rate_pickup(slot);
            let eg_kon = k0 + kd;
            let first_u = next_eg_update(eg_kon + 3); // Attack->Decay on +1, Decay->Sustain on +2
            let eg_t = first_u + 15 * 3;
            let restart = eg_t + 1;
            let last_override = restart + 2 - pickup;
            let end = restart + 42;

            for ssg in [0x0Au8, 0x0E] {
                let op = Operator {
                    detune_multiple: 0x0F,
                    key_scale_attack: 31,
                    am_decay: 0,
                    sustain_rate: 31,
                    sustain_release: 0x0F, // SL 0, RR 15
                    ssg,
                    ..Operator::SINE
                };
                let mut base = lone(variant, channel, operator, op, 0, 0x300);
                render(&mut base, k0);
                key(&mut base, channel, 0xF);

                let run_with_override = |at: Option<usize>| -> Vec<[i32; 2]> {
                    let mut chip = base.clone();
                    let mut out = Vec::with_capacity(end - k0);
                    for sample in k0..end {
                        if at == Some(sample) {
                            write_operator_register(&mut chip, channel, operator, 0x80, 0xFF);
                        }
                        out.push(chip.clock_native_sample());
                    }
                    out
                };

                let control = run_with_override(None);
                let prevented = run_with_override(Some(last_override));
                let missed = run_with_override(Some(last_override + 1));
                assert_ne!(
                    prevented, control,
                    "{variant:?} slot {slot} SSG ${ssg:02X}: SL 0->15 at {last_override} prevents Sustain on R+2"
                );
                assert_eq!(
                    missed,
                    control,
                    "{variant:?} slot {slot} SSG ${ssg:02X}: SL 0->15 at {} misses R+2",
                    last_override + 1
                );
            }
        }
    }
}
