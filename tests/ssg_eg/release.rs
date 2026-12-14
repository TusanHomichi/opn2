//! Inverted SSG-EG key-off at a rate step, a sustain turn or a loop restart.

use super::{BLOCK, FNUM, WINDOW};
use crate::common::{self, Operator, envelope::lone, key, render, write_operator_register};
use opn2::{ChipVariant, Opn2};

fn lone_s4(variant: ChipVariant, patch: Operator) -> Opn2 {
    lone(variant, 0, 3, patch, BLOCK, FNUM)
}

/// Peak positive excursion above the silent baseline across `samples` left
/// samples (stays on the positive side of zero, avoiding the discrete DAC's
/// negative crossover offset).
fn peak_above_baseline(chip: &mut Opn2, baseline: i32, samples: usize) -> i32 {
    render(chip, samples)
        .into_iter()
        .map(|[left, _]| (left - baseline).max(0))
        .max()
        .unwrap_or(0)
}

#[test]
fn inverted_ssg_key_off_on_update_inverts_before_decay_step() {
    use ChipVariant::{Ym2612Discrete, Ym3438Cmos};

    // Channel 1 S4 has key_delay 2 and fm_latch 1. With key-on at t=200, AR=31,
    // D1R=31, SL=15, RR=0: key-on arrives at 202, Attack->Decay at 203, and
    // EG updates run at 206, 209, ..., 248 (att=0x1E0), 251 (would reach 0x200).
    for variant in [Ym3438Cmos, Ym2612Discrete] {
        let baseline = Opn2::new(variant).clock_native_sample()[0];
        for ssg in [0x0C, 0x0D] {
            let patch = Operator {
                am_decay: 31,
                sustain_release: 0xF0, // SL=15, RR=0
                ssg,
                ..Operator::SINE
            };
            let mut base = lone_s4(variant, patch);
            render(&mut base, 200);
            key(&mut base, 0, 0xF);

            // Key-off at 248 arrives at non-update sample 250 (att=0x1E0 -> 0x020).
            let mut non_update = base.clone();
            render(&mut non_update, 48);
            key(&mut non_update, 0, 0);
            render(&mut non_update, 6);
            let peak_non_update = peak_above_baseline(&mut non_update, baseline, WINDOW);

            // Key-off at 249 arrives at update sample 251: inversion (0x1E0 -> 0x020)
            // precedes D1R=31's +0x20 step, leaving att=0x040 (about 3 dB quieter
            // than non-update, rather than stepping to 0x200 and inverting to full).
            let mut on_update = base.clone();
            render(&mut on_update, 49);
            key(&mut on_update, 0, 0);
            render(&mut on_update, 6);
            let peak_on_update = peak_above_baseline(&mut on_update, baseline, WINDOW);

            let drop_db = common::decibels(f64::from(peak_non_update) / f64::from(peak_on_update));
            assert!(
                (2.5..3.5).contains(&drop_db),
                "{variant:?} ${ssg:02X}: expected ~3 dB drop on update key-off, got {drop_db:.2} dB \
                 (non_update={peak_non_update}, on_update={peak_on_update})"
            );

            // Control: in Sustain with D2R=0 and RR=15 (SL=4, att=0x080 -> 0x180),
            // a key-off on an update sample takes D2R=0's zero step, not RR=15's.
            let sus_patch = Operator {
                am_decay: 31,
                sustain_rate: 0,
                sustain_release: 0x4F, // SL=4, RR=15
                ssg,
                ..Operator::SINE
            };
            let mut sus_base = lone_s4(variant, sus_patch);
            render(&mut sus_base, 200);
            key(&mut sus_base, 0, 0xF);
            // Already in Sustain at att=0x080 well before t=224.
            // Update at 227 (koff=225) vs non-update at 226 (koff=224): both must
            // remain at att=0x180 on sample 227 (heard at 228) before Release steps.
            let mut sus_non_upd = sus_base.clone();
            render(&mut sus_non_upd, 24);
            key(&mut sus_non_upd, 0, 0);
            let out_non_upd = render(&mut sus_non_upd, 12);

            let mut sus_on_upd = sus_base.clone();
            render(&mut sus_on_upd, 25);
            key(&mut sus_on_upd, 0, 0);
            let out_on_upd = render(&mut sus_on_upd, 11);

            // At t=228 (index 4 of non_upd, index 3 of on_upd): non_upd already
            // took one RR=15 release step at update 227 (att 0x180->0x1A0), while
            // on_upd took D2R=0 (0 step, staying at 0x180, louder than non_upd).
            let amp_non_upd = (out_non_upd[4][0] - baseline).abs();
            let amp_on_upd = (out_on_upd[3][0] - baseline).abs();
            assert!(
                amp_on_upd > amp_non_upd,
                "{variant:?} ${ssg:02X}: update key-off in D2R=0 sustain must not take RR=15 \
                 (on_upd={amp_on_upd}, non_upd={amp_non_upd})"
            );
        }
    }
}

#[test]
fn mode_0d_hold_key_off_on_update_steps_from_full_level_by_pre_key_off_rate() {
    use ChipVariant::{Ym2612Discrete, Ym3438Cmos};

    for variant in [Ym3438Cmos, Ym2612Discrete] {
        let baseline = Opn2::new(variant).clock_native_sample()[0];
        // Both Decay-hold (D1R=31 -> +0x20, ~3 dB) and Sustain-hold (D2R=24 at
        // kc=22 -> rate 50 -> +8, ~0.75 dB), both with RR=0.
        for (label, patch, wait_koff, expected_db) in [
            (
                "decay hold D1R=31",
                Operator {
                    am_decay: 31,
                    sustain_release: 0xF0,
                    ssg: 0x0D,
                    ..Operator::SINE
                },
                51usize, // arrives at 253 (non-update) vs 254 (update)
                2.5..3.5,
            ),
            (
                "sustain hold D2R=24",
                Operator {
                    am_decay: 31,
                    sustain_rate: 24,
                    sustain_release: 0x10, // SL=1, RR=0
                    ssg: 0x0D,
                    ..Operator::SINE
                },
                261usize, // arrives at 463 (non-update) vs 464 (update)
                0.5..1.0,
            ),
        ] {
            let mut base = lone_s4(variant, patch);
            render(&mut base, 200);
            key(&mut base, 0, 0xF);

            let mut non_update = base.clone();
            render(&mut non_update, wait_koff);
            key(&mut non_update, 0, 0);
            render(&mut non_update, 6);
            let peak_non_update = peak_above_baseline(&mut non_update, baseline, WINDOW);

            let mut on_update = base.clone();
            render(&mut on_update, wait_koff + 1);
            key(&mut on_update, 0, 0);
            render(&mut on_update, 6);
            let peak_on_update = peak_above_baseline(&mut on_update, baseline, WINDOW);

            let drop_db = common::decibels(f64::from(peak_non_update) / f64::from(peak_on_update));
            assert!(
                expected_db.contains(&drop_db),
                "{variant:?} {label}: expected {expected_db:?} dB drop, got {drop_db:.2} dB \
                 (non_update={peak_non_update}, on_update={peak_on_update})"
            );
        }
    }
}

#[test]
fn inverted_ssg_key_off_checks_sustain_level_after_inversion() {
    use ChipVariant::{Ym2612Discrete, Ym3438Cmos};

    for variant in [Ym3438Cmos, Ym2612Discrete] {
        let baseline = Opn2::new(variant).clock_native_sample()[0];
        let patch = Operator {
            am_decay: 31,
            sustain_rate: 0,
            sustain_release: 0xF0, // SL=15, RR=0
            ssg: 0x0C,
            ..Operator::SINE
        };
        let mut base = lone_s4(variant, patch);
        render(&mut base, 200);
        key(&mut base, 0, 0xF);

        // C1: att enters update sample 242 at 0x180 (inverted 0x080 == SL 4).
        // Writing SL=4 at t=232 (after att passed 0x080) makes the post-inversion
        // sustain check suppress D1R=31 on koff=240, matching non-update koff=239.
        let mut c1_non_upd = base.clone();
        render(&mut c1_non_upd, 32);
        write_operator_register(&mut c1_non_upd, 0, 3, 0x80, 0x40);
        render(&mut c1_non_upd, 7);
        key(&mut c1_non_upd, 0, 0);
        let out_c1_non_upd = render(&mut c1_non_upd, 24);

        let mut c1_on_upd = base.clone();
        render(&mut c1_on_upd, 32);
        write_operator_register(&mut c1_on_upd, 0, 3, 0x80, 0x40);
        render(&mut c1_on_upd, 8);
        key(&mut c1_on_upd, 0, 0);
        let out_c1_on_upd = render(&mut c1_on_upd, 23);

        assert_eq!(
            out_c1_non_upd[4..],
            out_c1_on_upd[3..],
            "{variant:?} C1: inverted att=0x080 matching SL=4 must suppress D1R step"
        );

        // C2: att enters update sample 236 at 0x140 (== SL 10), inverted to
        // 0x0C0 (!= SL 10). Writing SL=10 at t=235 arrives at 236 (slot 18 rate
        // pickup=1). Without key-off it turns Decay->Sustain and halts the rise;
        // with koff=234 arriving at 236, inversion moves att to 0x0C0 before the
        // SL check, so D1R=31 still steps 0x0C0 -> 0x0E0 (~3 dB quieter).
        let mut c2_ctrl = base.clone();
        render(&mut c2_ctrl, 35);
        write_operator_register(&mut c2_ctrl, 0, 3, 0x80, 0xA0);
        render(&mut c2_ctrl, 6);
        let peak_c2_ctrl = peak_above_baseline(&mut c2_ctrl, baseline, WINDOW);

        let mut c2_non_upd = base.clone();
        render(&mut c2_non_upd, 33);
        key(&mut c2_non_upd, 0, 0);
        render(&mut c2_non_upd, 2);
        write_operator_register(&mut c2_non_upd, 0, 3, 0x80, 0xA0);
        render(&mut c2_non_upd, 6);
        let peak_c2_non_upd = peak_above_baseline(&mut c2_non_upd, baseline, WINDOW);
        assert_eq!(
            peak_c2_ctrl, peak_c2_non_upd,
            "{variant:?} C2 control: SL=10 at t=235 must halt decay at att=0x140 (heard 0x0C0)"
        );

        let mut c2_on_upd = base.clone();
        render(&mut c2_on_upd, 34);
        key(&mut c2_on_upd, 0, 0);
        render(&mut c2_on_upd, 1);
        write_operator_register(&mut c2_on_upd, 0, 3, 0x80, 0xA0);
        render(&mut c2_on_upd, 6);
        let peak_c2_on_upd = peak_above_baseline(&mut c2_on_upd, baseline, WINDOW);

        let drop_db = common::decibels(f64::from(peak_c2_non_upd) / f64::from(peak_c2_on_upd));
        assert!(
            (2.5..3.5).contains(&drop_db),
            "{variant:?} C2: inverted att=0x0C0 missing SL=10 must still step D1R=31 \
             (got {drop_db:.2} dB, non_upd={peak_c2_non_upd}, on_upd={peak_c2_on_upd})"
        );
    }
}

#[test]
fn mode_0c_key_off_on_restart_sample_resets_phase_and_releases_full_level() {
    use ChipVariant::{Ym2612Discrete, Ym3438Cmos};

    for variant in [Ym3438Cmos, Ym2612Discrete] {
        let baseline = Opn2::new(variant).clock_native_sample()[0];
        for ar_before_restart in [31u8, 20] {
            let patch = Operator {
                am_decay: 31,
                sustain_release: 0xF0, // SL=15, RR=0
                ssg: 0x0C,
                ..Operator::SINE
            };
            let mut chip = lone_s4(variant, patch);
            render(&mut chip, 200);
            key(&mut chip, 0, 0xF);
            render(&mut chip, 40);
            if ar_before_restart != 31 {
                write_operator_register(&mut chip, 0, 3, 0x50, ar_before_restart);
            }

            // Key-off at t=250 arrives at sample 252, the $0C cycle-end restart
            // sample (att=0x200). Phase resets to 0 (heard at 253) and release
            // holds full level (att=0x000, RR=0) starting up the positive quarter-wave.
            let mut on_restart = chip.clone();
            render(&mut on_restart, 10);
            key(&mut on_restart, 0, 0);
            let out = render(&mut on_restart, WINDOW + 6);
            // t=252 (index 2) is the last sample before restart (negative half-wave);
            // t=253 (index 3) is phase 0 (baseline); t=254..258 climb positive to full peak.
            assert!(
                out[2][0] < baseline - 150,
                "{variant:?} AR={ar_before_restart}"
            );
            assert_eq!(
                out[3][0], baseline,
                "{variant:?} AR={ar_before_restart}: restart resets phase to 0"
            );
            assert!(
                out[4][0] > baseline + 20 && out[5][0] > out[4][0],
                "{variant:?} AR={ar_before_restart}: climbs positive from phase 0"
            );
            let peak = out[3..]
                .iter()
                .map(|[left, _]| (left - baseline).abs())
                .max()
                .unwrap_or(0);
            assert!(
                peak >= 250,
                "{variant:?} AR={ar_before_restart}: expected full-level release, peak={peak}"
            );

            // Contrast (AR=31): key-off one sample later (t=251 -> sample 253)
            // arrives after the restart already set att=0x000 (heard 0x200),
            // so release starts silent.
            if ar_before_restart == 31 {
                let mut after_restart = chip;
                render(&mut after_restart, 11);
                key(&mut after_restart, 0, 0);
                render(&mut after_restart, 6);
                let after_peak = peak_above_baseline(&mut after_restart, baseline, WINDOW);
                assert_eq!(after_peak, 0, "{variant:?}: post-restart key-off is silent");
            }
        }
    }
}

#[test]
fn inverted_ssg_key_off_at_zero_attenuation_silences_immediately_outside_attack() {
    use ChipVariant::{Ym2612Discrete, Ym3438Cmos};

    // With SL=0, D2R=0, RR=0 on an inverted shape, att stays 0x000 (heard 0x200).
    // On the negative half-wave (block 5, fnum 0x400, ~48 samples after key-on),
    // att=0x200 produces a non-zero excursion below baseline while 0x3FF is baseline.
    for variant in [Ym3438Cmos, Ym2612Discrete] {
        let baseline = Opn2::new(variant).clock_native_sample()[0];
        for ssg in [0x0C, 0x0D, 0x0E, 0x0F] {
            let patch = Operator {
                am_decay: 31,
                sustain_rate: 0,
                sustain_release: 0x00, // SL=0, RR=0
                ssg,
                ..Operator::SINE
            };
            let mut base = lone_s4(variant, patch);
            render(&mut base, 200);
            key(&mut base, 0, 0xF);
            // Key-off at t=245, 246, 247 (all 3 EG phases) arrives in Sustain at
            // 247, 248, 249 (heard at 248, 249, 250 = index 3 after key-off).
            for dt in [45usize, 46, 47] {
                let mut chip = base.clone();
                render(&mut chip, dt);
                key(&mut chip, 0, 0);
                let out = render(&mut chip, 6);
                assert_ne!(
                    out[2][0], baseline,
                    "{variant:?} ${ssg:02X} dt={dt}: inverted 0x200 is audible before key-off"
                );
                assert_eq!(
                    out[3][0], baseline,
                    "{variant:?} ${ssg:02X} dt={dt}: inverted 0x000->0x200 silences on key-off sample"
                );
            }
        }

        // ALT loop $0A enters its inverted second cycle at t=252 (restart -> Attack)
        // with phase running continuously into the negative half-wave:
        // key-off arriving in Attack (t=253, koff=251) keeps 0x200 for one sample,
        // whereas key-off arriving in Decay (t=254, koff=252) silences immediately.
        let alt_patch = Operator {
            am_decay: 31,
            sustain_release: 0xF0, // SL=15, RR=0
            ssg: 0x0A,
            ..Operator::SINE
        };
        let mut alt = lone_s4(variant, alt_patch);
        render(&mut alt, 200);
        key(&mut alt, 0, 0xF);

        let mut in_attack = alt.clone();
        render(&mut in_attack, 51);
        key(&mut in_attack, 0, 0);
        let out_atk = render(&mut in_attack, 6);
        assert_ne!(
            out_atk[3][0], baseline,
            "{variant:?} $0A: key-off in Attack at att=0x000 keeps 0x200 on that sample"
        );
        assert_eq!(
            out_atk[4][0], baseline,
            "{variant:?} $0A: silences on the sample after Attack key-off"
        );

        let mut in_decay = alt;
        render(&mut in_decay, 52);
        key(&mut in_decay, 0, 0);
        let out_dec = render(&mut in_decay, 6);
        assert_eq!(
            out_dec[3][0], baseline,
            "{variant:?} $0A: key-off in Decay at att=0x000 silences immediately"
        );
    }
}

#[test]
fn mode_0b_hold_key_off_on_update_steps_from_full_level_by_pre_key_off_rate() {
    use ChipVariant::{Ym2612Discrete, Ym3438Cmos};

    for variant in [Ym3438Cmos, Ym2612Discrete] {
        let baseline = Opn2::new(variant).clock_native_sample()[0];
        let patch = Operator {
            am_decay: 31,
            sustain_release: 0xF0, // SL=15, RR=0
            ssg: 0x0B,
            ..Operator::SINE
        };
        let mut base = lone_s4(variant, patch);
        render(&mut base, 200);
        key(&mut base, 0, 0xF);

        let mut non_update = base.clone();
        render(&mut non_update, 51);
        key(&mut non_update, 0, 0);
        render(&mut non_update, 6);
        let peak_non_update = peak_above_baseline(&mut non_update, baseline, WINDOW);

        let mut on_update = base;
        render(&mut on_update, 52);
        key(&mut on_update, 0, 0);
        render(&mut on_update, 6);
        let peak_on_update = peak_above_baseline(&mut on_update, baseline, WINDOW);

        let drop_db = common::decibels(f64::from(peak_non_update) / f64::from(peak_on_update));
        assert!(
            (2.5..3.5).contains(&drop_db),
            "{variant:?} $0B hold: expected ~3 dB drop on update key-off, got {drop_db:.2} dB \
             (non_update={peak_non_update}, on_update={peak_on_update})"
        );
    }
}
