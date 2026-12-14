//! Slow-attack (AR < 31) SSG-EG loop phase resets, key-off delay, and re-key.

use super::{BLOCK, FNUM};
use crate::common::envelope::lone;
use crate::common::{self, Operator, key, render, write_operator_register};
use opn2::{ChipVariant, Opn2};

const VARIANTS: [ChipVariant; 2] = [ChipVariant::Ym3438Cmos, ChipVariant::Ym2612Discrete];

/// The first key-on reaches channel 1 S4 on sample 202. With AR and
/// D1R at 31 the first decay reaches the cycle threshold on sample 251.
fn start_s4(variant: ChipVariant, ssg: u8, attack: u8, release: u8) -> Opn2 {
    let patch = Operator {
        key_scale_attack: attack,
        am_decay: 31,
        sustain_release: 0xF0 | release,
        ssg,
        ..Operator::SINE
    };
    let mut chip = lone(variant, 0, 3, patch, BLOCK, FNUM);
    render(&mut chip, 200);
    key(&mut chip, 0, 0xF);
    chip
}

#[test]
fn non_alt_loop_modes_hold_phase_reset_during_slow_attack_above_cycle_end() {
    for variant in VARIANTS {
        let baseline = Opn2::new(variant).clock_native_sample()[0];

        // With AR=0, a keyed operator stays at att=0x3FF (>= 0x200). On $0C
        // (invert(0x3FF)=0x201), continuous phase reset keeps output at baseline
        // forever, whereas hold mode $0D lets phase advance into the negative
        // half-wave and deviates from baseline.
        let run_stalled = |ssg: u8| -> Vec<i32> {
            let mut chip = start_s4(variant, ssg, 0, 0);
            render(&mut chip, 80).into_iter().map(|[l, _]| l).collect()
        };
        let stalled_0c = run_stalled(0x0C);
        let stalled_0d = run_stalled(0x0D);
        assert!(
            stalled_0c.iter().all(|&sample| sample == baseline),
            "{variant:?} $0C AR=0 must hold phase at 0 while att >= 0x200"
        );
        assert!(
            stalled_0d.iter().any(|&sample| sample != baseline),
            "{variant:?} $0D AR=0 control must let phase advance"
        );

        // Mid-note AR=15 on $0C (D1R=31): cycle 1 ends at EG 251 (heard 252).
        // Loop restarts into Attack(0x200) at EG 252 (heard 253). While att
        // remains 0x200 until the first attack update drops it below 0x200
        // (EG 266, heard 267), phase stays reset at 0 (output == baseline),
        // then climbs from phase 0 starting at EG 267 (heard 268).
        let mut chip = start_s4(variant, 0x0C, 31, 0);
        render(&mut chip, 35);
        write_operator_register(&mut chip, 0, 3, 0x50, 15);
        let out = render(&mut chip, 45);
        // Index i corresponds to sample 235 + i.
        // t=253..=267 (indices 18..=32) must stay at baseline; t=268 (index 33) climbs positive.
        assert!(
            out[18..=32].iter().all(|&[l, _]| l == baseline),
            "{variant:?} $0C mid-note AR=15 must keep phase at 0 through EG 266"
        );
        assert!(
            out[33][0] > baseline + 10 && out[34][0] > out[33][0],
            "{variant:?} $0C mid-note AR=15 must climb from phase 0 after dropping below 0x200"
        );
    }
}

#[test]
fn non_hold_loop_key_off_above_cycle_end_delays_release_by_one_sample() {
    for variant in VARIANTS {
        let baseline = Opn2::new(variant).clock_native_sample()[0];

        // Channel 1 S4, changing AR to 24 before the first loop ends.
        // Cycle 1 reaches 0x200 at EG 251; EG 252 restarts into Attack(0x200);
        // on EG 253 (koff=251), both $0C and $0E are inverted (heard 0x000).
        // Key-off converts att to 0x000, but loop restart holds phase=Attack
        // on EG 253 so EG 254's update is consumed by Attack(0)->Decay and the
        // first RR=15 release step waits until EG 257 (heard at t=258).
        for ssg in [0x0Cu8, 0x0E] {
            let run_with_rr = |rr: u8| -> Vec<[i32; 2]> {
                let mut chip = start_s4(variant, ssg, 31, rr);
                render(&mut chip, 35);
                write_operator_register(&mut chip, 0, 3, 0x50, 24);
                render(&mut chip, 16); // t=251 -> koff arrives at EG 253
                key(&mut chip, 0, 0);
                render(&mut chip, 12)
            };
            let rr15 = run_with_rr(15);
            let rr0 = run_with_rr(0);
            // Both rates agree through t=257, including the update at EG 254.
            assert_eq!(
                &rr15[..7],
                &rr0[..7],
                "{variant:?} ${ssg:02X}: EG 254 update must be consumed before Release steps"
            );
            // Index 7 is t=258 (EG 257 update): RR=15 takes its first +0x20 (~3 dB) step.
            let amp0 = (rr0[7][0] - baseline).abs();
            let amp15 = (rr15[7][0] - baseline).abs();
            let drop_db = common::decibels(f64::from(amp0) / f64::from(amp15));
            assert!(
                (2.5..3.5).contains(&drop_db),
                "{variant:?} ${ssg:02X}: expected ~3 dB release step at EG 257, got {drop_db:.2} dB"
            );
        }

        // Compare an alternating loop with a held shape during the first attack.
        // Key-off at t=240 (arrives EG 242, while att >= 0x200 and uninverted)
        // stays audible for one extra sample on $0A (t=244 = EG 243) before
        // clamping to silence at t=245 (EG 244), while $0B silences at t=244.
        let run_init_koff = |ssg: u8| -> Vec<[i32; 2]> {
            let mut chip = start_s4(variant, ssg, 20, 0);
            render(&mut chip, 40);
            key(&mut chip, 0, 0);
            render(&mut chip, 10)
        };
        let out_0a = run_init_koff(0x0A);
        let out_0b = run_init_koff(0x0B);
        // Index 3 is t=243 (EG 242 key-off sample); index 4 is t=244 (EG 243); index 5 is t=245.
        assert_ne!(
            out_0a[3][0], baseline,
            "{variant:?} $0A audible on key-off sample"
        );
        assert_ne!(
            out_0a[4][0], baseline,
            "{variant:?} $0A stays audible one sample after key-off above 0x200"
        );
        assert_eq!(
            out_0a[5][0], baseline,
            "{variant:?} $0A silences two samples after key-off"
        );
        assert_eq!(
            out_0b[4][0], baseline,
            "{variant:?} $0B hold silences on sample after key-off"
        );
    }
}

#[test]
fn rekey_on_first_ssg_release_sample_retraces_without_clamping_to_max() {
    for variant in VARIANTS {
        let baseline = Opn2::new(variant).clock_native_sample()[0];

        for ssg in [0x08u8, 0x0A, 0x0C, 0x0E] {
            let patch = Operator {
                detune_multiple: 0x0F,
                key_scale_attack: 24,
                am_decay: 25,
                sustain_release: 0xFF,
                ssg,
                ..Operator::SINE
            };
            let run_rekey = |gap: usize| -> usize {
                let mut chip = lone(variant, 0, 0, patch, 0, 0x300);
                render(&mut chip, 200);
                key(&mut chip, 0, 0xF);
                render(&mut chip, 30); // att still >= 0x200 during slow attack
                key(&mut chip, 0, 0);
                render(&mut chip, gap);
                key(&mut chip, 0, 0xF);
                let tail = render(&mut chip, 90);
                tail.iter()
                    .position(|&[l, _]| (l - baseline).abs() >= 4)
                    .expect("re-keyed attack becomes clearly audible")
            };
            // gap=2 lands k2 on S+2 (first Release sample) before the silence clamp
            // fires, retracing from the mid-attack attenuation; gap=5 lets S+2 clamp
            // to 0x3FF first so the re-keyed attack takes noticeably longer.
            let fast_retrace = run_rekey(2);
            let clamped_restart = run_rekey(5);
            assert!(
                fast_retrace < clamped_restart,
                "{variant:?} ${ssg:02X}: gap=2 retrace ({fast_retrace}) must beat clamped gap=5 ({clamped_restart})"
            );
        }
    }
}

#[test]
fn mid_attack_raise_to_instant_ar_snaps_non_hold_ssg_loops_above_cycle_end() {
    // Raising AR from 15 to 31 while a slow attack is still at or above 0x200
    // stalls ordinary envelopes and HOLD SSG modes ($09/$0B/$0D/$0F), but on
    // non-HOLD loop modes ($08/$0A/$0C/$0E) the active loop restart snaps
    // attenuation to 0 as soon as the new AR arrives.
    for variant in VARIANTS {
        let baseline = Opn2::new(variant).clock_native_sample()[0];
        let run_raise = |ssg: u8| -> i32 {
            let patch = Operator {
                detune_multiple: 0x05,
                key_scale_attack: 15,
                am_decay: 31,
                sustain_release: 0xFF,
                ssg,
                ..Operator::SINE
            };
            let mut chip = lone(variant, 0, 0, patch, BLOCK, FNUM);
            render(&mut chip, 200);
            key(&mut chip, 0, 0xF);
            render(&mut chip, 20);
            write_operator_register(&mut chip, 0, 0, 0x50, 31);
            render(&mut chip, 60)
                .into_iter()
                .map(|[l, _]| (l - baseline).abs())
                .max()
                .unwrap_or(0)
        };
        for ssg in [0x08u8, 0x0A, 0x0C, 0x0E] {
            let peak = run_raise(ssg);
            assert!(
                peak >= 100,
                "{variant:?} ${ssg:02X}: mid-attack AR 15->31 must snap to full level, peak={peak}"
            );
        }
        for ssg in [0x00u8, 0x09, 0x0B, 0x0D, 0x0F] {
            let peak = run_raise(ssg);
            assert!(
                peak <= 8,
                "{variant:?} ${ssg:02X}: control must stay stalled at AR 15->31, peak={peak}"
            );
        }
    }
}
