//! Multi-driver integration scenarios exercising Mega Drive sound-driver
//! patterns beyond PSIV: SMPS-style busy polling + rapid FM/DAC switching,
//! GEMS-style live patch swaps + LFO modulation, Channel 3 special/CSM
//! combinations, SSG-EG basslines, and mid-song save/load + channel isolation.

mod common;

use common::{Operator, key, set_algorithm, set_operator, set_pitch, write_channel_register};
use opn2::{ChipVariant, EnvelopePhase, Opn2, ResampleMode};

/// Writes a register through the bus ports and advances master clocks until
/// the busy flag clears on port 0, as a real Z80/68k sound driver does.
fn write_polling_busy(chip: &mut Opn2, bank: u8, reg: u8, val: u8, out: &mut Vec<[i32; 2]>) {
    chip.write_port(bank * 2, reg);
    assert!(!chip.is_busy(), "address write must not assert busy");
    chip.write_port(bank * 2 + 1, val);
    assert!(chip.is_busy(), "data write must assert busy");
    let mut polls = 0u32;
    while chip.read_port(0) & 0x80 != 0 {
        chip.advance_master_clocks(16, |frame| out.push(frame));
        polls += 1;
        assert!(polls <= 16, "busy flag must clear within 192 master clocks");
    }
}

#[test]
fn smps_style_busy_polling_and_channel_6_fm_dac_switching() {
    for variant in [ChipVariant::Ym2612Discrete, ChipVariant::Ym3438Cmos] {
        let mut chip = Opn2::new(variant);
        let mut audio = Vec::new();

        // Program channel 1 bass (alg 4) and channel 6 FM lead (alg 7).
        write_polling_busy(&mut chip, 0, 0xB0, 4, &mut audio);
        write_polling_busy(&mut chip, 0, 0x30, 0x02, &mut audio);
        write_polling_busy(&mut chip, 0, 0x40, 0x18, &mut audio);
        write_polling_busy(&mut chip, 0, 0x50, 0x1F, &mut audio);
        write_polling_busy(&mut chip, 0, 0x38, 0x01, &mut audio);
        write_polling_busy(&mut chip, 0, 0x48, 0x00, &mut audio);
        write_polling_busy(&mut chip, 0, 0x58, 0x1F, &mut audio);
        write_polling_busy(&mut chip, 0, 0xA4, 0x24, &mut audio);
        write_polling_busy(&mut chip, 0, 0xA0, 0x3B, &mut audio);
        write_polling_busy(&mut chip, 0, 0x28, 0x30, &mut audio);

        write_polling_busy(&mut chip, 1, 0xB2, 7, &mut audio);
        write_polling_busy(&mut chip, 1, 0x3E, 0x01, &mut audio);
        write_polling_busy(&mut chip, 1, 0x4E, 0x04, &mut audio);
        write_polling_busy(&mut chip, 1, 0x5E, 0x1F, &mut audio);
        write_polling_busy(&mut chip, 1, 0xA6, 0x2C, &mut audio);
        write_polling_busy(&mut chip, 1, 0xA2, 0x90, &mut audio);
        write_polling_busy(&mut chip, 0, 0x28, 0x86, &mut audio);

        // Let FM play on both channels.
        chip.advance_master_clocks(144 * 200, |frame| audio.push(frame));

        // Enable DAC on channel 6 and stream a drum hit while channel 1 continues.
        write_polling_busy(&mut chip, 0, 0x2B, 0x80, &mut audio);
        for step in 0..64u8 {
            let pcm = if step % 2 == 0 {
                0x80 + (64 - step)
            } else {
                0x80 - (64 - step)
            };
            write_polling_busy(&mut chip, 0, 0x2A, pcm, &mut audio);
            chip.advance_master_clocks(144 * 3, |frame| audio.push(frame));
        }

        // Switch channel 6 back to FM; its sustained note must still be active.
        write_polling_busy(&mut chip, 0, 0x2B, 0x00, &mut audio);
        let ch6 = chip.channel_state(5);
        assert!(ch6.operators[3].key_on);
        assert_ne!(ch6.operators[3].envelope_phase, EnvelopePhase::Release);

        let before = audio.len();
        chip.advance_master_clocks(144 * 200, |frame| audio.push(frame));
        let tail_peak = audio[before..]
            .iter()
            .map(|&[l, r]| l.abs().max(r.abs()))
            .max()
            .unwrap_or(0);
        assert!(tail_peak > 100, "{variant:?}: tail peak {tail_peak}");
    }
}

#[test]
fn multi_channel_ensemble_with_ssg_eg_csm_lfo_and_mid_song_snapshot() {
    let mut chip =
        Opn2::new(ChipVariant::Ym2612Discrete).with_resample_mode(ResampleMode::BandLimited);

    // Global LFO at rate 5 and Timer A for CSM + Timer B for tempo ticks.
    chip.write_register(0, 0x22, 0x0D);
    chip.write_register(0, 0x24, 0xF0); // Timer A period 64 samples
    chip.write_register(0, 0x25, 0x00);
    chip.write_register(0, 0x26, 0xFA); // Timer B period 96 samples
    chip.write_register(0, 0x27, 0x8F); // CSM + Timer A & B running & flags enabled

    // Ch 1: SSG-EG looping bass (mode 0x0A alternating).
    set_algorithm(&mut chip, 0, 4, 6);
    set_operator(
        &mut chip,
        0,
        0,
        Operator {
            detune_multiple: 0x01,
            total_level: 0x16,
            key_scale_attack: 0x1F,
            am_decay: 0x18,
            sustain_rate: 0x08,
            sustain_release: 0x2F,
            ssg: 0x0A,
        },
    );
    set_operator(
        &mut chip,
        0,
        1,
        Operator {
            detune_multiple: 0x01,
            total_level: 0x04,
            key_scale_attack: 0x1F,
            am_decay: 0x16,
            sustain_rate: 0x06,
            sustain_release: 0x3F,
            ssg: 0x08,
        },
    );
    set_pitch(&mut chip, 0, 2, 0x320);
    write_channel_register(&mut chip, 0, 0xB4, 0xC0);

    // Ch 2: LFO vibrato + tremolo lead panned left.
    set_algorithm(&mut chip, 1, 2, 4);
    for op in 0..4 {
        set_operator(
            &mut chip,
            1,
            op,
            Operator {
                detune_multiple: 0x31 + u8::try_from(op).expect("op"),
                total_level: if op == 3 { 0x08 } else { 0x18 },
                key_scale_attack: 0x5C,
                am_decay: 0x8C,
                sustain_rate: 0x04,
                sustain_release: 0x4A,
                ssg: 0,
            },
        );
    }
    set_pitch(&mut chip, 1, 5, 0x450);
    write_channel_register(&mut chip, 1, 0xB4, 0x80 | 0x36); // left, AMS 3, PMS 6

    // Ch 3: CSM formant chord (all 4 operators at distinct special pitches).
    set_algorithm(&mut chip, 2, 7, 0);
    for op in 0..4 {
        set_operator(
            &mut chip,
            2,
            op,
            Operator {
                detune_multiple: 0x01,
                total_level: 0x14,
                key_scale_attack: 0x1F,
                am_decay: 0x10,
                sustain_rate: 0x00,
                sustain_release: 0x0D,
                ssg: 0,
            },
        );
    }
    set_pitch(&mut chip, 2, 4, 900);
    for (high, low, fnum) in [(0xAD, 0xA9, 450u16), (0xAE, 0xAA, 600), (0xAC, 0xA8, 750)] {
        let [msb, lsb] = fnum.to_be_bytes();
        chip.write_register(0, high, (4 << 3) | msb);
        chip.write_register(0, low, lsb);
    }

    // Ch 4 & 5: detuned pad panned right.
    for (ch, dt) in [(3usize, 0x11u8), (4usize, 0x51u8)] {
        set_algorithm(&mut chip, ch, 5, 3);
        for op in 0..4 {
            set_operator(
                &mut chip,
                ch,
                op,
                Operator {
                    detune_multiple: dt,
                    total_level: if op == 0 { 0x1C } else { 0x10 },
                    key_scale_attack: 0x12,
                    am_decay: 0x0A,
                    sustain_rate: 0x02,
                    sustain_release: 0x58,
                    ssg: 0,
                },
            );
        }
        set_pitch(&mut chip, ch, 4, 0x380);
        write_channel_register(&mut chip, ch, 0xB4, 0x40); // right
    }

    // Key on FM channels (Ch 3 is keyed by CSM Timer A overflows).
    key(&mut chip, 0, 0x3);
    key(&mut chip, 1, 0xF);
    key(&mut chip, 3, 0xF);
    key(&mut chip, 4, 0xF);

    // Render first half.
    let mut part1 = vec![[0_i16; 2]; 2400];
    chip.render_stereo_i16(48_000, &mut part1);
    assert!(chip.timer_state().a_flag, "Timer A should have overflowed");
    assert!(chip.timer_state().b_flag, "Timer B should have overflowed");

    // Take a mid-song save state and verify bit-exact continuation.
    let snapshot = chip.save_state();
    let mut restored = Opn2::new(ChipVariant::Ym3438Cmos);
    restored.load_state(&snapshot).expect("valid snapshot");

    // Verify per-channel isolation on a clone: every active FM channel outputs energy.
    let mut probe = restored.clone();
    let mut channel_peaks = [0i32; 6];
    for _ in 0..512 {
        let per_ch = probe.clock_native_channels();
        for (peak, &[l, r]) in channel_peaks.iter_mut().zip(&per_ch) {
            *peak = (*peak).max((l - 4).abs()).max((r - 4).abs());
        }
    }
    for (ch, &peak) in channel_peaks.iter().enumerate().take(5) {
        assert!(
            peak > 10,
            "channel {} should have active signal (peak {peak})",
            ch + 1,
        );
    }

    // Continue rendering both original and restored with band-limited i16 output.
    let mut orig_part2 = vec![[0_i16; 2]; 2400];
    let mut rest_part2 = vec![[0_i16; 2]; 2400];
    chip.render_stereo_i16(48_000, &mut orig_part2);
    restored.render_stereo_i16(48_000, &mut rest_part2);
    assert_eq!(rest_part2, orig_part2);
}
