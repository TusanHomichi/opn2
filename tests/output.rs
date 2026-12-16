//! The output stage: panning, the channel 6 DAC, the two DAC ladders, the
//! status flags, the bus ports and reset.

mod common;

use common::{
    Operator, chip, key, render, render_left, rms, set_operator, set_pitch, sine, voice_on,
};
use opn2::{ChipVariant, Opn2};

fn pan(value: u8) -> Vec<[i32; 2]> {
    let mut chip = sine(4, 640, 1);
    chip.write_register(0, 0xB4, value);
    render(&mut chip, 2000)
}

#[test]
fn pan_bits_route_each_side() {
    let peak =
        |samples: &[[i32; 2]], side: usize| samples.iter().map(|frame| frame[side].abs()).max();
    let left = pan(0x80);
    assert_eq!((peak(&left, 0), peak(&left, 1)), (Some(256), Some(0)));
    let right = pan(0x40);
    assert_eq!((peak(&right, 0), peak(&right, 1)), (Some(0), Some(256)));
    let both = pan(0xC0);
    assert!(both.iter().all(|frame| frame[0] == frame[1]));
    assert_eq!(peak(&both, 0), Some(256));
    assert!(pan(0x00).iter().all(|frame| *frame == [0, 0]));
}

#[test]
fn reset_leaves_every_channel_panned_to_both_sides() {
    // `sine` never writes `$B4`.
    let samples = render(&mut sine(4, 640, 1), 2000);
    assert!(samples.iter().all(|frame| frame[0] == frame[1]));
    assert!(samples.iter().any(|frame| frame[0] != 0));
}

#[test]
fn the_dac_replaces_channel_6_with_8_bit_pcm() {
    let mut chip = chip();
    chip.write_register(0, 0x2B, 0x80);
    for (value, level) in [(0xFF, 254), (0x80, 0), (0x7F, -2), (0x00, -256)] {
        chip.write_register(0, 0x2A, value);
        assert_eq!(
            chip.clock_native_sample(),
            [level, level],
            "DAC {value:#04x}"
        );
    }
    chip.write_register(1, 0xB6, 0x80);
    chip.write_register(0, 0x2A, 0xFF);
    assert_eq!(
        render(&mut chip, 2),
        [[254, 254], [254, 0]],
        "`$B6` pans the DAC a sample after the level"
    );
    chip.write_register(0, 0x2B, 0x00);
    assert_eq!(
        chip.clock_native_sample(),
        [0, 0],
        "disabled: channel 6 is FM again"
    );
}

#[test]
fn the_dac_rests_at_its_midpoint_until_written() {
    // Enabling the DAC before any `$2A` write adds nothing, as `$2A = 0x80`
    // does: 0 on the linear DAC and the silent ladder's +24 on the discrete
    // one. A reset returns it there.
    for (variant, silent) in [
        (ChipVariant::Ym3438Cmos, [0, 0]),
        (ChipVariant::Ym2612Discrete, [24, 24]),
    ] {
        let enabled = |chip: &mut Opn2| {
            chip.write_register(0, 0x2B, 0x80);
            chip.write_register(1, 0xB6, 0xC0);
            render(chip, 100)
        };
        let mut midpoint = Opn2::new(variant);
        midpoint.write_register(0, 0x2A, 0x80);
        assert_eq!(enabled(&mut midpoint), [silent; 100], "{variant:?}: 0x80");
        let mut fresh = Opn2::new(variant);
        assert_eq!(enabled(&mut fresh), [silent; 100], "{variant:?}: fresh");
        fresh.write_register(0, 0x2A, 0x00);
        assert_ne!(render(&mut fresh, 1), [silent], "{variant:?}: 0x00");
        fresh.reset();
        assert_eq!(enabled(&mut fresh), [silent; 100], "{variant:?}: reset");
    }
}

#[test]
fn the_dac_silences_channel_6_fm() {
    let mut chip = chip();
    set_operator(&mut chip, 5, 3, Operator::SINE);
    chip.write_register(1, 0xB2, 0x07);
    set_pitch(&mut chip, 5, 4, 640);
    key(&mut chip, 5, 0xF);
    assert!(
        render_left(&mut chip, 500)
            .iter()
            .any(|&value| value.abs() > 200.0)
    );
    chip.write_register(0, 0x2A, 0x90);
    chip.write_register(0, 0x2B, 0x80);
    assert!(
        render_left(&mut chip, 500)
            .iter()
            .all(|&value| value == 32.0)
    );
}

/// A sine on S4 at a total level, on one variant.
fn tone(variant: ChipVariant, total_level: u8) -> Vec<f64> {
    let silent = Operator::SILENT;
    let s4 = Operator::SINE.with_total_level(total_level);
    render_left(
        &mut voice_on(variant, 7, 0, [silent, silent, silent, s4], 4, 640),
        8192,
    )
}

#[test]
fn the_ladders_differ_by_the_crossover_step_alone() {
    let quiet_cmos = rms(&tone(ChipVariant::Ym3438Cmos, 0x50));
    let quiet_discrete = rms(&tone(ChipVariant::Ym2612Discrete, 0x50));
    assert!(
        quiet_discrete > 1.5 * quiet_cmos,
        "{quiet_discrete:.3} vs {quiet_cmos:.3}"
    );

    // At full scale each discrete sample is the linear one stepped away
    // from zero, +4 or -3, plus the five silent channels' +4 each.
    let loud_cmos = tone(ChipVariant::Ym3438Cmos, 0);
    let loud_discrete = tone(ChipVariant::Ym2612Discrete, 0);
    for (&linear, &discrete) in loud_cmos.iter().zip(&loud_discrete) {
        let step = if linear >= 0.0 { 4.0 } else { -3.0 };
        assert_eq!(discrete, linear + step + 20.0, "linear level {linear}");
    }
    let extremes = |signal: &[f64]| {
        let max = signal.iter().copied().fold(f64::MIN, f64::max);
        let min = signal.iter().copied().fold(f64::MAX, f64::min);
        (max, min)
    };
    assert_eq!(extremes(&loud_cmos), (255.0, -256.0));
    assert_eq!(extremes(&loud_discrete), (259.0 + 20.0, -259.0 + 20.0));
}

#[test]
fn a_muted_side_leaks_the_discrete_ladders_sign_rail() {
    // A full-scale sine panned left: the right side still carries the
    // ladder's ±4 rail, switching with the sine's sign (plus +4 from each
    // of the five silent channels).
    let s4 = [
        Operator::SILENT,
        Operator::SILENT,
        Operator::SILENT,
        Operator::SINE,
    ];
    for variant in [ChipVariant::Ym2612Discrete, ChipVariant::Ym3438Cmos] {
        let mut panned = voice_on(variant, 7, 0, s4, 4, 640);
        let mut linear = voice_on(ChipVariant::Ym3438Cmos, 7, 0, s4, 4, 640);
        panned.write_register(0, 0xB4, 0x80);
        linear.write_register(0, 0xB4, 0x80);
        let signal = render(&mut panned, 4096);
        let levels = render(&mut linear, 4096);
        let mut rails = [0; 2];
        for (&[_, right], &[level, _]) in signal.iter().zip(&levels) {
            let expected = match variant {
                ChipVariant::Ym2612Discrete if level >= 0 => 4 + 20,
                ChipVariant::Ym2612Discrete => -4 + 20,
                ChipVariant::Ym3438Cmos => 0,
            };
            assert_eq!(right, expected, "{variant:?} at level {level}");
            rails[usize::from(level >= 0)] += 1;
        }
        assert!(rails[0] > 1000 && rails[1] > 1000, "both rails: {rails:?}");
    }
}

#[test]
fn timers_raise_status_flags() {
    let mut chip = chip();
    chip.write_register(0, 0x24, 0xFF);
    chip.write_register(0, 0x25, 0x00);
    chip.write_register(0, 0x26, 0xFF);
    chip.write_register(0, 0x27, 0x0F);
    let mut a = None;
    let mut b = None;
    for sample in 1..=100 {
        chip.clock_native_sample();
        let status = chip.read_status();
        if status & 1 != 0 && a.is_none() {
            a = Some(sample);
        }
        if status & 2 != 0 && b.is_none() {
            b = Some(sample);
        }
    }
    // NA 0x3FC counts 4 samples; NB 0xFF counts one 16-sample tick.
    assert_eq!((a, b), (Some(4), Some(16)));
    chip.write_register(0, 0x27, 0x3F);
    assert_eq!(chip.read_status() & 3, 0, "reset bits clear both flags");
}

#[test]
fn timers_keep_active_count_on_reload_write_and_redundant_load() {
    let mut chip = chip();
    // Timer A: NA = 1024 - 20 = 1004 (0x3EC).
    chip.write_register(0, 0x24, 0xFB);
    chip.write_register(0, 0x25, 0x00);
    chip.write_register(0, 0x27, 0x05); // LOAD_A | ENABLE_A

    // Advance 10 samples; rewrite NA to period 4 and rewrite LOAD_A=1.
    // Neither should reset the active 20-sample count.
    render(&mut chip, 10);
    assert_eq!(chip.read_status() & 1, 0);
    chip.write_register(0, 0x24, 0xFF);
    chip.write_register(0, 0x25, 0x00); // NA = 1020 (period 4)
    chip.write_register(0, 0x27, 0x05); // LOAD_A already 1

    render(&mut chip, 9);
    assert_eq!(chip.read_status() & 1, 0, "still finishing original 20");
    chip.clock_native_sample();
    assert_eq!(chip.read_status() & 1, 1, "overflows at sample 20");

    // Reset flag; the new period of 4 now applies after reload on overflow.
    chip.write_register(0, 0x27, 0x15);
    assert_eq!(chip.read_status() & 1, 0);
    render(&mut chip, 3);
    assert_eq!(chip.read_status() & 1, 0);
    chip.clock_native_sample();
    assert_eq!(chip.read_status() & 1, 1, "subsequent period is 4");
}

#[test]
fn timer_b_prescaler_runs_freely_across_stop_and_start() {
    let mut chip = chip();
    chip.write_register(0, 0x26, 0xFF); // NB = 255: 1 prescaler tick
    // Advance 5 samples before starting Timer B, shifting prescaler phase.
    render(&mut chip, 5);
    chip.write_register(0, 0x27, 0x0A); // LOAD_B | ENABLE_B
    // Next prescaler wrap happens 11 samples later (at total sample 16).
    render(&mut chip, 10);
    assert_eq!(chip.read_status() & 2, 0);
    chip.clock_native_sample();
    assert_eq!(chip.read_status() & 2, 2);
}

#[test]
fn busy_flag_holds_for_192_master_clocks_after_data_writes() {
    let mut chip = Opn2::new(ChipVariant::Ym2612Discrete);
    assert!(!chip.is_busy());
    assert_eq!(chip.read_status(), 0);

    // Address writes do not assert busy.
    chip.write_port(0, 0x2A);
    chip.write_port(2, 0xB4);
    assert!(!chip.is_busy());
    assert_eq!(chip.read_status() & 0x80, 0);

    // A data write asserts busy for exactly 192 master clocks.
    chip.write_port(1, 0x80);
    assert!(chip.is_busy());
    assert_eq!(chip.read_status() & 0x80, 0x80);

    let mut samples = Vec::new();
    chip.advance_master_clocks(191, |s| samples.push(s));
    assert_eq!(
        samples.len(),
        1,
        "191 clocks crosses one 144-clock boundary"
    );
    assert_eq!(chip.pending_master_clocks(), 47);
    assert!(chip.is_busy(), "still busy at 191 master clocks");
    assert_eq!(chip.read_status() & 0x80, 0x80);

    chip.advance_master_clocks(1, |s| samples.push(s));
    assert_eq!(samples.len(), 1);
    assert_eq!(chip.pending_master_clocks(), 48);
    assert!(!chip.is_busy(), "clears on master clock 192");
    assert_eq!(chip.read_status() & 0x80, 0);

    // Clocking one native sample (144 clocks) leaves 48 clocks of busy time.
    chip.write_register(0, 0x2A, 0x90);
    assert!(chip.is_busy());
    chip.clock_native_sample();
    assert!(chip.is_busy(), "48 clocks remain after one native sample");
    chip.clock_native_sample();
    assert!(!chip.is_busy(), "clears by the second native sample");

    // Invalid bank writes are ignored and do not assert busy.
    chip.write_register(2, 0x2A, 0x80);
    assert!(!chip.is_busy());

    // Reset clears busy and pending master clocks.
    chip.write_register(0, 0x2A, 0x80);
    chip.advance_master_clocks(50, |_| {});
    assert!(chip.is_busy());
    assert_eq!(chip.pending_master_clocks(), 98);
    chip.reset();
    assert!(!chip.is_busy());
    assert_eq!(chip.pending_master_clocks(), 0);
}

#[test]
fn drop_writes_while_busy_ignores_data_writes_until_192_clocks_elapse() {
    let mut chip = Opn2::new(ChipVariant::Ym2612Discrete).with_drop_writes_while_busy(true);
    assert!(chip.drop_writes_while_busy());

    chip.write_register(0, 0x2B, 0x80); // enables DAC, sets busy = 192
    assert!(chip.dac_enabled());
    assert_eq!(chip.busy_master_clocks_remaining(), 192);

    // Writing $2A while busy must be dropped and must not reload busy_clocks.
    chip.advance_master_clocks(100, |_| {});
    assert_eq!(chip.busy_master_clocks_remaining(), 92);
    chip.write_register(0, 0x2A, 0xFF);
    assert_eq!(chip.dac_sample(), 0x80, "data write dropped while busy");
    assert_eq!(chip.busy_master_clocks_remaining(), 92);

    // Once the remaining 92 master clocks elapse, writes succeed again.
    chip.advance_master_clocks(92, |_| {});
    assert_eq!(chip.busy_master_clocks_remaining(), 0);
    chip.write_register(0, 0x2A, 0xFF);
    assert_eq!(chip.dac_sample(), 0xFF);

    // Setting persists across reset.
    chip.reset();
    assert!(chip.drop_writes_while_busy());
}

#[test]
fn read_port_distinguishes_discrete_and_cmos_variants() {
    let mut discrete = Opn2::new(ChipVariant::Ym2612Discrete);
    let mut cmos = Opn2::new(ChipVariant::Ym3438Cmos);

    for chip in [&mut discrete, &mut cmos] {
        chip.write_register(0, 0x24, 0xFF);
        chip.write_register(0, 0x25, 0x03);
        chip.write_register(0, 0x27, 0x05); // Timer A period 1, flag enabled
        chip.clock_native_sample(); // sets Timer A flag; busy still high (48 clocks left)
        assert_eq!(chip.read_status(), 0x81);
    }

    for port in 0..8u8 {
        assert_eq!(
            discrete.read_port(port),
            0x81,
            "discrete YM2612 mirrors status across all ports (port {port})"
        );
        let expected_cmos = if port & 3 == 0 { 0x81 } else { 0 };
        assert_eq!(
            cmos.read_port(port),
            expected_cmos,
            "CMOS YM3438 returns status only on port 0 (port {port})"
        );
    }
}

#[test]
fn advance_master_clocks_matches_native_stepping_across_arbitrary_splits() {
    let mut native = sine(4, 0x2B3, 2);
    let mut stepped = native.clone();
    let expected = render(&mut native, 500);
    let mut got = Vec::new();
    let chunks = [1u32, 7, 13, 37, 144, 289, 500, 1000];
    let mut remaining = 500 * opn2::MASTER_CLOCKS_PER_SAMPLE;
    let mut i = 0;
    while remaining > 0 {
        let step = chunks[i % chunks.len()].min(remaining);
        stepped.advance_master_clocks(step, |frame| got.push(frame));
        remaining -= step;
        i += 1;
    }
    assert_eq!(stepped.pending_master_clocks(), 0);
    assert_eq!(got, expected);
}

#[test]
fn port_writes_match_register_writes() {
    let mut direct = sine(5, 0x3A1, 3);
    let mut ported = Opn2::new(ChipVariant::Ym3438Cmos);
    let writes: [(u8, u8, u8); 11] = [
        (0, 0xB0, 0x07),
        (0, 0x3C, 0x03),
        (0, 0x5C, 0x1F),
        (0, 0x8C, 0x0F),
        (0, 0x40, 0x7F),
        (0, 0x44, 0x7F),
        (0, 0x48, 0x7F),
        (0, 0xA4, (5 << 3) | 0x03),
        (0, 0xA0, 0xA1),
        (0, 0x28, 0xF0),
        (1, 0xB4, 0x00),
    ];
    for (bank, register, value) in writes {
        ported.write_port(bank * 2, register);
        ported.write_port(bank * 2 + 1, value);
    }
    direct.write_register(1, 0xB4, 0x00);
    assert_eq!(render(&mut direct, 3000), render(&mut ported, 3000));
}

/// A busy patch on several channels with LFO, SSG-EG and the DAC.
fn play_patch(chip: &mut Opn2) -> Vec<[i32; 2]> {
    chip.write_register(0, 0x22, 0x0B);
    for channel in 0..5 {
        common::set_algorithm(chip, channel, u8::try_from(channel).expect("small"), 5);
        for operator in 0..4 {
            let patch = Operator {
                detune_multiple: 0x31 + u8::try_from(operator).expect("small"),
                total_level: 0x10,
                key_scale_attack: 0x5A,
                am_decay: 0x88,
                sustain_rate: 0x05,
                sustain_release: 0x37,
                ssg: if operator == 1 { 0x0A } else { 0 },
            };
            set_operator(chip, channel, operator, patch);
        }
        common::write_channel_register(chip, channel, 0xB4, 0xF7);
        set_pitch(
            chip,
            channel,
            3,
            500 + 37 * u16::try_from(channel).expect("small"),
        );
        key(chip, channel, 0xF);
    }
    chip.write_register(0, 0x2B, 0x80);
    let mut samples = Vec::new();
    for value in 0..2000u32 {
        chip.write_register(0, 0x2A, u8::try_from(value & 0xFF).expect("byte"));
        samples.extend(render(chip, 3));
    }
    samples
}

#[test]
fn reset_returns_to_the_power_on_state() {
    let mut fresh = Opn2::new(ChipVariant::Ym2612Discrete);
    let first = play_patch(&mut fresh);
    let mut reused = fresh.clone();
    reused.reset();
    assert_eq!(play_patch(&mut reused), first);
    reused.reset();
    assert!(
        render(&mut reused, 1000)
            .iter()
            .all(|frame| *frame == [24, 24]),
        "silent after reset"
    );
    assert_eq!(reused.read_status(), 0);
}

#[test]
fn sixteen_bit_output_is_native_times_16() {
    let mut native = Opn2::new(ChipVariant::Ym2612Discrete);
    play_patch(&mut native);
    let mut wide = native.clone();
    for _ in 0..1000 {
        let frame = native.clock_native_sample();
        assert_eq!(
            wide.clock_sample_i16().map(i32::from),
            frame.map(|side| side * 16)
        );
    }
}

#[test]
fn clock_native_channels_sums_to_native_sample_and_respects_mutes() {
    let mut mixed = Opn2::new(ChipVariant::Ym2612Discrete);
    for ch in 0..6 {
        common::set_algorithm(&mut mixed, ch, 7, 0);
        set_operator(&mut mixed, ch, 3, Operator::SINE);
        set_pitch(&mut mixed, ch, 4, 400 + 80 * u16::try_from(ch).expect("ch"));
        key(&mut mixed, ch, 0x8);
    }
    let mut split = mixed.clone();
    for _ in 0..200 {
        let total = mixed.clock_native_sample();
        let channels = split.clock_native_channels();
        let sum = channels
            .iter()
            .fold([0, 0], |[l, r], &[cl, cr]| [l + cl, r + cr]);
        assert_eq!(sum, total);
    }

    // Host muting suppresses selected channels without disturbing synthesis.
    let mut muted = mixed.clone();
    muted.set_channel_muted(1, true);
    muted.set_channel_muted(4, true);
    assert_eq!(muted.channel_mute_mask(), (1 << 1) | (1 << 4));
    assert!(muted.is_channel_muted(1));
    assert!(!muted.is_channel_muted(0));
    for _ in 0..50 {
        let expected = mixed.clock_native_channels();
        let got = muted.clock_native_channels();
        for ch in 0..6 {
            if ch == 1 || ch == 4 {
                assert_eq!(got[ch], [0, 0], "muted channel {ch} outputs zero");
            } else {
                assert_eq!(got[ch], expected[ch]);
            }
        }
    }
    // Unmuting resumes bit-identically with the unmuted chip.
    muted.set_channel_mute_mask(0);
    for _ in 0..100 {
        assert_eq!(muted.clock_native_sample(), mixed.clock_native_sample());
    }

    // Mute mask persists across reset.
    muted.set_channel_mute_mask(0b101010);
    muted.reset();
    assert_eq!(muted.channel_mute_mask(), 0b101010);
}

#[test]
fn state_inspection_reflects_registers_and_live_synthesis() {
    use opn2::EnvelopePhase;

    let mut chip = Opn2::new(ChipVariant::Ym3438Cmos);
    chip.write_register(0, 0x22, 0x0D); // LFO enabled, freq 5
    chip.write_register(0, 0x24, 0xFE);
    chip.write_register(0, 0x25, 0x02);
    chip.write_register(0, 0x26, 0xF0);
    chip.write_register(0, 0x27, 0x4F); // ch3 special mode, both timers loaded & enabled
    chip.write_register(0, 0x2A, 0xA5);
    chip.write_register(0, 0x2B, 0x80);

    // Program channel 3 (index 2) and its special pitches.
    chip.write_register(0, 0xB2, (5 << 3) | 4); // fb=5, alg=4
    chip.write_register(0, 0xB6, 0x80 | (2 << 4) | 6); // left only, ams=2, pms=6
    chip.write_register(0, 0xAD, (3 << 3) | 0x02);
    chip.write_register(0, 0xA9, 0x34); // S1 special pitch: block 3, fnum 0x234
    chip.write_register(0, 0xAE, (4 << 3) | 0x05);
    chip.write_register(0, 0xAA, 0x67); // S2 special pitch: block 4, fnum 0x567
    chip.write_register(0, 0xAC, (5 << 3) | 0x01);
    chip.write_register(0, 0xA8, 0x89); // S3 special pitch: block 5, fnum 0x189
    chip.write_register(0, 0xA6, (6 << 3) | 0x03);
    chip.write_register(0, 0xA2, 0x21); // channel 3 pitch: block 6, fnum 0x321

    // Program S4 on channel 3 (offset +0x0C + 2 = 0x0E).
    chip.write_register(0, 0x3E, (3 << 4) | 7); // dt=3, mul=7
    chip.write_register(0, 0x4E, 18); // tl=18
    chip.write_register(0, 0x5E, (2 << 6) | 31); // ks=2, ar=31
    chip.write_register(0, 0x6E, 0x80 | 12); // am=true, d1r=12
    chip.write_register(0, 0x7E, 9); // d2r=9
    chip.write_register(0, 0x8E, (4 << 4) | 11); // sl=4, rr=11
    chip.write_register(0, 0x9E, 0x0A); // ssg=0x0A

    render(&mut chip, 10);
    chip.write_register(0, 0x28, 0x82); // key on S4 of channel 3
    render(&mut chip, 20);

    assert!(chip.dac_enabled());
    assert_eq!(chip.dac_sample(), 0xA5);
    assert_eq!(chip.channel3_mode(), 1);
    assert_eq!(chip.special_pitches(), [(0x234, 3), (0x567, 4), (0x189, 5)]);

    let lfo = chip.lfo_state();
    assert!(lfo.enabled);
    assert_eq!(lfo.frequency, 5);

    let timers = chip.timer_state();
    assert_eq!(timers.a_reload, (0xFE << 2) | 2);
    assert!(timers.a_running && timers.a_flag_enabled && timers.a_flag);
    assert_eq!(timers.b_reload, 0xF0);
    assert!(timers.b_running && timers.b_flag_enabled);

    let ch = chip.channel_state(2);
    assert_eq!((ch.fnum, ch.block), (0x321, 6));
    assert_eq!((ch.algorithm, ch.feedback), (4, 5));
    assert_eq!((ch.left, ch.right, ch.ams, ch.pms), (true, false, 2, 6));

    let s4 = ch.operators[3];
    assert_eq!((s4.detune, s4.multiple, s4.total_level), (3, 7, 18));
    assert_eq!((s4.key_scale, s4.attack_rate), (2, 31));
    assert_eq!(
        (s4.am_enabled, s4.decay_rate, s4.sustain_rate),
        (true, 12, 9)
    );
    assert_eq!((s4.sustain_level, s4.release_rate, s4.ssg), (4, 11, 0x0A));
    assert!(s4.key_on);
    assert_ne!(s4.envelope_phase, EnvelopePhase::Release);
    assert!(s4.attenuation < 0x3FF);
    assert_ne!(s4.phase_counter, 0);
}
