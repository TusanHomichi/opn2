//! Deterministic binary save-state snapshots: round-trip fidelity and error
//! handling on corrupt buffers.

mod common;

use common::{Operator, key, set_algorithm, set_operator, set_pitch};
use opn2::{
    ChipVariant, Opn2, OutputFilter, PAL_MASTER_CLOCK_HZ, ResampleMode, STATE_SIZE, StateError,
};

/// Builds a chip exercising every subsystem: all six channels, feedback,
/// LFO, SSG-EG, Channel 3 special/CSM mode, timers, DAC, pending key edges,
/// pending boundary latches, busy flag, master-clock remainder and resampler.
fn busy_chip(variant: ChipVariant, mode: ResampleMode) -> Opn2 {
    let mut chip = Opn2::new(variant)
        .with_master_clock(PAL_MASTER_CLOCK_HZ)
        .with_resample_mode(mode)
        .with_output_filter(OutputFilter::MegaDriveModel2);
    chip.set_channel_mute_mask(0b000100);
    chip.write_register(0, 0x22, 0x0E); // LFO on, rate 6
    chip.write_register(0, 0x24, 0xE0);
    chip.write_register(0, 0x25, 0x02);
    chip.write_register(0, 0x26, 0xC0);
    chip.write_register(0, 0x27, 0x8F); // CSM + timers A & B

    for ch in 0..6 {
        set_algorithm(&mut chip, ch, u8::try_from(ch).expect("ch"), 6);
        for op in 0..4 {
            let patch = Operator {
                detune_multiple: 0x21 + u8::try_from(op).expect("op"),
                total_level: 0x0C + u8::try_from(ch).expect("ch"),
                key_scale_attack: 0x56,
                am_decay: 0x8A,
                sustain_rate: 0x06,
                sustain_release: 0x48,
                ssg: if op == 2 { 0x0A } else { 0 },
            };
            set_operator(&mut chip, ch, op, patch);
        }
        common::write_channel_register(&mut chip, ch, 0xB4, 0xF5);
        set_pitch(&mut chip, ch, 4, 512 + 43 * u16::try_from(ch).expect("ch"));
        key(&mut chip, ch, 0xF);
    }

    // Special pitches on channel 3.
    for (high, low, fnum) in [(0xAD, 0xA9, 320u16), (0xAE, 0xAA, 480), (0xAC, 0xA8, 640)] {
        let [msb, lsb] = fnum.to_be_bytes();
        chip.write_register(0, high, (4 << 3) | msb);
        chip.write_register(0, low, lsb);
    }

    // Advance partway so envelopes, LFO, timers and feedback are mid-flight.
    let mut warmup = [[0.0_f32; 2]; 333];
    chip.render_stereo_f32(44_100, &mut warmup);

    // Leave mid-boundary writes, pending key edges, DAC, busy and partial clocks.
    chip.write_register(0, 0x2B, 0x80);
    chip.write_register(0, 0x2A, 0xC3);
    chip.write_register(0, 0x21, 0x02); // LSI test register $21
    chip.write_register(0, 0x2C, 0x20); // LSI test register $2C
    chip.write_register(0, 0x50, 0xDF); // pending KS/AR
    chip.write_register(0, 0xA4, 0x25); // pending high pitch latch
    chip.write_register(0, 0xA0, 0x77); // paired pitch on boundary
    chip.write_register(0, 0x28, 0x00); // key off
    chip.write_register(0, 0x28, 0xF0); // immediate re-key
    chip.advance_master_clocks(73, |_| {});
    // Trigger an active mid-sample partial 24-slot state (cursor == 12) before saving!
    chip.write_register(0, 0x4C, 0x12);
    chip
}

#[test]
fn save_and_load_state_is_bit_exact_for_native_and_resampled_streams() {
    for variant in [
        ChipVariant::Ym2612Discrete,
        ChipVariant::Ym3438Cmos,
        ChipVariant::Ym3438Asic,
    ] {
        for mode in [ResampleMode::Linear, ResampleMode::BandLimited] {
            let mut original = busy_chip(variant, mode);
            let snapshot = original.save_state();
            assert_eq!(snapshot.len(), STATE_SIZE);

            let mut restored = Opn2::new(ChipVariant::Ym3438Cmos);
            restored.load_state(&snapshot).expect("valid snapshot");
            assert_eq!(restored.save_state(), snapshot);
            assert_eq!(restored.variant(), original.variant());
            assert_eq!(restored.master_clock_hz(), original.master_clock_hz());
            assert_eq!(restored.resample_mode(), original.resample_mode());
            assert_eq!(restored.output_filter(), original.output_filter());
            assert_eq!(
                restored.drop_writes_while_busy(),
                original.drop_writes_while_busy()
            );
            assert_eq!(restored.channel_mute_mask(), original.channel_mute_mask());
            assert_eq!(restored.read_status(), original.read_status());
            assert_eq!(
                restored.pending_master_clocks(),
                original.pending_master_clocks()
            );

            // Native stepping from restored matches original bit-for-bit.
            let mut orig_native = original.clone();
            let mut rest_native = restored.clone();
            let mut orig_samples = Vec::new();
            let mut rest_samples = Vec::new();
            orig_native.advance_master_clocks(500 * 144 + 71, |s| orig_samples.push(s));
            rest_native.advance_master_clocks(500 * 144 + 71, |s| rest_samples.push(s));
            assert_eq!(rest_samples, orig_samples, "{variant:?} {mode:?} native");
            assert_eq!(rest_native.read_status(), orig_native.read_status());

            // Resampled output from restored matches original bit-for-bit.
            let mut orig_f32 = vec![[0.0_f32; 2]; 1024];
            let mut rest_f32 = vec![[0.0_f32; 2]; 1024];
            original.render_stereo_f32(48_000, &mut orig_f32);
            restored.render_stereo_f32(48_000, &mut rest_f32);
            assert_eq!(rest_f32, orig_f32, "{variant:?} {mode:?} resampled");
        }
    }
}

#[test]
fn load_state_rejects_corrupt_buffers_without_mutating_chip() {
    let mut chip = busy_chip(ChipVariant::Ym2612Discrete, ResampleMode::BandLimited);
    let good = chip.save_state();

    // Wrong length on save_state_into and load_state.
    let mut short = [0u8; 16];
    assert_eq!(
        chip.save_state_into(&mut short),
        Err(StateError::InvalidLength {
            expected: STATE_SIZE,
            actual: 16
        })
    );
    assert_eq!(
        chip.load_state(&short),
        Err(StateError::InvalidLength {
            expected: STATE_SIZE,
            actual: 16
        })
    );

    // Bad magic.
    let mut bad_magic = good;
    bad_magic[0] = b'X';
    assert_eq!(chip.load_state(&bad_magic), Err(StateError::InvalidMagic));

    // Unsupported version.
    let mut bad_version = good;
    bad_version[4..6].copy_from_slice(&99u16.to_le_bytes());
    assert_eq!(
        chip.load_state(&bad_version),
        Err(StateError::UnsupportedVersion(99))
    );

    // Invalid variant tag.
    let mut bad_variant = good;
    bad_variant[6] = 7;
    assert!(matches!(
        chip.load_state(&bad_variant),
        Err(StateError::InvalidData(_))
    ));

    // Zero master clock.
    let mut zero_clock = good;
    zero_clock[8..12].copy_from_slice(&0u32.to_le_bytes());
    assert!(matches!(
        chip.load_state(&zero_clock),
        Err(StateError::InvalidData(_))
    ));

    // Chip state must remain untouched after every failed load.
    assert_eq!(chip.save_state(), good);
}

#[test]
fn dc_block_filter_round_trips_and_state_error_implements_error() {
    let mut chip = busy_chip(ChipVariant::Ym2612Discrete, ResampleMode::BandLimited)
        .with_output_filter(OutputFilter::DcBlock);
    let mut warmup = [[0.0_f32; 2]; 256];
    chip.render_stereo_f32(48_000, &mut warmup);
    let snap = chip.save_state();

    let mut restored = Opn2::new(ChipVariant::Ym3438Cmos);
    restored.load_state(&snap).expect("valid dc-block snapshot");
    assert_eq!(restored.output_filter(), OutputFilter::DcBlock);

    let mut a = [[0.0_f32; 2]; 512];
    let mut b = [[0.0_f32; 2]; 512];
    chip.render_stereo_f32(48_000, &mut a);
    restored.render_stereo_f32(48_000, &mut b);
    assert_eq!(a, b);

    let err: &dyn core::error::Error = &StateError::InvalidMagic;
    assert!(!err.to_string().is_empty());
}

#[test]
fn fuzz_corrupt_snapshots_and_random_register_writes_never_panic() {
    let mut seed = 0x1234_5678u32;
    let mut next = || {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        seed
    };

    let base = busy_chip(ChipVariant::Ym2612Discrete, ResampleMode::BandLimited);
    let valid = base.save_state();
    let mut probe = base.clone();

    // Flip bits across every single byte offset of a valid snapshot.
    for offset in 0..STATE_SIZE {
        let mut mutated = valid;
        mutated[offset] ^= 0xFF;
        if probe.load_state(&mutated).is_ok() {
            // Any accepted mutation must remain safely renderable without panics.
            let mut out = [[0.0_f32; 2]; 16];
            probe.render_stereo_f32(48_000, &mut out);
            assert!(out.iter().all(|[l, r]| l.is_finite() && r.is_finite()));
        }
    }

    // Random garbage buffers of varying lengths (short, exact, oversized).
    let mut guard = base.clone();
    for len in [
        0usize,
        1,
        4,
        6,
        32,
        STATE_SIZE - 1,
        STATE_SIZE,
        STATE_SIZE + 1,
    ] {
        let mut buf = vec![0u8; len];
        for b in &mut buf {
            *b = (next() & 0xFF) as u8;
        }
        let _ = guard.load_state(&buf);
    }

    // Random register/port write storm + rendering + save/load round-trips.
    let mut chip = Opn2::new(ChipVariant::Ym2612Discrete)
        .with_resample_mode(ResampleMode::BandLimited)
        .with_output_filter(OutputFilter::DcBlock);
    let mut f32_buf = [[0.0_f32; 2]; 32];
    let mut i16_buf = [[0_i16; 2]; 32];
    for step in 0..500 {
        for _ in 0..8 {
            let port = (next() & 3) as u8;
            let val = (next() & 0xFF) as u8;
            chip.write_port(port, val);
        }
        chip.advance_master_clocks(next() % 400, |_| {});
        if step % 2 == 0 {
            chip.render_stereo_f32(48_000, &mut f32_buf);
            assert!(f32_buf.iter().all(|[l, r]| l.is_finite() && r.is_finite()));
        } else {
            chip.render_stereo_i16(44_100, &mut i16_buf);
        }
        if step % 50 == 0 {
            let snap = chip.save_state();
            let mut clone = Opn2::new(ChipVariant::Ym3438Cmos);
            clone.load_state(&snap).expect("fresh snapshot valid");
            assert_eq!(clone.save_state(), snap);
        }
    }
}
