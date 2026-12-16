# Changelog

All notable changes to `opn2` are documented in this file.

## [Unreleased]

## [0.2.0] - 2026-12-16

### Added
- `ChipVariant::Ym3438Asic` for Mega Drive / Genesis Model 2 integrated ASIC OPN2C (linear CMOS 9-bit DAC with 4-port status mirroring).
- Lazy-triggered true 24-slot intra-sample TDM execution engine (`src/slot.rs`) via `advance_master_clocks`, plus `MASTER_CLOCKS_PER_SLOT`, `SLOTS_PER_SAMPLE`, and `current_slot()`—executing multiple mid-sample writes (even to the same register within one 144-clock sample) at their exact 6-clock operator slot with zero fast-path overhead on boundary writes.
- Documented LSI test register modes for `$21` (bit 1 fast LFO clock, bit 3 PG phase freeze, bit 5 EG test clamp, bits 6–7 serial slot output readback via `read_status()`/`read_port()`) and `$2C` (bit 5 DAC test override), with `test_register_21()` / `test_register_2c()` inspection and v4 save-state snapshots (`STATE_SIZE = 2505`, preserving mid-sample partial slot state).
- Batch native synthesis APIs: `clock_native_samples` and `clock_samples_i16`.

### Performance & Efficiency
- Precomputed `const` half-wave `LOG_SIN_HALF`, pre-shifted `EXP_SHIFTED`, and 64-entry `EG_RATE_TABLE`.
- Per-operator steady-state register caches (`tl_shifted`, `am_mask`, `sustain_cmp`, effective rates) and non-update envelope watch mask (`env_watch_mask`), skipping 100% of envelope calls on steady non-update samples.
- Compacted `Resampler::history` to `[[i16; 2]; 32]`, `Delay::samples` to `u8`, and grouped hot synthesis fields contiguously at the front of `Channel`, specializing the DAC variant loop outside batch and resampled renders.

## [0.1.0] - 2026-12-16

### Added
- Clean-room `#![no_std]`, `#![forbid(unsafe_code)]`, zero-dependency Yamaha YM2612 (discrete 9-bit ladder DAC) and YM3438 (linear CMOS DAC) FM synthesizer model.
- Six 4-operator FM channels with all 8 algorithms, S1 feedback, 12-slot operator pipeline, hardware 9-bit per-carrier clipping, global LFO (AM + PM), Timers A and B, Channel 3 special and CSM modes, SSG-EG shapes (`$08`–`$0F`), and Channel 6 8-bit PCM DAC.
- Accurate bus port I/O (`write_port`, `read_port`), master-clock stepping (`advance_master_clocks`), 192-clock busy flag (`is_busy`, `busy_master_clocks_remaining`), and optional strict busy-write dropping (`with_drop_writes_while_busy`).
- Exact-fraction stereo resamplers (`ResampleMode::Linear` and 32-tap Blackman-windowed sinc `ResampleMode::BandLimited`) with `render_stereo_f32`, `render_stereo_i16`, `mix_stereo_f32`, and `mix_stereo_i16`.
- Optional `#![no_std]` console analog output filters (`OutputFilter::MegaDriveModel1`, `MegaDriveModel1Va3`, `MegaDriveModel2`, `DcBlock`, and custom `LowPass`).
- Per-channel native output (`clock_native_channels`), host channel mute masks, read-only state inspection (`channel_state`, `lfo_state`, `timer_state`), and deterministic binary save-state snapshots (`save_state`, `save_state_into`, `load_state`).
- Examples: `tone` (two-operator WAV), `vgm` (full Mega Drive VGM renderer with DAC stream control, looping, fade-out, filters and mute masks), and `bench` (throughput benchmark).
- Bit-exact settled-channel fast path with cached phase increments and doubled SoA ring-buffer sinc convolution.
