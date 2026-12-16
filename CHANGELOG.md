# Changelog

All notable changes to `opn2` are documented in this file.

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
