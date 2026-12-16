# opn2

[![CI](https://github.com/TusanHomichi/opn2/actions/workflows/ci.yml/badge.svg)](https://github.com/TusanHomichi/opn2/actions/workflows/ci.yml)
[![crates.io](https://img.shields.io/crates/v/opn2.svg)](https://crates.io/crates/opn2)
[![docs.rs](https://docs.rs/opn2/badge.svg)](https://docs.rs/opn2)

A Rust library for the Yamaha YM2612 and YM3438 FM synthesizers. Write
registers or bus ports, advance the chip, and read stereo samples. It
models six four-operator channels, the channel 6 PCM input, timers, the LFO
and SSG envelopes. The discrete YM2612 and linear YM3438 have distinct DACs.

The library is `#![no_std]` with no dependencies, forbids unsafe code and
has an [MIT license](LICENSE). It runs without a ROM, audio device, external
chip library or emulator frontend. For full Mega Drive / Genesis audio, pair
it with the companion [sn76489](https://github.com/TusanHomichi/sn76489) PSG
crate.

## Hear it

With Rust 1.88 or later, run the [two-operator example](examples/tone.rs),
render an uncompressed Mega Drive [`.vgm` file](examples/vgm.rs), or run the
[throughput benchmark](examples/bench.rs):

```sh
git clone https://github.com/TusanHomichi/opn2.git
cd opn2
cargo run --release --example tone -- tone.wav
cargo run --release --example vgm -- track.vgm track.wav
cargo run --release --example bench
```

Open `tone.wav` in a player. You should hear a one-second stereo example
with a sustained note and a short release. Both `tone` and `vgm` create a new
file and refuse to overwrite an existing one. `vgm` also accepts `--ym2612` /
`--ym3438` / `--ym3438-asic`, `--linear` / `--band-limited`, `--filter none|md1|md1-va3|md2|dc-block|lp:<hz>`,
`--rate <hz>`, `--loops <n>`, `--fade <secs>` and `--mute <mask>`. Change the
first operator's attenuation in `tone.rs` to hear how the modulator changes
the timbre.

## Use it in a Rust project

```sh
cargo add opn2
```

```rust
use opn2::{ChipVariant, Opn2};

let mut chip = Opn2::new(ChipVariant::Ym3438Cmos);
chip.write_register(0, 0xB0, 7);    // independent operators
chip.write_register(0, 0xB4, 0xC0); // pan channel 1 to both sides
chip.write_register(0, 0x30, 1);    // S1 frequency multiplier
chip.write_register(0, 0x50, 0x1F); // fast attack
chip.write_register(0, 0xA4, 0x24); // high pitch byte first
chip.write_register(0, 0xA0, 0x3B);
chip.write_register(0, 0x28, 0x10); // key on S1

let mut frames = [[0.0_f32; 2]; 512];
chip.render_stereo_f32(48_000, &mut frames);
assert!(frames.iter().any(|[left, right]| *left > 0.05 && left == right));
```

Keep the chip between buffers. The second call continues the note and the
resampler at the same phase. For real-time use, build with optimizations.

| If your host needs | Use |
| --- | --- |
| Register writes by bank (0 or 1) | `write_register(bank, register, value)` |
| Physical bus port reads and writes | `write_port(port, value)` and `read_port(port)` |
| Master-clock stepping with 24-slot TDM & busy flag | `advance_master_clocks(clocks, on_sample)`, `current_slot()`, and `read_status()` |
| Native stereo, batch, 16-bit PCM, or per-channel | `clock_native_sample()`, `clock_native_samples(&mut buf)`, `clock_samples_i16(&mut buf)`, `clock_native_channels()` |
| Resampled stereo frames (`f32` or `i16`) | `render_stereo_f32(rate_hz, &mut frames)` or `render_stereo_i16(...)` |
| Additive mixing into an existing stereo buffer | `mix_stereo_f32(rate_hz, gain, &mut frames)` or `mix_stereo_i16(...)` |
| Anti-aliased resampling, DC block & analog LPF | `with_resample_mode(ResampleMode::BandLimited)` and `with_output_filter(...)` |
| Strict busy-write dropping | `with_drop_writes_while_busy(true)` |
| Host channel muting and state inspection | `set_channel_muted(ch, muted)`, `channel_state(ch)`, `lfo_state()`, `timer_state()` |
| Deterministic binary save states | `save_state()` / `save_state_into(&mut buf)` and `load_state(&buf)` |
| A different master clock | `Opn2::new(variant).with_master_clock(hz)` |

## Timing and fidelity

Each native frame takes 144 master clocks (24 six-clock operator slots).
The default is the NTSC clock. Register writes at a sample boundary run on
the fast whole-sample path with register-specific pipeline delays; writes
landing mid-sample via `advance_master_clocks` lazily step the 24-slot TDM
pipeline to the exact landing slot so even multiple writes to the same
register within one sample take effect at their own slot. Data port writes
assert the status busy flag (bit 7) for 192 master clocks (32 internal
ticks). Use native or master-clock stepping to schedule writes and poll
status precisely. The resampler buffers native samples ahead of its output
(2 in linear mode, 17 in band-limited mode), so mixing direct and resampled
calls on the same instance skips samples.

The discrete DAC (`ChipVariant::Ym2612Discrete`) has a nonzero output at rest.
Choose `ChipVariant::Ym3438Cmos` (standalone CMOS, status on port 0) or
`ChipVariant::Ym3438Asic` (Mega Drive 2 integrated ASIC, linear DAC with
4-port status mirroring) for a linear DAC with a zero baseline. Optional Mega
Drive analog low-pass filters and DC blocking (`OutputFilter`), strict
write-dropping while busy (`with_drop_writes_while_busy`), lazy 24-slot
intra-sample TDM execution, and LSI test registers (`$21` including bits
6–7 serial slot output readback, and `$2C`) are supported.

This is an independent implementation derived from public documentation,
published hardware research and black-box comparisons with Nuked OPN2.
The public tests use synthetic register sequences. See the
[chip notes](src/lib.rs) for sources, measurements and limits, or run
`cargo doc --no-deps --open` for the API.

## Contribute

A small reproducer for a register or timing discrepancy is useful even
without a proposed fix. See [Contributing](CONTRIBUTING.md) for the test
commands and the details to include. This crate began in
[PSIV](https://github.com/TusanHomichi/PSIV/tree/9525be996ea950ea45046e043e6be6e002129feb/rust/opn2).
