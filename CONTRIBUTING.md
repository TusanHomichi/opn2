# Contributing to opn2

Bug reports, measurements, tests and patches are welcome.
[Open an issue](https://github.com/TusanHomichi/opn2/issues/new) or send
a pull request against `main`.

## Reproduce a sound difference

A few writes and a sample number are usually more useful than a recording.
Give the chip variant, master clock, reset state and output method. Include
the host rate if you use the resampler. List the bank, register and value
for each write, in order, and the number of native frames advanced between
writes. Describe the first differing stereo frame and what you expected.

Please say how you established the expected behavior. Distinguish hardware
measurements, public documentation, black-box observations and modeling
choices. Include a document section or measurement method where possible.
Keep experiments reproducible with synthetic inputs. Leave ROMs, game
audio, proprietary data and other emulator implementations out of patches.

## Check a change

Rust 1.88 is the minimum supported version. The library is `#![no_std]` and
the library and examples have no third-party dependencies. From the
repository root, run

```sh
cargo fmt --all --check
cargo clippy --locked --all-targets -- -D warnings
cargo test --locked --all-targets
cargo test --locked --doc
RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps
```

CI also renders a short note and verifies the source package from a
clean checkout. Choose a new output path for the note each time.

```sh
cargo run --locked --offline --release --example tone -- tone.wav
cargo package --locked --offline
```

For a timing fix, use a small regression test that fails on the previous
version. Try adjacent write times and an unaffected channel or operator.
Prefer a public API test in [tests](tests) when you can measure the effect
at the outputs. The [test helpers](tests/common/mod.rs) build synthetic
voices and measure frequency, levels and sample boundaries. Explain any
observable changes and limitations in the pull request.
