//! Shared helpers for the black-box tests: register programming through the
//! public API only, plus the signal measurements the tests make on the
//! output.

#![expect(
    dead_code,
    reason = "each integration test binary uses a subset of this helper module"
)]

pub mod envelope;

use opn2::{ChipVariant, NTSC_MASTER_CLOCK_HZ, Opn2};

/// The native sample rate at the NTSC clock.
pub fn native_rate() -> f64 {
    f64::from(NTSC_MASTER_CLOCK_HZ) / 144.0
}

/// Register offsets of S1..S4: the chip interleaves them S1, S3, S2, S4.
pub const OPERATOR_OFFSET: [u8; 4] = [0x0, 0x8, 0x4, 0xC];

/// One operator's register bytes, `$30`..=`$90`.
#[derive(Clone, Copy, Debug)]
pub struct Operator {
    pub detune_multiple: u8,
    pub total_level: u8,
    pub key_scale_attack: u8,
    pub am_decay: u8,
    pub sustain_rate: u8,
    pub sustain_release: u8,
    pub ssg: u8,
}

impl Operator {
    /// A steady full-level sine: MUL 1, instant attack, no decay.
    pub const SINE: Operator = Operator {
        detune_multiple: 0x01,
        total_level: 0,
        key_scale_attack: 0x1F,
        am_decay: 0,
        sustain_rate: 0,
        sustain_release: 0x0F,
        ssg: 0,
    };

    /// The same operator silenced by TL 127.
    pub const SILENT: Operator = Operator {
        total_level: 0x7F,
        ..Operator::SINE
    };

    pub fn with_total_level(self, total_level: u8) -> Self {
        Operator {
            total_level,
            ..self
        }
    }

    pub fn with_multiple(self, multiple: u8) -> Self {
        Operator {
            detune_multiple: (self.detune_multiple & 0x70) | multiple,
            ..self
        }
    }
}

/// The YM3438: its linear DAC keeps measurements free of the ladder step.
pub fn chip() -> Opn2 {
    Opn2::new(ChipVariant::Ym3438Cmos)
}

/// The bank and in-bank offset of channel 0..6.
pub fn channel_address(channel: usize) -> (u8, u8) {
    let channel = u8::try_from(channel).expect("channel index");
    (channel / 3, channel % 3)
}

/// Writes a per-operator register (`base` is `$30`, `$40`, ...).
pub fn write_operator_register(
    chip: &mut Opn2,
    channel: usize,
    operator: usize,
    base: u8,
    value: u8,
) {
    let (bank, offset) = channel_address(channel);
    chip.write_register(bank, base + OPERATOR_OFFSET[operator] + offset, value);
}

/// Programs all of one operator's registers.
pub fn set_operator(chip: &mut Opn2, channel: usize, operator: usize, patch: Operator) {
    let registers = [
        (0x30, patch.detune_multiple),
        (0x40, patch.total_level),
        (0x50, patch.key_scale_attack),
        (0x60, patch.am_decay),
        (0x70, patch.sustain_rate),
        (0x80, patch.sustain_release),
        (0x90, patch.ssg),
    ];
    for (base, value) in registers {
        write_operator_register(chip, channel, operator, base, value);
    }
}

/// Writes a per-channel register (`base` is `$A0`, `$A4`, `$B0` or `$B4`).
pub fn write_channel_register(chip: &mut Opn2, channel: usize, base: u8, value: u8) {
    let (bank, offset) = channel_address(channel);
    chip.write_register(bank, base + offset, value);
}

/// Sets a channel's algorithm and feedback.
pub fn set_algorithm(chip: &mut Opn2, channel: usize, algorithm: u8, feedback: u8) {
    write_channel_register(chip, channel, 0xB0, (feedback << 3) | algorithm);
}

/// Sets a channel's block and F-number: high byte first, as the latch
/// requires.
pub fn set_pitch(chip: &mut Opn2, channel: usize, block: u8, fnum: u16) {
    let [high, low] = fnum.to_be_bytes();
    write_channel_register(chip, channel, 0xA4, (block << 3) | high);
    write_channel_register(chip, channel, 0xA0, low);
}

/// Writes `$28` for a channel: `operators` is a bit set, bit 0 for S1.
pub fn key(chip: &mut Opn2, channel: usize, operators: u8) {
    let channel = u8::try_from(channel).expect("channel index");
    let code = if channel < 3 { channel } else { channel + 1 };
    chip.write_register(0, 0x28, (operators << 4) | code);
}

/// A one-voice chip: channel 0 playing `operators` with an algorithm.
pub fn voice(algorithm: u8, feedback: u8, operators: [Operator; 4], block: u8, fnum: u16) -> Opn2 {
    voice_on(
        ChipVariant::Ym3438Cmos,
        algorithm,
        feedback,
        operators,
        block,
        fnum,
    )
}

/// [`voice`] on a chosen variant.
pub fn voice_on(
    variant: ChipVariant,
    algorithm: u8,
    feedback: u8,
    operators: [Operator; 4],
    block: u8,
    fnum: u16,
) -> Opn2 {
    let mut chip = Opn2::new(variant);
    program_voice(&mut chip, algorithm, feedback, operators, block, fnum);
    chip
}

/// Programs and keys on channel 0 of an existing chip.
pub fn program_voice(
    chip: &mut Opn2,
    algorithm: u8,
    feedback: u8,
    operators: [Operator; 4],
    block: u8,
    fnum: u16,
) {
    set_algorithm(chip, 0, algorithm, feedback);
    for (index, patch) in operators.into_iter().enumerate() {
        set_operator(chip, 0, index, patch);
    }
    set_pitch(chip, 0, block, fnum);
    key(chip, 0, 0xF);
}

/// The operators of [`sine`].
pub fn sine_operators(multiple: u8) -> [Operator; 4] {
    let s4 = Operator::SINE.with_multiple(multiple);
    [Operator::SILENT, Operator::SILENT, Operator::SILENT, s4]
}

/// A single sine on S4 (algorithm 7, the others silent).
pub fn sine(block: u8, fnum: u16, multiple: u8) -> Opn2 {
    voice(7, 0, sine_operators(multiple), block, fnum)
}

/// Renders native samples.
pub fn render(chip: &mut Opn2, samples: usize) -> Vec<[i32; 2]> {
    (0..samples).map(|_| chip.clock_native_sample()).collect()
}

/// The samples an AR write takes to reach every operator: channel 3-6's
/// S3 takes it up two samples after its write, a sample after a key-on
/// written on the same boundary reaches that slot, so a key-on written
/// there before the AR finds the old one.
pub const SETTLE: usize = 2;

/// Lets the registers written so far reach every operator before the next
/// write, as a writer waiting out the busy flag between writes does.
pub fn settle(chip: &mut Opn2) {
    render(chip, SETTLE);
}

/// The first native sample, counted from 0, at which `write` changes the
/// output: two copies of `chip` run side by side, and only one takes the
/// write. `write` gets the copy and the sample number, and runs before every
/// sample, so it can spread writes over several samples. `None` when nothing
/// differs within `limit` samples.
pub fn first_change(
    chip: &Opn2,
    limit: usize,
    mut write: impl FnMut(&mut Opn2, usize),
) -> Option<usize> {
    let mut reference = chip.clone();
    let mut written = chip.clone();
    (0..limit).find(|&sample| {
        write(&mut written, sample);
        reference.clock_native_sample() != written.clock_native_sample()
    })
}

/// Samples a write can take at most to reach the output.
pub const LATENCY_LIMIT: usize = 300;

/// The chip at three consecutive samples, from a chip at the first: the
/// three places a write can land in the envelope's 3-sample update cycle.
pub fn at_writes(chip: Opn2) -> [Opn2; 3] {
    let mut later = chip.clone();
    let second = {
        later.clock_native_sample();
        later.clone()
    };
    later.clock_native_sample();
    [chip, second, later]
}

/// The latency of a write at each of [`at_writes`]' samples. `write` gets
/// the chip and the sample counted from the first write, as
/// [`first_change`] gives it.
pub fn latencies(chip: Opn2, write: impl Fn(&mut Opn2, usize)) -> [Option<usize>; 3] {
    at_writes(chip).map(|chip| first_change(&chip, LATENCY_LIMIT, &write))
}

/// The same write landing just before each of [`at_writes`]' samples.
pub fn latencies_of(chip: Opn2, write: impl Fn(&mut Opn2)) -> [Option<usize>; 3] {
    latencies(chip, |chip, sample| {
        if sample == 0 {
            write(chip);
        }
    })
}

/// `expected` at each write sample.
pub fn every_write(expected: usize) -> [Option<usize>; 3] {
    [Some(expected); 3]
}

/// The first output sample at which two chips differ.
pub fn first_difference(a: &Opn2, b: &Opn2) -> Option<usize> {
    let (mut a, mut b) = (a.clone(), b.clone());
    (0..LATENCY_LIMIT).find(|_| a.clock_native_sample() != b.clock_native_sample())
}

/// Renders native samples and keeps the left side as floats.
pub fn render_left(chip: &mut Opn2, samples: usize) -> Vec<f64> {
    render(chip, samples)
        .into_iter()
        .map(|[left, _]| f64::from(left))
        .collect()
}

/// The signal with its mean removed.
pub fn without_dc(signal: &[f64]) -> Vec<f64> {
    let mean = signal.iter().sum::<f64>() / signal.len() as f64;
    signal.iter().map(|value| value - mean).collect()
}

/// Root-mean-square level after removing the mean.
pub fn rms(signal: &[f64]) -> f64 {
    let centered = without_dc(signal);
    (centered.iter().map(|value| value * value).sum::<f64>() / centered.len() as f64).sqrt()
}

/// The amplitude of DFT bin `bin` over the whole signal (a sine of
/// amplitude A that completes exactly `bin` cycles reads A).
pub fn bin_amplitude(signal: &[f64], bin: f64) -> f64 {
    let n = signal.len() as f64;
    let (mut re, mut im) = (0.0, 0.0);
    for (index, value) in signal.iter().enumerate() {
        let angle = std::f64::consts::TAU * bin * index as f64 / n;
        re += value * angle.cos();
        im -= value * angle.sin();
    }
    2.0 * re.hypot(im) / n
}

/// The times, in samples, at which the signal crosses zero going up,
/// interpolated between samples.
pub fn rising_crossings(signal: &[f64]) -> Vec<f64> {
    let centered = without_dc(signal);
    centered
        .windows(2)
        .enumerate()
        .filter(|(_, pair)| pair[0] < 0.0 && pair[1] >= 0.0)
        .map(|(index, pair)| index as f64 + pair[0] / (pair[0] - pair[1]))
        .collect()
}

/// The mean frequency over the signal from its first to last rising zero
/// crossing.
pub fn crossing_frequency(signal: &[f64], rate: f64) -> f64 {
    let crossings = rising_crossings(signal);
    let (first, last) = (crossings[0], crossings[crossings.len() - 1]);
    rate * (crossings.len() - 1) as f64 / (last - first)
}

/// The largest absolute value in each consecutive window.
pub fn window_peaks(signal: &[f64], window: usize) -> Vec<f64> {
    signal
        .chunks(window)
        .map(|chunk| {
            chunk
                .iter()
                .fold(0.0, |peak: f64, value| peak.max(value.abs()))
        })
        .collect()
}

/// Amplitude ratio in decibels.
pub fn decibels(ratio: f64) -> f64 {
    20.0 * ratio.log10()
}

/// The manual's frequency formula for a sine operator.
pub fn expected_frequency(block: u8, fnum: u16, multiple: u8) -> f64 {
    let multiple = if multiple == 0 {
        0.5
    } else {
        f64::from(multiple)
    };
    native_rate() * f64::from(fnum) * multiple / f64::from(1u32 << (21 - u32::from(block)))
}
