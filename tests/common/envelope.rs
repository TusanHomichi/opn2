//! Expected native timing and single-operator setup for envelope tests.

use super::{Operator, set_algorithm, set_operator, set_pitch};
use opn2::{ChipVariant, Opn2};

/// Operator slot `0..24` in compute order: S1, S3, S2, S4 across channels 1–6.
pub fn slot(channel: usize, operator: usize) -> usize {
    [0, 12, 6, 18][operator] + channel
}

/// Buffered slot-14 uptake delay for envelope rates and SL, in native samples.
pub fn rate_pickup(slot: usize) -> usize {
    if slot >= 14 { 1 } else { 2 }
}

/// `$28` key path delay from write to envelope, in native samples.
pub fn key_delay(channel: usize, operator: usize) -> usize {
    let channel_delay = if channel < 2 { 2 } else { 1 };
    channel_delay + usize::from(operator == 0)
}

/// One carrier in algorithm 7 on `variant`, not yet keyed on.
pub fn lone(
    variant: ChipVariant,
    channel: usize,
    operator: usize,
    patch: Operator,
    block: u8,
    fnum: u16,
) -> Opn2 {
    let mut chip = Opn2::new(variant);
    set_algorithm(&mut chip, channel, 7, 0);
    for index in 0..4 {
        let patch = if index == operator {
            patch
        } else {
            Operator::SILENT
        };
        set_operator(&mut chip, channel, index, patch);
    }
    set_pitch(&mut chip, channel, block, fnum);
    chip
}

/// First envelope update sample (`s % 3 == 2`) at or after `from`.
pub fn next_eg_update(from: usize) -> usize {
    from + (2 + 3 - from % 3) % 3
}

/// Samples from envelope calculation to output on each channel.
pub fn output_latency(channel: usize) -> usize {
    [1, 2, 1, 2, 1, 2][channel]
}
