//! The phase generator: one 20-bit phase counter per operator.
//!
//! Each native sample, every operator's counter advances by an increment
//! built in the order Nemesis's notes establish on hardware:
//!
//! 1. the 11-bit F-number shifted up one bit, plus the LFO's vibrato offset
//!    in half steps, wrapped to 12 bits;
//! 2. shifted by the block: block 0 drops the F-number's LSB, block `b`
//!    shifts it up by `b - 1` (a 17-bit result), so a half step of vibrato
//!    counts from block 2;
//! 3. plus or minus the detune step from the key code, wrapped to 17 bits, so
//!    a negative detune on a near-zero frequency overflows to a very high
//!    one (the "detune overflow" heard in several games);
//! 4. times MUL (MUL 0 halves), kept to 20 bits;
//! 5. added to the 20-bit counter.
//!
//! The operator unit reads the counter's top 10 bits as its phase. One
//! counter wrap is one waveform period, so an operator sounds at
//! `sample_rate * increment / 2^20`, which is the manual's F-number formula.

use crate::tables::DETUNE;

const PHASE_MASK: u32 = 0xF_FFFF;
const FREQUENCY_MASK: u32 = 0x1_FFFF;
/// The F-number with its one fraction bit for vibrato: 12 bits.
const FNUM_HALVES_MASK: i32 = 0xFFF;

/// A frequency as written to the chip: an 11-bit F-number and a 3-bit block.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Pitch {
    pub(crate) fnum: u16,
    pub(crate) block: u8,
}

impl Pitch {
    /// Decodes the block/F-number high byte (`$A4` style) and the low byte.
    pub(crate) fn from_registers(high: u8, low: u8) -> Self {
        Pitch {
            fnum: (u16::from(high & 7) << 8) | u16::from(low),
            block: (high >> 3) & 7,
        }
    }

    /// The 5-bit key code: the block, then the manual's N4/N3 note bits
    /// (page 25). N4 is F11; N3 is `F11 & (F10 | F9 | F8)` or
    /// `!F11 & F10 & F9 & F8`, with F11 the F-number's top bit.
    pub(crate) fn key_code(self) -> u8 {
        let bit = |n: u8| (self.fnum >> n) & 1 == 1;
        let (f11, f10, f9, f8) = (bit(10), bit(9), bit(8), bit(7));
        let n4 = f11;
        let n3 = (f11 && (f10 || f9 || f8)) || (!f11 && f10 && f9 && f8);
        (self.block << 2) | (u8::from(n4) << 1) | u8::from(n3)
    }
}

/// One operator's phase-increment inputs: its pitch, the LFO's F-number
/// offset in half steps, and its `$30` register (detune bits 6-4, MUL bits
/// 3-0).
pub(crate) fn increment(pitch: Pitch, vibrato: i32, detune: u8, multiple: u8) -> u32 {
    let halves = (((i32::from(pitch.fnum) << 1) + vibrato) & FNUM_HALVES_MASK).unsigned_abs();
    let shifted = (halves << pitch.block) >> 2;
    let step = u32::from(DETUNE[usize::from(detune & 3)][usize::from(pitch.key_code())]);
    let detuned = if detune & 4 == 0 {
        shifted.wrapping_add(step)
    } else {
        shifted.wrapping_sub(step)
    } & FREQUENCY_MASK;
    let scaled = match multiple & 15 {
        0 => detuned >> 1,
        factor => detuned * u32::from(factor),
    };
    scaled & PHASE_MASK
}

/// Advances a 20-bit phase counter by one native sample.
pub(crate) fn advance(phase: u32, increment: u32) -> u32 {
    phase.wrapping_add(increment) & PHASE_MASK
}

/// The 10-bit phase the operator unit reads from a counter.
pub(crate) fn phase_output(phase: u32) -> u32 {
    phase >> 10
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pitch(fnum: u16, block: u8) -> Pitch {
        Pitch { fnum, block }
    }

    #[test]
    fn key_code_matches_the_manuals_note_table() {
        // The manual's Table 2-4: F-numbers for C#4..C5 at 8 MHz and their
        // note divisions (N4 N3).
        let table = [
            (654, 0),
            (693, 0),
            (734, 0),
            (778, 0),
            (824, 0),
            (873, 0),
            (925, 1),
            (980, 1),
            (1038, 2),
            (1100, 2),
            (1165, 3),
            (1235, 3),
        ];
        for (fnum, division) in table {
            assert_eq!(
                pitch(fnum, 4).key_code(),
                (4 << 2) | division,
                "F-number {fnum}"
            );
        }
    }

    #[test]
    fn block_zero_drops_the_fnum_lsb() {
        // Nemesis's notes: at block 0 an F-number of 1 sounds as 0, 3 as 2.
        assert_eq!(
            increment(pitch(1, 0), 0, 0, 1),
            increment(pitch(0, 0), 0, 0, 1)
        );
        assert_eq!(
            increment(pitch(3, 0), 0, 0, 1),
            increment(pitch(2, 0), 0, 0, 1)
        );
        assert_eq!(increment(pitch(0x7FF, 7), 0, 0, 1), 0x1FFC0);
        assert_eq!(increment(pitch(0x7FF, 0), 0, 0, 1), 0x3FF);
    }

    #[test]
    fn detune_applies_before_the_multiplier() {
        // Nemesis's worked example: F-number 0x100, block 5, key code 0x14.
        assert_eq!(pitch(0x100, 5).key_code(), 0x14);
        assert_eq!(increment(pitch(0x100, 5), 0, 3, 1), 0x100B);
        assert_eq!(increment(pitch(0x100, 5), 0, 7, 1), 0xFF5);
        assert_eq!(increment(pitch(0x100, 5), 0, 3, 2), 0x100B * 2);
    }

    #[test]
    fn negative_detune_overflows_at_seventeen_bits() {
        // Key code 0, detune -3 subtracts 2 from a zero frequency.
        assert_eq!(increment(pitch(0, 0), 0, 7, 1), 0x1FFFE);
        assert_eq!(increment(pitch(0, 0), 0, 7, 0), 0xFFFF);
        assert_eq!(
            increment(pitch(0, 0), 0, 7, 15),
            (0x1FFFE * 15) & PHASE_MASK
        );
    }

    #[test]
    fn multiple_zero_halves_and_others_multiply() {
        // Nemesis's example: F-number 0x1FF, block 4 gives 0xFF8.
        assert_eq!(increment(pitch(0x1FF, 4), 0, 0, 8), 0x7FC0);
        assert_eq!(increment(pitch(0x1FF, 4), 0, 0, 0), 0x7FC);
    }

    #[test]
    fn vibrato_wraps_the_fnum_at_twelve_bits() {
        assert_eq!(increment(pitch(0x7FF, 1), 2, 0, 1), 0);
        assert_eq!(increment(pitch(0x400, 1), -2, 0, 1), 0x3FF);
        assert_eq!(increment(pitch(0x7FF, 2), 1, 0, 1), 0xFFF);
    }

    #[test]
    fn a_half_step_of_vibrato_counts_from_block_2() {
        assert_eq!(increment(pitch(0x400, 1), 1, 0, 1), 0x400);
        assert_eq!(increment(pitch(0x400, 2), 1, 0, 1), 0x801);
        assert_eq!(increment(pitch(0x400, 7), -1, 0, 1), 0x1_0000 - 0x20);
    }

    #[test]
    fn phase_counter_wraps_at_twenty_bits() {
        assert_eq!(advance(0xF_FFFF, 1), 0);
        assert_eq!(phase_output(0xF_FC00), 0x3FF);
    }
}
