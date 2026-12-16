//! The register map: decoding a bank, register and value into chip state.
//!
//! From the manual's register tables (section 1 and Table 2-2) and the
//! YM2612 notes:
//!
//! - **Bank 0 only** (`$20`..=`$2F`):
//!   - `$22`: LFO.
//!   - `$24`-`$26`: timer reload values.
//!   - `$27`: channel 3 mode in bits 7-6, timer control in bits 5-0. The
//!     mode is 00 normal, 01 special, 10 CSM (special plus timer A key-on)
//!     and 11 special without CSM. The manual's Table 2-1C lists CSM as 01.
//!     Nemesis's hardware tests found CSM at 10 and none at 11, and the
//!     Mega Drive notes agree, so this model follows the tests.
//!   - `$28`: key on/off. The manual's key-on table: D4-D7 key slots 1-4
//!     (S1-S4). Bits 2-0 pick the channel: 0-2 are channels 1-3 and 4-6 are
//!     channels 4-6. Codes 3 and 7 name no channel and are ignored. The
//!     envelopes see the edges a few samples later, see [`crate::key`].
//!   - `$2A`: DAC data.
//!   - `$2B` bit 7: DAC enable.
//!
//!   The LSI test registers (`$21`, `$2C`) and the unused addresses are
//!   ignored, as is bank 1's `$20`..=`$2F` range.
//! - **Operators** (`$30`..=`$9F`): bits 1-0 pick the bank's channel, where 3
//!   names none. Bits 3-2 pick the operator in register order S1, S3, S2, S4.
//! - **Channels** (`$A0`..=`$B6`):
//!   - `$A4`-`$A6`: block and F-number high bits. These wait in a latch, one
//!     per channel, until the matching `$A0`-`$A2` low-byte write commits
//!     both.
//!   - `$B0`-`$B2`: feedback and algorithm.
//!   - `$B4`-`$B6`: pan, AMS and PMS.
//! - **Channel 3 special mode** (bank 0 only): `$A8`-`$AA` and `$AC`-`$AE`
//!   hold the pitches of S3, S1 and S2, in that register order. That is
//!   the manual's Table 2-2 row for channel 3 (S1 `$A9`/`$AD`, S3 `$A8`/`$AC`,
//!   S2 `$AA`/`$AE`, S4 `$A2`/`$A6`). Each pair has its own latch. The same
//!   addresses in bank 1 are ignored.
//!
//! Nemesis's notes establish that the high-byte latches are separate per
//! channel and per special-mode register. A low byte written right after its
//! high byte, on the same sample boundary, reaches fewer operators within
//! the sample than one written alone (black-box measurement on `$A0`-`$A6`,
//! see [`crate::timing`]), so each register pair keeps whether its latch was
//! written on the boundary. This model treats the special-mode pairs the
//! same; no measurement covers them.

use crate::channel::OPERATORS;
use crate::phase::Pitch;
use crate::timing::Input;
use crate::{CHANNEL_3, Opn2};

/// Operator index (S1..S4) for each register offset `+0`, `+4`, `+8`, `+C`.
const REGISTER_OPERATOR: [usize; OPERATORS] = [0, 2, 1, 3];

/// The operator whose pitch each special-mode register pair holds:
/// `$A8`/`$AC` S3, `$A9`/`$AD` S1, `$AA`/`$AE` S2.
const SPECIAL_OPERATOR: [usize; 3] = [2, 0, 1];

/// A block and F-number register pair: an `$A4`-style high byte waits in a
/// latch until the `$A0`-style low byte commits both.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct PitchRegisters {
    pub(crate) latch: u8,
    /// Whether the latch was written since the last sample.
    pub(crate) latched_on_boundary: bool,
    pub(crate) pitch: Pitch,
    /// Whether a low byte committed the pitch right after its high byte,
    /// on the boundary now ending.
    pub(crate) paired_on_boundary: bool,
}

impl PitchRegisters {
    /// A pair already holding `pitch`, committed long ago.
    #[cfg(test)]
    pub(crate) fn holding(pitch: Pitch) -> Self {
        PitchRegisters {
            pitch,
            ..PitchRegisters::default()
        }
    }

    /// The high byte: block and F-number bits 10-8, into the latch.
    pub(crate) fn write_high(&mut self, value: u8) {
        self.latch = value;
        self.latched_on_boundary = true;
    }

    /// The low byte, committing the latch with it.
    pub(crate) fn write_low(&mut self, value: u8) {
        self.pitch = Pitch::from_registers(self.latch, value);
        self.paired_on_boundary = self.latched_on_boundary;
    }

    /// Closes the sample boundary the writes landed on.
    pub(crate) fn end_boundary(&mut self) {
        self.latched_on_boundary = false;
        self.paired_on_boundary = false;
    }

    /// The committed pitch.
    pub(crate) fn pitch(&self) -> Pitch {
        self.pitch
    }

    /// The input the pitch reaches the operators as this sample: paired when
    /// a low byte committed it right behind its high byte on this boundary,
    /// and otherwise as from a lone `$A0`. A channel 3 mode switch, which
    /// changes S1-S3's pitch without a pitch write, takes the lone timing;
    /// no measurement covers it.
    pub(crate) fn input(&self) -> Input {
        if self.paired_on_boundary {
            Input::PairedPitch
        } else {
            Input::Pitch
        }
    }
}

/// Channel 3's per-operator pitches for special and CSM modes: S1, S2 and
/// S3's. S4 keeps the channel's own pitch.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct SpecialPitches(pub(crate) [PitchRegisters; 3]);

impl SpecialPitches {
    /// The four operators' pitch registers with channel 3's own for S4.
    pub(crate) fn with_channel_pitch(
        &self,
        channel: PitchRegisters,
    ) -> [PitchRegisters; OPERATORS] {
        let [s1, s2, s3] = self.0;
        [s1, s2, s3, channel]
    }

    /// The three special-mode pitches as `(fnum, block)` for S1, S2 and S3.
    pub(crate) fn pitches(&self) -> [(u16, u8); 3] {
        self.0.map(|registers| {
            let pitch = registers.pitch();
            (pitch.fnum, pitch.block)
        })
    }

    /// Closes the sample boundary the writes landed on.
    pub(crate) fn end_boundary(&mut self) {
        for registers in &mut self.0 {
            registers.end_boundary();
        }
    }
}

impl Opn2 {
    /// Applies one register write to bank 0 or 1. When the write arrives
    /// mid-sample (`current_slot() > 0`), advances the 24-slot TDM engine up
    /// to the exact landing slot before mutating registers so earlier slots
    /// evaluate with the prior register state and multiple mid-sample writes
    /// to the same register each take effect at their exact slot.
    pub(crate) fn apply_register(&mut self, bank: u8, register: u8, value: u8) {
        let landing_slot = self.current_slot();
        if landing_slot > 0 {
            self.core.advance_slots_to(landing_slot);
        }
        match register {
            0x20..=0x2F if bank == 0 => self.apply_global(register, value, landing_slot),
            0x30..=0x9F => {
                let Some(channel) = channel_index(bank, register) else {
                    return;
                };
                if landing_slot > 0 {
                    self.core.channels[channel].commit_qualified_before_overwrite(landing_slot);
                }
                let operator = REGISTER_OPERATOR[usize::from((register >> 2) & 3)];
                self.core.channels[channel].operators[operator].write(register >> 4, value);
                self.core.channels[channel].mark_unsettled_at_slot(landing_slot);
            }
            0xA0..=0xB7 => self.apply_channel(bank, register, value, landing_slot),
            _ => {}
        }
    }

    fn apply_global(&mut self, register: u8, value: u8, landing_slot: u8) {
        match register {
            0x21 => {
                self.core.test_21 = value;
                if value & 0x08 != 0 {
                    for ch in &mut self.core.channels {
                        ch.freeze_phase_zero();
                    }
                }
            }
            0x22 => self.core.lfo.write(value),
            0x24 => self.core.timers.write_a_high(value),
            0x25 => self.core.timers.write_a_low(value),
            0x26 => self.core.timers.write_b(value),
            0x27 => {
                let mode = value >> 6;
                if self.core.channel3_mode != mode {
                    if landing_slot > 0 {
                        self.core.channels[CHANNEL_3]
                            .commit_qualified_before_overwrite(landing_slot);
                    }
                    self.core.channel3_mode = mode;
                    self.core.channels[CHANNEL_3].mark_unsettled_at_slot(landing_slot);
                }
                self.core.timers.write_control(value);
            }
            0x28 => {
                let channel = match value & 7 {
                    code @ 0..=2 => usize::from(code),
                    code @ 4..=6 => usize::from(code - 1),
                    _ => return,
                };
                if landing_slot > 0 {
                    self.core.channels[channel].commit_qualified_before_overwrite(landing_slot);
                }
                let pitches = self.core.channel_pitches(channel);
                self.core.channels[channel].write_keys(value, pitches);
                if landing_slot > 0 {
                    self.core.channels[channel].mark_unsettled_at_slot(landing_slot);
                }
            }
            0x2A => self.core.dac_sample = value,
            0x2B => self.core.dac_enabled = value & 0x80 != 0,
            0x2C => self.core.test_2c = value,
            _ => {}
        }
    }

    fn apply_channel(&mut self, bank: u8, register: u8, value: u8, landing_slot: u8) {
        let special = usize::from(register & 3);
        match register & 0xFC {
            0xA8 | 0xAC if bank == 0 && special < 3 => {
                if landing_slot > 0 {
                    self.core.channels[CHANNEL_3].commit_qualified_before_overwrite(landing_slot);
                }
                let registers = &mut self.core.special.0[SPECIAL_OPERATOR[special]];
                if register & 4 == 0 {
                    registers.write_low(value);
                } else {
                    registers.write_high(value);
                }
                self.core.channels[CHANNEL_3].mark_unsettled_at_slot(landing_slot);
                return;
            }
            0xA8 | 0xAC => return,
            _ => {}
        }
        let Some(channel) = channel_index(bank, register) else {
            return;
        };
        let channel = &mut self.core.channels[channel];
        if landing_slot > 0 {
            channel.commit_qualified_before_overwrite(landing_slot);
        }
        match register & 0xFC {
            0xA0 => {
                channel.pitch.write_low(value);
                channel.mark_unsettled_at_slot(landing_slot);
            }
            0xA4 => {
                channel.pitch.write_high(value);
                channel.mark_unsettled_at_slot(landing_slot);
            }
            0xB0 => {
                channel.write_algorithm(value);
                if landing_slot > 0 {
                    channel.mark_unsettled_at_slot(landing_slot);
                }
            }
            0xB4 => {
                channel.write_output(value);
                if landing_slot > 0 {
                    channel.mark_unsettled_at_slot(landing_slot);
                }
            }
            _ => {}
        }
    }
}

/// The channel (0..6) a per-channel register addresses in a bank, or `None`
/// for the unused offset 3.
fn channel_index(bank: u8, register: u8) -> Option<usize> {
    match register & 3 {
        3 => None,
        offset => Some(usize::from(offset) + 3 * usize::from(bank)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ChipVariant;

    fn chip() -> Opn2 {
        Opn2::new(ChipVariant::Ym3438Cmos)
    }

    #[test]
    fn key_register_maps_channel_codes_and_slots() {
        let mut chip = chip();
        chip.write_register(0, 0x28, 0x10 | 0x80 | 5);
        assert_eq!(
            chip.core.channels[4].key_registers(),
            [true, false, false, true]
        );
        chip.write_register(0, 0x28, 0xF3);
        chip.write_register(0, 0x28, 0xF7);
        assert!(
            chip.core
                .channels
                .iter()
                .enumerate()
                .all(|(index, channel)| index == 4 || channel.key_registers() == [false; 4])
        );
        for (bit, operator) in [(0x10, 0), (0x20, 1), (0x40, 2), (0x80, 3)] {
            chip.write_register(0, 0x28, bit);
            let mut expected = [false; 4];
            expected[operator] = true;
            assert_eq!(
                chip.core.channels[0].key_registers(),
                expected,
                "`$28` bit {bit:#04x}"
            );
        }
    }

    #[test]
    fn operator_registers_interleave_s1_s3_s2_s4() {
        let mut chip = chip();
        for (offset, value) in [(0x0, 0x11), (0x4, 0x12), (0x8, 0x13), (0xC, 0x14)] {
            chip.write_register(1, 0x40 + offset + 2, value);
        }
        let levels: Vec<u8> = chip.core.channels[5]
            .operators
            .iter()
            .map(|operator| operator.written.scale.total_level)
            .collect();
        assert_eq!(levels, [0x11, 0x13, 0x12, 0x14]);
        chip.write_register(0, 0x43, 0x7F);
        chip.write_register(1, 0x4F, 0x7F);
        assert!(chip.core.channels.iter().all(|c| {
            c.operators
                .iter()
                .all(|o| o.written.scale.total_level != 0x7F)
        }));
    }

    #[test]
    fn pitch_high_bytes_latch_per_channel() {
        let mut chip = chip();
        chip.write_register(0, 0xA4, 0x22);
        chip.write_register(0, 0xA5, 0x13);
        assert_eq!(
            chip.core.channels[0].pitch.pitch(),
            Pitch::default(),
            "nothing commits before the low byte"
        );
        chip.write_register(0, 0xA0, 0x44);
        chip.write_register(0, 0xA1, 0x55);
        assert_eq!(
            chip.core.channels[0].pitch.pitch(),
            Pitch::from_registers(0x22, 0x44)
        );
        assert_eq!(
            chip.core.channels[1].pitch.pitch(),
            Pitch::from_registers(0x13, 0x55)
        );
        chip.write_register(1, 0xA4, 0x3F);
        chip.write_register(1, 0xA0, 0xFF);
        assert_eq!(
            chip.core.channels[3].pitch.pitch(),
            Pitch {
                fnum: 0x7FF,
                block: 7
            }
        );
    }

    #[test]
    fn special_registers_map_s3_s1_s2_with_their_own_latches() {
        let mut chip = chip();
        chip.write_register(0, 0xAC, 0x01);
        chip.write_register(0, 0xAD, 0x02);
        chip.write_register(0, 0xAE, 0x03);
        chip.write_register(0, 0xA6, 0x04);
        for register in [0xA8, 0xA9, 0xAA, 0xA2] {
            chip.write_register(0, register, register);
        }
        let pitches = chip
            .core
            .special
            .with_channel_pitch(chip.core.channels[2].pitch)
            .map(|registers| registers.pitch());
        assert_eq!(
            pitches,
            [
                Pitch::from_registers(0x02, 0xA9),
                Pitch::from_registers(0x03, 0xAA),
                Pitch::from_registers(0x01, 0xA8),
                Pitch::from_registers(0x04, 0xA2),
            ]
        );
        let before = chip.core.special.0;
        chip.write_register(1, 0xAD, 0x3F);
        chip.write_register(1, 0xA9, 0xFF);
        assert_eq!(
            chip.core.special.0, before,
            "bank 1 has no special registers"
        );
    }

    #[test]
    fn a_low_byte_right_after_its_high_byte_is_paired() {
        let mut registers = PitchRegisters::default();
        registers.write_high(0x22);
        registers.write_low(0x44);
        assert_eq!(registers.input(), Input::PairedPitch);
        registers.end_boundary();
        assert_eq!(registers.input(), Input::Pitch, "only on its boundary");
        registers.write_low(0x45);
        assert_eq!(registers.input(), Input::Pitch, "a boundary later");
        assert_eq!(registers.pitch(), Pitch::from_registers(0x22, 0x45));
    }

    #[test]
    fn globals_exist_only_in_bank_0() {
        let mut chip = chip();
        chip.write_register(1, 0x2B, 0x80);
        chip.write_register(1, 0x28, 0xF0);
        assert!(!chip.core.dac_enabled);
        assert_eq!(chip.core.channels[0].key_registers(), [false; 4]);
        chip.write_register(0, 0x2B, 0x80);
        chip.write_register(0, 0x2A, 0x12);
        assert!(chip.core.dac_enabled);
        assert_eq!(chip.core.dac_sample, 0x12);
    }
}
