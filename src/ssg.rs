//! SSG-EG: the envelope modes that loop, alternate or hold the decay.
//!
//! The manual draws the eight shapes `$08..=$0F` and requires AR = 31 with
//! them. Nemesis's hardware notes give most of the mechanism:
//!
//! - While SSG-EG is on, decay, sustain and release add 4 times the usual
//!   step. Attack is unchanged. A cycle runs from attenuation 0 to 0x200.
//! - The output is inverted as `(0x200 - att) & 0x3FF`, a two's complement
//!   reflection about 0x200. This happens outside release, whenever ATT
//!   differs from a toggle flag. The flag clears at key-on. The inversion
//!   applies to the output copy, before TL and AM.
//! - Every native sample, before any envelope update, an attenuation at or
//!   past 0x200 acts:
//!   - in release, it jumps to 0x3FF;
//!   - otherwise, with ALT, the toggle flag flips; with HOLD as well, it
//!     flips only once;
//!   - without HOLD, the envelope re-enters attack, which AR 31 completes at
//!     once; without ALT as well, the phase counter restarts. Like a key-on,
//!     this loop restart is that sample's single non-chained phase transition:
//!     it does not chain into attack-to-decay or a rate update on the same
//!     sample (see [`crate::envelope`]).
//!
//! The notes consulted give the rest only as emulator code, which this
//! crate does not use, so the following are this model's reading:
//!
//! - With HOLD, the level freezes, and a non-inverted output is forced to
//!   0x3FF. That gives the manual's drawn hold shapes, which end silent when
//!   the held output is not inverted and at full level when it is.
//! - Hold and the loop restart act only outside attack (see below).
//! - Nothing else happens at or past 0x200: the phase counter runs on, and
//!   a loop starts its attack from the level it reached, unclamped.
//! - At key-off, an inverted output is converted to the plain attenuation
//!   it shows, so release starts from the level being heard.
//!
//! **AR below 31.** The manual leaves SSG-EG undefined there. Nemesis's
//! notes say the toggle flag flips on every sample while the attenuation is
//! at or past 0x200 in attack, decay or sustain. A key-on from above 0x200
//! toggles through the attack's lead-in, overriding the starting ATT state,
//! and the "noise spike" between repetitions of `$0A` and `$0E` is that
//! toggling while a slow attack holds the level above 0x200. The sample the
//! level drops under 0x200 fixes the inversion for that repetition, so the
//! outcome varies from run to run. The notes give the exact hold and loop
//! conditions only as emulator code. This model's rule: with ALT, the flag
//! toggles in any phase, while hold and the loop restart wait until the
//! attack has brought the level under 0x200. That reproduces black-box
//! measurements at AR 20: `$09` and `$0F` both attack smoothly to the peak
//! and then decay to silence. Were hold to act during attack as well, both
//! would stay silent, because a key-on from silence starts at 0x3FF. With
//! AR 31 the attack ends the sample it starts, and none of this applies.
//!
//! **Turnaround (open).** At AR 31 the alternating shapes `$0A` and `$0E`
//! toggle and restart the attack in the same sample, so their output turns
//! around without a step. Black-box measurement of a chip shows a transient
//! of about 16 samples at each bottom turnaround of `$0A` and `$0E`, and
//! none in the hold shapes `$0B` and `$0D`. The notes consulted do not
//! account for it: their noise spike needs a slow attack, and they compare
//! no AR 31 traces of these shapes. This model leaves the transient out.

use crate::envelope::{Envelope, EnvelopeRegisters, Phase};
use crate::tables::MAX_ATTENUATION;

const CYCLE_END: u16 = 0x200;
const ENABLE: u8 = 8;
const ATTACK: u8 = 4;
const ALTERNATE: u8 = 2;
const HOLD: u8 = 1;

fn enabled(registers: &EnvelopeRegisters) -> bool {
    registers.ssg & ENABLE != 0
}

/// The SSG-EG output reflection.
pub(crate) fn invert(attenuation: u16) -> u16 {
    CYCLE_END.wrapping_sub(attenuation) & MAX_ATTENUATION
}

/// Whether SSG-EG inverts this envelope's output now.
pub(crate) fn output_inverted(envelope: &Envelope, registers: &EnvelopeRegisters) -> bool {
    enabled(registers)
        && envelope.phase != Phase::Release
        && ((registers.ssg & ATTACK != 0) != envelope.ssg_toggled)
}

/// The effect of one per-sample SSG-EG step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Step {
    /// Apply the ordinary envelope logic for this sample.
    Advance,
    /// Re-enter attack and keep the phase counter running (ALT).
    RestartEnvelope,
    /// Re-enter attack and reset the phase counter.
    RestartEnvelopeAndPhase,
}

/// The per-sample SSG-EG step.
pub(crate) fn step(envelope: &mut Envelope, registers: &EnvelopeRegisters, key_code: u8) -> Step {
    if !enabled(registers) || envelope.attenuation < CYCLE_END {
        return Step::Advance;
    }
    if envelope.phase == Phase::Release {
        envelope.attenuation = MAX_ATTENUATION;
        return Step::Advance;
    }
    let (alternate, hold) = (registers.ssg & ALTERNATE != 0, registers.ssg & HOLD != 0);
    if alternate && !(hold && envelope.ssg_toggled) {
        envelope.ssg_toggled = !envelope.ssg_toggled;
    }
    if envelope.phase == Phase::Attack {
        return Step::Advance;
    }
    if hold {
        if !output_inverted(envelope, registers) {
            envelope.attenuation = MAX_ATTENUATION;
        }
        return Step::Advance;
    }
    envelope.enter_attack(registers, key_code);
    if alternate {
        Step::RestartEnvelope
    } else {
        Step::RestartEnvelopeAndPhase
    }
}

/// The step decay, sustain or release adds on an update, or `None` when an
/// SSG-EG decay has reached the end of its cycle and waits for [`step`].
pub(crate) fn decay_step(
    envelope: &Envelope,
    registers: &EnvelopeRegisters,
    step: u8,
) -> Option<u16> {
    if !enabled(registers) {
        return Some(u16::from(step));
    }
    (envelope.attenuation < CYCLE_END).then_some(u16::from(step) * 4)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tables::EG_COUNTER_MASK;

    fn registers(ssg: u8) -> EnvelopeRegisters {
        with_attack(ssg, 31)
    }

    fn with_attack(ssg: u8, attack_rate: u8) -> EnvelopeRegisters {
        EnvelopeRegisters {
            attack_rate,
            decay_rate: 24,
            sustain_level: 15,
            release_rate: 15,
            ssg,
            ..EnvelopeRegisters::default()
        }
    }

    /// Plays `samples` native samples of a keyed-on operator, envelope
    /// updates on every third, and returns each sample's output.
    fn run(ssg: u8, samples: usize) -> (Vec<u16>, usize) {
        run_with(registers(ssg), samples)
    }

    /// [`run`] with any registers.
    fn run_with(registers: EnvelopeRegisters, samples: usize) -> (Vec<u16>, usize) {
        let mut envelope = Envelope::default();
        envelope.key_on(&registers, 0);
        let mut counter = 0;
        let mut restarts = 0;
        let mut outputs = Vec::with_capacity(samples);
        for sample in 0..samples {
            let ssg = step(&mut envelope, &registers, 0);
            if ssg == Step::RestartEnvelopeAndPhase {
                restarts += 1;
            }
            let eg_counter = if sample % 3 == 0 {
                let c = counter;
                counter = (counter + 1) & EG_COUNTER_MASK;
                Some(c)
            } else {
                None
            };
            if ssg == Step::Advance {
                envelope.clock(&registers, 0, eg_counter);
            }
            outputs.push(envelope.output(&registers));
        }
        (outputs, restarts)
    }

    /// The number of times the output jumps by more than 0x100 in a sample.
    fn jumps(outputs: &[u16]) -> usize {
        outputs
            .windows(2)
            .filter(|pair| pair[0].abs_diff(pair[1]) > 0x100)
            .count()
    }

    /// The number of times the output turns from rising to falling or back,
    /// ignoring the flat samples between envelope updates.
    fn turns(outputs: &[u16]) -> usize {
        let directions: Vec<bool> = outputs
            .windows(2)
            .filter(|pair| pair[0] != pair[1])
            .map(|pair| pair[1] > pair[0])
            .collect();
        directions
            .windows(2)
            .filter(|pair| pair[0] != pair[1])
            .count()
    }

    #[test]
    fn inversion_reflects_about_0x200() {
        // Nemesis's notes give these three pairs.
        assert_eq!(invert(0x001), 0x1FF);
        assert_eq!(invert(0x110), 0x0F0);
        assert_eq!(invert(0x250), 0x3B0);
        assert_eq!(invert(0x200), 0x000);
    }

    #[test]
    fn decay_runs_four_times_faster() {
        let plain = registers(0);
        let ssg = registers(ENABLE);
        let envelope = Envelope::default();
        let low = Envelope {
            attenuation: 0x100,
            ..envelope
        };
        assert_eq!(decay_step(&low, &plain, 2), Some(2));
        assert_eq!(decay_step(&low, &ssg, 2), Some(8));
        let end = Envelope {
            attenuation: 0x200,
            ..envelope
        };
        assert_eq!(decay_step(&end, &ssg, 2), None);
    }

    #[test]
    fn mode_08_repeats_the_decay_and_restarts_the_phase() {
        let (outputs, restarts) = run(0x08, 6000);
        assert!(restarts >= 5, "{restarts} restarts");
        assert_eq!(jumps(&outputs), restarts);
        assert!(outputs.iter().all(|&level| level <= 0x200));
    }

    #[test]
    fn mode_09_decays_once_then_holds_silent() {
        let (outputs, restarts) = run(0x09, 6000);
        assert_eq!(restarts, 0);
        let first_end = outputs
            .iter()
            .position(|&level| level >= 0x200)
            .expect("cycle ends");
        assert!(
            outputs[first_end + 1..]
                .iter()
                .all(|&level| level == MAX_ATTENUATION)
        );
    }

    #[test]
    fn mode_0a_alternates_without_jumps() {
        let (outputs, restarts) = run(0x0A, 6000);
        assert_eq!(restarts, 0, "alternating shapes keep the phase running");
        assert_eq!(jumps(&outputs), 0);
        assert!(
            turns(&outputs) >= 10,
            "{} direction changes",
            turns(&outputs)
        );
        let (repeating, _) = run(0x08, 6000);
        assert!(
            repeating
                .windows(2)
                .filter(|pair| pair[1] < pair[0])
                .all(|pair| pair[0] - pair[1] > 0x100),
            "a sawtooth turns back only by jumping"
        );
    }

    #[test]
    fn mode_0b_decays_once_then_holds_full_level() {
        let (outputs, _) = run(0x0B, 6000);
        let end = outputs
            .iter()
            .position(|&level| level == 0x200)
            .expect("cycle ends");
        assert!(end > 100);
        assert!(outputs[end + 1..].iter().all(|&level| level == 0));
    }

    #[test]
    fn attack_bit_inverts_from_the_start() {
        let registers = registers(0x0C);
        let mut envelope = Envelope::default();
        envelope.key_on(&registers, 0);
        assert_eq!(envelope.output(&registers), 0x200, "/ shapes start quiet");
        let (rising, _) = run(0x0C, 300);
        assert!(rising.windows(2).take(200).all(|pair| pair[1] <= pair[0]));
        let (held, _) = run(0x0D, 6000);
        assert_eq!(*held.last().expect("ran"), 0, "/‾ holds at full level");
        let (silent, _) = run(0x0F, 6000);
        assert_eq!(
            *silent.last().expect("ran"),
            MAX_ATTENUATION,
            "/_ ends silent"
        );
        let (alternating, restarts) = run(0x0E, 6000);
        assert_eq!((restarts, jumps(&alternating)), (0, 0));
    }

    #[test]
    fn key_off_releases_from_the_level_heard() {
        let registers = registers(0x0D);
        let mut envelope = Envelope::default();
        envelope.key_on(&registers, 0);
        envelope.attenuation = 0x80;
        let heard = envelope.output(&registers);
        assert_eq!(heard, 0x180);
        envelope.key_off(&registers);
        assert_eq!(envelope.output(&registers), heard);
        assert_eq!(envelope.phase, Phase::Release);
    }

    #[test]
    fn release_past_the_cycle_end_goes_silent() {
        let registers = registers(0x08);
        let mut envelope = Envelope {
            phase: Phase::Release,
            attenuation: 0x200,
            ssg_toggled: false,
        };
        assert_eq!(step(&mut envelope, &registers, 0), Step::Advance);
        assert_eq!(envelope.attenuation, MAX_ATTENUATION);
    }

    #[test]
    fn a_slow_attack_runs_before_hold_shapes_act() {
        // From silence a key-on starts at 0x3FF, past the cycle end. Hold
        // must wait for the attack, or the shape freezes silent at once.
        for ssg in [0x09, 0x0F] {
            let (outputs, restarts) = run_with(with_attack(ssg, 20), 12_000);
            assert_eq!(restarts, 0);
            let peak = outputs
                .iter()
                .position(|&level| level == 0)
                .unwrap_or_else(|| panic!("${ssg:02X} reaches full level"));
            assert!(peak > 300, "${ssg:02X} attacks slowly: {peak}");
            assert!(
                outputs[..=peak].windows(2).all(|pair| pair[1] <= pair[0]),
                "${ssg:02X} only rises during the attack"
            );
            let silent = peak
                + outputs[peak..]
                    .iter()
                    .position(|&level| level == MAX_ATTENUATION)
                    .unwrap_or_else(|| panic!("${ssg:02X} falls silent"));
            assert!(
                outputs[peak..silent]
                    .windows(2)
                    .all(|pair| pair[1] >= pair[0]),
                "${ssg:02X} only falls after the peak"
            );
            assert!(
                outputs[silent..]
                    .iter()
                    .all(|&level| level == MAX_ATTENUATION)
            );
        }
    }

    #[test]
    fn hold_waits_for_the_attack_but_the_toggle_does_not() {
        let registers = with_attack(0x0F, 20);
        let mut envelope = Envelope::default();
        envelope.key_on(&registers, 0);
        assert!(
            output_inverted(&envelope, &registers),
            "ATT starts inverted"
        );
        assert_eq!(step(&mut envelope, &registers, 0), Step::Advance);
        assert_eq!(envelope.phase, Phase::Attack);
        assert_eq!(envelope.attenuation, MAX_ATTENUATION, "not frozen yet");
        assert!(envelope.ssg_toggled, "the attack starts past the cycle end");
        assert!(!output_inverted(&envelope, &registers));
        step(&mut envelope, &registers, 0);
        assert!(envelope.ssg_toggled, "HOLD lets it flip once");
    }

    #[test]
    fn upper_register_bits_and_disabled_modes_change_nothing() {
        let (plain, _) = run(0x00, 3000);
        for ssg in [0x01, 0x07, 0xF0, 0xF7] {
            assert_eq!(run(ssg, 3000).0, plain, "SSG-EG ${ssg:02X}");
        }
    }

    #[test]
    fn step_reports_loop_restarts_separately_from_phase_resets() {
        for (ssg, expected) in [
            (0x08, Step::RestartEnvelopeAndPhase),
            (0x0C, Step::RestartEnvelopeAndPhase),
            (0x0A, Step::RestartEnvelope),
            (0x0E, Step::RestartEnvelope),
            (0x09, Step::Advance),
            (0x0B, Step::Advance),
            (0x0D, Step::Advance),
            (0x0F, Step::Advance),
        ] {
            let regs = registers(ssg);
            let mut envelope = Envelope {
                phase: Phase::Sustain,
                attenuation: CYCLE_END,
                ssg_toggled: false,
            };
            assert_eq!(step(&mut envelope, &regs, 0), expected, "SSG ${ssg:02X}");
            if expected != Step::Advance {
                assert_eq!((envelope.phase, envelope.attenuation), (Phase::Attack, 0));
            }
        }
    }
}
