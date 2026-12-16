//! One FM operator: its phase counter, its envelope, and the log-domain
//! sine unit that turns the two into a signed 14-bit sample.
//!
//! The sine unit works in the log domain, as the manual's block diagram and
//! Nemesis's die analysis describe:
//!
//! 1. The 10-bit phase splits into a sign (bit 9), a mirror bit (bit 8) and
//!    an 8-bit quarter-wave index. The mirror bit reverses the index.
//! 2. The log-sin ROM gives `-log2(sin)` in 1/256 octave steps. The total
//!    attenuation, shifted up 2 (one attenuation step is 4/256 octave), is
//!    added.
//! 3. The exp ROM turns the sum's low 8 bits back into a 10-bit mantissa
//!    with an implied 11th bit. Shifted up 2 and down by the sum's whole
//!    octaves, it is the 13-bit magnitude, at most 8168.
//! 4. The sign bit negates it, giving a value from -8168 to 8168.
//!
//! The phase the unit reads is the counter's top 10 bits plus a modulation
//! input. The input is another operator's output, or the operator's own
//! feedback, halved: a full-scale modulator moves the phase ±4 cycles.

use crate::envelope::{Envelope, EnvelopeRegisters, KeyEdges, total_attenuation};
use crate::key::{AttackWrite, KeyInput, KeyState};
use crate::phase::{self, Pitch};
use crate::ssg;
use crate::tables::{EXP_SHIFTED, LOG_SIN_HALF};
use crate::timing::Input;

const SIGN_BIT: u32 = 0x200;

/// Attenuation threshold at or above which `sine_unit` always outputs 0:
/// `0x340 << 2 = 0xD00` (`level >> 8 >= 13`, and `(mantissa << 2) < 2^13`).
pub(crate) const SILENT_ATTENUATION: u16 = 0x340;

/// The sine unit: a 10-bit phase and a 10-bit attenuation to a signed
/// sample in -8168..=8168.
#[inline]
pub(crate) fn sine_unit(phase: u32, attenuation: u16) -> i32 {
    if attenuation >= SILENT_ATTENUATION {
        return 0;
    }
    let level = u32::from(LOG_SIN_HALF[(phase & 0x1FF) as usize]) + (u32::from(attenuation) << 2);
    let magnitude = (u32::from(EXP_SHIFTED[(level & 0xFF) as usize]) >> (level >> 8)) as i32;
    if phase & SIGN_BIT == 0 {
        magnitude
    } else {
        -magnitude
    }
}

/// The envelope registers taken up through [`Input::Control`] and
/// [`Input::Rates`]: the rate registers and sustain level (KS, AR, D1R,
/// D2R, SL and RR) have their own buffered timing within this group (see
/// [`Operator::take_up`]), leaving SSG on [`Input::Control`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct ControlRegisters {
    pub(crate) envelope: EnvelopeRegisters,
}

/// The registers an operator takes up as [`Input::Scale`] (slot 14): DT,
/// MUL, TL and AM enable.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct ScaleRegisters {
    /// Detune, `$30` bits 6-4.
    pub(crate) detune: u8,
    /// Multiple, `$30` bits 3-0.
    pub(crate) multiple: u8,
    /// Total level, `$40` bits 6-0.
    pub(crate) total_level: u8,
    /// AM enable, `$60` bit 7.
    pub(crate) am_enabled: bool,
}

/// One operator's registers, `$30`..=`$90`, grouped by when the chip takes
/// them up (see [`crate::timing`]). `$60` splits: AM enable is a scale
/// input, D1R a rate input.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct OperatorRegisters {
    pub(crate) control: ControlRegisters,
    pub(crate) scale: ScaleRegisters,
}

impl OperatorRegisters {
    /// Applies a write to one of the per-operator register groups (`group`
    /// is the register's top nibble).
    fn write(&mut self, group: u8, value: u8) {
        let envelope = &mut self.control.envelope;
        match group {
            0x3 => {
                self.scale.detune = (value >> 4) & 7;
                self.scale.multiple = value & 15;
            }
            0x4 => self.scale.total_level = value & 0x7F,
            0x5 => {
                envelope.key_scale = value >> 6;
                envelope.attack_rate = value & 31;
            }
            0x6 => {
                self.scale.am_enabled = value & 0x80 != 0;
                envelope.decay_rate = value & 31;
            }
            0x7 => envelope.sustain_rate = value & 31,
            0x8 => {
                envelope.sustain_level = value >> 4;
                envelope.release_rate = value & 15;
            }
            0x9 => envelope.ssg = value & 15,
            _ => {}
        }
    }
}

/// Envelope rate registers and sustain level at the end of the previous
/// sample, taken up together on [`Input::Rates`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct RateLine {
    pub(crate) key_scale: u8,
    pub(crate) attack_rate: u8,
    pub(crate) decay_rate: u8,
    pub(crate) sustain_rate: u8,
    pub(crate) sustain_level: u8,
    pub(crate) release_rate: u8,
}

impl RateLine {
    fn from_envelope(envelope: EnvelopeRegisters) -> Self {
        RateLine {
            key_scale: envelope.key_scale,
            attack_rate: envelope.attack_rate,
            decay_rate: envelope.decay_rate,
            sustain_rate: envelope.sustain_rate,
            sustain_level: envelope.sustain_level,
            release_rate: envelope.release_rate,
        }
    }

    fn apply_to(self, envelope: &mut EnvelopeRegisters) {
        envelope.key_scale = self.key_scale;
        envelope.attack_rate = self.attack_rate;
        envelope.decay_rate = self.decay_rate;
        envelope.sustain_rate = self.sustain_rate;
        envelope.sustain_level = self.sustain_level;
        envelope.release_rate = self.release_rate;
    }
}

/// Precomputed steady-state operator constants rebuilt when a channel settles.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct OpCache {
    pub(crate) tl_shifted: u16,
    pub(crate) am_mask: u16,
    pub(crate) sustain_cmp: u16,
    pub(crate) rates: [u8; 4],
}

/// One operator's registers and running state.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Operator {
    /// The registers as last written.
    pub(crate) written: OperatorRegisters,
    /// The registers the operator computes with: each group of `written` as
    /// of its last [`Operator::take_up`]. The channel decides when that is
    /// (see [`crate::channel`]).
    pub(crate) registers: OperatorRegisters,
    pub(crate) envelope: Envelope,
    /// Rate registers and sustain level at the end of the previous sample,
    /// taken up together on [`Input::Rates`]. Only `$50` (KS and AR) can
    /// ride a key edge.
    pub(crate) rate_line: RateLine,
    /// The 20-bit phase counter.
    pub(crate) phase: u32,
    /// The last combined `$28` and CSM key level.
    pub(crate) key: KeyState,
}

impl Operator {
    /// Applies a write to one of the per-operator register groups,
    /// `$30`..=`$90` (`group` is the register's top nibble). The operator
    /// computes with it from its next [`Operator::take_up`] of that group.
    pub(crate) fn write(&mut self, group: u8, value: u8) {
        self.written.write(group, value);
    }

    /// Starts computing with the registers of the inputs `taken` picks: as
    /// last written, with envelope rate registers and sustain level (KS, AR,
    /// D1R, D2R, SL, RR) from a sample earlier.
    pub(crate) fn take_up(&mut self, taken: impl Fn(Input) -> bool) {
        if taken(Input::Control) {
            let current = RateLine::from_envelope(self.registers.control.envelope);
            self.registers.control = self.written.control;
            current.apply_to(&mut self.registers.control.envelope);
        }
        if taken(Input::Rates) {
            self.rate_line
                .apply_to(&mut self.registers.control.envelope);
        }
        if taken(Input::Scale) {
            self.registers.scale = self.written.scale;
        }
    }

    /// KS and AR as written on the boundary now open, when a `$50` write there
    /// changed either field: what a `$28` written now carries to its key-ons.
    pub(crate) fn attack_written_on_boundary(&self) -> Option<AttackWrite> {
        let written = self.written.control.envelope;
        (written.key_scale != self.rate_line.key_scale
            || written.attack_rate != self.rate_line.attack_rate)
            .then_some(AttackWrite {
                key_scale: written.key_scale,
                attack_rate: written.attack_rate,
            })
    }

    /// Finish taking up this sample's inputs before advancing the rate line.
    pub(crate) fn end_sample(&mut self) {
        self.take_up(|_| true);
        self.rate_line = RateLine::from_envelope(self.written.control.envelope);
    }

    /// Starts computing with every register as last written, as long
    /// after the writes as their latency allows.
    #[cfg(test)]
    pub(crate) fn take_up_all(&mut self) {
        self.end_sample();
        self.end_sample();
    }

    /// An SSG-EG loop restart, a phase change and an attenuation update
    /// each consume a separate sample. Restarts and phase changes can
    /// occur between updates. A key-off coincident with an SSG-EG loop
    /// restart reaches release one sample later. A key-on, or a key-off
    /// during attack, suppresses the current update (see [`crate::envelope`]).
    ///
    /// A key-on resets the phase and uses any KS, AR and key code carried
    /// by `$28` (see [`crate::timing`]). CSM holds the operator keyed on
    /// for the whole sample via `extra_key`.
    pub(crate) fn clock_envelope(
        &mut self,
        keys: KeyInput,
        extra_key: bool,
        key_code: u8,
        eg_counter: Option<u16>,
    ) {
        let registers = self.registers.control.envelope;
        let states = keys.edges.states().chain([keys.level]);
        let states = states.map(|state| state || extra_key);
        let initial = self.key;
        let mut edges = self.key_edges(states.clone());
        let step = ssg::step(&mut self.envelope, &registers, key_code, initial, edges);
        if step.resets_phase() {
            self.phase = 0;
        }
        if !step.restarts_envelope() {
            // Complete the delayed edge after the envelope step, just like
            // an ordinary key-off. Its level was converted last sample.
            edges.off |= initial == KeyState::PendingRelease;
            self.envelope
                .before_keys(&registers, key_code, eg_counter, edges);
        }
        if initial == KeyState::PendingRelease {
            self.envelope.key_off();
            self.key = KeyState::Off;
        }
        if let Some(attack) = keys.attack.filter(|_| edges.on) {
            self.registers.control.envelope.key_scale = attack.key_scale;
            self.registers.control.envelope.attack_rate = attack.attack_rate;
        }
        let key_on_code = keys.key_code.filter(|_| edges.on).unwrap_or(key_code);
        for state in states {
            self.set_key(state, key_on_code, initial, step);
        }
        if self.key != KeyState::PendingRelease {
            ssg::update_inversion(&mut self.envelope, &registers);
        }
    }

    /// The edges the key states, applied in order, make.
    fn key_edges(&self, states: impl Iterator<Item = bool>) -> KeyEdges {
        let mut keyed = self.key == KeyState::On;
        let mut edges = KeyEdges::default();
        for state in states {
            edges.on |= state && !keyed;
            edges.off |= !state && keyed;
            keyed = state;
        }
        edges
    }

    /// Applies a key state, acting on an edge against the last one.
    fn set_key(&mut self, on: bool, key_code: u8, initial: KeyState, step: ssg::Step) {
        let registers = &self.registers.control.envelope;
        if on && self.key != KeyState::On {
            self.envelope.key_on(registers, key_code);
            self.phase = 0;
            self.key = KeyState::On;
        } else if !on && self.key == KeyState::On {
            // An on/off pulse starts from an unkeyed operator. Its attack
            // established the level to release during this sample.
            if initial != KeyState::On {
                self.envelope.attenuation = self.envelope.output(registers);
            }
            if step.restarts_envelope() {
                self.key = KeyState::PendingRelease;
            } else {
                self.envelope.key_off();
                self.key = KeyState::Off;
            }
        }
    }

    /// Precomputed per-operator steady-state parameters rebuilt whenever a
    /// channel finishes settling.
    #[inline]
    pub(crate) fn build_cache(&self, key_code: u8) -> OpCache {
        use crate::envelope::Phase;
        let env = &self.registers.control.envelope;
        let scale = &self.registers.scale;
        OpCache {
            tl_shifted: u16::from(scale.total_level & 0x7F) << 3,
            am_mask: if scale.am_enabled { u16::MAX } else { 0 },
            sustain_cmp: env.sustain_band() << 1,
            rates: [
                env.rate(Phase::Attack, key_code),
                env.rate(Phase::Decay, key_code),
                env.rate(Phase::Sustain, key_code),
                env.rate(Phase::Release, key_code),
            ],
        }
    }

    /// Fast-path steady-state envelope clock for an SSG-EG-enabled operator.
    #[inline]
    pub(crate) fn clock_envelope_settled_ssg(&mut self, key_code: u8, eg_counter: Option<u16>) {
        let registers = &self.registers.control.envelope;
        let step = ssg::step(
            &mut self.envelope,
            registers,
            key_code,
            self.key,
            KeyEdges::default(),
        );
        if step.resets_phase() {
            self.phase = 0;
        }
        if !step.restarts_envelope() {
            self.envelope
                .before_keys(registers, key_code, eg_counter, KeyEdges::default());
        }
        ssg::update_inversion(&mut self.envelope, registers);
    }

    /// This sample's output for a settled operator using precomputed [`OpCache`].
    #[inline]
    pub(crate) fn output_cached(
        &self,
        modulation: i32,
        am: u16,
        cache: &OpCache,
        has_ssg: bool,
    ) -> i32 {
        let envelope = if !has_ssg {
            self.envelope.attenuation
        } else {
            self.envelope.output(&self.registers.control.envelope)
        };
        let attenuation = (envelope + cache.tl_shifted + (am & cache.am_mask))
            .min(crate::tables::MAX_ATTENUATION);
        if attenuation >= SILENT_ATTENUATION {
            return 0;
        }
        let phase = phase::phase_output(self.phase).wrapping_add_signed(modulation >> 1);
        sine_unit(phase, attenuation)
    }

    /// Advances the phase counter by a precomputed increment.
    #[inline]
    pub(crate) fn advance_by(&mut self, increment: u32) {
        self.phase = phase::advance(self.phase, increment);
    }

    /// This sample's output for a modulation input (in sine-unit phase
    /// steps, before halving) and the channel's AM attenuation.
    #[inline]
    pub(crate) fn output(&self, modulation: i32, am: u16) -> i32 {
        let registers = &self.registers.control.envelope;
        let envelope = if self.key == KeyState::PendingRelease {
            self.envelope.attenuation
        } else {
            self.envelope.output(registers)
        };
        let scale = &self.registers.scale;
        let attenuation = total_attenuation(envelope, scale.total_level, scale.am_enabled, am);
        let phase = phase::phase_output(self.phase).wrapping_add_signed(modulation >> 1);
        sine_unit(phase, attenuation)
    }

    /// Advances the phase counter by one native sample.
    pub(crate) fn advance(&mut self, pitch: Pitch, vibrato: i32) {
        let scale = &self.registers.scale;
        let increment = phase::increment(pitch, vibrato, scale.detune, scale.multiple);
        self.phase = phase::advance(self.phase, increment);
    }

    /// Read-only snapshot of this operator's programmed registers and live state.
    pub(crate) fn state(&self, key_on: bool) -> crate::inspect::OperatorState {
        let scale = self.written.scale;
        let env = self.written.control.envelope;
        crate::inspect::OperatorState {
            detune: scale.detune,
            multiple: scale.multiple,
            total_level: scale.total_level,
            key_scale: env.key_scale,
            attack_rate: env.attack_rate,
            am_enabled: scale.am_enabled,
            decay_rate: env.decay_rate,
            sustain_rate: env.sustain_rate,
            sustain_level: env.sustain_level,
            release_rate: env.release_rate,
            ssg: env.ssg,
            envelope_phase: self.envelope.phase.into(),
            attenuation: self.envelope.attenuation,
            key_on,
            phase_counter: self.phase,
        }
    }

    /// The 20-bit phase counter, for tests.
    #[cfg(test)]
    pub(crate) fn phase(&self) -> u32 {
        self.phase
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn full_level_sine_peaks_at_8168_and_is_odd() {
        let samples: Vec<i32> = (0..1024).map(|phase| sine_unit(phase, 0)).collect();
        assert_eq!(samples.iter().max(), Some(&8168));
        assert_eq!(samples.iter().min(), Some(&-8168));
        for phase in 0..512 {
            assert_eq!(samples[phase], -samples[phase + 512], "phase {phase}");
            assert!(samples[phase] > 0);
        }
        for phase in 0..256 {
            assert_eq!(samples[phase], samples[511 - phase], "phase {phase}");
        }
    }

    #[test]
    fn sine_unit_tracks_a_true_sine() {
        for phase in 0..1024u32 {
            let ideal = 8192.0 * ((f64::from(phase) + 0.5) * PI / 512.0).sin();
            let error = (f64::from(sine_unit(phase, 0)) - ideal).abs();
            assert!(error < 8192.0 * 0.006, "phase {phase}: error {error}");
        }
    }

    #[test]
    fn each_attenuation_step_is_three_32nds_of_a_decibel() {
        // Each step is 4/256 octave, so 64 steps halve the output exactly:
        // the mantissa is unchanged and the shift grows by one.
        for phase in [0x40, 0x80, 0xFF] {
            for attenuation in [0, 0x80, 0x100] {
                let loud = sine_unit(phase, attenuation);
                let quiet = sine_unit(phase, attenuation + 0x40);
                assert_eq!(loud >> 1, quiet);
            }
        }
    }

    #[test]
    fn full_attenuation_is_silent() {
        for phase in 0..1024 {
            assert_eq!(sine_unit(phase, 0x3FF), 0);
        }
    }

    #[test]
    fn key_on_restarts_the_phase_and_key_off_releases() {
        let mut operator = Operator::default();
        operator.write(0x3, 0x01);
        operator.write(0x5, 0x1F);
        operator.take_up_all();
        let pitch = Pitch {
            fnum: 0x400,
            block: 4,
        };
        let key_code = pitch.key_code();
        operator.clock_envelope(KeyInput::held(true), false, key_code, None);
        for _ in 0..10 {
            operator.advance(pitch, 0);
        }
        assert_ne!(operator.phase(), 0);
        operator.clock_envelope(KeyInput::held(true), false, key_code, None);
        assert_ne!(operator.phase(), 0, "a held key is not a new edge");
        operator.clock_envelope(KeyInput::held(false), false, key_code, None);
        assert_eq!(operator.envelope.phase, crate::envelope::Phase::Release);
        operator.clock_envelope(KeyInput::held(true), false, key_code, None);
        assert_eq!(operator.phase(), 0);
        assert_eq!(operator.envelope.attenuation, 0, "AR 31 attacks at once");
    }

    #[test]
    fn loop_restart_defers_release_once_and_allows_an_immediate_retrigger() {
        use crate::envelope::Phase;
        use crate::key::Edges;

        for shape in [0x08, 0x0A, 0x0C, 0x0E] {
            let mut op = Operator::default();
            op.write(0x5, 20);
            op.write(0x9, shape);
            op.take_up_all();
            op.clock_envelope(KeyInput::held(true), false, 0, None);
            op.envelope.attenuation = 0x200;
            let heard = op.envelope.output(&op.registers.control.envelope);
            op.clock_envelope(KeyInput::edges(Edges::One(false), false), false, 0, None);
            assert_eq!(op.key, KeyState::PendingRelease);
            assert_eq!(op.envelope.phase, Phase::Attack);
            assert_eq!(op.envelope.attenuation, heard);

            let retrigger = op;
            op.clock_envelope(KeyInput::held(false), false, 0, Some(0));
            assert_eq!(op.key, KeyState::Off);
            assert_eq!(op.envelope.phase, Phase::Release);
            assert_eq!(op.envelope.attenuation, heard);
            for csm in [false, true] {
                let mut rekey = retrigger;
                rekey.clock_envelope(KeyInput::held(!csm), csm, 0, Some(0));
                assert_eq!(rekey.key, KeyState::On);
                assert_eq!(rekey.envelope.phase, Phase::Attack);
                assert_eq!(rekey.envelope.attenuation, heard);
                rekey.clock_envelope(KeyInput::held(true), false, 0, None);
                assert_eq!(rekey.key, KeyState::On);
            }
        }
    }

    #[test]
    fn one_sample_on_off_pulse_releases_the_level_established_by_its_attack() {
        use crate::envelope::Phase;
        use crate::key::Edges;

        for (shape, release_level) in [(0, 0), (0x08, 0), (0x0C, 0x200), (0x0D, 0x200)] {
            let mut operator = Operator::default();
            operator.write(0x5, 31);
            operator.write(0x9, shape);
            operator.take_up_all();

            let pulse = KeyInput::edges(Edges::Pair(true), false);
            operator.clock_envelope(pulse, false, 0, Some(0));

            assert_eq!(operator.key, KeyState::Off);
            assert_eq!(operator.envelope.phase, Phase::Release);
            assert_eq!(
                operator.envelope.attenuation, release_level,
                "shape {shape:#x}"
            );
        }
    }

    #[test]
    fn an_off_on_pair_in_one_sample_retriggers() {
        use crate::envelope::Phase;
        use crate::key::Edges;
        // AR 20 keeps the attack from jumping to 0, so the level the key-off
        // leaves shows. SSG-EG with ATT starts the output inverted.
        let mut operator = Operator::default();
        operator.write(0x3, 0x01);
        operator.write(0x5, 20);
        operator.write(0x9, 0x0C);
        operator.take_up_all();
        operator.clock_envelope(KeyInput::held(true), false, 0, None);
        operator.envelope.phase = Phase::Decay;
        operator.envelope.attenuation = 0x80;
        operator.advance(
            Pitch {
                fnum: 0x400,
                block: 4,
            },
            0,
        );
        let heard = operator
            .envelope
            .output(&operator.registers.control.envelope);
        assert_eq!(heard, 0x180);
        let retrigger = KeyInput::edges(Edges::Pair(false), true);
        operator.clock_envelope(retrigger, false, 0, None);
        assert_eq!(operator.phase(), 0, "the key-on restarts the phase");
        assert_eq!(operator.envelope.phase, Phase::Attack);
        assert_eq!(
            operator.envelope.attenuation, heard,
            "the key-off first converted the inverted output"
        );
    }

    #[test]
    fn a_csm_key_holds_through_register_edges() {
        let mut operator = Operator::default();
        operator.write(0x5, 0x1F);
        operator.take_up_all();
        operator.clock_envelope(KeyInput::held(true), false, 0, None);
        operator.advance(
            Pitch {
                fnum: 0x400,
                block: 4,
            },
            0,
        );
        let pair = KeyInput::edges(crate::key::Edges::Pair(false), true);
        operator.clock_envelope(pair, true, 0, None);
        assert_ne!(operator.phase(), 0, "keyed throughout: no new edge");
        operator.clock_envelope(KeyInput::held(false), true, 0, None);
        assert_ne!(
            operator.envelope.phase,
            crate::envelope::Phase::Release,
            "the CSM key holds the note"
        );
        operator.clock_envelope(KeyInput::held(false), false, 0, None);
        assert_eq!(operator.envelope.phase, crate::envelope::Phase::Release);
    }

    #[test]
    fn consecutive_decay_writes_take_am_on_scale_not_control() {
        let mut op = Operator::default();
        op.write(0x6, 8);
        op.take_up_all();
        // AM enable uses Input::Scale (slot 14), not Control (slot 6), while
        // D1R stays buffered on Input::Rates. Neither pending rate may be
        // overwritten.
        let mut prev_am = false;
        for (am, written, previous) in [(true, 28, 8), (false, 13, 28), (true, 24, 13)] {
            op.write(0x6, written | if am { 0x80 } else { 0 });
            op.take_up(|input| input == Input::Control);
            assert_eq!(op.registers.scale.am_enabled, prev_am);
            op.take_up(|input| input == Input::Scale);
            assert_eq!(op.registers.scale.am_enabled, am);
            op.end_sample();
            assert_eq!(op.registers.control.envelope.decay_rate, previous);
            prev_am = am;
        }
        op.end_sample();
        assert_eq!(op.registers.control.envelope.decay_rate, 24);
    }

    #[test]
    fn detune_and_multiple_both_take_up_on_scale_not_control() {
        let mut op = Operator::default();
        op.write(0x3, 0x12);
        op.take_up_all();
        op.write(0x3, 0x75);
        op.take_up(|input| input == Input::Control);
        assert_eq!(op.registers.scale.detune, 1);
        assert_eq!(op.registers.scale.multiple, 2);
        op.take_up(|input| input == Input::Scale);
        assert_eq!(op.registers.scale.detune, 7);
        assert_eq!(op.registers.scale.multiple, 5);
    }

    #[test]
    fn consecutive_rate_writes_buffer_ks_d2r_sl_and_rr_and_leave_ssg_on_control() {
        let mut op = Operator::default();
        op.write(0x5, 10); // KS 0, AR 10
        op.write(0x7, 4);
        op.write(0x8, (15 << 4) | 2);
        op.write(0x9, 0x08);
        op.take_up_all();
        for (ks, d2r, sl, rr, ssg, prev_ks, prev_d2r, prev_sl, prev_rr) in [
            (3, 28, 2, 15, 0x0A, 0, 4, 15, 2),
            (1, 12, 7, 6, 0x0C, 3, 28, 2, 15),
            (2, 24, 0, 11, 0x09, 1, 12, 7, 6),
        ] {
            let before_sl = op.registers.control.envelope.sustain_level;
            let before_rr = op.registers.control.envelope.release_rate;
            op.write(0x5, (ks << 6) | 10);
            op.write(0x7, d2r);
            op.write(0x8, (sl << 4) | rr);
            op.write(0x9, ssg);
            op.take_up(|input| input == Input::Control);
            assert_eq!(op.registers.control.envelope.ssg, ssg);
            assert_eq!(
                op.registers.control.envelope.sustain_level, before_sl,
                "SL waits for buffered Input::Rates with RR"
            );
            assert_eq!(op.registers.control.envelope.release_rate, before_rr);
            op.end_sample();
            assert_eq!(op.registers.control.envelope.key_scale, prev_ks);
            assert_eq!(op.registers.control.envelope.sustain_rate, prev_d2r);
            assert_eq!(op.registers.control.envelope.sustain_level, prev_sl);
            assert_eq!(op.registers.control.envelope.release_rate, prev_rr);
        }
        op.end_sample();
        assert_eq!(op.registers.control.envelope.key_scale, 2);
        assert_eq!(op.registers.control.envelope.sustain_rate, 24);
        assert_eq!(op.registers.control.envelope.sustain_level, 0);
        assert_eq!(op.registers.control.envelope.release_rate, 11);
    }

    #[test]
    fn writes_wait_until_the_operator_takes_them_up() {
        let mut operator = Operator::default();
        operator.write(0x5, 0x1F);
        operator.write(0x4, 0x10);
        operator.clock_envelope(KeyInput::held(true), false, 0, None);
        assert_eq!(operator.envelope.attenuation, 0x3FF, "AR 0 until taken up");
        assert_eq!(operator.output(0x200, 0), 0);
        operator.take_up_all();
        operator.clock_envelope(KeyInput::held(false), false, 0, None);
        operator.clock_envelope(KeyInput::held(true), false, 0, None);
        assert_eq!(operator.envelope.attenuation, 0, "AR 31 attacks at once");
        assert_eq!(operator.output(0x200, 0), sine_unit(0x100, 0x80));
    }

    #[test]
    fn an_edge_on_an_update_sample_waits_for_the_next_update() {
        // RR 15 releases 8 steps an update. A key-off arriving with an
        // update is applied after it, so the release starts on the next.
        let mut operator = Operator::default();
        operator.write(0x5, 0x1F);
        operator.write(0x8, 0x0F);
        operator.take_up_all();
        operator.clock_envelope(KeyInput::held(true), false, 0, None);
        assert_eq!(operator.envelope.attenuation, 0);
        let key_off = KeyInput::edges(crate::key::Edges::One(false), false);
        operator.clock_envelope(key_off, false, 0, Some(0));
        assert_eq!(operator.envelope.phase, crate::envelope::Phase::Release);
        assert_eq!(operator.envelope.attenuation, 0, "the update came first");
        operator.clock_envelope(KeyInput::held(false), false, 0, Some(1));
        assert_eq!(operator.envelope.attenuation, 8);
    }

    #[test]
    fn a_key_off_on_an_update_sample_drops_an_attacks_step_but_not_a_decays() {
        // AR 24 and D1R 24 at key code 0, rates 48: a step every update.
        // RR 0 releases too slowly to step here.
        use crate::envelope::Phase;
        let key_off = KeyInput::edges(crate::key::Edges::One(false), false);
        let run = |phase, keys, counter| {
            let mut operator = Operator::default();
            operator.write(0x5, 24);
            operator.write(0x6, 24);
            operator.write(0x8, 0xF0);
            operator.take_up_all();
            operator.clock_envelope(KeyInput::held(true), false, 0, None);
            operator.envelope.phase = phase;
            operator.envelope.attenuation = 0x200;
            operator.clock_envelope(keys, false, 0, counter);
            (operator.envelope.phase, operator.envelope.attenuation)
        };
        let held = KeyInput::held(true);
        assert_eq!(
            run(Phase::Attack, held, Some(1)),
            (Phase::Attack, 0x200 - 33)
        );
        assert_eq!(
            run(Phase::Attack, key_off, Some(1)),
            (Phase::Release, 0x200)
        );
        assert_eq!(run(Phase::Attack, key_off, None), (Phase::Release, 0x200));
        assert_eq!(run(Phase::Decay, held, Some(1)), (Phase::Decay, 0x201));
        assert_eq!(run(Phase::Decay, key_off, Some(1)), (Phase::Release, 0x201));
        assert_eq!(
            run(Phase::Sustain, key_off, Some(1)),
            (Phase::Release, 0x200)
        );
        assert_eq!(run(Phase::Decay, key_off, None), (Phase::Release, 0x200));
    }

    #[test]
    fn an_ar_31_note_turns_to_decay_on_the_sample_after_its_key_on() {
        // D1R 31 decays 8 steps an update, SL 15 keeps it decaying, and
        // updates come every third sample. Turns run before key edges on
        // every sample, so an AR 31 key-on stays in attack on its key-on
        // sample (even on an update sample) and turns to decay on the next.
        use crate::envelope::Phase;
        let key_on = KeyInput::edges(crate::key::Edges::One(true), true);
        let held = KeyInput::held(true);
        let run = |samples: [(KeyInput, Option<u16>); 4]| {
            let mut operator = Operator::default();
            operator.write(0x5, 0x1F);
            operator.write(0x6, 0x1F);
            operator.write(0x8, 0xF0);
            operator.take_up_all();
            samples.map(|(keys, counter)| {
                operator.clock_envelope(keys, false, 0, counter);
                (operator.envelope.phase, operator.envelope.attenuation)
            })
        };
        assert_eq!(
            run([(key_on, None), (held, None), (held, Some(1)), (held, None)]),
            [
                (Phase::Attack, 0),
                (Phase::Decay, 0),
                (Phase::Decay, 8),
                (Phase::Decay, 8)
            ]
        );
        assert_eq!(
            run([
                (key_on, Some(0)),
                (held, None),
                (held, None),
                (held, Some(1))
            ]),
            [
                (Phase::Attack, 0),
                (Phase::Decay, 0),
                (Phase::Decay, 0),
                (Phase::Decay, 8)
            ]
        );
    }

    #[test]
    fn ssg_eg_loop_restart_does_not_chain_into_decay_or_step_on_its_sample() {
        use crate::envelope::Phase;
        let held = KeyInput::held(true);
        let mut operator = Operator::default();
        operator.write(0x5, 0x1F); // AR 31
        operator.write(0x6, 0x1F); // D1R 31
        operator.write(0x7, 0x1F); // D2R 31
        operator.write(0x8, 0x0F); // SL 0, RR 15
        operator.write(0x9, 0x08); // SSG-EG repeating decay
        operator.take_up_all();
        operator.clock_envelope(held, false, 0, None);
        operator.envelope.phase = Phase::Sustain;
        operator.envelope.attenuation = 0x200;

        // Restart sample (non-update): enters Attack at 0, does not chain to Decay.
        operator.clock_envelope(held, false, 0, None);
        assert_eq!(
            (operator.envelope.phase, operator.envelope.attenuation),
            (Phase::Attack, 0)
        );
        // Next sample (non-update): Attack -> Decay.
        operator.clock_envelope(held, false, 0, None);
        assert_eq!(
            (operator.envelope.phase, operator.envelope.attenuation),
            (Phase::Decay, 0)
        );
        // Next sample (update): Decay -> Sustain at SL 0, replacing the update.
        operator.clock_envelope(held, false, 0, Some(1));
        assert_eq!(
            (operator.envelope.phase, operator.envelope.attenuation),
            (Phase::Sustain, 0)
        );
        // Following update: first D2R step (+32 under SSG-EG).
        operator.clock_envelope(held, false, 0, Some(2));
        assert_eq!(
            (operator.envelope.phase, operator.envelope.attenuation),
            (Phase::Sustain, 32)
        );
    }

    #[test]
    fn inverted_ssg_key_off_at_zero_attenuation_silences_outside_attack_only() {
        use crate::envelope::Phase;
        use crate::tables::MAX_ATTENUATION;
        let key_off = KeyInput::edges(crate::key::Edges::One(false), false);
        for (phase, expected_on_koff) in [
            (Phase::Attack, 0x200),
            (Phase::Decay, MAX_ATTENUATION),
            (Phase::Sustain, MAX_ATTENUATION),
        ] {
            for counter in [None, Some(1)] {
                let mut op = Operator::default();
                op.write(0x5, 0x1F); // AR 31
                op.write(0x6, 0x1F); // D1R 31
                op.write(0x8, 0xF0); // SL 15, RR 0
                op.write(0x9, 0x0C); // SSG-EG ATT=1 (inverted)
                op.take_up_all();
                op.clock_envelope(KeyInput::held(true), false, 0, None);
                op.envelope.phase = phase;
                op.envelope.attenuation = 0;

                op.clock_envelope(key_off, false, 0, counter);
                assert_eq!(
                    (op.envelope.phase, op.envelope.attenuation),
                    (Phase::Release, expected_on_koff),
                    "phase={phase:?} counter={counter:?}"
                );
                // On the following sample, Release at 0x200 also silences.
                op.clock_envelope(KeyInput::held(false), false, 0, None);
                assert_eq!(op.envelope.attenuation, MAX_ATTENUATION);
            }
        }
    }

    #[test]
    fn modulation_is_halved_into_phase_steps() {
        let mut operator = Operator::default();
        operator.write(0x5, 0x1F);
        operator.take_up_all();
        operator.clock_envelope(KeyInput::held(true), false, 0, None);
        assert_eq!(operator.output(0, 0), sine_unit(0, 0));
        assert_eq!(operator.output(0x200, 0), sine_unit(0x100, 0));
        assert_eq!(operator.output(-2, 0), sine_unit(0x3FF, 0));
    }
}
