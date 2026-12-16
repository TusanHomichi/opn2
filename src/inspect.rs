//! Read-only snapshots of chip, channel, operator, LFO and timer state.

use crate::envelope::Phase;

/// The four ADSR envelope phases of an operator.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum EnvelopePhase {
    /// Rising toward full level (attenuation 0).
    Attack,
    /// Falling from full level toward the sustain level (D1R).
    Decay,
    /// Falling from the sustain level toward silence (D2R).
    Sustain,
    /// Falling toward silence after key-off (RR).
    Release,
}

impl From<Phase> for EnvelopePhase {
    fn from(phase: Phase) -> Self {
        match phase {
            Phase::Attack => EnvelopePhase::Attack,
            Phase::Decay => EnvelopePhase::Decay,
            Phase::Sustain => EnvelopePhase::Sustain,
            Phase::Release => EnvelopePhase::Release,
        }
    }
}

/// Read-only snapshot of one operator's programmed registers and live state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OperatorState {
    /// Detune (`$30` bits 6-4, 0..=7).
    pub detune: u8,
    /// Frequency multiple (`$30` bits 3-0, 0..=15).
    pub multiple: u8,
    /// Total level (`$40` bits 6-0, 0..=127).
    pub total_level: u8,
    /// Key scaling (`$50` bits 7-6, 0..=3).
    pub key_scale: u8,
    /// Attack rate (`$50` bits 4-0, 0..=31).
    pub attack_rate: u8,
    /// Amplitude modulation enable (`$60` bit 7).
    pub am_enabled: bool,
    /// First decay rate (`$60` bits 4-0, 0..=31).
    pub decay_rate: u8,
    /// Second decay (sustain) rate (`$70` bits 4-0, 0..=31).
    pub sustain_rate: u8,
    /// Sustain level (`$80` bits 7-4, 0..=15).
    pub sustain_level: u8,
    /// Release rate (`$80` bits 3-0, 0..=15).
    pub release_rate: u8,
    /// SSG-EG control (`$90` bits 3-0, 0..=15).
    pub ssg: u8,
    /// Current ADSR envelope phase.
    pub envelope_phase: EnvelopePhase,
    /// Current 10-bit envelope attenuation (0 = loudest, 0x3FF = silent).
    pub attenuation: u16,
    /// Whether the operator's `$28` key register bit is currently set.
    pub key_on: bool,
    /// Current 20-bit phase counter.
    pub phase_counter: u32,
}

/// Read-only snapshot of one FM channel's registers and four operators.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChannelState {
    /// 11-bit F-number (`$A0`/`$A4`).
    pub fnum: u16,
    /// 3-bit octave block (`$A4` bits 5-3).
    pub block: u8,
    /// FM connection algorithm (`$B0` bits 2-0, 0..=7).
    pub algorithm: u8,
    /// S1 self-feedback depth (`$B0` bits 5-3, 0..=7).
    pub feedback: u8,
    /// Left speaker pan enable (`$B4` bit 7).
    pub left: bool,
    /// Right speaker pan enable (`$B4` bit 6).
    pub right: bool,
    /// Amplitude modulation sensitivity (`$B4` bits 5-4, 0..=3).
    pub ams: u8,
    /// Phase modulation sensitivity (`$B4` bits 2-0, 0..=7).
    pub pms: u8,
    /// Operators S1..=S4 in logical order.
    pub operators: [OperatorState; 4],
}

/// Read-only snapshot of the global LFO (`$22`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LfoState {
    /// Whether the LFO is enabled (`$22` bit 3).
    pub enabled: bool,
    /// Rate index (`$22` bits 2-0, 0..=7).
    pub frequency: u8,
    /// Current 7-bit LFO counter (0..=127).
    pub counter: u8,
    /// Current AM triangle depth (0..=126 attenuation steps).
    pub am: u8,
    /// Current PM step (0..=31).
    pub pm_step: u8,
}

/// Read-only snapshot of Timers A and B (`$24`..=`$27`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TimerState {
    /// Timer A 10-bit reload value (`$24`/`$25`).
    pub a_reload: u16,
    /// Timer A current 10-bit counter.
    pub a_counter: u16,
    /// Whether Timer A is running (`$27` bit 0).
    pub a_running: bool,
    /// Whether Timer A overflow sets status bit 0 (`$27` bit 2).
    pub a_flag_enabled: bool,
    /// Timer A status flag (status bit 0).
    pub a_flag: bool,
    /// Timer B 8-bit reload value (`$26`).
    pub b_reload: u8,
    /// Timer B current 8-bit counter.
    pub b_counter: u8,
    /// Whether Timer B is running (`$27` bit 1).
    pub b_running: bool,
    /// Whether Timer B overflow sets status bit 1 (`$27` bit 3).
    pub b_flag_enabled: bool,
    /// Timer B status flag (status bit 1).
    pub b_flag: bool,
}
