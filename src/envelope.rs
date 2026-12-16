//! The envelope generator: one 10-bit attenuation per operator.
//!
//! The attenuation runs from 0 (full level) to 0x3FF. Each step is 4/256 of
//! an octave in amplitude, 0.094 dB, so TL's ×8 weighting gives the manual's
//! 0.75 dB per TL step. Behavior established by the manual and Nemesis's
//! hardware notes:
//!
//! - The generator updates once every three native samples (see
//!   [`crate::Opn2`]). A global counter picks which rates move on each update
//!   ([`crate::tables::eg_increment`]).
//! - The rate is `2R + Rks`, capped at 63, or 0 when R is 0. RR is widened to
//!   `2 * RR + 1`. `Rks = key code >> (3 - KS)`. Rates are recomputed on every
//!   update from the registers the operator has taken up, so a register
//!   change applies from the first update after it reaches the operator
//!   (see [`crate::timing`]).
//! - Attack moves exponentially toward 0, `att += (!att * inc) >> 4`, and
//!   ends at 0. An attack rate of 62 or 63 jumps straight to 0 when the attack
//!   begins. Raising it to 62 or 63 mid-attack stalls an ordinary attack.
//!   An SSG-EG loop still at or past its cycle limit restarts immediately.
//!   In that signed arithmetic the step takes `ceil((att + 1) * inc / 16)`
//!   off, at least 1 even at 0. An attack can sit at 0 for an update: a
//!   key-on that reaches a note still at full level, or a rate lowered on
//!   the sample after an instant attack, both before the turn to decay. The
//!   formula would carry it past 0, which no 10-bit attenuation holds, and
//!   no source consulted says what the chip does there. This model's
//!   choice: an attack at 0 has finished, and stays at 0 until it turns.
//! - Decay, sustain and release add the increment, capped at 0x3FF. At
//!   the next sample, a level in the last 16 codes goes to 0x3FF unless
//!   an attack takes it over. This happens even between rate updates.
//!   The external, aligned re-key probe in `tests/envelope_timing.rs`
//!   distinguishes this from clamping on the step or at the next update.
//! - Decay becomes sustain when the attenuation's top six bits equal SL's
//!   five-bit level shifted left by one (`att >> 4 == sustain_band << 1`),
//!   with SL 15 widened to 31 so its 3 dB bands end at 93 dB. That matches
//!   the lower 16-step half of each 32-step band (bit 4 clear). The
//!   transition is one-way and does not clamp.
//! - That test is an equality on the lower half-band, not a threshold
//!   (black-box measurement). Plain decay steps at most 8 an update, so
//!   from 0 it meets every 16-step lower half and turns where a threshold
//!   would. An SL written mid-decay to a band the attenuation has passed,
//!   or to the upper 16 steps (`bit 4` set) of its own band, is not met.
//!   Measured across SL 0..=14 at +1 attenuation per update (D1R 24, key
//!   code 0), decay turns to sustain across `SL * 32..=SL * 32 + 15` and
//!   decays past `SL * 32 + 16..=SL * 32 + 31`; SL 15's upper half
//!   (`0x3F0..=0x3FF`) overlaps the silence band (`0x3F0`), which clamps
//!   non-attack levels to `0x3FF` on the next sample regardless. Because
//!   SSG-EG multiplies decay steps by 4, alternating 16- and 32-step
//!   SSG-EG decays (rates 58–59) can jump from `16` to `48` and skip SL 1's
//!   lower half under this rule; that SSG-EG interaction is inferred from
//!   the 6-bit comparison rather than directly measured.
//! - Key-on and key-off act on whatever sample they reach the envelope,
//!   not only on updates. They arrive from `$28` through [`crate::key`].
//!
//! Black-box measurement fixes the order within a sample (see
//! [Timing](crate#timing)):
//!
//! 1. Outside attack, a sample without a key-on clamps attenuation to
//!    `0x3FF` at or above `0x3F0`. SSG-EG uses `0x200` during release,
//!    including the key-off sample after reflecting any inverted level.
//! 2. At most one phase turn on the state carried into the sample, on
//!    update and non-update samples alike: an attack at 0 turns to decay,
//!    else a decay matching SL turns to sustain. Turns do not chain within
//!    one sample, and a turn replaces any rate update on that sample.
//! 3. Otherwise, on an update sample, the rate update steps the
//!    attenuation, unless dropped by a key-on edge or by a key-off edge
//!    reaching an attack. A key-on keeps the attenuation the sample found,
//!    so a release cut short by a re-key steps only on the updates strictly
//!    between the two edges.
//! 4. The key edges.
//!
//! A key-off on an update sample therefore misses that update's release
//! step. From decay (when not at SL) or sustain it keeps the sample's D1R
//! or D2R step, and from attack it takes no step at all: the attack's step
//! needs the key held, and the release's waits for the edge. Black-box
//! measurement finds both. Key-offs landing at each place in the update
//! cycle on decaying and sustaining notes, at RR 0 and RR 15, keep that
//! sample's step. A key-off reaching channel 5's S1 while its attack ran
//! at rate 53 changed the output, against an attack step before the
//! release, only when it reached the envelope on an update sample; delayed
//! a sample or two, the same stream matched it exactly.
//!
//! An AR 31 key-on reaching the envelope on sample `K` leaves attack at 0
//! on `K`, turns attack to decay on `K + 1`, and at SL 0 turns decay to
//! sustain on `K + 2` (replacing any update on `K + 1` or `K + 2`). Its
//! first decay step therefore comes at the first update at least two
//! samples after `K`. At SL 0 it never takes a decay step, and its first
//! sustain step still comes at the second update from `K`, counting one on
//! `K` itself: measured on channel 1's S4, channel 4's S2 and channel 6's
//! S3, the first D2R step is heard at those exact updates for every D2R
//! from 8 to 31 and at all three places in the update cycle. Sweeping SL
//! writes across all 24 slots separates this from chained post-key turns:
//! an SL 1→15 write arriving the sample after an update enters band 1
//! prevents the turn to sustain, an SL 15→1 write arriving on a non-update
//! sample lets D2R step on the immediately following update, and an
//! SL 0→15 write arriving by `K + 2` keeps an instant-attack note decaying.
//!
//! SSG-EG (`$90` bit 3; bits 2-0 are ATT, ALT and HOLD) is in [`crate::ssg`].

use crate::tables::{MAX_ATTENUATION, eg_increment};

/// The attenuation bits below SL's five-bit level: each band is 32 steps,
/// 3 dB.
const SUSTAIN_BAND_SHIFT: u32 = 5;
/// The sustain comparison checks the top six attenuation bits against
/// `sustain_band << 1` (the lower 16-step half of the 32-step band, bit 4
/// clear).
const SUSTAIN_COMPARE_SHIFT: u32 = 4;
const SILENCE_BAND: u16 = 0x3F0;

/// The four ADSR phases.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Phase {
    Attack,
    Decay,
    Sustain,
    Release,
}

/// One operator's envelope registers. TL and AM enable, which the chip reads
/// later in a sample, are with DT and MUL (see [`crate::timing`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct EnvelopeRegisters {
    /// Key scale, `$50` bits 7-6.
    pub(crate) key_scale: u8,
    /// Attack rate, `$50` bits 4-0.
    pub(crate) attack_rate: u8,
    /// Decay (first decay) rate, `$60` bits 4-0.
    pub(crate) decay_rate: u8,
    /// Sustain (second decay) rate, `$70` bits 4-0.
    pub(crate) sustain_rate: u8,
    /// Sustain level, `$80` bits 7-4.
    pub(crate) sustain_level: u8,
    /// Release rate, `$80` bits 3-0.
    pub(crate) release_rate: u8,
    /// SSG-EG mode, `$90` bits 3-0.
    pub(crate) ssg: u8,
}

impl EnvelopeRegisters {
    /// SL as the five-bit level decay hands over to sustain at: the
    /// attenuation's top five bits. SL 15 is 31, the bottom band.
    #[inline]
    pub(crate) fn sustain_band(&self) -> u16 {
        match self.sustain_level & 15 {
            15 => MAX_ATTENUATION >> SUSTAIN_BAND_SHIFT,
            level => u16::from(level),
        }
    }

    /// The effective 6-bit rate for a phase at a key code.
    #[inline]
    pub(crate) fn rate(&self, phase: Phase, key_code: u8) -> u8 {
        let base = match phase {
            Phase::Attack => self.attack_rate & 31,
            Phase::Decay => self.decay_rate & 31,
            Phase::Sustain => self.sustain_rate & 31,
            Phase::Release => (self.release_rate & 15) * 2 + 1,
        };
        if base == 0 {
            return 0;
        }
        let key_scaling = (key_code & 31) >> (3 - (self.key_scale & 3));
        (base * 2 + key_scaling).min(63)
    }
}

/// The two fastest rates jump to full level on entering attack.
pub(crate) const INSTANT_ATTACK: u8 = 62;

/// The key edges a sample brings an operator.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct KeyEdges {
    /// A key-on among them.
    pub(crate) on: bool,
    /// A key-off among them.
    pub(crate) off: bool,
}

/// One operator's envelope state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Envelope {
    pub(crate) phase: Phase,
    pub(crate) attenuation: u16,
    /// Whether SSG-EG has toggled the output inversion away from ATT's
    /// starting value; see [`crate::ssg`].
    pub(crate) ssg_toggled: bool,
}

impl Default for Envelope {
    /// The power-on state: released and silent.
    fn default() -> Self {
        Envelope {
            phase: Phase::Release,
            attenuation: MAX_ATTENUATION,
            ssg_toggled: false,
        }
    }
}

impl Envelope {
    /// Enters the attack phase. Rates of 62 and 63 skip it at once.
    pub(crate) fn enter_attack(&mut self, registers: &EnvelopeRegisters, key_code: u8) {
        self.phase = Phase::Attack;
        if registers.rate(Phase::Attack, key_code) >= INSTANT_ATTACK {
            self.attenuation = 0;
        }
    }

    /// A key-on edge: attack begins from the current attenuation.
    pub(crate) fn key_on(&mut self, registers: &EnvelopeRegisters, key_code: u8) {
        self.ssg_toggled = false;
        self.enter_attack(registers, key_code);
    }

    /// Enter release after the current sample's phase and rate decisions.
    /// The SSG-EG step has already converted an inverted release level.
    pub(crate) fn key_off(&mut self) {
        self.phase = Phase::Release;
    }

    /// A sample's envelope work before its key edges. On every sample:
    ///
    /// 1. Apply the silence clamp outside attack unless a key-on arrives.
    ///    SSG-EG release uses the lower cycle limit.
    /// 2. At most one phase turn on the state entering this sample: an attack
    ///    at 0 turns to decay, else a decay at SL turns to sustain. A turn
    ///    replaces any rate step on that sample.
    /// 3. Otherwise, on an update sample (`eg_counter` is `Some`) unless
    ///    dropped by a key-on or by a key-off reaching an attack, the rate
    ///    update steps the attenuation.
    pub(crate) fn before_keys(
        &mut self,
        registers: &EnvelopeRegisters,
        key_code: u8,
        eg_counter: Option<u16>,
        edges: KeyEdges,
    ) {
        // A key-on can still retrace the last rate step inside the band.
        if !edges.on
            && self.phase != Phase::Attack
            && (self.attenuation >= SILENCE_BAND
                || crate::ssg::at_release_limit(self, registers, edges.off))
        {
            self.attenuation = MAX_ATTENUATION;
        }
        if self.phase == Phase::Attack && self.attenuation == 0 {
            self.phase = Phase::Decay;
            return;
        }
        if self.reached_sustain(registers) {
            self.phase = Phase::Sustain;
            return;
        }
        let dropped = edges.on || (edges.off && self.phase == Phase::Attack);
        if let Some(counter) = eg_counter.filter(|_| !dropped) {
            self.update(registers, key_code, counter);
        }
    }

    /// One sample with no key edge.
    #[cfg(test)]
    pub(crate) fn clock(
        &mut self,
        registers: &EnvelopeRegisters,
        key_code: u8,
        eg_counter: Option<u16>,
    ) {
        self.before_keys(registers, key_code, eg_counter, KeyEdges::default());
    }

    /// Whether a decay is at its sustain level: in the lower 16 steps of
    /// SL's 32-step band (top six bits equal `sustain_band << 1`, bit 4 clear).
    fn reached_sustain(&self, registers: &EnvelopeRegisters) -> bool {
        self.phase == Phase::Decay
            && self.attenuation >> SUSTAIN_COMPARE_SHIFT == registers.sustain_band() << 1
    }

    /// One envelope update, numbered `counter` by the global update counter:
    /// the step the phase's rate takes.
    fn update(&mut self, registers: &EnvelopeRegisters, key_code: u8, counter: u16) {
        let rate = registers.rate(self.phase, key_code);
        let step = eg_increment(rate, counter);
        if step == 0 {
            return;
        }
        if self.phase == Phase::Attack {
            if rate < INSTANT_ATTACK {
                self.attenuation = attack_step(self.attenuation, step);
            }
            return;
        }
        let step = match crate::ssg::decay_step(self, registers, step) {
            Some(step) => step,
            None => return,
        };
        self.attenuation = (self.attenuation + step).min(MAX_ATTENUATION);
    }

    /// Fast-path steady-state envelope step with precomputed effective rates,
    /// precomputed sustain comparison (`sustain_band << 1`), and SSG-EG off.
    /// Returns `true` if this operator still needs non-update-sample checks
    /// (`Attack`, `Decay`, or attenuation in `0x3F0..0x3FF`).
    #[inline]
    pub(crate) fn clock_settled_no_ssg_cached(
        &mut self,
        rates: [u8; 4],
        sustain_cmp: u16,
        eg_counter: Option<u16>,
    ) -> bool {
        match self.phase {
            Phase::Attack => {
                if self.attenuation == 0 {
                    self.phase = Phase::Decay;
                    return true;
                }
                if let Some(counter) = eg_counter {
                    let rate = rates[0];
                    if rate < INSTANT_ATTACK {
                        let step = eg_increment(rate, counter);
                        if step != 0 {
                            self.attenuation = attack_step(self.attenuation, step);
                        }
                    }
                }
                true
            }
            Phase::Decay => {
                if self.attenuation >= SILENCE_BAND {
                    self.attenuation = MAX_ATTENUATION;
                }
                if self.attenuation >> SUSTAIN_COMPARE_SHIFT == sustain_cmp {
                    self.phase = Phase::Sustain;
                    return self.attenuation >= SILENCE_BAND && self.attenuation < MAX_ATTENUATION;
                }
                if let Some(counter) = eg_counter {
                    let step = eg_increment(rates[1], counter);
                    if step != 0 {
                        self.attenuation =
                            (self.attenuation + u16::from(step)).min(MAX_ATTENUATION);
                    }
                }
                true
            }
            Phase::Sustain => {
                if self.attenuation >= SILENCE_BAND {
                    self.attenuation = MAX_ATTENUATION;
                    return false;
                }
                if let Some(counter) = eg_counter {
                    let step = eg_increment(rates[2], counter);
                    if step != 0 {
                        self.attenuation =
                            (self.attenuation + u16::from(step)).min(MAX_ATTENUATION);
                    }
                }
                self.attenuation >= SILENCE_BAND && self.attenuation < MAX_ATTENUATION
            }
            Phase::Release => {
                if self.attenuation >= SILENCE_BAND {
                    self.attenuation = MAX_ATTENUATION;
                    return false;
                }
                if let Some(counter) = eg_counter {
                    let step = eg_increment(rates[3], counter);
                    if step != 0 {
                        self.attenuation =
                            (self.attenuation + u16::from(step)).min(MAX_ATTENUATION);
                    }
                }
                self.attenuation >= SILENCE_BAND && self.attenuation < MAX_ATTENUATION
            }
        }
    }

    /// Whether a non-SSG operator needs envelope checks on non-update samples.
    #[inline]
    pub(crate) fn needs_non_update_check(&self) -> bool {
        matches!(self.phase, Phase::Attack | Phase::Decay)
            || (self.attenuation >= SILENCE_BAND && self.attenuation < MAX_ATTENUATION)
    }

    /// The attenuation this envelope feeds the operator, before TL and AM.
    #[inline]
    pub(crate) fn output(&self, registers: &EnvelopeRegisters) -> u16 {
        if crate::ssg::output_inverted(self, registers) {
            crate::ssg::invert(self.attenuation)
        } else {
            self.attenuation
        }
    }
}

/// One attack update's attenuation from `attenuation` with the rate's
/// `step`: `att += (!att * inc) >> 4`, which takes
/// `ceil((att + 1) * inc / 16)` off and ends at 0, full level.
#[inline]
fn attack_step(attenuation: u16, step: u8) -> u16 {
    let fall = ((attenuation + 1) * u16::from(step)).div_ceil(16);
    attenuation.saturating_sub(fall)
}

/// The full attenuation an operator's output is scaled by: the envelope,
/// then `TL << 3`, then the channel's AM if the operator takes it, capped at
/// 0x3FF.
#[inline]
pub(crate) fn total_attenuation(envelope: u16, total_level: u8, am_enabled: bool, am: u16) -> u16 {
    let total_level = u16::from(total_level & 0x7F) << 3;
    let am = if am_enabled { am } else { 0 };
    (envelope + total_level + am).min(MAX_ATTENUATION)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tables::EG_COUNTER_MASK;

    fn registers() -> EnvelopeRegisters {
        EnvelopeRegisters {
            attack_rate: 31,
            release_rate: 15,
            ..EnvelopeRegisters::default()
        }
    }

    /// Runs updates from `start` until `done`, returning how many it took.
    fn updates_until(
        envelope: &mut Envelope,
        registers: &EnvelopeRegisters,
        start: u16,
        done: impl Fn(&Envelope) -> bool,
    ) -> u32 {
        let mut counter = start;
        let mut count = 0;
        while !done(envelope) {
            envelope.clock(registers, 0, Some(counter));
            counter = (counter + 1) & EG_COUNTER_MASK;
            count += 1;
            assert!(count < 1 << 24, "the envelope never finished");
        }
        count
    }

    #[test]
    fn rates_follow_the_manual_formula() {
        let mut registers = registers();
        registers.key_scale = 3;
        assert_eq!(registers.rate(Phase::Attack, 31), 63, "capped at 63");
        assert_eq!(
            registers.rate(Phase::Decay, 31),
            0,
            "R = 0 ignores key scaling"
        );
        assert_eq!(
            registers.rate(Phase::Release, 0),
            62,
            "RR 15 widens to R = 31"
        );
        registers.release_rate = 0;
        assert_eq!(
            registers.rate(Phase::Release, 0),
            2,
            "release never has rate 0"
        );
        registers.decay_rate = 10;
        for (key_scale, expected) in [(0, 20 + 2), (1, 20 + 4), (2, 20 + 9), (3, 20 + 19)] {
            registers.key_scale = key_scale;
            assert_eq!(registers.rate(Phase::Decay, 19), expected, "KS {key_scale}");
        }
    }

    #[test]
    fn sustain_level_steps_are_three_db_and_fifteen_is_the_bottom_band() {
        let mut registers = registers();
        for level in 0..15u8 {
            registers.sustain_level = level;
            assert_eq!(registers.sustain_band(), u16::from(level));
        }
        registers.sustain_level = 15;
        assert_eq!(registers.sustain_band(), 31);
        assert_eq!(MAX_ATTENUATION >> SUSTAIN_BAND_SHIFT, 31);
    }

    #[test]
    fn a_decay_from_zero_meets_sl_where_a_threshold_would() {
        // A decay steps at most 8 an update, 32 with SSG-EG, so from 0 it
        // enters every 32-step band in turn: the equality with SL's band
        // turns it on the update that first takes it to SL << 5 or more,
        // inside the band, where a threshold at the band's start would.
        for sustain_level in 0..16u8 {
            for decay_rate in [4, 16, 24, 28, 31] {
                for ssg in [0, 8] {
                    let registers = EnvelopeRegisters {
                        decay_rate,
                        sustain_level,
                        ssg,
                        ..registers()
                    };
                    let band = registers.sustain_band();
                    let floor = band << SUSTAIN_BAND_SHIFT;
                    if ssg != 0 && floor >= 0x200 {
                        // An SSG-EG decay stops at 0x200.
                        continue;
                    }
                    let name = format!("SL {sustain_level}, D1R {decay_rate}, SSG {ssg}");
                    let mut envelope = Envelope {
                        phase: Phase::Decay,
                        attenuation: 0,
                        ssg_toggled: false,
                    };
                    let mut counter = 1;
                    loop {
                        envelope.clock(&registers, 3, Some(counter));
                        envelope.clock(&registers, 3, None);
                        counter = (counter + 1) & EG_COUNTER_MASK;
                        if envelope.phase != Phase::Decay {
                            break;
                        }
                        assert!(envelope.attenuation < floor, "{name}: decayed past SL");
                    }
                    assert_eq!(envelope.phase, Phase::Sustain, "{name}");
                    assert_eq!(
                        envelope.attenuation >> SUSTAIN_BAND_SHIFT,
                        band,
                        "{name}: turned in SL's band"
                    );
                }
            }
        }
    }

    #[test]
    fn a_sustain_level_lowered_past_the_decay_is_never_met() {
        // SL 1 written once the decay is in band 3: it decays on at D1R to
        // the floor and never turns. Raised ahead of it instead, SL turns it
        // as usual.
        let registers = EnvelopeRegisters {
            decay_rate: 31,
            sustain_rate: 8,
            sustain_level: 1,
            ..registers()
        };
        let mut envelope = Envelope {
            phase: Phase::Decay,
            attenuation: 100,
            ssg_toggled: false,
        };
        let mut levels = Vec::new();
        for counter in 1..200 {
            envelope.clock(&registers, 0, Some(counter));
            levels.push(envelope.attenuation);
            assert_eq!(envelope.phase, Phase::Decay, "update {counter}");
        }
        let steps: Vec<u16> = levels.windows(2).map(|pair| pair[1] - pair[0]).collect();
        assert!(steps[..100].iter().all(|&step| step == 8), "D1R 31's steps");
        assert_eq!(envelope.attenuation, MAX_ATTENUATION);

        let raised = EnvelopeRegisters {
            sustain_level: 5,
            ..registers
        };
        let mut envelope = Envelope {
            phase: Phase::Decay,
            attenuation: 100,
            ssg_toggled: false,
        };
        let mut counter = 1;
        while envelope.phase == Phase::Decay {
            envelope.clock(&raised, 0, Some(counter));
            counter += 1;
        }
        assert_eq!(envelope.attenuation, 164, "turned on entering band 5");
    }

    #[test]
    fn fastest_attack_is_instant_and_slow_attack_is_exponential() {
        let mut registers = registers();
        let mut envelope = Envelope::default();
        envelope.key_on(&registers, 0);
        assert_eq!(envelope.attenuation, 0);

        registers.attack_rate = 15;
        let mut envelope = Envelope::default();
        envelope.key_on(&registers, 0);
        assert_eq!(envelope.attenuation, 0x3FF);
        let mut levels = vec![envelope.attenuation];
        let mut counter = 0;
        while envelope.attenuation > 0 {
            envelope.clock(&registers, 0, Some(counter));
            counter = (counter + 1) & EG_COUNTER_MASK;
            if levels.last() != Some(&envelope.attenuation) {
                levels.push(envelope.attenuation);
            }
        }
        let falls: Vec<u16> = levels.windows(2).map(|pair| pair[0] - pair[1]).collect();
        assert!(
            falls.first() > falls.last(),
            "attack slows as it nears full level"
        );
    }

    #[test]
    fn the_attack_step_is_the_notes_formula_until_it_ends_at_zero() {
        for attenuation in 0..=MAX_ATTENUATION {
            for step in [1u8, 2, 4, 8] {
                let current = i32::from(attenuation);
                let formula = current + ((!current * i32::from(step)) >> 4);
                let expected = u16::try_from(formula).unwrap_or(0);
                assert_eq!(attack_step(attenuation, step), expected, "{attenuation}");
                assert_eq!(formula < 0, attenuation == 0, "{attenuation}, {step}");
            }
        }
    }

    #[test]
    fn attack_never_undershoots_full_level_at_any_rate_or_update() {
        // Every rate, every update of the global counter, from every
        // attenuation: an attack moves toward 0, never past it, and one at 0
        // stays there and turns to decay, and at SL 0 on to sustain.
        for rate in 0..64u8 {
            let registers = EnvelopeRegisters {
                attack_rate: rate / 2,
                key_scale: 3,
                ..registers()
            };
            let key_code = rate % 2;
            for counter in 0..=EG_COUNTER_MASK {
                for attenuation in [0, 1, 2, 15, 16, 17, 0x200, MAX_ATTENUATION] {
                    let mut envelope = Envelope {
                        phase: Phase::Attack,
                        attenuation,
                        ssg_toggled: false,
                    };
                    envelope.clock(&registers, key_code, Some(counter));
                    assert!(
                        envelope.attenuation <= attenuation,
                        "rate {rate}, update {counter}, from {attenuation}"
                    );
                    if attenuation == 0 {
                        assert_eq!(envelope.phase, Phase::Decay, "rate {rate}");
                        envelope.clock(&registers, key_code, None);
                        assert_eq!(envelope.phase, Phase::Sustain, "rate {rate}");
                    }
                }
            }
        }
    }

    #[test]
    fn raising_the_attack_rate_mid_attack_stalls_it() {
        let mut registers = registers();
        registers.attack_rate = 10;
        let mut envelope = Envelope::default();
        envelope.key_on(&registers, 0);
        registers.attack_rate = 31;
        for counter in 0..4096 {
            envelope.clock(&registers, 0, Some(counter));
        }
        assert_eq!(
            envelope.attenuation, 0x3FF,
            "Nemesis's notes: the attack stalls"
        );
    }

    #[test]
    fn decay_overshoots_sustain_level_without_clamping() {
        let mut registers = registers();
        registers.decay_rate = 31;
        registers.sustain_level = 1;
        let mut envelope = Envelope::default();
        envelope.key_on(&registers, 0);
        envelope.clock(&registers, 0, Some(0));
        envelope.attenuation = 30;
        envelope.clock(&registers, 0, Some(0));
        assert_eq!(envelope.attenuation, 38);
        envelope.clock(&registers, 0, Some(0));
        assert_eq!(envelope.phase, Phase::Sustain);
        assert_eq!(
            envelope.attenuation, 38,
            "sustain rate 0 holds where decay overshot"
        );
        registers.sustain_level = 4;
        envelope.clock(&registers, 0, Some(0));
        assert_eq!(
            envelope.phase,
            Phase::Sustain,
            "decay to sustain is one-way"
        );
    }

    #[test]
    fn phase_turns_are_non_chained_and_run_on_non_update_samples_too() {
        // Each sample runs at most one turn (before any rate step), on
        // update and non-update samples alike.
        let registers = EnvelopeRegisters {
            decay_rate: 31,
            sustain_rate: 31,
            ..registers()
        };
        let mut envelope = Envelope::default();
        envelope.key_on(&registers, 0);
        envelope.clock(&registers, 0, None);
        assert_eq!((envelope.phase, envelope.attenuation), (Phase::Decay, 0));
        envelope.clock(&registers, 0, None);
        assert_eq!((envelope.phase, envelope.attenuation), (Phase::Sustain, 0));
        envelope.clock(&registers, 0, Some(1));
        assert_eq!(envelope.attenuation, 8, "sustain steps from the next");

        // On update samples, turns still do not chain and replace the update.
        let mut envelope = Envelope::default();
        envelope.key_on(&registers, 0);
        envelope.clock(&registers, 0, Some(0));
        assert_eq!((envelope.phase, envelope.attenuation), (Phase::Decay, 0));
        envelope.clock(&registers, 0, Some(1));
        assert_eq!((envelope.phase, envelope.attenuation), (Phase::Sustain, 0));
        envelope.clock(&registers, 0, Some(2));
        assert_eq!(envelope.attenuation, 8);
    }

    #[test]
    fn a_decay_reaching_sustain_level_on_an_update_turns_on_the_next_sample() {
        let registers = EnvelopeRegisters {
            decay_rate: 31,
            sustain_rate: 31,
            sustain_level: 1,
            ..registers()
        };
        let mut envelope = Envelope {
            phase: Phase::Decay,
            attenuation: 24,
            ssg_toggled: false,
        };
        envelope.clock(&registers, 0, Some(0));
        assert_eq!((envelope.phase, envelope.attenuation), (Phase::Decay, 32));
        envelope.clock(&registers, 0, None);
        assert_eq!((envelope.phase, envelope.attenuation), (Phase::Sustain, 32));
        envelope.clock(&registers, 0, Some(1));
        assert_eq!(envelope.attenuation, 40, "sustain steps on the next");
    }

    #[test]
    fn the_silence_band_is_tested_on_samples_between_updates() {
        let regs = EnvelopeRegisters {
            attack_rate: 14,
            decay_rate: 0,
            sustain_rate: 0,
            ..registers()
        };
        for level in 0x3e0..=0x3ff {
            for phase in [Phase::Decay, Phase::Sustain, Phase::Release, Phase::Attack] {
                for on in [false, true] {
                    let mut envelope = Envelope {
                        phase,
                        attenuation: level,
                        ssg_toggled: false,
                    };
                    envelope.before_keys(&regs, 0, None, KeyEdges { on, off: false });
                    if on {
                        envelope.key_on(&regs, 0);
                    }
                    let silent = level >= 1008 && phase != Phase::Attack && !on;
                    let want = if silent { MAX_ATTENUATION } else { level };
                    assert_eq!(envelope.attenuation, want, "{phase:?} at {level}, on={on}");
                }
            }
        }
    }

    #[test]
    fn the_step_into_the_silence_band_can_still_be_retraced() {
        let regs = EnvelopeRegisters {
            attack_rate: 14,
            release_rate: 15,
            ..registers()
        };
        let mut envelope = Envelope {
            phase: Phase::Release,
            attenuation: 1000,
            ssg_toggled: false,
        };
        envelope.clock(&regs, 0, Some(1));
        assert_eq!(envelope.attenuation, 1008);
        let mut early = envelope;
        early.before_keys(
            &regs,
            0,
            None,
            KeyEdges {
                on: true,
                off: false,
            },
        );
        early.key_on(&regs, 0);
        assert_eq!(early.attenuation, 1008);
        early.clock(&regs, 0, None);
        assert_eq!(early.attenuation, 1008, "a slow attack keeps the level");
        envelope.clock(&regs, 0, None);
        assert_eq!(envelope.attenuation, MAX_ATTENUATION);
    }

    #[test]
    fn full_decay_at_the_top_rate_hits_the_silence_band_on_update_126() {
        // D1R 31 takes 124 updates to SL 15. D2R 31 adds eight on
        // each of the next two. The next sample has no rate update.
        let mut registers = registers();
        registers.decay_rate = 31;
        registers.sustain_rate = 31;
        registers.sustain_level = 15;
        registers.key_scale = 3;
        let mut envelope = Envelope {
            phase: Phase::Decay,
            attenuation: 0,
            ssg_toggled: false,
        };
        let count = updates_until(&mut envelope, &registers, 0, |e| e.phase == Phase::Sustain);
        assert_eq!((count, envelope.attenuation), (125, 992));
        envelope.clock(&registers, 0, Some(124));
        assert_eq!(envelope.attenuation, 1000);
        envelope.clock(&registers, 0, Some(125));
        assert_eq!(envelope.attenuation, 1008);
        envelope.clock(&registers, 0, None);
        assert_eq!(envelope.attenuation, MAX_ATTENUATION);
        for counter in [126, 127] {
            envelope.clock(&registers, 0, Some(counter));
            assert_eq!(envelope.attenuation, MAX_ATTENUATION);
        }
    }

    #[test]
    fn four_rate_steps_halve_the_decay_time() {
        let decay_time = |decay_rate: u8| {
            let mut registers = registers();
            registers.decay_rate = decay_rate;
            registers.sustain_level = 15;
            let mut envelope = Envelope {
                phase: Phase::Decay,
                attenuation: 0,
                ssg_toggled: false,
            };
            updates_until(&mut envelope, &registers, 1, |e| e.attenuation >= 0x200)
        };
        for decay_rate in [6u8, 10, 14, 18, 22] {
            let ratio = f64::from(decay_time(decay_rate)) / f64::from(decay_time(decay_rate + 2));
            assert!(
                (ratio - 2.0).abs() < 0.05,
                "D1R {decay_rate}: ratio {ratio}"
            );
        }
    }

    #[test]
    fn release_reaches_the_floor_and_stays() {
        let registers = registers();
        let mut envelope = Envelope::default();
        envelope.key_on(&registers, 0);
        envelope.key_off();
        assert_eq!(envelope.phase, Phase::Release);
        updates_until(&mut envelope, &registers, 0, |e| {
            e.attenuation == MAX_ATTENUATION
        });
        envelope.clock(&registers, 0, Some(0));
        assert_eq!(envelope.attenuation, MAX_ATTENUATION);
    }

    #[test]
    fn total_level_and_am_add_after_the_envelope() {
        assert_eq!(total_attenuation(0, 1, false, 100), 8);
        assert_eq!(total_attenuation(0, 1, true, 100), 108);
        assert_eq!(total_attenuation(0, 127, true, 0), 1016);
        assert_eq!(total_attenuation(500, 127, true, 126), MAX_ATTENUATION);
    }

    #[test]
    fn sustain_comparison_matches_only_the_lower_half_of_each_sl_band() {
        for sustain_level in 0..16u8 {
            let registers = EnvelopeRegisters {
                sustain_level,
                ..registers()
            };
            let base = registers.sustain_band() << SUSTAIN_BAND_SHIFT;
            for offset in 0..32u16 {
                let envelope = Envelope {
                    phase: Phase::Decay,
                    attenuation: base + offset,
                    ssg_toggled: false,
                };
                assert_eq!(
                    envelope.reached_sustain(&registers),
                    offset < 16,
                    "SL {sustain_level} offset {offset}"
                );
            }
        }
    }

    #[test]
    fn key_off_on_update_skips_d1r_in_sustain_lower_half_but_steps_in_upper_half() {
        // At SL 1, band 1 is 32..=63: lower half 32..=47 matches SL and turns
        // Decay -> Sustain instead of stepping D1R before key-off; upper half
        // 48..=63 does not match SL, so D1R steps before key-off enters Release.
        let regs = EnvelopeRegisters {
            decay_rate: 31,
            sustain_level: 1,
            release_rate: 0,
            ..registers()
        };
        let key_off = KeyEdges {
            on: false,
            off: true,
        };
        for (start, expected_att) in [(32, 32), (47, 47), (48, 56), (63, 71)] {
            let mut env = Envelope {
                phase: Phase::Decay,
                attenuation: start,
                ssg_toggled: false,
            };
            env.before_keys(&regs, 0, Some(0), key_off);
            env.key_off();
            assert_eq!(
                (env.phase, env.attenuation),
                (Phase::Release, expected_att),
                "start attenuation {start}"
            );
        }
    }

    #[test]
    fn ssg_fast_alternating_steps_can_skip_a_sustain_lower_half_band() {
        // Inferred consequence of the 6-bit comparison `att >> 4 == band << 1`:
        // D1R 29 at key code 0 is rate 58 (pattern [8, 4, 8, 4, ...]), whose
        // 4x SSG-EG steps are [32, 16, 32, 16, ...]. Starting on an odd
        // update steps 0 -> 16 -> 48, skipping SL 1's lower half (32..=47).
        // Starting on an even update steps 0 -> 32 and catches SL 1.
        let ssg_regs = EnvelopeRegisters {
            decay_rate: 29,
            sustain_rate: 0,
            sustain_level: 1,
            ssg: 0x09,
            ..registers()
        };
        let mut odd = Envelope {
            phase: Phase::Decay,
            attenuation: 0,
            ssg_toggled: false,
        };
        odd.clock(&ssg_regs, 0, Some(1));
        assert_eq!(odd.attenuation, 16);
        odd.clock(&ssg_regs, 0, None);
        odd.clock(&ssg_regs, 0, Some(2));
        assert_eq!(odd.attenuation, 48);
        odd.clock(&ssg_regs, 0, None);
        assert_eq!(odd.phase, Phase::Decay, "48 is in SL 1's upper half");

        let mut even = Envelope {
            phase: Phase::Decay,
            attenuation: 0,
            ssg_toggled: false,
        };
        even.clock(&ssg_regs, 0, Some(0));
        assert_eq!(even.attenuation, 32);
        even.clock(&ssg_regs, 0, None);
        assert_eq!(even.phase, Phase::Sustain, "32 is in SL 1's lower half");
    }

    #[test]
    fn ssg_loop_restart_at_sl_0_consumes_next_update_for_sustain_turn() {
        // An SSG-EG loop restart on U+1 enters Attack(0) without chaining into
        // before_keys on U+1: Attack -> Decay runs on U+2 (non-update), Decay ->
        // Sustain runs on U+3 (replacing that update), and D2R steps on U+6.
        let regs = EnvelopeRegisters {
            attack_rate: 31,
            decay_rate: 24,
            sustain_rate: 31,
            sustain_level: 0,
            ssg: 0x08,
            ..registers()
        };
        let mut env = Envelope {
            phase: Phase::Decay,
            attenuation: 0x200,
            ssg_toggled: false,
        };
        // U+1: SSG-EG restarts into Attack(0); before_keys is skipped on this sample.
        let ssg = crate::ssg::step(
            &mut env,
            &regs,
            0,
            crate::key::KeyState::On,
            KeyEdges::default(),
        );
        assert_eq!(ssg, crate::ssg::Step::RestartEnvelopeAndPhase);
        assert_eq!((env.phase, env.attenuation), (Phase::Attack, 0));
        // U+2 (non-update): Attack -> Decay.
        env.clock(&regs, 0, None);
        assert_eq!((env.phase, env.attenuation), (Phase::Decay, 0));
        // U+3 (update): Decay -> Sustain at SL 0, replacing the update.
        env.clock(&regs, 0, Some(1));
        assert_eq!((env.phase, env.attenuation), (Phase::Sustain, 0));
        // U+6 (next update): first SSG-EG 4x D2R 31 step.
        env.clock(&regs, 0, Some(2));
        assert_eq!(env.attenuation, 32, "SSG-EG 4x D2R 31 step on U+6");
    }
}
