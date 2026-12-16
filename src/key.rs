//! The `$28` key path: each operator's key-on and key-off edges on their way
//! from the register to its envelope.
//!
//! **Latency (black-box measurement).** Writes landing on a sample boundary
//! were timed to the first native sample they change. A key edge reaches
//! S2-S4's envelopes 2 samples after its `$28` write on channels 1 and 2 and
//! 1 sample after it on channels 3-6 (see [`crate::timing`]). S1 takes one
//! sample more, for key-on and key-off alike, as it does for every input
//! (see [`crate::channel`]). The output latch adds a sample on top. Nemesis's
//! notes say only that key-on is processed every sample, not every third,
//! and the forum thread leaves any S1-versus-S2-S4 order unestablished for
//! the YM2612, so this model takes every delay from the measurement.
//!
//! **Edges, not levels.** The line carries every edge written, in order, so
//! a key-off and a key-on written between the same two samples still reach
//! the envelope as a release followed by a new attack. Sampling the register
//! once per sample would lose that retrigger. An operator sees at most two
//! edges in one sample: the first, and its reversal. A third edge written
//! between the same two samples cancels the second, which keeps the line
//! short and leaves the envelope in the register's final state.
//!
//! **KS/AR and key code riding a key-on.** A `$28` written right after `$50`
//! or a paired pitch write on one boundary carries that KS/AR or key code
//! with its key-on edge, for the slots whose key edge would otherwise arrive
//! before the rate registers or envelope key code do (see [`crate::timing`]).

use crate::timing::{Delay, MAX_KEY_DELAY};

/// The key level between samples. A coincident SSG-EG restart can hold
/// the envelope in attack for one sample after the key goes low.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum KeyState {
    #[default]
    Off,
    On,
    PendingRelease,
}

/// The edges one sample delivers to one operator, in order.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Edges {
    #[default]
    None,
    /// A single edge to the given key state.
    One(bool),
    /// An edge to the given key state, then one back.
    Pair(bool),
}

impl Edges {
    /// The edges with one more appended, as long as the result is at most a
    /// pair. A third edge cancels the second.
    fn then(self, on: bool) -> Edges {
        match self {
            Edges::None => Edges::One(on),
            Edges::One(first) => Edges::Pair(first),
            Edges::Pair(first) => Edges::One(first),
        }
    }

    /// The key states the edges lead through, in order.
    pub(crate) fn states(self) -> impl Iterator<Item = bool> + Clone {
        let (states, count) = match self {
            Edges::None => ([false; 2], 0),
            Edges::One(on) => ([on, on], 1),
            Edges::Pair(first) => ([first, !first], 2),
        };
        states.into_iter().take(count)
    }
}

/// KS and AR from a `$50` write carried by a same-boundary `$28` key-on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct AttackWrite {
    pub(crate) key_scale: u8,
    pub(crate) attack_rate: u8,
}

/// What one boundary's `$28` writes send one operator.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Written {
    pub(crate) edges: Edges,
    /// The KS and AR a key-on edge among them carries.
    pub(crate) attack: Option<AttackWrite>,
    /// The key code from a same-boundary paired pitch write a key-on edge carries.
    pub(crate) key_code: Option<u8>,
}

/// What the envelope sees of `$28` in one sample.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct KeyInput {
    /// The edges reaching it this sample, in order.
    pub(crate) edges: Edges,
    /// The key state they leave, held until the next edge.
    pub(crate) level: bool,
    /// The KS and AR written right before the `$28` that made a key-on edge
    /// among them, on that write's boundary, for the key-on to start with.
    pub(crate) attack: Option<AttackWrite>,
    /// The key code committed by a paired pitch write right before the `$28`
    /// that made a key-on edge among them, on that write's boundary.
    pub(crate) key_code: Option<u8>,
}

impl KeyInput {
    /// A steady key state with no edge this sample.
    #[cfg(test)]
    pub(crate) fn held(level: bool) -> Self {
        KeyInput {
            edges: Edges::None,
            level,
            attack: None,
            key_code: None,
        }
    }

    /// Edges arriving this sample, carrying no `$50` or paired pitch write.
    #[cfg(test)]
    pub(crate) fn edges(edges: Edges, level: bool) -> Self {
        KeyInput {
            edges,
            level,
            attack: None,
            key_code: None,
        }
    }
}

/// One operator's `$28` bit and the edges still on their way.
#[derive(Clone, Copy, Debug)]
pub(crate) struct KeyLine {
    /// The bit as last written.
    pub(crate) register: bool,
    /// The bit as the envelope has it.
    pub(crate) delivered: bool,
    /// What `$28` wrote since the last sample.
    pub(crate) written: Written,
    /// What earlier boundaries wrote, on its way to the envelope.
    pub(crate) line: Delay<Written, MAX_KEY_DELAY>,
}

impl KeyLine {
    /// A line that delivers each edge `delay` samples after its write.
    pub(crate) fn new(delay: usize) -> Self {
        KeyLine {
            register: false,
            delivered: false,
            written: Written::default(),
            line: Delay::new(delay),
        }
    }

    /// The bit as last written to `$28`.
    pub(crate) fn register(&self) -> bool {
        self.register
    }

    /// A `$28` write of this operator's bit. `attack` is a `$50` KS/AR written
    /// before it on this boundary, and `key_code` is a paired pitch write's
    /// key code written before it on this boundary, which a key-on edge carries.
    pub(crate) fn write(&mut self, on: bool, attack: Option<AttackWrite>, key_code: Option<u8>) {
        if on != self.register {
            self.register = on;
            self.written.edges = self.written.edges.then(on);
            if on {
                self.written.attack = attack;
                self.written.key_code = key_code;
            } else if self.written.edges == Edges::One(false) {
                self.written.attack = None;
                self.written.key_code = None;
            }
        }
    }

    /// Advances one sample and returns what reaches the envelope.
    pub(crate) fn clock(&mut self) -> KeyInput {
        let Written {
            edges,
            attack,
            key_code,
        } = self.line.push(core::mem::take(&mut self.written));
        if let Some(last) = edges.states().last() {
            self.delivered = last;
        }
        KeyInput {
            edges,
            level: self.delivered,
            attack,
            key_code,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Clocks a line `samples` times and returns what each sample delivered.
    fn run(line: &mut KeyLine, samples: usize) -> Vec<KeyInput> {
        (0..samples).map(|_| line.clock()).collect()
    }

    /// The sample at which each edge arrives.
    fn arrivals(inputs: &[KeyInput]) -> Vec<(usize, Edges)> {
        inputs
            .iter()
            .enumerate()
            .filter(|(_, input)| input.edges != Edges::None)
            .map(|(sample, input)| (sample, input.edges))
            .collect()
    }

    #[test]
    fn both_edges_take_the_lines_delay() {
        for delay in 1..=MAX_KEY_DELAY {
            let mut line = KeyLine::new(delay);
            line.write(true, None, None);
            let inputs = run(&mut line, 6);
            assert_eq!(arrivals(&inputs), [(delay, Edges::One(true))]);
            assert!(inputs[..delay].iter().all(|input| !input.level));
            assert!(inputs[delay..].iter().all(|input| input.level));
            line.write(false, None, None);
            assert_eq!(arrivals(&run(&mut line, 6)), [(delay, Edges::One(false))]);
        }
    }

    #[test]
    fn rewriting_the_same_state_is_no_edge() {
        let mut line = KeyLine::new(2);
        line.write(false, None, None);
        line.write(true, None, None);
        line.write(true, None, None);
        assert_eq!(arrivals(&run(&mut line, 6)), [(2, Edges::One(true))]);
    }

    #[test]
    fn off_then_on_between_samples_retriggers() {
        let mut line = KeyLine::new(3);
        line.write(true, None, None);
        run(&mut line, 4);
        line.write(false, None, None);
        line.write(true, None, None);
        let inputs = run(&mut line, 6);
        assert_eq!(arrivals(&inputs), [(3, Edges::Pair(false))]);
        assert!(inputs.last().expect("ran").level);
    }

    #[test]
    fn on_then_off_between_samples_never_sticks() {
        let mut line = KeyLine::new(3);
        line.write(true, None, None);
        line.write(false, None, None);
        let inputs = run(&mut line, 6);
        assert_eq!(arrivals(&inputs), [(3, Edges::Pair(true))]);
        assert!(inputs.iter().all(|input| !input.level));
    }

    #[test]
    fn edges_a_sample_apart_arrive_a_sample_apart() {
        let mut line = KeyLine::new(3);
        line.write(true, None, None);
        line.clock();
        line.write(false, None, None);
        let inputs = run(&mut line, 6);
        assert_eq!(
            arrivals(&inputs),
            [(2, Edges::One(true)), (3, Edges::One(false))]
        );
        assert!(!inputs.last().expect("ran").level);
    }

    #[test]
    fn a_third_edge_in_one_sample_cancels_the_second() {
        let mut line = KeyLine::new(2);
        for on in [true, false, true] {
            line.write(on, None, None);
        }
        assert_eq!(arrivals(&run(&mut line, 4)), [(2, Edges::One(true))]);
        for on in [false, true, false, true] {
            line.write(on, None, None);
        }
        assert_eq!(arrivals(&run(&mut line, 4)), [(2, Edges::Pair(false))]);
    }

    #[test]
    fn only_a_key_on_edge_carries_the_ar_written_before_it() {
        let mut line = KeyLine::new(1);
        let fast = AttackWrite {
            key_scale: 3,
            attack_rate: 31,
        };
        let mid = AttackWrite {
            key_scale: 0,
            attack_rate: 20,
        };
        let slow = AttackWrite {
            key_scale: 2,
            attack_rate: 7,
        };
        line.write(true, Some(fast), Some(29));
        let carried: Vec<_> = run(&mut line, 3)
            .iter()
            .map(|input| (input.attack, input.key_code))
            .collect();
        assert_eq!(
            carried,
            [(None, None), (Some(fast), Some(29)), (None, None)]
        );
        line.write(true, Some(mid), Some(5));
        line.write(false, Some(mid), Some(5));
        line.write(false, Some(mid), Some(5));
        assert!(
            run(&mut line, 3)
                .iter()
                .all(|input| input.attack.is_none() && input.key_code.is_none()),
            "a rewrite and a key-off carry nothing"
        );
        // Same-boundary on -> off keeps the key-on's carry.
        line.write(true, Some(mid), Some(14));
        line.write(false, Some(slow), Some(3));
        let pair = run(&mut line, 3);
        assert_eq!(pair[1].edges, Edges::Pair(true));
        assert_eq!((pair[1].attack, pair[1].key_code), (Some(mid), Some(14)));
        // A third edge on -> off -> on replaces prior carry even with None.
        line.write(true, Some(fast), Some(29));
        line.write(false, None, None);
        line.write(true, None, None);
        let replaced = run(&mut line, 3);
        assert_eq!(replaced[1].edges, Edges::One(true));
        assert_eq!((replaced[1].attack, replaced[1].key_code), (None, None));
        // A re-key (off -> on) carries the new key-on's values.
        line.write(false, Some(fast), Some(1));
        line.write(true, Some(slow), Some(27));
        let rekey = run(&mut line, 3);
        assert_eq!(rekey[1].edges, Edges::Pair(false));
        assert_eq!(
            (rekey[1].attack, rekey[1].key_code),
            (Some(slow), Some(27)),
            "a re-key carries it"
        );
        // A third edge off -> on -> off cancels the key-on and clears carry.
        line.write(false, None, None);
        line.write(true, Some(fast), Some(29));
        line.write(false, None, None);
        let cancelled = run(&mut line, 3);
        assert_eq!(cancelled[1].edges, Edges::One(false));
        assert_eq!((cancelled[1].attack, cancelled[1].key_code), (None, None));
    }

    #[test]
    fn any_write_pattern_ends_in_the_register_state() {
        // A fixed pseudo-random pattern of writes and samples: once the line
        // drains, the envelope holds whatever `$28` last said.
        let mut seed = 0x2545_F491_u32;
        let mut next = move || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed
        };
        for delay in 1..=MAX_KEY_DELAY {
            let mut line = KeyLine::new(delay);
            for _ in 0..20_000 {
                let roll = next();
                if roll & 3 == 0 {
                    line.clock();
                } else {
                    line.write(roll & 4 != 0, None, None);
                }
                if roll & 0xF00 == 0 {
                    let drained = run(&mut line, delay + 1);
                    let level = drained.last().expect("ran").level;
                    assert_eq!(level, line.register(), "delay {delay}");
                }
            }
        }
    }
}
