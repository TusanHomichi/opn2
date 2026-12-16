//! Timers A and B (`$24`..=`$27`) and the status flags they raise.
//!
//! From the manual's timer section, at one tick per native sample
//! (144 master clocks):
//!
//! - Timer A is 10 bits. It counts up from NA once per sample and overflows
//!   at 1024, so its period is `1024 - NA` samples. That is the manual's
//!   `18 × (1024 - NA)` µs at 8 MHz.
//! - Timer B is 8 bits. It counts up from NB once every 16 samples and
//!   overflows at 256: `16 × (256 - NB)` samples, the manual's
//!   `288 × (256 - NB)` µs. The divide-by-16 prescaler runs freely and is
//!   not reset by a load.
//!
//! `$27` bits 0-1 (LOAD) start and stop the timers. A start reloads the
//! counter from N, and an overflow reloads it as well. Bits 2-3 (ENABLE) let
//! an overflow raise its status flag. Bits 4-5 (RESET) clear the flags. A
//! stopped timer neither counts nor raises its flag. Status bit 0 is timer
//! A's flag and bit 1 is timer B's; the busy flag (bit 7) is combined in
//! [`crate::Opn2::read_status`].
//!
//! Timer A's overflow also drives CSM key-on (see [`crate::Opn2`]), whether
//! or not its flag is enabled. Only the overflow does: loading timer A with
//! CSM on keys nothing, so the first CSM key-on comes `1024 - NA` samples
//! after the load. Nemesis's hardware tests found this ("the YM2612 does not
//! evaluate the CSM mode when Timer A is loaded, only when it expires").

const TIMER_A_LIMIT: u16 = 1024;
const TIMER_B_LIMIT: u16 = 256;
const TIMER_B_PRESCALE_MASK: u8 = 15;

const LOAD_A: u8 = 0x01;
const LOAD_B: u8 = 0x02;
const ENABLE_A: u8 = 0x04;
const ENABLE_B: u8 = 0x08;
const RESET_A: u8 = 0x10;
const RESET_B: u8 = 0x20;

/// Status flag bits.
const FLAG_A: u8 = 0x01;
const FLAG_B: u8 = 0x02;

#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Timer {
    /// The reload value N.
    pub(crate) reload: u16,
    pub(crate) counter: u16,
    pub(crate) running: bool,
    pub(crate) flag_enabled: bool,
}

impl Timer {
    fn set_running(&mut self, running: bool) {
        if running && !self.running {
            self.counter = self.reload;
        }
        self.running = running;
    }

    /// One count. Returns whether the timer overflowed.
    fn tick(&mut self, limit: u16) -> bool {
        if !self.running {
            return false;
        }
        self.counter += 1;
        if self.counter < limit {
            return false;
        }
        self.counter = self.reload;
        true
    }
}

/// Both timers, the timer B prescaler, and the status flags.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Timers {
    pub(crate) a: Timer,
    pub(crate) b: Timer,
    pub(crate) b_prescaler: u8,
    pub(crate) flags: u8,
}

impl Timers {
    /// `$24`: NA bits 9-2.
    pub(crate) fn write_a_high(&mut self, value: u8) {
        self.a.reload = (u16::from(value) << 2) | (self.a.reload & 3);
    }

    /// `$25`: NA bits 1-0.
    pub(crate) fn write_a_low(&mut self, value: u8) {
        self.a.reload = (self.a.reload & !3) | u16::from(value & 3);
    }

    /// `$26`: NB.
    pub(crate) fn write_b(&mut self, value: u8) {
        self.b.reload = u16::from(value);
    }

    /// `$27` bits 5-0. The channel 3 mode in bits 7-6 is the caller's.
    pub(crate) fn write_control(&mut self, value: u8) {
        self.a.set_running(value & LOAD_A != 0);
        self.b.set_running(value & LOAD_B != 0);
        self.a.flag_enabled = value & ENABLE_A != 0;
        self.b.flag_enabled = value & ENABLE_B != 0;
        if value & RESET_A != 0 {
            self.flags &= !FLAG_A;
        }
        if value & RESET_B != 0 {
            self.flags &= !FLAG_B;
        }
    }

    /// Advances both timers by one native sample. Returns whether timer A
    /// overflowed.
    #[inline]
    pub(crate) fn clock(&mut self) -> bool {
        self.b_prescaler = (self.b_prescaler + 1) & TIMER_B_PRESCALE_MASK;
        if !self.a.running && !self.b.running {
            return false;
        }
        let a_overflow = self.a.tick(TIMER_A_LIMIT);
        if a_overflow && self.a.flag_enabled {
            self.flags |= FLAG_A;
        }
        if self.b_prescaler == 0 && self.b.tick(TIMER_B_LIMIT) && self.b.flag_enabled {
            self.flags |= FLAG_B;
        }
        a_overflow
    }

    /// The status byte's timer flags.
    pub(crate) fn status(&self) -> u8 {
        self.flags
    }

    /// Read-only snapshot of both timers.
    pub(crate) fn state(&self) -> crate::inspect::TimerState {
        crate::inspect::TimerState {
            a_reload: self.a.reload,
            a_counter: self.a.counter,
            a_running: self.a.running,
            a_flag_enabled: self.a.flag_enabled,
            a_flag: self.flags & FLAG_A != 0,
            b_reload: self.b.reload as u8,
            b_counter: self.b.counter as u8,
            b_running: self.b.running,
            b_flag_enabled: self.b.flag_enabled,
            b_flag: self.flags & FLAG_B != 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The samples at which timer A overflows in the first `samples`.
    fn a_overflows(timers: &mut Timers, samples: usize) -> Vec<usize> {
        (0..samples).filter(|_| timers.clock()).collect()
    }

    #[test]
    fn timer_a_period_is_1024_minus_na() {
        for na in [0u16, 1, 0x200, 0x3FE, 0x3FF] {
            let mut timers = Timers::default();
            timers.write_a_high((na >> 2) as u8);
            timers.write_a_low((na & 3) as u8);
            timers.write_control(LOAD_A);
            let period = usize::from(TIMER_A_LIMIT - na);
            let overflows = a_overflows(&mut timers, period * 3);
            let expected: Vec<usize> = (1..=3).map(|n| n * period - 1).collect();
            assert_eq!(overflows, expected, "NA {na}");
        }
    }

    #[test]
    fn timer_b_counts_every_16_samples() {
        let mut timers = Timers::default();
        timers.write_b(0xF0);
        timers.write_control(LOAD_B | ENABLE_B);
        let first = (1..=1000).find(|_| {
            timers.clock();
            timers.status() & FLAG_B != 0
        });
        assert_eq!(first, Some(16 * 16));
    }

    #[test]
    fn flags_need_enable_and_clear_on_reset() {
        let mut timers = Timers::default();
        timers.write_a_high(0xFF);
        timers.write_a_low(3);
        timers.write_control(LOAD_A);
        assert!(timers.clock(), "NA 1023 overflows every sample");
        assert_eq!(timers.status(), 0, "flag not enabled");
        timers.write_control(LOAD_A | ENABLE_A);
        timers.clock();
        assert_eq!(timers.status(), FLAG_A);
        timers.write_control(LOAD_A | RESET_A);
        assert_eq!(timers.status(), 0);
    }

    #[test]
    fn a_stopped_timer_holds_and_a_restart_reloads() {
        let mut timers = Timers::default();
        timers.write_a_high(0xFE);
        timers.write_control(LOAD_A);
        timers.clock();
        timers.write_control(0);
        assert!(a_overflows(&mut timers, 100).is_empty());
        timers.write_control(LOAD_A);
        assert_eq!(a_overflows(&mut timers, 8), [7]);
    }
}
