//! The chip's lookup tables, each derived from a public source named beside it.
//!
//! Sources, cited by short name throughout the crate:
//!
//! - **the manual**: the Yamaha YM2608 (OPNA) Application Manual, in the
//!   English transcription Nemesis published in 2008. The YM2612 keeps the
//!   YM2608's FM unit unchanged, so its tables and figures apply.
//! - **Nemesis's notes**: Nemesis's hardware-test write-ups in the SpritesMind
//!   thread "New Documentation: An authoritative reference on the YM2612"
//!   (2008-2012). Only the prose findings are used.
//! - **the die-shot reading**: Sauraen's 2017 posts in the same thread, read
//!   from a YM2612 die photograph. Only the prose findings are used.
//! - **black-box measurement**: a chip's output timed and levelled against
//!   register stimuli, with no view of how it computes them.
//!
//! The operator unit converts phase to amplitude through two 256-entry ROMs:
//! a quarter-wave log-sine table (attenuation in 1/256 octave steps) and an
//! exponent table that turns the summed attenuation back into a linear level.
//! Nemesis's notes confirm both tables have 256 entries. They also confirm the
//! power table spans 0x400 to 0x7FA with its fixed bit 10 dropped.

/// `-log2(sin((i + 0.5) * pi / 512)) * 256`, rounded: the attenuation of
/// one quarter of a sine wave, in 4.8 fixed-point octaves (12 bits).
pub(crate) const LOG_SIN_ROM: [u16; 256] = [
    2137, 1731, 1543, 1419, 1326, 1252, 1190, 1137, 1091, 1050, 1013, 979, 949, 920, 894, 869, 846,
    825, 804, 785, 767, 749, 732, 717, 701, 687, 672, 659, 646, 633, 621, 609, 598, 587, 576, 566,
    556, 546, 536, 527, 518, 509, 501, 492, 484, 476, 468, 461, 453, 446, 439, 432, 425, 418, 411,
    405, 399, 392, 386, 380, 375, 369, 363, 358, 352, 347, 341, 336, 331, 326, 321, 316, 311, 307,
    302, 297, 293, 289, 284, 280, 276, 271, 267, 263, 259, 255, 251, 248, 244, 240, 236, 233, 229,
    226, 222, 219, 215, 212, 209, 205, 202, 199, 196, 193, 190, 187, 184, 181, 178, 175, 172, 169,
    167, 164, 161, 159, 156, 153, 151, 148, 146, 143, 141, 138, 136, 134, 131, 129, 127, 125, 122,
    120, 118, 116, 114, 112, 110, 108, 106, 104, 102, 100, 98, 96, 94, 92, 91, 89, 87, 85, 83, 82,
    80, 78, 77, 75, 74, 72, 70, 69, 67, 66, 64, 63, 62, 60, 59, 57, 56, 55, 53, 52, 51, 49, 48, 47,
    46, 45, 43, 42, 41, 40, 39, 38, 37, 36, 35, 34, 33, 32, 31, 30, 29, 28, 27, 26, 25, 24, 23, 23,
    22, 21, 20, 20, 19, 18, 17, 17, 16, 15, 15, 14, 13, 13, 12, 12, 11, 10, 10, 9, 9, 8, 8, 7, 7,
    7, 6, 6, 5, 5, 5, 4, 4, 4, 3, 3, 3, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0,
];

/// `(2^(i / 256) - 1) * 1024`, rounded: the fractional part of the power
/// conversion (10 bits, 0..=0x3FA); bit 10 is implied.
pub(crate) const EXP_ROM: [u16; 256] = [
    0, 3, 6, 8, 11, 14, 17, 20, 22, 25, 28, 31, 34, 37, 40, 42, 45, 48, 51, 54, 57, 60, 63, 66, 69,
    72, 75, 78, 81, 84, 87, 90, 93, 96, 99, 102, 105, 108, 111, 114, 117, 120, 123, 126, 130, 133,
    136, 139, 142, 145, 148, 152, 155, 158, 161, 164, 168, 171, 174, 177, 181, 184, 187, 190, 194,
    197, 200, 204, 207, 210, 214, 217, 220, 224, 227, 231, 234, 237, 241, 244, 248, 251, 255, 258,
    262, 265, 268, 272, 276, 279, 283, 286, 290, 293, 297, 300, 304, 308, 311, 315, 318, 322, 326,
    329, 333, 337, 340, 344, 348, 352, 355, 359, 363, 367, 370, 374, 378, 382, 385, 389, 393, 397,
    401, 405, 409, 412, 416, 420, 424, 428, 432, 436, 440, 444, 448, 452, 456, 460, 464, 468, 472,
    476, 480, 484, 488, 492, 496, 501, 505, 509, 513, 517, 521, 526, 530, 534, 538, 542, 547, 551,
    555, 560, 564, 568, 572, 577, 581, 585, 590, 594, 599, 603, 607, 612, 616, 621, 625, 630, 634,
    639, 643, 648, 652, 657, 661, 666, 670, 675, 680, 684, 689, 693, 698, 703, 708, 712, 717, 722,
    726, 731, 736, 741, 745, 750, 755, 760, 765, 770, 774, 779, 784, 789, 794, 799, 804, 809, 814,
    819, 824, 829, 834, 839, 844, 849, 854, 859, 864, 869, 874, 880, 885, 890, 895, 900, 906, 911,
    916, 921, 927, 932, 937, 942, 948, 953, 959, 964, 969, 975, 980, 986, 991, 996, 1002, 1007,
    1013, 1018,
];

/// Half-wave log-sine table (512 entries: quarter wave followed by its mirror),
/// eliminating the quarter-wave mirror branch in the operator sine unit.
pub(crate) const LOG_SIN_HALF: [u16; 512] = {
    let mut table = [0u16; 512];
    let mut i = 0;
    while i < 256 {
        let v = LOG_SIN_ROM[i];
        table[i] = v;
        table[511 - i] = v;
        i += 1;
    }
    table
};

/// Pre-inverted, pre-shifted exp ROM: `(EXP_ROM[i ^ 0xFF] | 0x400) << 2`,
/// ready for direct right-shift by whole octaves (`level >> 8`).
pub(crate) const EXP_SHIFTED: [u16; 256] = {
    let mut table = [0u16; 256];
    let mut i = 0;
    while i < 256 {
        table[i] = (EXP_ROM[i ^ 0xFF] | 0x400) << 2;
        i += 1;
    }
    table
};

/// The manual's Table 2-6 (detune), in millihertz at its 8 MHz reference
/// clock, indexed `[detune magnitude - 1][key code]`. Each value is a whole
/// number of phase-increment steps of `8 MHz / 144 / 2^20 = 52.98 mHz`.
/// Nemesis's notes identify the table as stated in that unit.
const MANUAL_DETUNE_MILLIHZ: [[u32; 32]; 3] = [
    [
        0, 0, 0, 0, 53, 53, 53, 53, 53, 53, 53, 53, 106, 106, 106, 106, 106, 159, 159, 159, 212,
        212, 212, 264, 264, 317, 317, 370, 423, 423, 423, 423,
    ],
    [
        53, 53, 53, 53, 106, 106, 106, 106, 106, 159, 159, 159, 212, 212, 212, 264, 264, 317, 317,
        370, 423, 423, 476, 529, 582, 635, 688, 741, 846, 846, 846, 846,
    ],
    [
        106, 106, 106, 106, 106, 159, 159, 159, 212, 212, 212, 264, 264, 317, 317, 370, 423, 423,
        476, 529, 582, 635, 688, 741, 846, 899, 1005, 1058, 1164, 1164, 1164, 1164,
    ],
];

/// One detune step in the manual's units: `8e6 / 144 / 2^20` Hz, kept as the
/// exact fraction `numerator / denominator` millihertz.
const DETUNE_STEP_NUMERATOR: u64 = 8_000_000_000;
const DETUNE_STEP_DENOMINATOR: u64 = 144 * (1 << 20);

const fn detune_steps(millihz: u32) -> u8 {
    let scaled = millihz as u64 * DETUNE_STEP_DENOMINATOR;
    ((scaled + DETUNE_STEP_NUMERATOR / 2) / DETUNE_STEP_NUMERATOR) as u8
}

const fn build_detune() -> [[u8; 32]; 4] {
    let mut table = [[0u8; 32]; 4];
    let mut magnitude = 1;
    while magnitude < 4 {
        let mut key_code = 0;
        while key_code < 32 {
            table[magnitude][key_code] =
                detune_steps(MANUAL_DETUNE_MILLIHZ[magnitude - 1][key_code]);
            key_code += 1;
        }
        magnitude += 1;
    }
    table
}

/// Detune in phase-increment steps, `[detune & 3][key code]`; row 0 is no
/// detune. The detune register's bit 2 is the sign.
pub(crate) const DETUNE: [[u8; 32]; 4] = build_detune();

/// The envelope generator's 8-step increment patterns for rates below 48, by
/// `rate & 3`. Each pattern adds `4 + (rate & 3)` steps per 8 updates, so four
/// rate steps double the speed. Nemesis's notes confirm the 8-step loop and
/// its global counter on hardware.
const EG_PATTERNS_SLOW: [[u8; 8]; 4] = [
    [0, 1, 0, 1, 0, 1, 0, 1],
    [0, 1, 0, 1, 1, 1, 0, 1],
    [0, 1, 1, 1, 0, 1, 1, 1],
    [0, 1, 1, 1, 1, 1, 1, 1],
];

/// The patterns for rates 48..=59 at their base step of 1; rates 52 and 56
/// double and quadruple them. Rates 60 and up add 8 on every update. Each
/// pattern adds `8 + 2 * (rate & 3)` steps per 8 updates, and the extra
/// steps of each pattern include those of the one before.
///
/// Black-box measurement fixes their phase against the global counter: a
/// D1R 24 decay at key code 16 (rate 50) takes its larger step on the
/// even-numbered updates. That is when its first step is heard 6, 7 and 7
/// samples after a key-on written on three consecutive samples, on channel
/// 1 (see [`crate::channel`]). Rates 49, 53 and 57 take their two larger
/// steps on updates 0 and 4, among rate 50's. Measured attacks from key-on,
/// on channel 1's S4 at every AR, KS and block at F-numbers 1083 and 683,
/// keyed before samples 200, 201 and 202, fit those places. Of the 28 ways
/// to place two larger steps among the 8 updates, only these give the
/// measured first difference from steps on updates 2 and 6, and its
/// largest, at AR 17 to 23 with KS 2 on blocks 5 to 7: +32, +31 and +43
/// samples at rate 49, +11, +19 and +19 at rate 53, and +7 at rate 57,
/// keyed before sample 200. Every other rate from 25 up matched the
/// measurement already, so the other rows stand.
const EG_PATTERNS_FAST: [[u8; 8]; 4] = [
    [1, 1, 1, 1, 1, 1, 1, 1],
    [2, 1, 1, 1, 2, 1, 1, 1],
    [2, 1, 2, 1, 2, 1, 2, 1],
    [2, 2, 2, 1, 2, 2, 2, 1],
];

/// The width of the envelope generator's global update counter. With 12 bits,
/// rates whose shift is 10 or 11 see only the first 2 or 4 pattern entries.
/// This makes rates 2 and 3, 4 and 5, and 6 and 7 behave identically, as
/// Nemesis's notes report from hardware.
pub(crate) const EG_COUNTER_MASK: u16 = 0xFFF;

/// The global update counter after `counter`. It counts up from its reset
/// value of 0, and on overflow it skips 0, going from 0xFFF to 1, so after
/// its first pass each cycle takes 4,095 updates rather than 4,096. Black-box
/// measurement fixes this: every slow envelope step falls on its sample until
/// the first overflow, 12,288 samples from reset, and from there each one
/// comes 3 samples sooner per cycle, one update, every 12,285 samples. That
/// holds for decay, release and attack alike, on every slot measured.
pub(crate) const fn next_eg_counter(counter: u16) -> u16 {
    if counter >= EG_COUNTER_MASK {
        1
    } else {
        counter + 1
    }
}

/// The largest attenuation the envelope generator can hold (10 bits).
pub(crate) const MAX_ATTENUATION: u16 = 0x3FF;

/// Precomputed envelope-rate entry for O(1) [`eg_increment`] lookup.
#[derive(Clone, Copy, Debug)]
pub(crate) struct EgRateEntry {
    pub(crate) mask: u16,
    pub(crate) shift: u8,
    pub(crate) steps: [u8; 8],
}

/// 64-entry precomputed envelope increment table indexed by 6-bit rate `0..=63`.
pub(crate) const EG_RATE_TABLE: [EgRateEntry; 64] = {
    let mut table = [EgRateEntry {
        mask: 0,
        shift: 0,
        steps: [0; 8],
    }; 64];
    let mut rate = 0usize;
    while rate < 64 {
        if rate < 2 {
            table[rate] = EgRateEntry {
                mask: 0,
                shift: 0,
                steps: [0; 8],
            };
        } else {
            let q = (rate >> 2) as u8;
            let shift = 11u8.saturating_sub(q);
            let mask = (1u16 << shift) - 1;
            let pattern = rate & 3;
            let mut steps = [0u8; 8];
            let mut s = 0;
            while s < 8 {
                steps[s] = if rate <= 47 {
                    EG_PATTERNS_SLOW[pattern][s]
                } else if rate <= 59 {
                    EG_PATTERNS_FAST[pattern][s] << (q - 12)
                } else {
                    8
                };
                s += 1;
            }
            table[rate] = EgRateEntry { mask, shift, steps };
        }
        rate += 1;
    }
    table
};

/// The attenuation step an envelope of the given 6-bit `rate` takes on the
/// envelope update numbered `counter`, or 0 when this update skips it.
#[inline]
pub(crate) fn eg_increment(rate: u8, counter: u16) -> u8 {
    let entry = &EG_RATE_TABLE[usize::from(rate & 63)];
    if counter & entry.mask != 0 {
        return 0;
    }
    entry.steps[usize::from((counter >> entry.shift) & 7)]
}

/// LFO step periods, in native samples minus one, by `$22` frequency index.
/// The LFO's 7-bit counter advances once per `period + 1` samples. The manual's
/// LFO table (3.98, 5.56, 6.02, 6.37, 6.88, 9.63, 48.1 and 72.2 Hz at 8 MHz)
/// fixes these as `8e6 / 144 / (128 * (period + 1))`.
pub(crate) const LFO_PERIODS: [u8; 8] = [108, 77, 71, 67, 62, 44, 8, 5];

/// Right shift applied to the 0..=126 AM triangle by AMS 1..=3. The manual's
/// AMS depths (1.4, 5.9 and 11.8 dB) are 15, 63 and 126 attenuation steps of
/// 0.094 dB. AMS 0 applies no AM.
pub(crate) const AM_SHIFT: [Option<u8>; 4] = [None, Some(3), Some(1), Some(0)];

/// Vibrato depth by PMS at the LFO triangle's peak, in 1/512ths of the
/// F-number. The manual's PMS depths (3.4, 6.7, 10, 14, 20, 40 and 80 cents)
/// are `depth / 512` of the F-number to within 6%: 3.38 cents per unit.
/// Black-box measurement confirms the peak reaches this full depth.
const PM_PEAK: [u8; 8] = [0, 1, 2, 3, 4, 6, 12, 24];

/// The fraction bits of [`PM_STEPS`].
pub(crate) const PM_STEP_SHIFT: u32 = 7;

/// The quarter-wave steps of the vibrato triangle.
const PM_QUARTER_STEPS: usize = 8;

const fn build_pm_steps() -> [[u8; PM_QUARTER_STEPS]; 8] {
    let mut table = [[0u8; PM_QUARTER_STEPS]; 8];
    let last = (PM_QUARTER_STEPS - 1) as u32;
    let mut pms = 0;
    while pms < 8 {
        let peak = (PM_PEAK[pms] as u32) << (PM_STEP_SHIFT - 4);
        let mut step = 0;
        while step < PM_QUARTER_STEPS {
            // peak * step / last, rounded to nearest.
            table[pms][step] = ((2 * peak * step as u32 + last) / (2 * last)) as u8;
            step += 1;
        }
        pms += 1;
    }
    table
}

/// The vibrato table, `[PMS][quarter-wave step]`. At a step, the offset is
/// `(fnum >> 4) * PM_STEPS[pms][step] >> PM_STEP_SHIFT` half F-number steps:
/// only the F-number's top 7 bits take part, and the phase generator adds
/// the offset to the F-number shifted up one bit.
///
/// The die-shot reading gives the shape: F-number bits 4-10 feed the
/// vibrato multiplier, which yields a 12-bit result, and the key code is
/// taken from the F-number before vibrato. Nemesis's 2009 notes had the top
/// 6 bits and an 11-bit result, from a test he reopened and left
/// unfinished. This model follows the die-shot reading.
///
/// Step 0 is no offset, which a disabled LFO, held at step 0, needs. Step 7
/// is the full depth of [`PM_PEAK`]. The sources consulted give the chip's
/// values for the steps between only as emulator code, which this crate
/// does not use, so they are a straight line, rounded to the nearest 1/128:
/// this model's choice.
pub(crate) const PM_STEPS: [[u8; PM_QUARTER_STEPS]; 8] = build_pm_steps();

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::PI;

    fn log_sin_exact(i: usize) -> f64 {
        -(((i as f64) + 0.5) * PI / 512.0).sin().log2() * 256.0
    }

    fn exp_exact(i: usize) -> f64 {
        ((i as f64) / 256.0).exp2().mul_add(1024.0, -1024.0)
    }

    #[test]
    fn const_roms_match_exact_formulas() {
        for i in 0..256 {
            assert_eq!(
                LOG_SIN_ROM[i],
                log_sin_exact(i).round() as u16,
                "log_sin[{i}]"
            );
            assert_eq!(EXP_ROM[i], exp_exact(i).round() as u16, "exp[{i}]");
        }
    }

    #[test]
    fn log_sin_rom_spans_the_quarter_wave() {
        let rom = &LOG_SIN_ROM;
        assert_eq!(
            rom[0], 2137,
            "the smallest sine value is the deepest attenuation"
        );
        assert_eq!(rom[255], 0, "the peak of the wave is unattenuated");
        assert!(
            rom.windows(2).all(|pair| pair[0] >= pair[1]),
            "attenuation falls as sine rises"
        );
        assert!(
            rom.iter().all(|&value| value < 1 << 12),
            "the ROM is 12 bits wide"
        );
    }

    #[test]
    fn exp_rom_spans_one_octave() {
        let rom = &EXP_ROM;
        assert_eq!(rom[0], 0);
        assert_eq!(
            rom[255], 0x3FA,
            "Nemesis's notes: the power table tops out at 0x7FA"
        );
        assert!(rom.windows(2).all(|pair| pair[0] <= pair[1]));
        assert!(
            rom.iter().all(|&value| value < 1 << 10),
            "the ROM is 10 bits plus an implied 1"
        );
    }

    #[test]
    fn rom_formulas_round_far_from_a_half() {
        // Platform libm differences in the last bits of sin, log2 or exp2
        // cannot change a ROM entry unless it lies within that error of .5.
        for i in 0..256 {
            for exact in [log_sin_exact(i), exp_exact(i)] {
                let distance = (exact.fract() - 0.5).abs();
                assert!(
                    distance > 1e-6,
                    "entry {i} ({exact}) rounds too close to a half"
                );
            }
        }
    }

    #[test]
    fn log_sin_and_exp_round_trip_to_sine() {
        // Attenuation a maps back to 2^(-a / 256): looking up the log-sine of
        // each phase and converting it back gives the sine itself. The exp
        // lookup's inverted index reads one step low (-0.27%), and the two
        // ROMs' rounding adds up to about 0.19%, so the round trip is within
        // 0.5%.
        for (i, &attenuation) in LOG_SIN_ROM.iter().enumerate() {
            let fraction = usize::from(attenuation & 0xFF) ^ 0xFF;
            let mantissa = f64::from(EXP_ROM[fraction] | 0x400) / 2048.0;
            let level = mantissa / f64::from(1u32 << (attenuation >> 8));
            let sine = ((i as f64 + 0.5) * PI / 512.0).sin();
            assert!(
                (level - sine).abs() <= sine * 0.005,
                "entry {i}: {level} vs {sine}"
            );
        }
    }

    #[test]
    fn detune_matches_the_manual_in_whole_steps() {
        assert_eq!(DETUNE[0], [0; 32]);
        assert_eq!(
            DETUNE[3][31], 22,
            "Nemesis's notes: the largest detune is 22"
        );
        for (row, millihz) in DETUNE[1..].iter().zip(MANUAL_DETUNE_MILLIHZ) {
            for (&steps, millihz) in row.iter().zip(millihz) {
                let exact = f64::from(millihz) * DETUNE_STEP_DENOMINATOR as f64
                    / DETUNE_STEP_NUMERATOR as f64;
                assert!(
                    (exact - f64::from(steps)).abs() < 0.05,
                    "{millihz} mHz is {exact} steps"
                );
            }
            assert!(
                row.windows(2).all(|pair| pair[0] <= pair[1]),
                "detune grows with key code"
            );
        }
    }

    #[test]
    fn eg_patterns_double_every_four_rates() {
        let updates_per_cycle = |rate: u8| -> u32 {
            (0..4096u16)
                .map(|counter| u32::from(eg_increment(rate, counter)))
                .sum()
        };
        // From rate 8 up the counter cycles through whole patterns; rates 60
        // and up saturate at 8 per update, so only 56 -> 60 still doubles.
        for rate in (8..56u8).chain([56]) {
            let (slow, fast) = (updates_per_cycle(rate), updates_per_cycle(rate + 4));
            assert_eq!(fast, slow * 2, "rate {rate} -> {}", rate + 4);
        }
        assert_eq!(updates_per_cycle(0), 0);
        assert_eq!(updates_per_cycle(1), 0);
        assert_eq!(updates_per_cycle(60), 8 * 4096);
    }

    #[test]
    fn fast_patterns_take_their_extra_steps_from_the_even_updates() {
        let steps = |rate: u8| -> Vec<u8> { (0..8).map(|c| eg_increment(rate, c)).collect() };
        assert_eq!(steps(50), [2, 1, 2, 1, 2, 1, 2, 1], "black-box measured");
        for rate in 48..51u8 {
            let (fewer, more) = (steps(rate), steps(rate + 1));
            assert!(
                fewer.iter().zip(&more).all(|(a, b)| a <= b),
                "rate {rate}'s extra steps are among rate {}'s",
                rate + 1
            );
        }
    }

    #[test]
    fn rates_49_53_and_57_take_their_larger_steps_on_updates_0_and_4() {
        let steps = |rate: u8| -> [u8; 8] { std::array::from_fn(|c| eg_increment(rate, c as u16)) };
        for (rate, base) in [(49u8, 1u8), (53, 2), (57, 4)] {
            assert_eq!(
                steps(rate),
                [2, 1, 1, 1, 2, 1, 1, 1].map(|step| step * base)
            );
        }
        // The fast rates the measurement found right keep their patterns.
        let kept: [(u8, [u8; 8]); 9] = [
            (48, [1; 8]),
            (50, [2, 1, 2, 1, 2, 1, 2, 1]),
            (51, [2, 2, 2, 1, 2, 2, 2, 1]),
            (52, [2; 8]),
            (54, [4, 2, 4, 2, 4, 2, 4, 2]),
            (55, [4, 4, 4, 2, 4, 4, 4, 2]),
            (56, [4; 8]),
            (58, [8, 4, 8, 4, 8, 4, 8, 4]),
            (59, [8, 8, 8, 4, 8, 8, 8, 4]),
        ];
        for (rate, pattern) in kept {
            assert_eq!(steps(rate), pattern, "rate {rate}");
        }
        for rate in 48..60u8 {
            for counter in 0..=EG_COUNTER_MASK {
                let step = steps(rate)[usize::from(counter & 7)];
                assert_eq!(eg_increment(rate, counter), step, "rate {rate}");
            }
        }
    }

    #[test]
    fn the_update_counter_skips_zero_when_it_overflows() {
        assert_eq!(next_eg_counter(0), 1);
        assert_eq!(next_eg_counter(0xFFE), 0xFFF);
        assert_eq!(next_eg_counter(0xFFF), 1);
        // From reset: 4,096 updates to the first overflow, 4,095 to each
        // one after.
        let mut counter = 0;
        let mut overflows = Vec::new();
        for update in 1..=4 * 4096u32 {
            let next = next_eg_counter(counter);
            if next < counter {
                overflows.push(update);
            }
            counter = next;
        }
        assert_eq!(overflows, [4096, 8191, 12_286, 16_381]);
    }

    #[test]
    fn twelve_bit_counter_pairs_the_slowest_rates() {
        // Nemesis's notes: rates 2 and 3, 4 and 5, 6 and 7 give identical output.
        for (slow, fast) in [(2u8, 3u8), (4, 5), (6, 7)] {
            for counter in 0..=EG_COUNTER_MASK {
                assert_eq!(eg_increment(slow, counter), eg_increment(fast, counter));
            }
        }
        assert_ne!(
            (0..=EG_COUNTER_MASK)
                .map(|c| eg_increment(8, c))
                .collect::<Vec<_>>(),
            (0..=EG_COUNTER_MASK)
                .map(|c| eg_increment(9, c))
                .collect::<Vec<_>>(),
        );
    }

    #[test]
    fn lfo_periods_give_the_manuals_frequencies() {
        let manual_hz = [3.98, 5.56, 6.02, 6.37, 6.88, 9.63, 48.1, 72.2];
        let sample_rate = 8e6 / 144.0;
        for (period, hz) in LFO_PERIODS.iter().zip(manual_hz) {
            let measured = sample_rate / (128.0 * (f64::from(*period) + 1.0));
            assert!(
                (measured / hz - 1.0).abs() < 0.005,
                "{measured} Hz vs the manual's {hz}"
            );
        }
    }

    #[test]
    fn pm_steps_rise_in_a_line_from_zero_to_the_full_depth() {
        for (pms, steps) in PM_STEPS.iter().enumerate() {
            let peak = u32::from(PM_PEAK[pms]) * 8;
            assert_eq!(steps[0], 0, "PMS {pms}: a held LFO adds nothing");
            assert_eq!(u32::from(steps[7]), peak, "PMS {pms} reaches its depth");
            for (step, &value) in steps.iter().enumerate() {
                let line = f64::from(peak) * step as f64 / 7.0;
                assert!(
                    (f64::from(value) - line).abs() <= 0.5,
                    "PMS {pms} step {step}: {value} vs {line}"
                );
            }
        }
        assert_eq!(PM_STEPS[7], [0, 27, 55, 82, 110, 137, 165, 192]);
    }

    #[test]
    fn am_and_pm_depths_give_the_manuals_figures() {
        let step_db = 20.0 * 2f64.log10() * 4.0 / 256.0;
        for (shift, db) in AM_SHIFT[1..].iter().zip([1.4, 5.9, 11.8]) {
            let depth = f64::from(126u8 >> shift.expect("AMS 1..=3 apply AM")) * step_db;
            assert!((depth - db).abs() < 0.06, "{depth} dB vs {db} dB");
        }
        let manual_cents = [3.4, 6.7, 10.0, 14.0, 20.0, 40.0, 80.0];
        for (steps, cents) in PM_STEPS[1..].iter().zip(manual_cents) {
            // F-number 0x400 at its 12-bit precision is 2048 half steps.
            let peak = (64 * u32::from(steps[7])) >> PM_STEP_SHIFT;
            let nominal = 1200.0 * (1.0 + f64::from(peak) / 2048.0).log2();
            assert!(
                (nominal / cents - 1.0).abs() < 0.06,
                "{nominal} cents vs {cents}"
            );
        }
    }
}
