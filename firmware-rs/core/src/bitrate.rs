//! CAN bit timing: limits of the FDCAN and the baudrate tables of the Slcan commands `S` and `Y`.

use crate::types::Feedback;

/// One set of bit timing values. `brp == 0` means: no baudrate has been set.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct BitTiming {
    pub brp: u32,
    /// Segment 1 without the sync segment, before the samplepoint.
    pub seg1: u32,
    /// Segment 2 after the samplepoint.
    pub seg2: u32,
    pub sjw: u32,
}

impl BitTiming {
    pub const UNSET: Self = Self { brp: 0, seg1: 0, seg2: 0, sjw: 0 };

    pub const fn is_set(&self) -> bool {
        self.brp != 0
    }

    pub const fn quanta(&self) -> u32 {
        1 + self.seg1 + self.seg2
    }

    pub const fn baud(&self, can_clock: u32) -> u32 {
        match can_clock.checked_div(self.brp) {
            Some(value) => value / self.quanta(),
            None => 0,
        }
    }

    /// Returns 875 for a samplepoint of 87.5 %.
    pub const fn sample_permille(&self) -> u32 {
        1000 * (1 + self.seg1) / self.quanta()
    }
}

/// Maximum values of the FDCAN bit timing registers. The minimum of all values is 1.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct BitLimits {
    pub brp_max: u32,
    pub seg1_max: u32,
    pub seg2_max: u32,
    pub sjw_max: u32,
}

pub const LIMITS_NOMINAL: BitLimits = BitLimits { brp_max: 512, seg1_max: 256, seg2_max: 128, sjw_max: 128 };
pub const LIMITS_DATA: BitLimits = BitLimits { brp_max: 32, seg1_max: 32, seg2_max: 16, sjw_max: 16 };

impl BitLimits {
    pub const fn get(data: bool) -> Self {
        if data {
            LIMITS_DATA
        } else {
            LIMITS_NOMINAL
        }
    }

    pub const fn accepts(&self, t: &BitTiming) -> bool {
        t.brp >= 1
            && t.brp <= self.brp_max
            && t.seg1 >= 1
            && t.seg1 <= self.seg1_max
            && t.seg2 >= 1
            && t.seg2 <= self.seg2_max
            && t.sjw >= 1
            && t.sjw <= self.sjw_max
    }
}

/// The processor family defines the CAN clock and so the values of the baudrate tables.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Series {
    /// STM32G0xx: 60 MHz CAN clock (64 MHz would not allow to generate 5 Mbaud).
    G0,
    /// STM32G4xx: 160 MHz CAN clock.
    G4,
}

const fn t(brp: u16, seg1: u16, seg2: u16) -> Option<(u16, u16, u16)> {
    Some((brp, seg1, seg2))
}

/// Nominal baudrate for the Slcan command `S`. Outer `None`: invalid character.
pub const fn nominal_table(series: Series, baud_chr: u8) -> Option<Option<(u16, u16, u16)>> {
    let g4 = matches!(series, Series::G4);
    Some(match baud_chr {
        b'D' => if g4 { t(100, 239, 80) } else { t(40, 224, 75) }, // 5 k
        b'0' => if g4 { t(50, 239, 80) } else { t(20, 224, 75) },  // 10 k
        b'1' => if g4 { t(25, 239, 80) } else { t(10, 224, 75) },  // 20 k
        b'C' => if g4 { t(15, 239, 80) } else { t(6, 224, 75) },   // 33.3 k
        b'2' => if g4 { t(10, 239, 80) } else { t(4, 224, 75) },   // 50 k
        b'B' => if g4 { t(8, 239, 80) } else { t(3, 239, 80) },    // 62.5 k
        b'A' => if g4 { t(9, 176, 60) } else { t(4, 149, 50) },    // 75 k
        b'9' => if g4 { t(6, 239, 80) } else { t(3, 179, 60) },    // 83.3 k
        b'3' => if g4 { t(5, 239, 80) } else { t(2, 224, 75) },    // 100 k
        b'4' => if g4 { t(4, 239, 80) } else { t(2, 179, 60) },    // 125 k
        b'5' => if g4 { t(2, 239, 80) } else { t(1, 179, 60) },    // 250 k
        b'6' => if g4 { t(1, 239, 80) } else { t(1, 89, 30) },     // 500 k
        b'7' => if g4 { t(1, 149, 50) } else { t(1, 55, 19) },     // 800 k
        b'8' => if g4 { t(1, 119, 40) } else { t(1, 44, 15) },     // 1 M
        _ => return None,
    })
}

/// Data baudrate for the Slcan command `Y`. Inner `None`: not supported by this processor.
pub const fn data_table(series: Series, baud_chr: u8) -> Option<Option<(u16, u16, u16)>> {
    let g4 = matches!(series, Series::G4);
    Some(match baud_chr {
        b'0' => if g4 { t(8, 29, 10) } else { t(3, 29, 10) }, // 500 k
        b'1' => if g4 { t(4, 29, 10) } else { t(3, 14, 5) },  // 1 M
        b'2' => if g4 { t(2, 29, 10) } else { t(1, 17, 12) }, // 2 M
        b'4' => if g4 { t(2, 14, 5) } else { t(1, 8, 6) },    // 4 M
        b'5' => if g4 { t(2, 11, 4) } else { t(1, 8, 3) },    // 5 M
        b'8' => if g4 { t(2, 4, 5) } else { None },           // 8 M: samplepoint must be 50 %
        _ => return None,
    })
}

/// Resolves a baudrate character into a complete bit timing (port of `control_set_baudrate()`).
pub fn timing_for_char(series: Series, data: bool, baud_chr: u8) -> Result<BitTiming, Feedback> {
    let entry = if data { data_table(series, baud_chr) } else { nominal_table(series, baud_chr) };
    let (brp, seg1, seg2) = entry
        .ok_or(Feedback::InvalidParameter)?
        .ok_or(Feedback::UnsupportedFeature)?;

    let (seg1, seg2) = (seg1 as u32, seg2 as u32);
    // Set SJW to the same length as the shortest segment - 1 (CiA recommendation)
    let mut sjw = seg1.min(seg2).min(BitLimits::get(data).sjw_max);
    if sjw > 1 {
        sjw -= 1;
    }
    Ok(BitTiming { brp: brp as u32, seg1, seg2, sjw })
}

#[cfg(test)]
mod tests {
    use super::*;

    const G4_CLOCK: u32 = 160_000_000;
    const G0_CLOCK: u32 = 60_000_000;

    #[test]
    fn nominal_tables_match_the_baudrate_of_the_command() {
        let expected: [(u8, u32); 9] = [
            (b'0', 10_000),
            (b'1', 20_000),
            (b'2', 50_000),
            (b'3', 100_000),
            (b'4', 125_000),
            (b'5', 250_000),
            (b'6', 500_000),
            (b'7', 800_000),
            (b'8', 1_000_000),
        ];
        for (chr, baud) in expected {
            assert_eq!(timing_for_char(Series::G4, false, chr).unwrap().baud(G4_CLOCK), baud);
            assert_eq!(timing_for_char(Series::G0, false, chr).unwrap().baud(G0_CLOCK), baud);
        }
    }

    #[test]
    fn all_table_entries_are_within_the_limits() {
        for chr in 0..=255u8 {
            for series in [Series::G0, Series::G4] {
                for data in [false, true] {
                    if let Ok(timing) = timing_for_char(series, data, chr) {
                        assert!(BitLimits::get(data).accepts(&timing), "{chr} {series:?} {data}");
                    }
                }
            }
        }
    }

    #[test]
    fn data_tables() {
        assert_eq!(timing_for_char(Series::G4, true, b'8').unwrap().baud(G4_CLOCK), 8_000_000);
        assert_eq!(timing_for_char(Series::G0, true, b'5').unwrap().baud(G0_CLOCK), 5_000_000);
        assert_eq!(timing_for_char(Series::G0, true, b'8'), Err(Feedback::UnsupportedFeature));
        assert_eq!(timing_for_char(Series::G4, true, b'3'), Err(Feedback::InvalidParameter));
    }

    #[test]
    fn samplepoint_and_sjw() {
        let timing = timing_for_char(Series::G4, false, b'6').unwrap();
        assert_eq!(timing.sample_permille(), 750);
        assert_eq!(timing.sjw, 79);
        // SJW of the data table is limited by the shortest segment
        assert_eq!(timing_for_char(Series::G4, true, b'2').unwrap().sjw, 9);
    }
}
