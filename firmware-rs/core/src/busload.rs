//! Bus load calculation, written by Nakanishi Kiyomaro in the C firmware.

use crate::bitrate::BitTiming;
use crate::dlc::dlc_to_bytes;

// Bit count of each frame type with zero data length
const BITS_CBFF: u32 = 47;
const BITS_CEFF: u32 = 67;
const BITS_FBFF_ARBIT: u32 = 30;
const BITS_FEFF_ARBIT: u32 = 49;
const BITS_FXFF_DATA_SHORT_CRC: u32 = 26;
const BITS_FXFF_DATA_LONG_CRC: u32 = 30;

/// Dynamic bit stuffing is not calculated. This factor adds 12.5 % so the bus load is the same as on an oscilloscope.
const STUFFING_FACTOR: u64 = 1125;

/// Converts the length of a data bit into nominal bits, multiplied with 1 million.
pub fn brs_factor(nominal: &BitTiming, data: &BitTiming) -> u32 {
    if nominal.brp == 0 {
        return 0;
    }
    let numerator = data.quanta() as u64 * data.brp as u64 * 1_000_000;
    (numerator / nominal.quanta() as u64 / nominal.brp as u64) as u32
}

/// Calculates the bit count of a frame. Data bits with BRS are converted to the nominal baudrate.
pub fn bits_in_frame(dlc: u8, remote: bool, extended: bool, fd: bool, brs: bool, brs_factor: u32) -> u32 {
    if remote {
        return if extended { BITS_CEFF } else { BITS_CBFF };
    }
    let byte_count = dlc_to_bytes(dlc) as u32;
    if !fd {
        return byte_count * 8 + if extended { BITS_CEFF } else { BITS_CBFF };
    }

    let arbitration = if extended { BITS_FEFF_ARBIT } else { BITS_FBFF_ARBIT };
    let crc = if byte_count <= 16 { BITS_FXFF_DATA_SHORT_CRC } else { BITS_FXFF_DATA_LONG_CRC };
    let brs_bits = byte_count * 8 + crc;

    if brs {
        arbitration + (brs_bits as u64 * brs_factor as u64 / 1_000_000) as u32
    } else {
        arbitration + brs_bits
    }
}

/// `interval` is in steps of 100 ms. Returns the bus load in percent (0...100).
pub fn busload_percent(bit_count_total: u32, nom_bit_len_ns: u32, interval: u32) -> u8 {
    if interval == 0 {
        return 0;
    }
    // bits * ns / (100 * 1000 µs) = parts per million of the time. 64 bit arithmetic, because at low
    // baudrates and long intervals the C firmware overflowed here.
    let rate_us_ppm = bit_count_total as u64 * nom_bit_len_ns as u64 / 100_000;
    let busload_ppm = rate_us_ppm * STUFFING_FACTOR / interval as u64;
    (busload_ppm / 10_000).min(100) as u8
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classic_frames() {
        assert_eq!(bits_in_frame(8, false, false, false, false, 0), 47 + 64);
        assert_eq!(bits_in_frame(8, false, true, false, false, 0), 67 + 64);
        // remote frames have no data bits, although they have a DLC
        assert_eq!(bits_in_frame(8, true, false, false, false, 0), 47);
    }

    #[test]
    fn fd_frames_with_and_without_brs() {
        assert_eq!(bits_in_frame(15, false, false, true, false, 0), 30 + 512 + 30);
        assert_eq!(bits_in_frame(8, false, false, true, false, 0), 30 + 64 + 26);

        // 500 kbaud / 2 Mbaud -> a data bit lasts 1/4 of a nominal bit
        let nominal = BitTiming { brp: 1, seg1: 239, seg2: 80, sjw: 1 };
        let data = BitTiming { brp: 2, seg1: 29, seg2: 10, sjw: 1 };
        let factor = brs_factor(&nominal, &data);
        assert_eq!(factor, 250_000);
        assert_eq!(bits_in_frame(8, false, false, true, true, factor), 30 + 90 / 4);
    }

    #[test]
    fn busload() {
        // 500 kbaud: 2000 ns per bit, 50000 bits in 100 ms are 100 % (112 % with the stuffing factor)
        assert_eq!(busload_percent(50_000, 2000, 1), 100);
        assert_eq!(busload_percent(25_000, 2000, 1), 56);
        assert_eq!(busload_percent(0, 2000, 1), 0);
        // must not overflow
        assert_eq!(busload_percent(1_250_000, 8000, 100), 100);
        assert_eq!(busload_percent(1, 2000, 0), 0);
    }
}
