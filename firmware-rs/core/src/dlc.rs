//! Conversion between CAN DLC codes and byte counts.

/// Converts a DLC code into the number of data bytes. Returns 0 for values above 15.
pub const fn dlc_to_bytes(dlc: u8) -> usize {
    match dlc {
        0..=8 => dlc as usize,
        9 => 12,
        10 => 16,
        11 => 20,
        12 => 24,
        13 => 32,
        14 => 48,
        15 => 64,
        _ => 0,
    }
}

/// Converts a byte count into the smallest DLC code that can hold these bytes.
pub const fn bytes_to_dlc(bytes: usize) -> u8 {
    match bytes {
        0..=8 => bytes as u8,
        9..=12 => 9,
        13..=16 => 10,
        17..=20 => 11,
        21..=24 => 12,
        25..=32 => 13,
        33..=48 => 14,
        _ => 15,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_for_all_codes() {
        for dlc in 0..=15u8 {
            assert_eq!(bytes_to_dlc(dlc_to_bytes(dlc)), dlc);
        }
    }

    #[test]
    fn rounds_up_to_next_valid_size() {
        assert_eq!(bytes_to_dlc(13), 10);
        assert_eq!(bytes_to_dlc(49), 15);
        assert_eq!(dlc_to_bytes(16), 0);
    }
}
