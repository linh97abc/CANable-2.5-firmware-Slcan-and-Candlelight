//! ASCII helpers for the Slcan protocol. There is no `sprintf()` in this firmware.

/// Returns the numeric value of a hex digit.
pub const fn from_hex(chr: u8) -> Option<u8> {
    match chr {
        b'0'..=b'9' => Some(chr - b'0'),
        b'a'..=b'f' => Some(chr - b'a' + 10),
        b'A'..=b'F' => Some(chr - b'A' + 10),
        _ => None,
    }
}

pub const fn nibble_to_ascii(nibble: u8) -> u8 {
    if nibble < 10 {
        nibble + b'0'
    } else {
        nibble + b'A' - 10
    }
}

/// Reads exactly `digits` hex digits at `pos` and advances `pos`.
pub fn parse_hex_value(buf: &[u8], pos: &mut usize, digits: usize) -> Option<u32> {
    let mut value = 0u32;
    for _ in 0..digits {
        let digit = from_hex(*buf.get(*pos)?)?;
        value = (value << 4) | digit as u32;
        *pos += 1;
    }
    Some(value)
}

/// Result of [`parse_hex_delimiter`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Delimited {
    /// The separator was found, `pos` is behind the separator.
    Found { digits: usize, value: u32 },
    /// The end of the string was found, `pos` points to the end.
    End { digits: usize, value: u32 },
    /// An invalid character was found, `pos` points to it.
    Invalid,
}

/// Reads a hex number until a separator, an invalid character or the end of the string is found.
pub fn parse_hex_delimiter(buf: &[u8], pos: &mut usize, separator: u8) -> Delimited {
    let mut digits = 0;
    let mut value = 0u32;
    loop {
        let Some(&chr) = buf.get(*pos) else {
            return Delimited::End { digits, value };
        };
        if let Some(digit) = from_hex(chr) {
            digits += 1;
            value = (value << 4) | digit as u32;
            *pos += 1;
        } else if chr == separator {
            *pos += 1;
            return Delimited::Found { digits, value };
        } else {
            return Delimited::Invalid;
        }
    }
}

/// Reads a decimal number until `separator` or, if `separator` is `None`, until the end of the string.
pub fn parse_next_decimal(buf: &[u8], pos: &mut usize, separator: Option<u8>) -> Option<u32> {
    let mut value = 0u32;
    loop {
        match (buf.get(*pos).copied(), separator) {
            (Some(chr @ b'0'..=b'9'), _) => {
                value = value.wrapping_mul(10).wrapping_add((chr - b'0') as u32);
                *pos += 1;
            }
            (Some(chr), Some(sep)) if chr == sep => {
                *pos += 1;
                return Some(value);
            }
            (None, None) => return Some(value),
            _ => return None,
        }
    }
}

/// Fixed size output buffer that implements `core::fmt::Write` and silently truncates.
pub struct TextBuf<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> TextBuf<N> {
    pub const fn new() -> Self {
        Self { buf: [0; N], len: 0 }
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }

    pub fn push(&mut self, byte: u8) {
        if self.len < N {
            self.buf[self.len] = byte;
            self.len += 1;
        }
    }

    pub fn push_hex_u8(&mut self, byte: u8) {
        self.push(nibble_to_ascii(byte >> 4));
        self.push(nibble_to_ascii(byte & 0x0F));
    }
}

impl<const N: usize> Default for TextBuf<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> core::fmt::Write for TextBuf<N> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for byte in s.bytes() {
            self.push(byte);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fixed_hex() {
        let mut pos = 1;
        assert_eq!(parse_hex_value(b"t7Ef", &mut pos, 3), Some(0x7EF));
        assert_eq!(pos, 4);
        let mut pos = 0;
        assert_eq!(parse_hex_value(b"1G", &mut pos, 2), None);
        let mut pos = 0;
        assert_eq!(parse_hex_value(b"1", &mut pos, 2), None);
    }

    #[test]
    fn delimited_hex() {
        let mut pos = 0;
        let input = b"7E0,7FF";
        assert_eq!(parse_hex_delimiter(input, &mut pos, b','), Delimited::Found { digits: 3, value: 0x7E0 });
        assert_eq!(parse_hex_delimiter(input, &mut pos, b';'), Delimited::End { digits: 3, value: 0x7FF });

        let mut pos = 0;
        assert_eq!(parse_hex_delimiter(b"7X", &mut pos, b','), Delimited::Invalid);
        assert_eq!(pos, 1);
    }

    #[test]
    fn decimal() {
        let mut pos = 1;
        let input = b"s1,239,80,79";
        assert_eq!(parse_next_decimal(input, &mut pos, Some(b',')), Some(1));
        assert_eq!(parse_next_decimal(input, &mut pos, Some(b',')), Some(239));
        assert_eq!(parse_next_decimal(input, &mut pos, Some(b',')), Some(80));
        assert_eq!(parse_next_decimal(input, &mut pos, None), Some(79));

        // the separator is missing
        let mut pos = 0;
        assert_eq!(parse_next_decimal(b"12", &mut pos, Some(b',')), None);
        // an empty number is zero
        let mut pos = 1;
        assert_eq!(parse_next_decimal(b"L", &mut pos, None), Some(0));
    }
}
