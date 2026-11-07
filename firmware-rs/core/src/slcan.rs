//! The Slcan ASCII protocol: command parser and encoders (port of `Slcan/control.c` and `Slcan/buffer.c`).

use crate::bitrate::{timing_for_char, BitTiming, Series};
use crate::dlc::dlc_to_bytes;
use crate::error::ErrorState;
use crate::frame::{RxFrame, TxEvent, TxFrame};
use crate::hex::{nibble_to_ascii, parse_hex_delimiter, parse_hex_value, parse_next_decimal, Delimited, TextBuf};
use crate::types::{user_flags, CanMode, Feedback, MASK_11, MASK_29};

/// This version defines which Slcan commands are available.
pub const SLCAN_VERSION: u32 = 105;

/// Maximum command length: z/Z plus frame 138 plus timestamp 8 plus ESI plus \r plus some padding.
pub const SLCAN_MTU: usize = 1 + 138 + 8 + 1 + 1 + 16;

/// What the parser needs from the firmware.
pub trait Backend {
    fn channel_count(&self) -> u8;
    fn series(&self) -> Series;

    fn flags(&self, channel: u8) -> u8;
    fn set_flags(&mut self, channel: u8, flags: u8);
    fn mode(&self, channel: u8) -> CanMode;
    fn set_mode(&mut self, channel: u8, mode: CanMode);

    fn is_open(&self, channel: u8) -> bool;
    fn open(&mut self, channel: u8, mode: CanMode) -> Feedback;
    /// There is no error if the channel is already closed.
    fn close(&mut self, channel: u8);
    fn using_fd(&self, channel: u8) -> bool;
    fn is_passive(&self, channel: u8) -> bool;
    fn set_bit_timing(&mut self, channel: u8, data: bool, timing: BitTiming) -> Feedback;

    fn add_host_filter(&mut self, channel: u8, extended: bool, filter: u32, mask: u32) -> Feedback;
    fn clear_host_filters(&mut self, channel: u8) -> Feedback;
    #[allow(clippy::too_many_arguments)]
    fn set_bridge_filter(
        &mut self,
        channel: u8,
        dest_channel: u8,
        index: u8,
        enable: bool,
        extended: bool,
        block: bool,
        filter: u32,
        mask: u32,
    ) -> Feedback;
    fn enable_busload(&mut self, channel: u8, interval: u32) -> Feedback;
    /// Returns false if the board does not support this.
    fn set_termination(&mut self, channel: u8, enable: bool) -> bool;

    fn blink_identify(&mut self, channel: u8, enable: bool);
    fn flash_rx_led(&mut self, channel: u8);

    fn store_tx_frame(&mut self, channel: u8, frame: &TxFrame) -> Feedback;
    /// Sends ASCII data to the host. For channel 1 and 2 the channel prefix is added.
    fn send_to_host(&mut self, channel: u8, data: &[u8]);
    /// Sends the response to the command `V`.
    fn send_version(&mut self, channel: u8);

    fn enter_dfu(&mut self) -> Feedback;
    fn disable_boot0(&mut self) -> Feedback;
    /// `None`: the status of the pin is not available on this processor.
    fn boot0_enabled(&self) -> Option<bool>;
    /// `None`: the flash segment is occupied by the firmware.
    fn flash_read(&self, segment: u8) -> Option<&'static [u8]>;
    fn flash_write(&mut self, segment: u8, data: &[u8]) -> Feedback;
}

/// Executes one complete command (without the carriage return) and sends the feedback.
pub fn parse_command<B: Backend>(backend: &mut B, line: &[u8]) {
    let (channel, command) = match line.first() {
        Some(b'&') if backend.channel_count() > 1 => (1, &line[1..]),
        Some(b'$') if backend.channel_count() > 2 => (2, &line[1..]),
        _ => (0, line),
    };

    let result = parse_str(backend, channel, command);
    let advanced = backend.flags(channel) & user_flags::FEEDBACK != 0;
    match result {
        Feedback::RetString => {}
        Feedback::Success => backend.send_to_host(channel, if advanced { b"#\r" } else { b"\r" }),
        error => {
            if advanced {
                backend.send_to_host(channel, &[b'#', error as u8, b'\r']);
            } else {
                backend.send_to_host(channel, b"\x07");
            }
        }
    }
}

fn parse_str<B: Backend>(backend: &mut B, channel: u8, buf: &[u8]) -> Feedback {
    // If the bus is closed the Tx LED is on, so this is not the same as Rx flashing with bus open.
    if !backend.is_open(channel) {
        backend.flash_rx_led(channel);
    }

    // Reply Success to an empty command if the user has hit the Enter key in the terminal.
    let Some(&command) = buf.first() else {
        return Feedback::Success;
    };

    match command {
        b'A' => set_retransmit(backend, channel, buf),
        b'M' => set_mode_flags(backend, channel, buf),
        b'O' => open(backend, channel, buf),
        b'C' => {
            // This command never sends a response, so the application can execute it before Open
            // without knowing if the feedback is still enabled from the last usage.
            if buf.len() != 1 {
                return Feedback::InvalidParameter;
            }
            backend.close(channel);
            backend.set_mode(channel, CanMode::Normal);
            backend.set_flags(channel, user_flags::SLCAN_DEFAULT);
            Feedback::RetString
        }
        b'V' => {
            if buf.len() != 1 {
                return Feedback::InvalidParameter;
            }
            backend.send_version(channel);
            Feedback::RetString
        }
        b'S' | b'Y' => {
            if buf.len() != 2 {
                return Feedback::InvalidParameter;
            }
            let data = command == b'Y';
            match timing_for_char(backend.series(), data, buf[1]) {
                Ok(timing) => backend.set_bit_timing(channel, data, timing),
                Err(error) => error,
            }
        }
        b's' | b'y' => {
            let mut pos = 1;
            let values = (|| {
                Some(BitTiming {
                    brp: parse_next_decimal(buf, &mut pos, Some(b','))?,
                    seg1: parse_next_decimal(buf, &mut pos, Some(b','))?,
                    seg2: parse_next_decimal(buf, &mut pos, Some(b','))?,
                    sjw: parse_next_decimal(buf, &mut pos, None)?,
                })
            })();
            match values {
                Some(timing) => backend.set_bit_timing(channel, command == b'y', timing),
                None => Feedback::InvalidParameter,
            }
        }
        b'F' => {
            if buf.get(1) == Some(&b':') {
                bridge_filter(backend, channel, buf, true)
            } else {
                host_filter(backend, channel, buf)
            }
        }
        b'f' => {
            if buf.get(1) == Some(&b':') {
                bridge_filter(backend, channel, buf, false)
            } else if buf.len() == 1 {
                backend.clear_host_filters(channel)
            } else {
                Feedback::InvalidParameter
            }
        }
        b'L' => {
            let mut pos = 1;
            match parse_next_decimal(buf, &mut pos, None) {
                Some(interval) => backend.enable_busload(channel, interval),
                None => Feedback::InvalidParameter,
            }
        }
        b'*' => special_command(backend, channel, buf),
        _ => transmit(backend, channel, buf),
    }
}

fn set_retransmit<B: Backend>(backend: &mut B, channel: u8, buf: &[u8]) -> Feedback {
    if buf.len() != 2 {
        return Feedback::InvalidParameter;
    }
    if backend.is_open(channel) {
        return Feedback::AdapterMustBeClosed;
    }
    let flags = backend.flags(channel);
    match buf[1] {
        b'0' => backend.set_flags(channel, flags & !user_flags::RETRANSMIT),
        b'1' => backend.set_flags(channel, flags | user_flags::RETRANSMIT),
        _ => return Feedback::InvalidParameter,
    }
    Feedback::Success
}

/// Example: `"MEFS"` enables the error report, the feedback and the ESI report.
fn set_mode_flags<B: Backend>(backend: &mut B, channel: u8, buf: &[u8]) -> Feedback {
    if buf.len() < 2 {
        return Feedback::InvalidParameter;
    }
    for &flag in &buf[1..] {
        let flags = backend.flags(channel);
        match flag {
            b'A' | b'a' | b'0' | b'1' if backend.is_open(channel) => return Feedback::AdapterMustBeClosed,
            b'A' => backend.set_flags(channel, flags | user_flags::RETRANSMIT),
            b'a' => backend.set_flags(channel, flags & !user_flags::RETRANSMIT),
            b'D' => backend.set_flags(channel, flags | user_flags::DEBUG_REPORT),
            b'd' => backend.set_flags(channel, flags & !user_flags::DEBUG_REPORT),
            b'E' => backend.set_flags(channel, flags | user_flags::ERROR_REPORT),
            b'e' => backend.set_flags(channel, flags & !user_flags::ERROR_REPORT),
            b'F' => backend.set_flags(channel, flags | user_flags::FEEDBACK),
            b'f' => backend.set_flags(channel, flags & !user_flags::FEEDBACK),
            b'M' => backend.set_flags(channel, flags | user_flags::TX_ECHO),
            b'm' => backend.set_flags(channel, flags & !user_flags::TX_ECHO),
            b'S' => backend.set_flags(channel, flags | user_flags::REPORT_ESI),
            b's' => backend.set_flags(channel, flags & !user_flags::REPORT_ESI),
            b'I' => backend.blink_identify(channel, true),
            b'i' => backend.blink_identify(channel, false),
            b'0' => backend.set_mode(channel, CanMode::Normal),
            b'1' => backend.set_mode(channel, CanMode::BusMonitoring),
            b'R' | b'r' => {
                if !backend.set_termination(channel, flag == b'R') {
                    return Feedback::UnsupportedFeature;
                }
            }
            _ => return Feedback::InvalidParameter,
        }
    }
    Feedback::Success
}

fn open<B: Backend>(backend: &mut B, channel: u8, buf: &[u8]) -> Feedback {
    if buf.len() > 2 {
        return Feedback::InvalidParameter;
    }
    // The mode is also set by the command "M". It must only be modified here if 2 characters have been sent.
    if let Some(&mode) = buf.get(1) {
        let mode = match mode {
            b'N' => CanMode::Normal,
            b'S' => CanMode::BusMonitoring,
            b'I' => CanMode::InternalLoopback,
            b'E' => CanMode::ExternalLoopback,
            _ => return Feedback::InvalidParameter,
        };
        backend.set_mode(channel, mode);
    }
    let mode = backend.mode(channel);
    backend.open(channel, mode)
}

/// Special commands are somewhat longer to avoid that they are executed accidentally.
fn special_command<B: Backend>(backend: &mut B, channel: u8, buf: &[u8]) -> Feedback {
    match buf {
        b"*DFU" => backend.enter_dfu(),
        b"*Boot0:Off" => backend.disable_boot0(),
        b"*Boot0:?" => match backend.boot0_enabled() {
            None => Feedback::UnsupportedFeature,
            Some(enabled) => {
                backend.send_to_host(channel, if enabled { b"+1\r" } else { b"+0\r" });
                Feedback::RetString
            }
        },
        _ if buf.starts_with(b"*Flash:") => flash(backend, channel, buf),
        _ => Feedback::InvalidCommand,
    }
}

/// `"t600801020304050607083A"`
fn transmit<B: Backend>(backend: &mut B, channel: u8, buf: &[u8]) -> Feedback {
    let mut tx = TxFrame::new();
    tx.esi = backend.is_passive(channel);

    match buf[0] {
        b'r' => tx.remote = true,
        b'R' => {
            tx.remote = true;
            tx.extended = true;
        }
        b't' => {}
        b'T' => tx.extended = true,
        b'd' => tx.fd = true,
        b'D' => {
            tx.fd = true;
            tx.extended = true;
        }
        b'b' => {
            tx.fd = true;
            tx.brs = true;
        }
        b'B' => {
            tx.fd = true;
            tx.brs = true;
            tx.extended = true;
        }
        _ => return Feedback::InvalidCommand,
    }

    // A frame with the FDF flag requires a data baudrate to be set.
    if tx.fd && !backend.using_fd(channel) {
        return Feedback::BaudrateNotSet;
    }

    let mut pos = 1;
    let id_len = if tx.extended { 8 } else { 3 };
    let Some(id) = parse_hex_value(buf, &mut pos, id_len) else {
        return Feedback::InvalidParameter;
    };
    if id > if tx.extended { MASK_29 } else { MASK_11 } {
        return Feedback::ParamOutOfRange;
    }
    tx.id = id;

    let Some(dlc) = parse_hex_value(buf, &mut pos, 1) else {
        return Feedback::InvalidParameter;
    };
    if !tx.fd && dlc > 8 {
        return Feedback::InvalidParameter;
    }
    tx.dlc = dlc as u8;

    // Remote frames may have DLC > 0 but never send data bytes. Missing data bytes stay zero.
    if !tx.remote {
        for slot in tx.data.iter_mut().take(dlc_to_bytes(tx.dlc)) {
            if pos >= buf.len() {
                break;
            }
            let Some(byte) = parse_hex_value(buf, &mut pos, 2) else {
                return Feedback::InvalidParameter;
            };
            *slot = byte as u8;
        }
    }

    // The host generates a marker for each frame, which is sent back when the frame has been acknowledged.
    if backend.flags(channel) & user_flags::TX_ECHO != 0 {
        let Some(marker) = parse_hex_value(buf, &mut pos, 2) else {
            return Feedback::InvalidParameter;
        };
        tx.marker = marker as u8;
    }

    if pos != buf.len() {
        return Feedback::InvalidParameter;
    }
    backend.store_tx_frame(channel, &tx)
}

/// `"F7E0,7FF;1F005000,1FFFFFFF"` sets a 11 bit filter 0x7E0 with mask 0x7FF and a 29 bit filter 0x1F005000.
fn host_filter<B: Backend>(backend: &mut B, channel: u8, buf: &[u8]) -> Feedback {
    let mut pos = 1;
    loop {
        let (digits_f, filter) = match parse_hex_delimiter(buf, &mut pos, b',') {
            Delimited::Found { digits, value } => (digits, value),
            // The end of the string after a semicolon or directly behind the command
            Delimited::End { .. } => return Feedback::Success,
            Delimited::Invalid => return Feedback::InvalidParameter,
        };
        let (digits_m, mask, last) = match parse_hex_delimiter(buf, &mut pos, b';') {
            Delimited::Found { digits, value } => (digits, value, false),
            Delimited::End { digits, value } => (digits, value, true),
            Delimited::Invalid => return Feedback::InvalidParameter,
        };
        let extended = match (digits_f, digits_m) {
            (3, 3) => false,
            (8, 8) => true,
            _ => return Feedback::InvalidParameter,
        };
        let result = backend.add_host_filter(channel, extended, filter, mask);
        if result != Feedback::Success {
            return result;
        }
        if last {
            return Feedback::Success;
        }
    }
}

/// `"F:P0A=7E0,7F0>2"` sets the pass filter 0x0A for the CAN IDs 7E0...7EF to channel 2.
/// `"F:B11=7E5,7FF>2"` sets the block filter 0x11 for the CAN ID 7E5 to channel 2.
/// `"f:07"` clears the bridge filter 0x07 and `"f:FF"` clears all bridge filters.
fn bridge_filter<B: Backend>(backend: &mut B, channel: u8, buf: &[u8], enable: bool) -> Feedback {
    let mut pos = 2;
    let mut block = false;
    if enable {
        match buf.get(pos) {
            Some(b'B') => block = true,
            Some(b'P') => {}
            _ => return Feedback::InvalidParameter,
        }
        pos += 1;
    }

    let Some(index) = parse_hex_value(buf, &mut pos, 2) else {
        return Feedback::InvalidParameter;
    };

    let (mut extended, mut filter, mut mask, mut dest) = (false, 0, 0, 0);
    if enable {
        if buf.get(pos) != Some(&b'=') {
            return Feedback::InvalidParameter;
        }
        pos += 1;
        let Delimited::Found { digits: digits_f, value } = parse_hex_delimiter(buf, &mut pos, b',') else {
            return Feedback::InvalidParameter;
        };
        filter = value;
        let Delimited::Found { digits: digits_m, value } = parse_hex_delimiter(buf, &mut pos, b'>') else {
            return Feedback::InvalidParameter;
        };
        mask = value;
        extended = match (digits_f, digits_m) {
            (3, 3) => false,
            (8, 8) => true,
            _ => return Feedback::InvalidParameter,
        };
        let Some(value) = parse_hex_value(buf, &mut pos, 1) else {
            return Feedback::InvalidParameter;
        };
        dest = value as u8;
    }
    backend.set_bridge_filter(channel, dest, index as u8, enable, extended, block, filter, mask)
}

/// `"*Flash:1A=48656C6C6F"` writes "Hello" to the flash segment 1A.
/// `"*Flash:1A?"` reads the flash segment 1A and returns `"+48656C6C6F\r"`.
fn flash<B: Backend>(backend: &mut B, channel: u8, buf: &[u8]) -> Feedback {
    let mut pos = 7;
    let Some(segment) = parse_hex_value(buf, &mut pos, 2) else {
        return Feedback::InvalidParameter;
    };
    let segment = segment as u8;

    let operation = buf.get(pos).copied();
    pos += 1;
    match operation {
        Some(b'?') => {
            if pos != buf.len() {
                return Feedback::InvalidParameter;
            }
            let Some(data) = backend.flash_read(segment) else {
                return Feedback::ParamOutOfRange;
            };
            // 2 hex digits per flash byte
            let mut hex = [0u8; crate::types::MAX_FLASH_DATA_LEN * 2 + 2];
            let mut len = 0;
            hex[len] = b'+';
            len += 1;
            for byte in data {
                hex[len] = nibble_to_ascii(byte >> 4);
                hex[len + 1] = nibble_to_ascii(byte & 0x0F);
                len += 2;
            }
            hex[len] = b'\r';
            len += 1;
            backend.send_to_host(channel, &hex[..len]);
            Feedback::RetString
        }
        Some(b'=') => {
            // The command is limited to SLCAN_MTU characters
            let mut data = [0u8; SLCAN_MTU / 2];
            let mut len = 0;
            while pos < buf.len() {
                let Some(slot) = data.get_mut(len) else {
                    return Feedback::ParamOutOfRange;
                };
                let Some(byte) = parse_hex_value(buf, &mut pos, 2) else {
                    return Feedback::InvalidParameter;
                };
                *slot = byte as u8;
                len += 1;
            }
            backend.flash_write(segment, &data[..len])
        }
        _ => Feedback::InvalidParameter,
    }
}

// ================================ To the host =====================================

/// A frame has been received, encode it as `"t1232AABB\r"`.
pub fn encode_rx(frame: &RxFrame, report_esi: bool) -> TextBuf<SLCAN_MTU> {
    let mut out = TextBuf::new();

    let mut command = match (frame.fd, frame.brs, frame.remote) {
        (false, _, true) => b'r',
        (false, _, false) => b't',
        (true, true, _) => b'b',
        (true, false, _) => b'd',
    };
    let id_len = if frame.extended {
        command -= 32; // make uppercase for 29 bit ID
        8
    } else {
        3
    };
    out.push(command);

    for digit in (0..id_len).rev() {
        out.push(nibble_to_ascii(((frame.id >> (digit * 4)) & 0xF) as u8));
    }
    out.push(nibble_to_ascii(frame.dlc & 0xF));

    if !frame.remote {
        for &byte in &frame.data[..dlc_to_bytes(frame.dlc)] {
            out.push_hex_u8(byte);
        }
    }
    if report_esi && frame.fd && frame.esi {
        out.push(b'S');
    }
    out.push(b'\r');
    out
}

/// A frame has been acknowledged: send the marker back to the host as `"M1A\r"`.
pub fn encode_tx_echo(event: &TxEvent) -> [u8; 4] {
    [b'M', nibble_to_ascii(event.marker >> 4), nibble_to_ascii(event.marker & 0xF), b'\r']
}

/// `"EXXXXXXXX\r"`: bus status and last protocol error are packed into the first byte.
pub fn encode_error(state: &ErrorState) -> TextBuf<10> {
    let mut out = TextBuf::new();
    out.push(b'E');
    out.push_hex_u8(state.bus_status | state.last_proto_err);
    out.push_hex_u8(state.app_flags);
    out.push_hex_u8(state.tx_err_count);
    out.push_hex_u8(state.rx_err_count);
    out.push(b'\r');
    out
}

/// `"L55\r"`
pub fn encode_busload(percent: u8) -> TextBuf<6> {
    let mut out = TextBuf::new();
    out.push(b'L');
    if percent >= 100 {
        out.push(b'0' + percent / 100);
    }
    if percent >= 10 {
        out.push(b'0' + (percent / 10) % 10);
    }
    out.push(b'0' + percent % 10);
    out.push(b'\r');
    out
}

/// `">message\r"`, the maximum message length is 80 characters.
pub fn encode_debug(message: &str) -> TextBuf<85> {
    let bytes = if message.len() > 80 { b"*** Dbg msg too long".as_slice() } else { message.as_bytes() };
    let mut out = TextBuf::new();
    out.push(b'>');
    for &byte in bytes {
        out.push(byte);
    }
    out.push(b'\r');
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::app_flags;
    use std::string::String;
    use std::vec::Vec;

    /// A firmware simulation which records everything.
    struct Sim {
        channels: u8,
        flags: [u8; 3],
        modes: [CanMode; 3],
        open: [bool; 3],
        fd: bool,
        output: Vec<(u8, Vec<u8>)>,
        timings: Vec<(bool, BitTiming)>,
        tx: Vec<(u8, TxFrame)>,
        filters: Vec<(bool, u32, u32)>,
        bridge: Vec<(u8, u8, bool, bool, bool, u32, u32)>,
        busload: Option<u32>,
        flash_written: Vec<u8>,
        leds: u32,
        dfu: u32,
        boot0_off: u32,
        identify: Option<bool>,
    }

    impl Sim {
        fn new(channels: u8) -> Self {
            Self {
                channels,
                flags: [user_flags::SLCAN_DEFAULT; 3],
                modes: [CanMode::Normal; 3],
                open: [false; 3],
                fd: false,
                output: Vec::new(),
                timings: Vec::new(),
                tx: Vec::new(),
                filters: Vec::new(),
                bridge: Vec::new(),
                busload: None,
                flash_written: Vec::new(),
                leds: 0,
                dfu: 0,
                boot0_off: 0,
                identify: None,
            }
        }

        /// Runs a command and returns the response.
        fn run(&mut self, command: &str) -> String {
            self.output.clear();
            parse_command(self, command.as_bytes());
            let mut text = String::new();
            for (_, part) in &self.output {
                text.push_str(core::str::from_utf8(part).unwrap());
            }
            text
        }

        fn feedback_on(&mut self) {
            self.flags[0] |= user_flags::FEEDBACK;
        }
    }

    impl Backend for Sim {
        fn channel_count(&self) -> u8 {
            self.channels
        }
        fn series(&self) -> Series {
            Series::G4
        }
        fn flags(&self, channel: u8) -> u8 {
            self.flags[channel as usize]
        }
        fn set_flags(&mut self, channel: u8, flags: u8) {
            self.flags[channel as usize] = flags;
        }
        fn mode(&self, channel: u8) -> CanMode {
            self.modes[channel as usize]
        }
        fn set_mode(&mut self, channel: u8, mode: CanMode) {
            self.modes[channel as usize] = mode;
        }
        fn is_open(&self, channel: u8) -> bool {
            self.open[channel as usize]
        }
        fn open(&mut self, channel: u8, _mode: CanMode) -> Feedback {
            if self.open[channel as usize] {
                return Feedback::AdapterMustBeClosed;
            }
            self.open[channel as usize] = true;
            Feedback::Success
        }
        fn close(&mut self, channel: u8) {
            self.open[channel as usize] = false;
        }
        fn using_fd(&self, _channel: u8) -> bool {
            self.fd
        }
        fn is_passive(&self, _channel: u8) -> bool {
            false
        }
        fn set_bit_timing(&mut self, _channel: u8, data: bool, timing: BitTiming) -> Feedback {
            self.timings.push((data, timing));
            Feedback::Success
        }
        fn add_host_filter(&mut self, _channel: u8, extended: bool, filter: u32, mask: u32) -> Feedback {
            self.filters.push((extended, filter, mask));
            Feedback::Success
        }
        fn clear_host_filters(&mut self, _channel: u8) -> Feedback {
            self.filters.clear();
            Feedback::Success
        }
        fn set_bridge_filter(&mut self, _channel: u8, dest: u8, index: u8, enable: bool, extended: bool, block: bool, filter: u32, mask: u32) -> Feedback {
            let _ = enable;
            self.bridge.push((dest, index, enable, extended, block, filter, mask));
            Feedback::Success
        }
        fn enable_busload(&mut self, _channel: u8, interval: u32) -> Feedback {
            self.busload = Some(interval);
            Feedback::Success
        }
        fn set_termination(&mut self, _channel: u8, _enable: bool) -> bool {
            false
        }
        fn blink_identify(&mut self, _channel: u8, enable: bool) {
            self.identify = Some(enable);
        }
        fn flash_rx_led(&mut self, _channel: u8) {
            self.leds += 1;
        }
        fn store_tx_frame(&mut self, channel: u8, frame: &TxFrame) -> Feedback {
            self.tx.push((channel, *frame));
            Feedback::Success
        }
        fn send_to_host(&mut self, channel: u8, data: &[u8]) {
            self.output.push((channel, data.to_vec()));
        }
        fn send_version(&mut self, channel: u8) {
            self.send_to_host(channel, b"+V\r");
        }
        fn enter_dfu(&mut self) -> Feedback {
            self.dfu += 1;
            Feedback::Success
        }
        fn disable_boot0(&mut self) -> Feedback {
            self.boot0_off += 1;
            Feedback::Success
        }
        fn boot0_enabled(&self) -> Option<bool> {
            Some(true)
        }
        fn flash_read(&self, segment: u8) -> Option<&'static [u8]> {
            match segment {
                0x1A => Some(b"Hello"),
                0x1B => Some(&[]),
                _ => None,
            }
        }
        fn flash_write(&mut self, _segment: u8, data: &[u8]) -> Feedback {
            self.flash_written = data.to_vec();
            Feedback::Success
        }
    }

    #[test]
    fn legacy_and_advanced_feedback() {
        let mut sim = Sim::new(1);
        assert_eq!(sim.run(""), "\r");
        assert_eq!(sim.run("X"), "\x07");
        // The feedback format is selected after the command has been executed
        assert_eq!(sim.run("MF"), "#\r");
        assert_eq!(sim.run("Mf"), "\r");
    }

    #[test]
    fn advanced_feedback_codes() {
        let mut sim = Sim::new(1);
        sim.feedback_on();
        assert_eq!(sim.run(""), "#\r");
        assert_eq!(sim.run("X"), "#1\r");
        assert_eq!(sim.run("A"), "#2\r");
        assert_eq!(sim.run("A1"), "#\r");
        sim.open[0] = true;
        assert_eq!(sim.run("A1"), "#4\r");
        assert_eq!(sim.run("MA"), "#4\r");
        assert_eq!(sim.run("M1"), "#4\r");
    }

    #[test]
    fn mode_flags() {
        let mut sim = Sim::new(1);
        sim.feedback_on();
        assert_eq!(sim.run("MEDMS"), "#\r");
        let flags = sim.flags[0];
        assert_ne!(flags & user_flags::ERROR_REPORT, 0);
        assert_ne!(flags & user_flags::DEBUG_REPORT, 0);
        assert_ne!(flags & user_flags::TX_ECHO, 0);
        assert_ne!(flags & user_flags::REPORT_ESI, 0);
        assert_eq!(sim.run("Med"), "#\r");
        assert_eq!(sim.flags[0] & user_flags::ERROR_REPORT, 0);
        assert_eq!(sim.run("M"), "#2\r");
        assert_eq!(sim.run("MX"), "#2\r");
        assert_eq!(sim.run("MR"), "#6\r", "no terminator on this board");
        assert_eq!(sim.run("MI"), "#\r");
        assert_eq!(sim.identify, Some(true));
        assert_eq!(sim.run("M1"), "#\r");
        assert_eq!(sim.modes[0], CanMode::BusMonitoring);
    }

    #[test]
    fn open_and_close() {
        let mut sim = Sim::new(1);
        sim.feedback_on();
        assert_eq!(sim.run("OI"), "#\r");
        assert!(sim.open[0]);
        assert_eq!(sim.modes[0], CanMode::InternalLoopback);
        assert_eq!(sim.run("O"), "#4\r");
        assert_eq!(sim.run("OX"), "#2\r");
        assert_eq!(sim.run("OSS"), "#2\r");

        // close sends no response, and resets everything
        assert_eq!(sim.run("C"), "");
        assert!(!sim.open[0]);
        assert_eq!(sim.flags[0], user_flags::SLCAN_DEFAULT);
        assert_eq!(sim.modes[0], CanMode::Normal);
        assert_eq!(sim.run("CX"), "\x07");
    }

    #[test]
    fn baudrates() {
        let mut sim = Sim::new(1);
        sim.feedback_on();
        assert_eq!(sim.run("S6"), "#\r");
        assert_eq!(sim.timings[0], (false, BitTiming { brp: 1, seg1: 239, seg2: 80, sjw: 79 }));
        assert_eq!(sim.run("SX"), "#2\r");
        assert_eq!(sim.run("S"), "#2\r");
        assert_eq!(sim.run("Y2"), "#\r");
        assert!(sim.timings[1].0);

        assert_eq!(sim.run("s1,239,80,79"), "#\r");
        assert_eq!(sim.timings[2], (false, BitTiming { brp: 1, seg1: 239, seg2: 80, sjw: 79 }));
        assert_eq!(sim.run("y2,29,10,9"), "#\r");
        assert_eq!(sim.run("s1,239,80"), "#2\r");
        assert_eq!(sim.run("s1,239,80,7x"), "#2\r");
    }

    #[test]
    fn transmit_classic() {
        let mut sim = Sim::new(1);
        sim.feedback_on();
        assert_eq!(sim.run("t600801020304050607083A"), "#2\r", "too many digits");
        assert_eq!(sim.run("t6008010203040506070 8"), "#2\r");

        assert_eq!(sim.run("t123311AA2"), "#2\r", "odd digit count");
        assert_eq!(sim.run("t1232011A2B"), "#2\r", "more bytes than the DLC");

        assert_eq!(sim.run("t1233AABBCC"), "#\r");
        let (_, tx) = sim.tx[0];
        assert_eq!(tx.id, 0x123);
        assert_eq!(tx.dlc, 3);
        assert_eq!(tx.data[..3], [0xAA, 0xBB, 0xCC]);
        assert!(!tx.extended && !tx.remote && !tx.fd);

        assert_eq!(sim.run("t8001FF"), "#=\r", "ID out of range");
        assert_eq!(sim.run("T1FFFFFFF0"), "#\r");
        assert!(sim.tx[1].1.extended);
        assert_eq!(sim.run("T200000000"), "#=\r", "ID out of range");
        assert_eq!(sim.run("t1239"), "#2\r", "classic frames have max DLC 8");
        assert_eq!(sim.run("r1238"), "#\r");
        assert!(sim.tx[2].1.remote);
        assert_eq!(sim.run("R000001238"), "#\r");
        assert!(sim.tx[3].1.remote && sim.tx[3].1.extended);
    }

    #[test]
    fn transmit_fd() {
        let mut sim = Sim::new(1);
        sim.feedback_on();
        assert_eq!(sim.run("d1230"), "#:\r", "no data baudrate set");
        sim.fd = true;
        assert_eq!(sim.run("d1230"), "#\r");
        assert_eq!(sim.run("b12300"), "#2\r");
        assert_eq!(sim.run("b1239000102030405060708090A0B"), "#\r");
        let tx = sim.tx[1].1;
        assert!(tx.fd && tx.brs);
        assert_eq!(tx.dlc, 9);
        assert_eq!(tx.data[11], 0x0B);
        assert_eq!(sim.run("D000001230"), "#\r");
        assert!(sim.tx[2].1.fd && sim.tx[2].1.extended && !sim.tx[2].1.brs);
        assert_eq!(sim.run("B000001230"), "#\r");
        assert!(sim.tx[3].1.brs);
    }

    #[test]
    fn transmit_with_marker() {
        let mut sim = Sim::new(1);
        sim.feedback_on();
        sim.flags[0] |= user_flags::TX_ECHO;
        assert_eq!(sim.run("t1231AA"), "#2\r", "marker is missing");
        assert_eq!(sim.run("t1231AA7F"), "#\r");
        assert_eq!(sim.tx[0].1.marker, 0x7F);
    }

    #[test]
    fn missing_data_bytes_are_zero() {
        let mut sim = Sim::new(1);
        sim.feedback_on();
        assert_eq!(sim.run("t1238AA"), "#\r");
        assert_eq!(sim.tx[0].1.dlc, 8);
        assert_eq!(sim.tx[0].1.data[..2], [0xAA, 0]);
    }

    #[test]
    fn channel_prefix() {
        let mut sim = Sim::new(3);
        assert_eq!(sim.run("&t1230"), "\r");
        assert_eq!(sim.tx[0].0, 1);
        assert_eq!(sim.run("$t1230"), "\r");
        assert_eq!(sim.tx[1].0, 2);
        assert_eq!(sim.output[0].0, 2);

        // Not available on a board with only one channel
        let mut sim = Sim::new(1);
        assert_eq!(sim.run("&t1230"), "\x07");
        let mut sim = Sim::new(2);
        assert_eq!(sim.run("$t1230"), "\x07");
    }

    #[test]
    fn host_filters() {
        let mut sim = Sim::new(1);
        sim.feedback_on();
        assert_eq!(sim.run("F7E0,7FF;1F005000,1FFFFFFF"), "#\r");
        assert_eq!(sim.filters, [(false, 0x7E0, 0x7FF), (true, 0x1F005000, 0x1FFFFFFF)]);
        assert_eq!(sim.run("f"), "#\r");
        assert!(sim.filters.is_empty());

        assert_eq!(sim.run("F7E0,7FF;"), "#\r", "trailing semicolon");
        assert_eq!(sim.run("f"), "#\r");
        assert_eq!(sim.run("F7E0,7FFF"), "#2\r", "different digit count");
        assert_eq!(sim.run("F7E0"), "#\r", "the C firmware ignores an incomplete filter at the end");
        assert_eq!(sim.run("F7X0,7FF"), "#2\r");
        assert_eq!(sim.run("F7E0,7XF"), "#2\r");
        assert_eq!(sim.run("fX"), "#2\r");
        assert!(sim.filters.is_empty());
    }

    #[test]
    fn bridge_filters() {
        let mut sim = Sim::new(3);
        sim.feedback_on();
        assert_eq!(sim.run("F:P0A=7E0,7F0>2"), "#\r");
        assert_eq!(sim.bridge[0], (2, 0x0A, true, false, false, 0x7E0, 0x7F0));
        assert_eq!(sim.run("F:B11=1F005000,1FFFFFFF>1"), "#\r");
        assert_eq!(sim.bridge[1], (1, 0x11, true, true, true, 0x1F005000, 0x1FFFFFFF));
        assert_eq!(sim.run("f:07"), "#\r");
        assert_eq!(sim.bridge[2], (0, 0x07, false, false, false, 0, 0));
        assert_eq!(sim.run("f:FF"), "#\r");
        assert_eq!(sim.bridge[3].1, 0xFF);

        assert_eq!(sim.run("F:X0A=7E0,7F0>2"), "#2\r");
        assert_eq!(sim.run("F:P0A:7E0,7F0>2"), "#2\r");
        assert_eq!(sim.run("F:P0A=7E0,7F0"), "#2\r");
        assert_eq!(sim.run("F:P0A=7E0,7F00>2"), "#2\r");
        assert_eq!(sim.run("F:P0A=7E0,7F0>"), "#2\r");
        assert_eq!(sim.run("F:"), "#2\r");
        assert_eq!(sim.run("f:"), "#2\r");
    }

    #[test]
    fn busload_command() {
        let mut sim = Sim::new(1);
        sim.feedback_on();
        assert_eq!(sim.run("L7"), "#\r");
        assert_eq!(sim.busload, Some(7));
        assert_eq!(sim.run("Lx"), "#2\r");
    }

    #[test]
    fn special_commands() {
        let mut sim = Sim::new(1);
        sim.feedback_on();
        assert_eq!(sim.run("*DFU"), "#\r");
        assert_eq!(sim.dfu, 1);
        assert_eq!(sim.run("*DF"), "#1\r");
        assert_eq!(sim.run("*Boot0:Off"), "#\r");
        assert_eq!(sim.boot0_off, 1);
        assert_eq!(sim.run("*Boot0:?"), "+1\r");
    }

    #[test]
    fn flash_commands() {
        let mut sim = Sim::new(1);
        sim.feedback_on();
        assert_eq!(sim.run("*Flash:1A?"), "+48656C6C6F\r");
        assert_eq!(sim.run("*Flash:1B?"), "+\r");
        assert_eq!(sim.run("*Flash:1C?"), "#=\r");
        assert_eq!(sim.run("*Flash:1A?x"), "#2\r");
        assert_eq!(sim.run("*Flash:1"), "#2\r");
        assert_eq!(sim.run("*Flash:1A"), "#2\r");
        assert_eq!(sim.run("*Flash:1A=48656C6C6F"), "#\r");
        assert_eq!(sim.flash_written, b"Hello");
        assert_eq!(sim.run("*Flash:1A=4"), "#2\r");
        assert_eq!(sim.run("*Flash:1A="), "#\r");
        assert!(sim.flash_written.is_empty(), "an empty write erases the segment");
    }

    #[test]
    fn rx_encoding() {
        let mut f = RxFrame::new();
        f.id = 0x12;
        f.dlc = 2;
        f.data[0] = 0xAB;
        f.data[1] = 0x0C;
        assert_eq!(encode_rx(&f, false).as_bytes(), b"t0122AB0C\r");

        f.remote = true;
        assert_eq!(encode_rx(&f, false).as_bytes(), b"r0122\r");

        f.remote = false;
        f.extended = true;
        f.id = 0x1FFF_FFFF;
        assert_eq!(encode_rx(&f, false).as_bytes(), b"T1FFFFFFF2AB0C\r");

        f.extended = false;
        f.id = 0x7FF;
        f.fd = true;
        assert_eq!(encode_rx(&f, false).as_bytes(), b"d7FF2AB0C\r");
        f.brs = true;
        f.esi = true;
        assert_eq!(encode_rx(&f, false).as_bytes(), b"b7FF2AB0C\r");
        assert_eq!(encode_rx(&f, true).as_bytes(), b"b7FF2AB0CS\r");

        // The longest frame fits into the buffer
        f.extended = true;
        f.dlc = 15;
        assert_eq!(encode_rx(&f, true).as_bytes().len(), 1 + 8 + 1 + 128 + 1 + 1);
    }

    #[test]
    fn reports() {
        let event = TxEvent { marker: 0xA5, ..Default::default() };
        assert_eq!(&encode_tx_echo(&event), b"MA5\r");

        let state = ErrorState {
            bus_status: crate::types::bus_status::PASSIVE,
            app_flags: app_flags::CAN_TX_OVERFLOW,
            last_proto_err: crate::types::proto_err::ACK,
            tx_err_count: 0x80,
            rx_err_count: 1,
            back_to_active: false,
        };
        assert_eq!(encode_error(&state).as_bytes(), b"E23048001\r");

        assert_eq!(encode_busload(0).as_bytes(), b"L0\r");
        assert_eq!(encode_busload(55).as_bytes(), b"L55\r");
        assert_eq!(encode_busload(100).as_bytes(), b"L100\r");

        assert_eq!(encode_debug("Hi").as_bytes(), b">Hi\r");
        assert_eq!(encode_debug(&"x".repeat(80)).as_bytes().len(), 82);
        assert_eq!(encode_debug(&"x".repeat(81)).as_bytes(), b">*** Dbg msg too long\r");
    }
}
