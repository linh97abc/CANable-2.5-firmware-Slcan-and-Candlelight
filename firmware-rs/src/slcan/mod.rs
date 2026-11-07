//! Slcan protocol: ASCII commands over a virtual COM port (port of `Slcan/control.c` and `Slcan/buffer.c`).

pub mod usb;

use core::fmt::Write;

use canable_core::bitrate::{BitTiming, Series, LIMITS_DATA, LIMITS_NOMINAL};
use canable_core::fifo::{ByteRing, Fifo};
use canable_core::frame::{RxFrame, TxEvent, TxFrame};
use canable_core::hex::TextBuf;
use canable_core::slcan::{self, Backend, SLCAN_VERSION};
use canable_core::types::{app_flags, user_flags, CanMode, Feedback};
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::signal::Signal;

use crate::app::App;
use crate::board::{self, CHANNEL_COUNT};
use crate::clocks::{CAN_CLOCK_HZ, SERIES};
use crate::system::{self, OptionByte};
use crate::HAL_VERSION;

/// The C firmware has 3 buffers of 4096 bytes for the data to the host, this is one ring with the same RAM.
const CDC_TX_BUF_SIZE: usize = 3 * 4096;
const CAN_TX_QUEUE_LEN: usize = 64;

/// Wakes up the task that sends to the USB IN endpoint.
pub static CDC_TX_WAKE: Signal<ThreadModeRawMutex, ()> = Signal::new();

pub struct State {
    pub cdc_tx: ByteRing<CDC_TX_BUF_SIZE>,
    can_tx: [Fifo<TxFrame, CAN_TX_QUEUE_LEN>; CHANNEL_COUNT],
    modes: [CanMode; CHANNEL_COUNT],
}

impl State {
    pub const fn new() -> Self {
        Self {
            cdc_tx: ByteRing::new(),
            can_tx: [const { Fifo::new() }; CHANNEL_COUNT],
            modes: [CanMode::Normal; CHANNEL_COUNT],
        }
    }
}

impl App {
    pub fn proto_init(&mut self) {
        // all the other flags must be enabled by the user
        self.user_flags = [user_flags::SLCAN_DEFAULT; CHANNEL_COUNT];
    }

    pub fn clear_fifos(&mut self, channel: u8, _clear_can: bool, _clear_host: bool) {
        self.proto.can_tx[channel as usize].clear();
    }

    /// Enqueues data for the transmission over USB CDC to the host.
    /// The channel identifier character is stored together with the data.
    fn enqueue_cdc(&mut self, channel: u8, data: &[u8]) {
        let prefix: &[u8] = match channel {
            0 => b"",
            1 => b"&",
            _ => b"$",
        };
        if self.proto.cdc_tx.free() < prefix.len() + data.len() {
            self.errors[channel as usize].assert(app_flags::USB_IN_OVERFLOW, false); // the data does not fit in the buffer
            return;
        }
        self.proto.cdc_tx.push_all(prefix);
        self.proto.cdc_tx.push_all(data);
        CDC_TX_WAKE.signal(());
    }

    pub fn buf_process(&mut self, channel: u8) {
        let index = channel as usize;
        while !self.proto.can_tx[index].is_empty() && self.can_is_tx_fifo_free(channel) {
            if let Some(mut frame) = self.proto.can_tx[index].pop() {
                // At this point the Tx packet is in the CAN Tx FIFO, but it has not yet been transmitted.
                self.can_send_packet(channel, &mut frame);
            }
        }
        // report buffer full always --> Rx + Tx LED are permanently ON
        if self.proto.can_tx[index].is_full() {
            self.errors[index].assert(app_flags::CAN_TX_OVERFLOW, false);
        }
    }

    /// Enqueues a Tx packet to be sent to the CAN bus.
    pub fn store_tx_packet(&mut self, channel: u8, frame: &TxFrame) -> Feedback {
        let allowed = self.can_is_tx_allowed(channel);
        if allowed != Feedback::Success {
            return allowed; // not open, silent mode, bus off
        }
        if !self.proto.can_tx[channel as usize].push(frame) {
            self.errors[channel as usize].assert(app_flags::CAN_TX_OVERFLOW, false);
            return Feedback::TxBufferFull;
        }
        Feedback::Success
    }

    pub fn store_rx_packet(&mut self, channel: u8, frame: &RxFrame) {
        let report_esi = self.user_flags[channel as usize] & user_flags::REPORT_ESI != 0;
        let text = slcan::encode_rx(frame, report_esi);
        self.enqueue_cdc(channel, text.as_bytes());
    }

    /// Sends the same marker to the host that has been sent with the Tx packet.
    pub fn store_tx_echo(&mut self, channel: u8, event: &TxEvent) {
        self.enqueue_cdc(channel, &slcan::encode_tx_echo(event));
    }

    pub fn report_errors(&mut self, channel: u8, tick_now: u32) {
        let index = channel as usize;
        let enabled = self.user_flags[index] & user_flags::ERROR_REPORT != 0;
        let is_open = self.can_is_open(channel);
        let status = *self.can_status(channel);
        if !self.errors[index].is_report_due(enabled, is_open, &status, tick_now) {
            return;
        }
        let text = slcan::encode_error(self.errors[index].state());
        self.enqueue_cdc(channel, text.as_bytes());
        self.errors[index].clear();
    }

    pub fn report_busload(&mut self, channel: u8, percent: u8) {
        self.enqueue_cdc(channel, slcan::encode_busload(percent).as_bytes());
    }

    /// Sends a debug message. The maximum length is 80 characters.
    pub fn send_debug(&mut self, channel: u8, message: &str) {
        if self.user_flags[channel as usize] & user_flags::DEBUG_REPORT == 0 {
            return;
        }
        self.enqueue_cdc(channel, slcan::encode_debug(message).as_bytes());
    }

    pub fn send_debug_bytes(&mut self, channel: u8, message: &[u8]) {
        // The firmware generates only ASCII
        if let Ok(text) = core::str::from_utf8(message) {
            self.send_debug(channel, text);
        }
    }

    /// A received line is too long
    pub fn report_line_overflow(&mut self) {
        self.errors[0].assert(app_flags::USB_IN_OVERFLOW, false);
    }
}

impl Backend for App {
    fn channel_count(&self) -> u8 {
        CHANNEL_COUNT as u8
    }
    fn series(&self) -> Series {
        SERIES
    }
    fn flags(&self, channel: u8) -> u8 {
        self.user_flags[channel as usize]
    }
    fn set_flags(&mut self, channel: u8, flags: u8) {
        self.user_flags[channel as usize] = flags;
    }
    fn mode(&self, channel: u8) -> CanMode {
        self.proto.modes[channel as usize]
    }
    fn set_mode(&mut self, channel: u8, mode: CanMode) {
        self.proto.modes[channel as usize] = mode;
    }
    fn is_open(&self, channel: u8) -> bool {
        self.can_is_open(channel)
    }
    fn open(&mut self, channel: u8, mode: CanMode) -> Feedback {
        self.can_open(channel, mode)
    }
    fn close(&mut self, channel: u8) {
        self.can_close(channel);
    }
    fn using_fd(&self, channel: u8) -> bool {
        self.can_using_fd(channel)
    }
    fn is_passive(&self, channel: u8) -> bool {
        self.can_is_passive(channel)
    }
    fn set_bit_timing(&mut self, channel: u8, data: bool, timing: BitTiming) -> Feedback {
        self.can_set_bit_timing(channel, data, timing)
    }
    fn add_host_filter(&mut self, channel: u8, extended: bool, filter: u32, mask: u32) -> Feedback {
        self.can_add_host_filter(channel, extended, filter, mask)
    }
    fn clear_host_filters(&mut self, channel: u8) -> Feedback {
        self.can_clear_host_filters(channel)
    }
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
    ) -> Feedback {
        self.can_set_bridge_filter(channel, dest_channel, index, enable, extended, block, filter, mask)
    }
    fn enable_busload(&mut self, channel: u8, interval: u32) -> Feedback {
        self.can_enable_busload(channel, interval)
    }
    fn set_termination(&mut self, channel: u8, enable: bool) -> bool {
        self.can_set_termination(channel, enable)
    }
    fn blink_identify(&mut self, channel: u8, enable: bool) {
        self.led_blink_identify(channel, enable);
    }
    fn flash_rx_led(&mut self, channel: u8) {
        self.led_flash_rx(channel);
    }
    fn store_tx_frame(&mut self, channel: u8, frame: &TxFrame) -> Feedback {
        self.store_tx_packet(channel, frame)
    }
    fn send_to_host(&mut self, channel: u8, data: &[u8]) {
        self.enqueue_cdc(channel, data);
    }

    /// The host application needs the limits to calculate the bitrates (commands 's' and 'y').
    /// String responses start with '+', all other command responses start with '#'.
    fn send_version(&mut self, channel: u8) {
        let mut text = TextBuf::<260>::new();
        let (nom, data) = (LIMITS_NOMINAL, LIMITS_DATA);
        let serial = system::serial_number();
        let _ = write!(
            text,
            "+Board: {}\tMCU: {}\tDevID: {}\tFirmware: {}\tSlcan: {}\tClock: {}\tChannels: {}\tQuartz: {}\t\
             Limits: {},{},{},{},{},{},{},{}\tHAL: {}.{}.{}\tSerial: {}\r",
            board::ADAPTER_NAME,
            board::MCU_NAME,
            system::device_id(),
            board::FIRMWARE_VERSION_BCD,
            SLCAN_VERSION,
            CAN_CLOCK_HZ / 1_000_000,
            CHANNEL_COUNT,
            if board::QUARTZ_HZ > 0 { "Yes" } else { "No" },
            nom.brp_max,
            nom.seg1_max,
            nom.seg2_max,
            nom.sjw_max,
            data.brp_max,
            data.seg1_max,
            data.seg2_max,
            data.sjw_max,
            HAL_VERSION[0],
            HAL_VERSION[1],
            HAL_VERSION[2],
            core::str::from_utf8(&serial).unwrap_or("0"),
        );
        self.enqueue_cdc(channel, text.as_bytes());
    }

    fn enter_dfu(&mut self) -> Feedback {
        self.dfu_switch_to_bootloader()
    }
    fn disable_boot0(&mut self) -> Feedback {
        system::set_option_bytes(OptionByte::Boot0Disable, self.can_is_any_open())
    }
    fn boot0_enabled(&self) -> Option<bool> {
        Some(system::is_option_enabled(OptionByte::Boot0Enable))
    }
    fn flash_read(&self, segment: u8) -> Option<&'static [u8]> {
        system::flash_read(segment)
    }
    fn flash_write(&mut self, segment: u8, data: &[u8]) -> Feedback {
        system::flash_write(segment, data)
    }
}
