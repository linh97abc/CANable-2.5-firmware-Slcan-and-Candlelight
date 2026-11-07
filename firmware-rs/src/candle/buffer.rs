//! The FIFOs between CAN and USB (port of `Candlelight/buffer.c`).

use canable_core::fifo::{Fifo, HostFifo, HOST_FRAME_SIZE};
use canable_core::frame::{RxFrame, TxEvent, TxFrame};
use canable_core::gs::{self, msg, BLOB_HEADER, ECHO_RX_DATA};
use canable_core::types::{app_flags, user_flags, Feedback};
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::signal::Signal;

use super::control::Control;
use crate::app::App;
use crate::board::CHANNEL_COUNT;
use crate::system;

// If 3 Tx messages are in the Tx FIFO of the processor while 64 more Tx messages are in the buffer, we have
// 67 messages waiting for an ACK. If now another adapter acknowledges them all, we are flooded with 67 Tx
// events. So the host buffer should be larger than the CAN buffer to avoid the error USB_IN_OVERFLOW.
// At 100% busload with short CAN FD frames (1 MBaud / 5 MBaud) up to 28000 frames per second must be sent
// to the host. Use as much RAM as the processor allows.
const CAN_QUEUE_SIZE: usize = 64;
#[cfg(feature = "stm32g473")]
const HOST_QUEUE_SIZE: usize = 256; // 128 kB RAM, up to 3 channels
#[cfg(not(feature = "stm32g473"))]
const HOST_QUEUE_SIZE: usize = 112; // STM32G431: 32 kB RAM, STM32G0B1: 36 kB RAM

/// Wakes up the task that sends to the USB IN endpoint of each channel.
pub static HOST_WAKE: [Signal<ThreadModeRawMutex, ()>; CHANNEL_COUNT] = [const { Signal::new() }; CHANNEL_COUNT];

pub struct ChannelBuf {
    pub can_fifo: Fifo<TxFrame, CAN_QUEUE_SIZE>,
    pub host_fifo: HostFifo<HOST_QUEUE_SIZE>,
}

pub struct State {
    /// Global flag that enables the ElmüSoft protocol. It is not possible to enable it only for an
    /// individual channel, because ElmüSoft uses different USB interfaces while Legacy routes all traffic
    /// through the first USB interface.
    pub proto_elmue: bool,
    pub bufs: [ChannelBuf; CHANNEL_COUNT],
    pub control: Control,
}

impl State {
    pub const fn new() -> Self {
        Self {
            proto_elmue: false,
            bufs: [const { ChannelBuf { can_fifo: Fifo::new(), host_fifo: HostFifo::new() } }; CHANNEL_COUNT],
            control: Control::new(),
        }
    }
}

impl App {
    pub fn proto_init(&mut self) {
        self.user_flags = [user_flags::CANDLE_DEFAULT; CHANNEL_COUNT];
        self.control_init();
    }

    pub fn clear_fifos(&mut self, channel: u8, clear_can: bool, clear_host: bool) {
        let buf = &mut self.proto.bufs[channel as usize];
        if clear_can {
            buf.can_fifo.clear();
        }
        if clear_host {
            buf.host_fifo.clear();
        }
    }

    /// The legacy protocol routes all CAN channels through USB interface 0.
    fn usb_buf_index(&self, channel: u8) -> usize {
        if self.proto.proto_elmue {
            channel as usize
        } else {
            0
        }
    }

    fn push_to_host(&mut self, channel: u8, data: &[u8]) {
        let index = self.usb_buf_index(channel);
        // A FIFO overflow is reported in buf_process()
        if self.proto.bufs[index].host_fifo.push(data) {
            HOST_WAKE[index].signal(());
        }
    }

    pub fn buf_process(&mut self, channel: u8) {
        self.buf_process_can(channel);

        // The APP errors are deleted after sending them to the host. They must be refreshed here,
        // so the Rx + Tx LEDs stay ON permanently and show that there is a problem.
        let index = channel as usize;
        if self.proto.bufs[index].can_fifo.is_full() {
            self.errors[index].assert(app_flags::CAN_TX_OVERFLOW, false);
        }
        if self.proto.bufs[self.usb_buf_index(channel)].host_fifo.is_full() {
            self.errors[index].assert(app_flags::USB_IN_OVERFLOW, false);
        }
    }

    /// Sends a CAN packet to the CAN bus if the buffer has data.
    fn buf_process_can(&mut self, channel: u8) {
        let index = channel as usize;
        // This loop is new compared to the C firmware, which was called 100 times per millisecond.
        while self.can_is_tx_fifo_free(channel) {
            let Some(mut frame) = self.proto.bufs[index].can_fifo.pop() else {
                return;
            };
            // abort if the silent mode is enabled or the bus is off.
            if self.can_is_tx_allowed(channel) != Feedback::Success {
                self.errors[index].assert(app_flags::CAN_TX_FAIL, true);
                return;
            }

            self.can_send_packet(channel, &mut frame);

            // At this point the packet is in the CAN Tx FIFO, but it has not yet been transmitted to the CAN bus.
            if !self.proto.proto_elmue {
                // The legacy firmware sends a fake echo to the host after the packet was stored in the Tx FIFO.
                // This echo gives no information if the packet has really been sent, but this design error is
                // left unchanged for backwards compatibility. If Linux cangen does not receive this fake echo,
                // it stops sending after 10 USB OUT transfers with the error "No buffer space available".
                let rx = RxFrame::from_tx(&frame, system::timestamp_us());
                self.store_rx_packet_echo(channel, &rx, frame.marker as u32);
            }
        }
    }

    /// Takes data for the USB IN endpoint of this channel. Returns the count of bytes.
    pub fn take_host_data(&mut self, channel: u8, out: &mut [u8; gs::MAX_BLOB_SIZE]) -> usize {
        let index = channel as usize;
        let elmue = self.proto.proto_elmue;
        // The legacy protocol sends everything over the interface of channel 0.
        if !elmue && channel > 0 {
            return 0;
        }

        let buf = &mut self.proto.bufs[index];
        // Send multiple frames in one blob to the host if at least 2 frames are waiting.
        // The frames are directly copied, this keeps the processing fast at 100% busload.
        if elmue && self.user_flags[index] & user_flags::SEND_BLOBS != 0 && buf.host_fifo.len() >= 2 {
            let (frames, bytes) = buf.host_fifo.read_blob(&mut out[BLOB_HEADER..], 250);
            if frames > 0 {
                out[0] = frames as u8;
                out[1] = msg::RX_BLOB;
                return BLOB_HEADER + bytes;
            }
        }
        buf.host_fifo.pop_into(&mut out[..]).unwrap_or(0)
    }

    /// Handles a USB OUT transfer from the host (a frame or a blob of frames).
    pub fn store_host_transfer(&mut self, channel: u8, transfer: &[u8]) {
        let index = channel as usize;

        if self.proto.proto_elmue {
            if let Some(frame_count) = gs::blob_frame_count(transfer) {
                // If the host has sent more packets than fit into the FIFO -> reject them all.
                // The host must send the entire blob again after a short delay.
                let fifo = &self.proto.bufs[index].can_fifo;
                if fifo.len() + frame_count as usize > fifo.capacity() {
                    self.errors[index].assert(app_flags::CAN_TX_OVERFLOW, true);
                    return;
                }
                let mut offset = 0;
                for _ in 0..frame_count {
                    let Some(frame) = gs::next_blob_frame(transfer, &mut offset) else {
                        self.errors[index].assert(app_flags::CAN_TX_OVERFLOW, true);
                        return; // the host has sent an invalid blob
                    };
                    if !self.store_host_frame(channel, frame) {
                        return; // invalid frame or buffer overflow
                    }
                }
                return;
            }
        }
        self.store_host_frame(channel, transfer);
    }

    /// Enqueues a frame received from USB.
    fn store_host_frame(&mut self, channel: u8, frame: &[u8]) -> bool {
        let host = if self.proto.proto_elmue { gs::parse_tx_elmue(frame) } else { gs::parse_tx_legacy(frame) };
        let Some(host) = host else {
            self.errors[channel as usize].assert(app_flags::CAN_TX_FAIL, true);
            return false; // the host has sent an invalid frame
        };

        // The legacy protocol transmits the channel in the frame
        let channel = match host.channel {
            Some(frame_channel) if frame_channel as usize >= CHANNEL_COUNT => {
                self.errors[0].assert(app_flags::CAN_TX_FAIL, true);
                return false; // the host has sent an invalid channel
            }
            Some(frame_channel) => frame_channel,
            None => channel,
        };

        let using_fd = self.can_using_fd(channel);
        let passive = self.can_is_passive(channel);
        match gs::to_tx_frame(&host, using_fd, passive) {
            Ok(tx) => self.store_tx_packet(channel, &tx),
            Err(_) => {
                self.errors[channel as usize].assert(app_flags::CAN_TX_FAIL, true);
                false
            }
        }
    }

    /// Enqueues a packet for the CAN bus.
    pub fn store_tx_packet(&mut self, channel: u8, tx: &TxFrame) -> bool {
        if self.proto.bufs[channel as usize].can_fifo.push(tx) {
            return true;
        }
        // Inform the host immediately, so it stops sending more packets and displays an error to the user.
        self.errors[channel as usize].assert(app_flags::CAN_TX_OVERFLOW, true);
        false
    }

    /// Enqueues a CAN Rx packet for the host.
    pub fn store_rx_packet(&mut self, channel: u8, rx: &RxFrame) {
        self.store_rx_packet_echo(channel, rx, ECHO_RX_DATA);
    }

    fn store_rx_packet_echo(&mut self, channel: u8, rx: &RxFrame, echo_id: u32) {
        let use_timestamp = self.user_flags[channel as usize] & user_flags::TIMESTAMP != 0;
        let mut out = [0u8; HOST_FRAME_SIZE];
        let len = if self.proto.proto_elmue {
            gs::encode_rx_elmue(&mut out, rx, use_timestamp)
        } else {
            gs::encode_rx_legacy(&mut out, rx, channel, echo_id, use_timestamp)
        };
        self.push_to_host(channel, &out[..len]);
    }

    /// A CAN packet from the Tx FIFO has been acknowledged on the CAN bus --> send the marker to the host.
    /// The legacy protocol never comes here, it sends a fake echo.
    pub fn store_tx_echo(&mut self, channel: u8, event: &TxEvent) {
        if !self.proto.proto_elmue {
            return;
        }
        let use_timestamp = self.user_flags[channel as usize] & user_flags::TIMESTAMP != 0;
        let mut out = [0u8; HOST_FRAME_SIZE];
        let len = gs::encode_tx_echo(&mut out, event, use_timestamp);
        self.push_to_host(channel, &out[..len]);
    }

    /// If the error state has changed it is reported every 100 ms,
    /// if the error state did not change, the same state is reported only every 3000 ms.
    pub fn report_errors(&mut self, channel: u8, tick_now: u32) {
        let index = channel as usize;
        let enabled = self.user_flags[index] & user_flags::ERROR_REPORT != 0;
        let is_open = self.can_is_open(channel);
        let status = *self.can_status(channel);
        if !self.errors[index].is_report_due(enabled, is_open, &status, tick_now) {
            return;
        }

        let use_timestamp = self.user_flags[index] & user_flags::TIMESTAMP != 0;
        let mut out = [0u8; HOST_FRAME_SIZE];
        let state = *self.errors[index].state();
        let len = gs::encode_error(&mut out, &state, self.proto.proto_elmue, channel, system::timestamp_us(), use_timestamp);
        self.push_to_host(channel, &out[..len]);
        self.errors[index].clear();
    }

    pub fn report_busload(&mut self, channel: u8, percent: u8) {
        self.push_to_host(channel, &gs::encode_busload(percent));
    }

    /// Sends a debug message. The maximum length is 78 characters.
    /// `USR_DebugReport` is only set if the ElmüSoft protocol is enabled.
    pub fn send_debug(&mut self, channel: u8, message: &str) {
        if self.user_flags[channel as usize] & user_flags::DEBUG_REPORT == 0 {
            return;
        }
        let mut out = [0u8; HOST_FRAME_SIZE];
        let len = gs::encode_string(&mut out, message);
        self.push_to_host(channel, &out[..len]);
    }

    pub fn send_debug_bytes(&mut self, channel: u8, message: &[u8]) {
        // The firmware generates only ASCII
        if let Ok(text) = core::str::from_utf8(message) {
            self.send_debug(channel, text);
        }
    }
}
