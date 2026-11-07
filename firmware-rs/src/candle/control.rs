//! SETUP requests on endpoint 0 (port of `Candlelight/control.c`).

use canable_core::bitrate::BitTiming;
use canable_core::gs::{self, bus_state, dev_flag, filter_op, req, MS_EXT_PROPERTY_LEN, MS_FEATURE_MAX};
use canable_core::types::{user_flags, CanMode, Feedback, MAX_FLASH_DATA_LEN};
use embassy_usb::control::{InResponse, OutResponse, Recipient, Request, RequestType};

use crate::app::App;
use crate::board::{self, CHANNEL_COUNT, TERMINATION};
use crate::clocks::CAN_CLOCK_HZ;
use crate::system::{self, OptionByte};
use crate::HAL_VERSION;

/// Interface 1 is always the Firmware Update for backward compatibility.
pub const FIRMWARE_UPDATE_INTERFACE: u16 = 1;
pub const INTERFACE_COUNT: usize = CHANNEL_COUNT + 1;

// See "DFU Functional Descriptor 1.1.pdf" in the subfolder "Documentation".
const DFU_REQ_DETACH: u8 = 0;
const DFU_REQ_GET_STATUS: u8 = 3;
const DFU_REQ_CLEAR_STATUS: u8 = 4;
const DFU_STATE_APP_IDLE: u8 = 0;
const DFU_STATE_APP_DETACH: u8 = 1;
const DFU_STATE_ERROR: u8 = 10;

pub struct Control {
    /// `eFeedback` of the last SETUP request. Set to Success at startup.
    last_error: u8,
    dfu_state: u8,
    /// Index of a string for vendor specific errors. Here it transmits the feedback code.
    dfu_string_index: u8,
}

impl Control {
    pub const fn new() -> Self {
        Self { last_error: 0, dfu_state: 0, dfu_string_index: 0 }
    }
}

fn is_class_or_vendor(request: &Request) -> bool {
    matches!(request.request_type, RequestType::Class | RequestType::Vendor)
}

fn copy(buf: &mut [u8], data: &[u8]) -> Option<usize> {
    buf[..data.len()].copy_from_slice(data);
    Some(data.len())
}

impl App {
    pub fn control_init(&mut self) {
        self.proto.control.last_error = Feedback::Success as u8;
        self.dfu_reset_status();
    }

    pub fn dfu_reset_status(&mut self) {
        self.proto.control.dfu_state = DFU_STATE_APP_IDLE;
        self.proto.control.dfu_string_index = 0xFF; // no string or feedback code available
    }

    fn set_error(&mut self, error: Feedback) {
        self.proto.control.last_error = error as u8;
    }

    /// The first stage of a request: resolves the channel in `wValue` and clears the last error.
    /// Returns `None` if the request must be rejected.
    fn setup_channel(&mut self, request: &Request) -> Option<u8> {
        // To enable the ElmüSoft commands the host must send GS_ReqSetDeviceMode with ELM_DevFlagProtocolElmue first.
        if request.request >= req::ELM_FIRST && !self.proto.proto_elmue {
            self.set_error(Feedback::InvalidCommand);
            return None;
        }

        let last_channel = CHANNEL_COUNT as u16 - 1;
        let channel = match request.request {
            // wValue is the pin ID
            req::ELM_GET_PIN_STATUS => 0,
            // wValue is the flash segment
            req::ELM_READ_FLASH | req::ELM_WRITE_FLASH => {
                if request.value > 255 || system::flash_addr(request.value as u8).is_none() {
                    self.set_error(Feedback::ParamOutOfRange); // the segment is occupied by the firmware
                    return None;
                }
                0
            }
            // For per-device messages wValue is ignored (the Linux driver sets wValue = 1).
            req::SET_HOST_FORMAT | req::GET_DEVICE_VERSION | req::GET_TIMESTAMP | req::ELM_SET_PIN_STATUS | req::ELM_GET_BOARD_INFO => {
                request.value.min(last_channel)
            }
            // For per-channel messages wValue must be a valid channel.
            _ => {
                if request.value > last_channel {
                    self.set_error(Feedback::InvalidParameter);
                    return None;
                }
                request.value
            }
        } as u8;

        // If the channel is closed the Rx LED indicates that a USB Setup command was received.
        if !self.can_is_open(channel) {
            self.led_flash_rx(channel);
        }
        self.set_error(Feedback::Success);
        Some(channel)
    }

    // ------------------------------------------- IN --------------------------------------------------

    /// A request with data to the host. Returns the count of bytes in `buf`.
    fn control_request_in(&mut self, request: &Request, buf: &mut [u8]) -> Option<usize> {
        // GetLastError always sends a valid response even if the ElmüSoft protocol is not enabled.
        if request.request == req::ELM_GET_LAST_ERROR {
            buf[0] = self.proto.control.last_error;
            return Some(1);
        }

        let channel = self.setup_channel(request)?;

        match request.request {
            req::GET_CAPABILITIES => copy(buf, &gs::capability(feature_flags(), CAN_CLOCK_HZ)[..40]),
            req::GET_CAPABILITIES_FD => copy(buf, &gs::capability(feature_flags(), CAN_CLOCK_HZ)),
            req::GET_DEVICE_VERSION => {
                copy(buf, &gs::device_version(HAL_VERSION, CHANNEL_COUNT as u8, board::FIRMWARE_VERSION_BCD))
            }
            req::GET_TIMESTAMP => copy(buf, &system::timestamp_us().to_le_bytes()),
            req::GET_ERROR_STATE => {
                let mut out = [0u8; 12];
                let state = if self.can_is_open(channel) {
                    let status = self.can_status(channel);
                    out[4..8].copy_from_slice(&(status.rx_err_count as u32).to_le_bytes());
                    out[8..12].copy_from_slice(&(status.tx_err_count as u32).to_le_bytes());
                    if status.bus_off {
                        bus_state::OFF
                    } else if status.passive {
                        bus_state::PASSIVE
                    } else if status.warning {
                        bus_state::WARNING
                    } else {
                        bus_state::ACTIVE
                    }
                } else {
                    bus_state::STOPPED
                };
                out[..4].copy_from_slice(&state.to_le_bytes());
                copy(buf, &out)
            }
            req::GET_TERMINATION => match self.can_get_termination(channel) {
                Some(enabled) => {
                    let value = if enabled { gs::TERMINATION_ON } else { gs::TERMINATION_OFF };
                    copy(buf, &value.to_le_bytes())
                }
                None => {
                    self.set_error(Feedback::UnsupportedFeature);
                    None
                }
            },
            req::ELM_GET_BOARD_INFO => {
                let flags = if board::QUARTZ_HZ > 0 { gs::BRD_QUARTZ_IN_USE } else { 0 };
                copy(buf, &gs::board_info(system::device_id(), board::MCU_NAME, board::ADAPTER_NAME, flags))
            }
            // ePinID is transmitted in wValue, because processor pins do not depend on channels.
            req::ELM_GET_PIN_STATUS => {
                if request.value != gs::PINID_BOOT0 {
                    self.set_error(Feedback::InvalidParameter);
                    return None;
                }
                let status = if system::is_option_enabled(OptionByte::Boot0Enable) { gs::PINST_ENABLED } else { 0 };
                copy(buf, &status.to_le_bytes())
            }
            req::ELM_READ_FLASH => {
                let data = system::flash_read(request.value as u8)?;
                copy(buf, data)
            }
            _ => {
                self.set_error(Feedback::InvalidCommand);
                None
            }
        }
    }

    // ------------------------------------------- OUT -------------------------------------------------

    /// A request with data from the host. Errors in the content of the data do not reject the request.
    /// They are only reported by `ELM_GET_LAST_ERROR`. This is the same as in the C firmware, where the HAL
    /// does not allow to stall endpoint 0 in the data stage.
    fn control_request_out(&mut self, request: &Request, data: &[u8]) -> OutResponse {
        let Some(channel) = self.setup_channel(request) else {
            return OutResponse::Rejected;
        };

        let min_len = match request.request {
            req::SET_HOST_FORMAT | req::IDENTIFY | req::SET_TERMINATION => 4,
            req::SET_BIT_TIMING | req::SET_BIT_TIMING_FD => gs::SIZE_BIT_TIMING,
            req::SET_DEVICE_MODE => gs::SIZE_DEVICE_MODE,
            req::ELM_SET_FILTER => gs::SIZE_FILTER,
            req::ELM_SET_BUS_LOAD_REPORT => 1,
            req::ELM_SET_PIN_STATUS => gs::SIZE_PIN_STATUS,
            req::ELM_WRITE_FLASH => {
                if request.length as usize > MAX_FLASH_DATA_LEN {
                    self.set_error(Feedback::ParamOutOfRange);
                    return OutResponse::Rejected;
                }
                0
            }
            _ => {
                self.set_error(Feedback::InvalidCommand);
                return OutResponse::Rejected;
            }
        };
        // The host has sent incomplete OUT data
        if data.len() < min_len {
            self.set_error(Feedback::InvalidParameter);
            return OutResponse::Rejected;
        }

        let result = match request.request {
            req::SET_HOST_FORMAT => {
                // The legacy firmware exchanges all data in host byte order. The application sends the
                // value 0xbeef indicating the desired byte order. Only little endian is supported.
                if gs::get_u32(data, 0) == 0xBEEF {
                    Feedback::Success
                } else {
                    Feedback::UnsupportedFeature
                }
            }
            req::SET_BIT_TIMING | req::SET_BIT_TIMING_FD => {
                let (brp, seg1, seg2, sjw) = gs::parse_bit_timing(data);
                let timing = BitTiming { brp, seg1, seg2, sjw };
                self.can_set_bit_timing(channel, request.request == req::SET_BIT_TIMING_FD, timing)
            }
            req::SET_DEVICE_MODE => self.control_set_device_mode(channel, gs::get_u32(data, 0), gs::get_u32(data, 4)),
            req::IDENTIFY => {
                self.led_blink_identify(channel, gs::get_u32(data, 0) != 0);
                Feedback::Success
            }
            req::SET_TERMINATION => {
                if self.can_set_termination(channel, gs::get_u32(data, 0) == gs::TERMINATION_ON) {
                    Feedback::Success
                } else {
                    Feedback::UnsupportedFeature
                }
            }
            req::ELM_SET_FILTER => self.control_set_filter(channel, data),
            req::ELM_SET_BUS_LOAD_REPORT => self.can_enable_busload(channel, data[0] as u32),
            req::ELM_SET_PIN_STATUS => {
                // Enabling the pin needs not to be implemented here.
                // It is automatically enabled when entering DFU mode.
                if gs::get_u16(data, 2) == gs::PINID_BOOT0 && gs::get_u16(data, 0) == gs::PINOP_DISABLE {
                    system::set_option_bytes(OptionByte::Boot0Disable, self.can_is_any_open())
                } else {
                    Feedback::InvalidParameter
                }
            }
            req::ELM_WRITE_FLASH => system::flash_write(request.value as u8, data),
            _ => Feedback::InvalidCommand,
        };
        self.set_error(result);
        OutResponse::Accepted
    }

    fn control_set_device_mode(&mut self, channel: u8, mode: u32, flags: u32) -> Feedback {
        // ------------------------- 1.) Error Checking --------------------------------

        if mode != gs::MODE_START && mode != gs::MODE_RESET {
            return Feedback::InvalidParameter;
        }
        if mode == gs::MODE_START {
            if self.can_is_open(channel) {
                return Feedback::AdapterMustBeClosed;
            }
            // CAN FD is enabled automatically as soon as a data bitrate has been set.
            if flags & dev_flag::CAN_FD != 0 && !self.can_using_fd(channel) {
                return Feedback::BaudrateNotSet;
            }
        }

        // ------------------------- 2.) Set Flags -------------------------------------

        // The protocol is global for all channels, it stays enabled until all channels have been closed.
        if !self.can_is_any_open() {
            self.proto.proto_elmue = false;
        }
        if flags & dev_flag::PROTOCOL_ELMUE != 0 {
            self.proto.proto_elmue = true;
        }

        let index = channel as usize;
        self.user_flags[index] = user_flags::CANDLE_DEFAULT; // reset the channel flags to their default
        if flags & dev_flag::ONE_SHOT != 0 {
            self.user_flags[index] &= !user_flags::RETRANSMIT;
        }
        if flags & dev_flag::TIMESTAMP != 0 {
            self.user_flags[index] |= user_flags::TIMESTAMP;
        }
        if self.proto.proto_elmue {
            if flags & dev_flag::SEND_USB_BLOBS != 0 {
                self.user_flags[index] |= user_flags::SEND_BLOBS;
            }
            // When the ElmüSoft protocol is enabled, also debug messages are enabled by default.
            for value in &mut self.user_flags {
                *value |= user_flags::DEBUG_REPORT;
            }
        }

        // ------------------------- 3.) Start / Reset ----------------------------------

        if mode == gs::MODE_RESET {
            self.can_close(channel); // no error if already closed
            return Feedback::Success;
        }

        let listen_only = flags & dev_flag::LISTEN_ONLY != 0;
        let loopback = flags & dev_flag::LOOPBACK != 0;
        let open_mode = match (listen_only, loopback) {
            (true, false) => CanMode::BusMonitoring, // Do not send ACK to the CAN bus
            (true, true) => CanMode::InternalLoopback, // Do not send neither ACK nor packets to the CAN bus, Loopback Tx -> Rx
            (false, true) => CanMode::ExternalLoopback, // Send packets to the CAN bus and Loopback Tx -> Rx
            (false, false) => CanMode::Normal,
        };
        self.can_open(channel, open_mode)
    }

    /// `kFilter`: Operation u8, Filter u32, Mask u32, Index u8, DestChannel u8, Reserved[6]
    fn control_set_filter(&mut self, channel: u8, data: &[u8]) -> Feedback {
        let filter = gs::get_u32(data, 1);
        let mask = gs::get_u32(data, 5);
        let index = data[9];
        let dest = data[10];
        match data[0] {
            filter_op::HOST_CLEAR => self.can_clear_host_filters(channel),
            filter_op::HOST_PASS_11 => self.can_add_host_filter(channel, false, filter, mask),
            filter_op::HOST_PASS_29 => self.can_add_host_filter(channel, true, filter, mask),
            filter_op::BRIDGE_CLEAR => self.can_set_bridge_filter(channel, dest, index, false, false, false, filter, mask),
            filter_op::BRIDGE_PASS_11 => self.can_set_bridge_filter(channel, dest, index, true, false, false, filter, mask),
            filter_op::BRIDGE_PASS_29 => self.can_set_bridge_filter(channel, dest, index, true, true, false, filter, mask),
            filter_op::BRIDGE_BLOCK_11 => self.can_set_bridge_filter(channel, dest, index, true, false, true, filter, mask),
            filter_op::BRIDGE_BLOCK_29 => self.can_set_bridge_filter(channel, dest, index, true, true, true, filter, mask),
            _ => Feedback::InvalidParameter,
        }
    }

    // ------------------------------------------- DFU -------------------------------------------------

    /// A request to the firmware update interface. In the application only a reduced interface is available.
    fn dfu_request_out(&mut self, request: &Request) -> OutResponse {
        match request.request {
            DFU_REQ_DETACH => {
                self.dfu_reset_status();

                // Enter DFU mode with a delay of 300 ms. If the pin BOOT0 was disabled the user must reconnect
                // the USB cable. Inform the firmware updater by returning the state AppDetach.
                match self.dfu_switch_to_bootloader() {
                    Feedback::Success => {}
                    Feedback::ResetRequired => self.proto.control.dfu_state = DFU_STATE_APP_DETACH,
                    error => {
                        self.proto.control.dfu_state = DFU_STATE_ERROR;
                        self.proto.control.dfu_string_index = error as u8;
                    }
                }
                OutResponse::Accepted
            }
            DFU_REQ_CLEAR_STATUS => {
                self.dfu_reset_status();
                OutResponse::Accepted
            }
            _ => OutResponse::Rejected,
        }
    }

    fn dfu_request_in(&mut self, request: &Request, buf: &mut [u8]) -> Option<usize> {
        if request.request != DFU_REQ_GET_STATUS {
            return None;
        }
        // kDfuStatus: bStatus, bwPollTimeout[3], bState, iString
        copy(buf, &[0, 0, 0, 0, self.proto.control.dfu_state, self.proto.control.dfu_string_index])
    }

    // ------------------------------------- Called from the USB stack -------------------------------------

    pub fn on_control_in<'a>(&mut self, request: Request, buf: &'a mut [u8]) -> Option<InResponse<'a>> {
        // Microsoft OS SETUP requests, required for automatic driver installation on Windows.
        // Windows sends an interface request, but for testing with WinUSB also a device request is answered.
        if request.request == gs::MS_OS_VENDOR_CODE
            && matches!(request.recipient, Recipient::Device | Recipient::Interface)
            && (request.value as usize) < INTERFACE_COUNT
        {
            match request.index {
                4 => {
                    let mut descriptor = [0u8; MS_FEATURE_MAX];
                    let len = gs::ms_feature_descriptor(&mut descriptor, INTERFACE_COUNT as u8);
                    buf[..len].copy_from_slice(&descriptor[..len]);
                    return Some(InResponse::Accepted(&buf[..len]));
                }
                5 => {
                    let mut descriptor = [0u8; MS_EXT_PROPERTY_LEN];
                    gs::ms_ext_property_descriptor(&mut descriptor, request.value == FIRMWARE_UPDATE_INTERFACE);
                    buf[..descriptor.len()].copy_from_slice(&descriptor);
                    return Some(InResponse::Accepted(&buf[..descriptor.len()]));
                }
                _ => {}
            }
        }

        if !is_class_or_vendor(&request) {
            return None;
        }
        let len = if request.index == FIRMWARE_UPDATE_INTERFACE {
            if request.recipient == Recipient::Interface && request.request_type == RequestType::Class {
                self.dfu_request_in(&request, buf)
            } else {
                None
            }
        } else {
            self.control_request_in(&request, buf)
        };
        Some(match len {
            Some(len) => InResponse::Accepted(&buf[..len]),
            None => InResponse::Rejected,
        })
    }

    pub fn on_control_out(&mut self, request: Request, data: &[u8]) -> Option<OutResponse> {
        if !is_class_or_vendor(&request) {
            return None;
        }
        Some(if request.index == FIRMWARE_UPDATE_INTERFACE {
            if request.recipient == Recipient::Interface && request.request_type == RequestType::Class {
                self.dfu_request_out(&request)
            } else {
                OutResponse::Rejected
            }
        } else {
            self.control_request_out(&request, data)
        })
    }
}

fn feature_flags() -> u32 {
    let mut flags = dev_flag::LISTEN_ONLY
        | dev_flag::LOOPBACK
        | dev_flag::ONE_SHOT
        | dev_flag::TIMESTAMP
        | dev_flag::IDENTIFY
        | dev_flag::CAN_FD
        | dev_flag::BIT_TIMING_FD
        | dev_flag::GET_ERROR_STATE
        | dev_flag::PROTOCOL_ELMUE
        | dev_flag::SEND_USB_BLOBS;
    if TERMINATION[0].is_some() {
        flags |= dev_flag::TERMINATION;
    }
    flags
}
