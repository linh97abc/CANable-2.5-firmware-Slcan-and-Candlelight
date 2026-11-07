//! Wire format of the Candlelight protocol: the legacy Geschwister Schneider (GS) protocol and the
//! ElmüSoft CANable 2.5 protocol. Everything on the wire is little endian and packed.
//!
//! The Linux driver defines the legacy part: `drivers/net/can/usb/gs_usb.c`.

use crate::bitrate::{BitLimits, LIMITS_DATA, LIMITS_NOMINAL};
use crate::dlc::{bytes_to_dlc, dlc_to_bytes};
use crate::error::ErrorState;
use crate::fifo::HOST_FRAME_SIZE;
use crate::frame::{RxFrame, TxEvent, TxFrame};
use crate::types::{app_flags, bus_status, proto_err, MASK_11, MASK_29};

/// Commands sent by the host in a SETUP request.
pub mod req {
    pub const SET_HOST_FORMAT: u8 = 0;
    pub const SET_BIT_TIMING: u8 = 1;
    pub const SET_DEVICE_MODE: u8 = 2;
    pub const GET_CAPABILITIES: u8 = 4;
    pub const GET_DEVICE_VERSION: u8 = 5;
    pub const GET_TIMESTAMP: u8 = 6;
    pub const IDENTIFY: u8 = 7;
    pub const SET_BIT_TIMING_FD: u8 = 10;
    pub const GET_CAPABILITIES_FD: u8 = 11;
    pub const SET_TERMINATION: u8 = 12;
    pub const GET_TERMINATION: u8 = 13;
    pub const GET_ERROR_STATE: u8 = 14;
    /// First request that requires the ElmüSoft protocol to be enabled.
    pub const ELM_FIRST: u8 = 20;
    pub const ELM_GET_BOARD_INFO: u8 = 20;
    pub const ELM_SET_FILTER: u8 = 21;
    pub const ELM_GET_LAST_ERROR: u8 = 22;
    pub const ELM_SET_BUS_LOAD_REPORT: u8 = 23;
    pub const ELM_SET_PIN_STATUS: u8 = 24;
    pub const ELM_GET_PIN_STATUS: u8 = 25;
    pub const ELM_READ_FLASH: u8 = 26;
    pub const ELM_WRITE_FLASH: u8 = 27;
}

/// `eDeviceFlags`: flags of `SET_DEVICE_MODE` and the features of `GET_CAPABILITIES`.
pub mod dev_flag {
    pub const LISTEN_ONLY: u32 = 0x00001;
    pub const LOOPBACK: u32 = 0x00002;
    pub const ONE_SHOT: u32 = 0x00008;
    pub const TIMESTAMP: u32 = 0x00010;
    pub const IDENTIFY: u32 = 0x00020;
    pub const CAN_FD: u32 = 0x00100;
    pub const BIT_TIMING_FD: u32 = 0x00400;
    pub const TERMINATION: u32 = 0x00800;
    pub const GET_ERROR_STATE: u32 = 0x02000;
    pub const PROTOCOL_ELMUE: u32 = 0x04000;
    pub const SEND_USB_BLOBS: u32 = 0x08000;
}

pub const MODE_RESET: u32 = 0;
pub const MODE_START: u32 = 1;
pub const TERMINATION_OFF: u32 = 0;
pub const TERMINATION_ON: u32 = 1;

/// `eBusState` of `GET_ERROR_STATE`.
pub mod bus_state {
    pub const ACTIVE: u32 = 0;
    pub const WARNING: u32 = 1;
    pub const PASSIVE: u32 = 2;
    pub const OFF: u32 = 3;
    pub const STOPPED: u32 = 4;
}

/// `eErrFlagsCanID`
mod erid {
    pub const TX_TIMEOUT: u32 = 0x0001;
    pub const CONTROLLER_PROBLEM: u32 = 0x0004;
    pub const PROTOCOL_VIOLATION: u32 = 0x0008;
    pub const NO_ACK: u32 = 0x0020;
    pub const BUS_OFF: u32 = 0x0040;
    pub const CRC: u32 = 0x0200;
}

/// `eErrFlagsByte1`
mod er1 {
    pub const RX_OVERFLOW: u8 = 0x01;
    pub const TX_OVERFLOW: u8 = 0x02;
    pub const RX_WARNING: u8 = 0x04;
    pub const TX_WARNING: u8 = 0x08;
    pub const RX_PASSIVE: u8 = 0x10;
    pub const TX_PASSIVE: u8 = 0x20;
    pub const BACK_ACTIVE: u8 = 0x40;
}

/// `eErrFlagsByte2`
mod er2 {
    pub const FORM: u8 = 0x02;
    pub const STUFF: u8 = 0x04;
    pub const BIT0: u8 = 0x08;
    pub const BIT1: u8 = 0x10;
}

pub const CAN_ID_ERROR: u32 = 0x2000_0000;
pub const CAN_ID_RTR: u32 = 0x4000_0000;
pub const CAN_ID_29BIT: u32 = 0x8000_0000;

pub const FRM_FDF: u8 = 0x02;
pub const FRM_BRS: u8 = 0x04;
pub const FRM_ESI: u8 = 0x08;

/// The frame is a Rx packet, any other value is echoed back to the host by the legacy protocol.
pub const ECHO_RX_DATA: u32 = 0xFFFF_FFFF;

/// The buffer size for USB IN and OUT transfers.
pub const MAX_BLOB_SIZE: usize = 2048;

/// `eMessageType`
pub mod msg {
    pub const TX_FRAME: u8 = 0x0A;
    pub const TX_ECHO: u8 = 0x0B;
    pub const RX_FRAME: u8 = 0x0C;
    pub const ERROR: u8 = 0x0D;
    pub const STRING: u8 = 0x0E;
    pub const BUSLOAD: u8 = 0x0F;
    pub const TX_BLOB: u8 = 0x10;
    pub const RX_BLOB: u8 = 0x11;
}

/// `sizeof(kBlob)`
pub const BLOB_HEADER: usize = 2;
/// `sizeof(kTxFrameElmue)`
const ELMUE_TX_HEADER: usize = 8;
/// Offset of the data bytes in the legacy frame
const LEGACY_DATA: usize = 12;
/// Maximum length of the string in a debug message.
pub const MAX_STRING_LEN: usize = HOST_FRAME_SIZE - 2;

/// `eFilterOperation`
pub mod filter_op {
    pub const HOST_CLEAR: u8 = 0;
    pub const HOST_PASS_11: u8 = 1;
    pub const HOST_PASS_29: u8 = 2;
    pub const BRIDGE_CLEAR: u8 = 10;
    pub const BRIDGE_PASS_11: u8 = 11;
    pub const BRIDGE_PASS_29: u8 = 12;
    pub const BRIDGE_BLOCK_11: u8 = 13;
    pub const BRIDGE_BLOCK_29: u8 = 14;
}

pub const SIZE_BIT_TIMING: usize = 20;
pub const SIZE_DEVICE_MODE: usize = 8;
pub const SIZE_FILTER: usize = 17;
pub const SIZE_PIN_STATUS: usize = 12;

pub const PINID_BOOT0: u16 = 1;
pub const PINOP_DISABLE: u16 = 5;
pub const PINST_ENABLED: u16 = 2;

pub const BRD_QUARTZ_IN_USE: u32 = 1;

fn put_u32(out: &mut [u8], offset: usize, value: u32) {
    out[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
}

/// Reads a little endian `u32`. Returns 0 if the buffer is too short.
pub fn get_u32(data: &[u8], offset: usize) -> u32 {
    match data.get(offset..offset + 4) {
        Some(b) => u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
        None => 0,
    }
}

/// Reads a little endian `u16`. Returns 0 if the buffer is too short.
pub fn get_u16(data: &[u8], offset: usize) -> u16 {
    match data.get(offset..offset + 2) {
        Some(b) => u16::from_le_bytes([b[0], b[1]]),
        None => 0,
    }
}

fn rx_can_id(id: u32, extended: bool, remote: bool) -> u32 {
    let mut can_id = if extended { (id & MASK_29) | CAN_ID_29BIT } else { id & MASK_11 };
    if remote {
        can_id |= CAN_ID_RTR;
    }
    can_id
}

fn rx_flags(f: &RxFrame) -> u8 {
    let mut flags = 0;
    if f.fd {
        flags |= FRM_FDF;
        if f.brs {
            flags |= FRM_BRS;
        }
        if f.esi {
            flags |= FRM_ESI;
        }
    }
    flags
}

/// Builds the legacy frame (`kHostFrameLegacy`), returns the length on the wire.
/// For CAN FD the legacy protocol always sends 76 or 80 bytes, for classic frames 20 or 24 bytes.
pub fn encode_rx_legacy(out: &mut [u8; HOST_FRAME_SIZE], f: &RxFrame, channel: u8, echo_id: u32, use_timestamp: bool) -> usize {
    out.fill(0);
    put_u32(out, 0, echo_id);
    put_u32(out, 4, rx_can_id(f.id, f.extended, f.remote));
    out[8] = f.dlc;
    out[9] = channel;
    out[10] = rx_flags(f);

    // The timestamp comes behind the data bytes
    let capacity = if f.fd { 64 } else { 8 };
    let count = if f.remote { 0 } else { dlc_to_bytes(f.dlc).min(capacity) };
    out[LEGACY_DATA..LEGACY_DATA + count].copy_from_slice(&f.data[..count]);
    put_u32(out, LEGACY_DATA + capacity, f.timestamp);

    LEGACY_DATA + capacity + if use_timestamp { 4 } else { 0 }
}

/// Builds `kRxFrameElmue`: only the data bytes that are in use are sent. Returns the length.
pub fn encode_rx_elmue(out: &mut [u8; HOST_FRAME_SIZE], f: &RxFrame, use_timestamp: bool) -> usize {
    let mut pos = 7;
    out[1] = msg::RX_FRAME;
    out[2] = rx_flags(f);
    put_u32(out, 3, rx_can_id(f.id, f.extended, f.remote));
    if use_timestamp {
        put_u32(out, pos, f.timestamp);
        pos += 4;
    }
    if f.remote {
        // For remote frames the DLC is transmitted in the first data byte.
        out[pos] = f.dlc;
        pos += 1;
    } else {
        let count = dlc_to_bytes(f.dlc);
        out[pos..pos + count].copy_from_slice(&f.data[..count]);
        pos += count;
    }
    out[0] = pos as u8;
    pos
}

/// Builds `kTxEchoElmue`, returns the length.
pub fn encode_tx_echo(out: &mut [u8; HOST_FRAME_SIZE], event: &TxEvent, use_timestamp: bool) -> usize {
    out[1] = msg::TX_ECHO;
    out[2] = event.marker;
    let mut len = 3;
    if use_timestamp {
        put_u32(out, 3, event.timestamp);
        len = 7;
    }
    out[0] = len as u8;
    len
}

/// Builds `kBusloadElmue`
pub const fn encode_busload(percent: u8) -> [u8; 3] {
    [3, msg::BUSLOAD, percent]
}

/// Builds `kStringElmue`, returns the length. Too long messages are replaced.
pub fn encode_string(out: &mut [u8; HOST_FRAME_SIZE], message: &str) -> usize {
    let bytes = if message.len() > MAX_STRING_LEN { b"*** Dbg msg too long".as_slice() } else { message.as_bytes() };
    out[0] = (bytes.len() + 2) as u8;
    out[1] = msg::STRING;
    out[2..2 + bytes.len()].copy_from_slice(bytes);
    2 + bytes.len()
}

/// Builds the error report: `kErrorElmue` or a legacy frame with `CAN_ID_ERROR`. Returns the length.
pub fn encode_error(
    out: &mut [u8; HOST_FRAME_SIZE],
    state: &ErrorState,
    elmue: bool,
    channel: u8,
    timestamp: u32,
    use_timestamp: bool,
) -> usize {
    let mut can_id = 0u32;
    let mut data = [0u8; 8];

    match state.bus_status {
        bus_status::OFF => can_id |= erid::BUS_OFF,
        bus_status::PASSIVE => {
            if state.tx_err_count > 0 {
                data[1] |= er1::TX_PASSIVE;
            }
            if state.rx_err_count > 0 {
                data[1] |= er1::RX_PASSIVE;
            }
        }
        bus_status::WARNING => {
            if state.tx_err_count > 0 {
                data[1] |= er1::TX_WARNING;
            }
            if state.rx_err_count > 0 {
                data[1] |= er1::RX_WARNING;
            }
        }
        _ => {
            if state.back_to_active {
                data[1] |= er1::BACK_ACTIVE;
            }
        }
    }

    match state.last_proto_err {
        proto_err::ACK => can_id |= erid::NO_ACK,
        proto_err::CRC => can_id |= erid::CRC,
        proto_err::STUFF => data[2] |= er2::STUFF,
        proto_err::FORM => data[2] |= er2::FORM,
        proto_err::BIT1 => data[2] |= er2::BIT1,
        proto_err::BIT0 => data[2] |= er2::BIT0,
        _ => {}
    }

    if !elmue {
        // The legacy protocol has no byte with the application flags --> clone them to ID and byte 1.
        if state.app_flags & app_flags::CAN_TX_TIMEOUT != 0 {
            can_id |= erid::TX_TIMEOUT;
        }
        if state.app_flags & app_flags::USB_IN_OVERFLOW != 0 {
            data[1] |= er1::RX_OVERFLOW;
        }
        if state.app_flags & app_flags::CAN_TX_OVERFLOW != 0 {
            data[1] |= er1::TX_OVERFLOW;
        }
        // Useless flags, the information is already in the bytes 1 and 2, but legacy software wants them.
        if data[1] > 0 {
            can_id |= erid::CONTROLLER_PROBLEM;
        }
        if data[2] > 0 {
            can_id |= erid::PROTOCOL_VIOLATION;
        }
    }

    data[5] = state.app_flags;
    data[6] = state.tx_err_count;
    data[7] = state.rx_err_count;

    if elmue {
        out[1] = msg::ERROR;
        put_u32(out, 2, can_id);
        out[6..14].copy_from_slice(&data);
        put_u32(out, 14, timestamp);
        let len = if use_timestamp { 18 } else { 14 };
        out[0] = len as u8;
        len
    } else {
        out.fill(0);
        put_u32(out, 0, ECHO_RX_DATA);
        put_u32(out, 4, can_id | CAN_ID_ERROR);
        out[8] = 8;
        out[9] = channel;
        out[LEGACY_DATA..LEGACY_DATA + 8].copy_from_slice(&data);
        put_u32(out, LEGACY_DATA + 8, timestamp);
        LEGACY_DATA + 8 + if use_timestamp { 4 } else { 0 }
    }
}

// ---------------------------------- From the host --------------------------------------

/// The header values of a frame that the host wants to send to CAN bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HostTx<'a> {
    /// Only the legacy protocol transmits the channel in the frame.
    pub channel: Option<u8>,
    pub can_id: u32,
    pub flags: u8,
    pub dlc: u8,
    pub marker: u8,
    pub payload: &'a [u8],
}

/// Parses `kTxFrameElmue`. Returns `None` for an invalid frame.
pub fn parse_tx_elmue(frame: &[u8]) -> Option<HostTx<'_>> {
    let (&size, _) = frame.split_first()?;
    let size = size as usize;
    if *frame.get(1)? != msg::TX_FRAME || size < ELMUE_TX_HEADER || size > frame.len() {
        return None;
    }
    let payload = &frame[ELMUE_TX_HEADER..size];
    let can_id = get_u32(frame, 3);

    // Remote frames never send data bytes. The host can write the DLC value into the first data byte.
    let dlc = if can_id & CAN_ID_RTR != 0 {
        payload.first().map_or(0, |&dlc| dlc.min(8))
    } else {
        bytes_to_dlc(payload.len())
    };
    Some(HostTx { channel: None, can_id, flags: frame[2], dlc, marker: frame[7], payload })
}

/// Parses `kHostFrameLegacy`. Returns `None` if the transfer is too short.
pub fn parse_tx_legacy(frame: &[u8]) -> Option<HostTx<'_>> {
    if frame.len() < LEGACY_DATA {
        return None;
    }
    Some(HostTx {
        channel: Some(frame[9]),
        can_id: get_u32(frame, 4),
        flags: frame[10],
        dlc: frame[8],
        // The marker in the FDCAN is limited to 8 bit. The Linux driver uses echo IDs < 64.
        marker: frame[0],
        payload: &frame[LEGACY_DATA..],
    })
}

/// The reason why a frame from the host cannot be sent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TxReject {
    /// The DLC is invalid.
    InvalidDlc,
    /// The host tries to send a CAN FD frame in classic mode (no data baudrate has been set).
    FdNotEnabled,
}

/// Converts the frame from the host into the frame for the FDCAN.
pub fn to_tx_frame(host: &HostTx<'_>, using_fd: bool, passive: bool) -> Result<TxFrame, TxReject> {
    if host.dlc > 15 {
        return Err(TxReject::InvalidDlc);
    }
    let mut tx = TxFrame::new();
    tx.esi = passive;
    tx.marker = host.marker;
    tx.dlc = host.dlc;
    tx.extended = host.can_id & CAN_ID_29BIT != 0;
    tx.id = host.can_id & if tx.extended { MASK_29 } else { MASK_11 };
    tx.remote = host.can_id & CAN_ID_RTR != 0;

    let flags = if host.dlc > 8 { host.flags | FRM_FDF } else { host.flags };
    if flags & FRM_FDF != 0 {
        if !using_fd {
            return Err(TxReject::FdNotEnabled);
        }
        tx.fd = true;
        tx.brs = flags & FRM_BRS != 0;
    }

    let count = dlc_to_bytes(host.dlc).min(host.payload.len());
    tx.data[..count].copy_from_slice(&host.payload[..count]);
    Ok(tx)
}

/// Is this transfer a blob? Returns the count of frames in the blob.
pub fn blob_frame_count(transfer: &[u8]) -> Option<u8> {
    (transfer.get(1) == Some(&msg::TX_BLOB)).then(|| transfer[0])
}

/// Splits the next frame from a blob. `offset` starts at 0 and is advanced behind the frame.
/// Returns `None` if the blob is invalid.
pub fn next_blob_frame<'a>(transfer: &'a [u8], offset: &mut usize) -> Option<&'a [u8]> {
    let start = BLOB_HEADER + *offset;
    let size = *transfer.get(start)? as usize;
    let frame = transfer.get(start..start + size)?;
    if size == 0 {
        return None;
    }
    *offset += size;
    Some(frame)
}

// ------------------------------------ Control requests ---------------------------------------

/// `kDeviceVersion` of the request `GET_DEVICE_VERSION`
pub fn device_version(hal: [u8; 3], interface_count: u8, sw_version_bcd: u32) -> [u8; 12] {
    let mut out = [0; 12];
    out[..3].copy_from_slice(&hal);
    out[3] = interface_count - 1;
    put_u32(&mut out, 4, sw_version_bcd);
    put_u32(&mut out, 8, 0x200); // hardware = CANable 2.0
    out
}

fn put_limits(out: &mut [u8], limits: &BitLimits) {
    // The REAL limits of the processor, not totally wrong values as in the legacy firmware.
    let values = [1, limits.seg1_max, 1, limits.seg2_max, limits.sjw_max, 1, limits.brp_max, 1];
    for (i, value) in values.into_iter().enumerate() {
        put_u32(out, i * 4, value);
    }
}

/// `kCapabilityFD` of the request `GET_CAPABILITIES_FD`.
/// `kCapabilityClassic` of the request `GET_CAPABILITIES` are the first 40 bytes.
pub fn capability(feature: u32, can_clock: u32) -> [u8; 72] {
    let mut out = [0; 72];
    put_u32(&mut out, 0, feature);
    put_u32(&mut out, 4, can_clock);
    put_limits(&mut out[8..], &LIMITS_NOMINAL);
    put_limits(&mut out[40..], &LIMITS_DATA);
    out
}

/// `kBoardInfo` of the request `ELM_GET_BOARD_INFO`
pub fn board_info(device_id: u16, mcu: &str, board: &str, flags: u32) -> [u8; 56] {
    let mut out = [0; 56];
    out[..2].copy_from_slice(&device_id.to_le_bytes());
    // The strings are zero terminated
    let mcu = mcu.as_bytes();
    let board = board.as_bytes();
    let mcu_len = mcu.len().min(24);
    let board_len = board.len().min(24);
    out[2..2 + mcu_len].copy_from_slice(&mcu[..mcu_len]);
    out[27..27 + board_len].copy_from_slice(&board[..board_len]);
    put_u32(&mut out, 52, flags);
    out
}

/// Timing values of `SET_BIT_TIMING`: (brp, seg1, seg2, sjw). `prop` is added to `seg1`.
pub fn parse_bit_timing(data: &[u8]) -> (u32, u32, u32, u32) {
    (
        get_u32(data, 16),
        get_u32(data, 0).wrapping_add(get_u32(data, 4)),
        get_u32(data, 8),
        get_u32(data, 12),
    )
}

/// Microsoft OS descriptor: the vendor code in the string descriptor 0xEE.
pub const MS_OS_VENDOR_CODE: u8 = 0x20;
/// The answer to the string descriptor 0xEE: "MSFT100" + vendor code, which is a space.
pub const MS_OS_STRING: &str = "MSFT100 ";
/// A size that is sufficient for 4 interfaces.
pub const MS_FEATURE_MAX: usize = 16 + 24 * 4;
pub const MS_EXT_PROPERTY_LEN: usize = 0x92;

/// Builds the Microsoft Compatible ID Feature Descriptor, which assigns WinUSB to all interfaces.
pub fn ms_feature_descriptor(out: &mut [u8; MS_FEATURE_MAX], interface_count: u8) -> usize {
    let total = 16 + 24 * interface_count as usize;
    out.fill(0);
    put_u32(out, 0, total as u32);
    out[4..8].copy_from_slice(&[0x00, 0x01, 0x04, 0x00]); // version 1.0, descriptor index 4
    out[8] = interface_count;
    for i in 0..interface_count as usize {
        let section = &mut out[16 + 24 * i..16 + 24 * (i + 1)];
        section[0] = i as u8;
        section[1] = 1;
        section[2..8].copy_from_slice(b"WINUSB");
    }
    total
}

/// Builds the Microsoft Extended Properties Descriptor with the interface GUID.
/// If no GUID is returned for the DFU interface, Windows will not install the WinUSB driver and
/// the Firmware Updater cannot switch the CANable into DFU mode!
pub fn ms_ext_property_descriptor(out: &mut [u8; MS_EXT_PROPERTY_LEN], dfu_interface: bool) {
    out.fill(0);
    put_u32(out, 0, MS_EXT_PROPERTY_LEN as u32);
    out[4..10].copy_from_slice(&[0x00, 0x01, 0x05, 0x00, 0x01, 0x00]); // version 1.0, index 5, 1 section
    put_u32(out, 10, 0x88); // property section size
    put_u32(out, 14, 7); // data type: Unicode REG_MULTI_SZ
    out[18] = 0x2A; // property name length
    let mut pos = 20;
    for byte in b"DeviceInterfaceGUIDs\0".iter() {
        out[pos] = *byte;
        pos += 2;
    }
    put_u32(out, pos, 0x50); // property data length
    pos += 4;
    let guid: &[u8; 38] = if dfu_interface {
        b"{c25b4308-04d3-11e6-b3ea-6057189e6443}"
    } else {
        b"{c15b4308-04d3-11e6-b3ea-6057189e6443}"
    };
    for byte in guid.iter() {
        out[pos] = *byte;
        pos += 2;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rx(dlc: u8, fd: bool) -> RxFrame {
        let mut f = RxFrame::new();
        f.id = 0x123;
        f.dlc = dlc;
        f.fd = fd;
        f.timestamp = 0x0403_0201;
        f.data[0] = 0xAA;
        f.data[1] = 0xBB;
        f
    }

    #[test]
    fn legacy_rx_lengths_and_layout() {
        let mut out = [0xEE; 80];
        assert_eq!(encode_rx_legacy(&mut out, &rx(2, false), 1, ECHO_RX_DATA, true), 24);
        assert_eq!(&out[..4], &[0xFF; 4]);
        assert_eq!(&out[4..8], &[0x23, 0x01, 0, 0]);
        assert_eq!(out[8..12], [2, 1, 0, 0]);
        assert_eq!(&out[12..14], &[0xAA, 0xBB]);
        assert_eq!(&out[20..24], &[1, 2, 3, 4], "classic timestamp");

        assert_eq!(encode_rx_legacy(&mut out, &rx(2, false), 0, 5, false), 20);
        assert_eq!(out[0], 5);

        assert_eq!(encode_rx_legacy(&mut out, &rx(15, true), 0, 5, true), 80);
        assert_eq!(&out[76..80], &[1, 2, 3, 4], "FD timestamp");
        assert_eq!(out[10], FRM_FDF);
        assert_eq!(encode_rx_legacy(&mut out, &rx(15, true), 0, 5, false), 76);
    }

    #[test]
    fn elmue_rx_sends_only_used_bytes() {
        let mut out = [0; 80];
        assert_eq!(encode_rx_elmue(&mut out, &rx(2, false), false), 9);
        assert_eq!(&out[..9], &[9, msg::RX_FRAME, 0, 0x23, 0x01, 0, 0, 0xAA, 0xBB]);

        assert_eq!(encode_rx_elmue(&mut out, &rx(2, false), true), 13);
        assert_eq!(&out[7..13], &[1, 2, 3, 4, 0xAA, 0xBB]);

        let mut remote = rx(5, false);
        remote.remote = true;
        remote.extended = true;
        assert_eq!(encode_rx_elmue(&mut out, &remote, false), 8);
        assert_eq!(get_u32(&out, 3), 0x123 | CAN_ID_RTR | CAN_ID_29BIT);
        assert_eq!(out[7], 5, "DLC of remote frames is in the first data byte");
        // the largest frame must fit
        assert_eq!(encode_rx_elmue(&mut out, &rx(15, true), true), 75);
    }

    #[test]
    fn fd_flags() {
        let mut out = [0; 80];
        let mut f = rx(8, true);
        f.brs = true;
        f.esi = true;
        encode_rx_elmue(&mut out, &f, false);
        assert_eq!(out[2], FRM_FDF | FRM_BRS | FRM_ESI);
    }

    #[test]
    fn echo_busload_string() {
        let mut out = [0; 80];
        let event = TxEvent { marker: 0x42, timestamp: 0x0403_0201, ..Default::default() };
        assert_eq!(encode_tx_echo(&mut out, &event, false), 3);
        assert_eq!(&out[..3], &[3, msg::TX_ECHO, 0x42]);
        assert_eq!(encode_tx_echo(&mut out, &event, true), 7);
        assert_eq!(&out[3..7], &[1, 2, 3, 4]);

        assert_eq!(encode_busload(55), [3, msg::BUSLOAD, 55]);

        assert_eq!(encode_string(&mut out, "Hi"), 4);
        assert_eq!(&out[..4], &[4, msg::STRING, b'H', b'i']);
        let long = "x".repeat(79);
        assert_eq!(encode_string(&mut out, &long), 22);
        assert_eq!(&out[2..22], b"*** Dbg msg too long");
    }

    #[test]
    fn error_report_elmue() {
        let state = ErrorState {
            bus_status: bus_status::OFF,
            app_flags: app_flags::CAN_TX_OVERFLOW,
            last_proto_err: proto_err::STUFF,
            tx_err_count: 200,
            rx_err_count: 7,
            back_to_active: false,
        };
        let mut out = [0; 80];
        assert_eq!(encode_error(&mut out, &state, true, 0, 0x0403_0201, false), 14);
        assert_eq!(out[1], msg::ERROR);
        assert_eq!(get_u32(&out, 2), erid::BUS_OFF, "no legacy flags");
        assert_eq!(&out[6..14], &[0, 0, er2::STUFF, 0, 0, app_flags::CAN_TX_OVERFLOW, 200, 7]);
        assert_eq!(encode_error(&mut out, &state, true, 0, 0x0403_0201, true), 18);
        assert_eq!(&out[14..18], &[1, 2, 3, 4]);
    }

    #[test]
    fn error_report_legacy() {
        let state = ErrorState {
            bus_status: bus_status::PASSIVE,
            app_flags: app_flags::USB_IN_OVERFLOW | app_flags::CAN_TX_TIMEOUT,
            last_proto_err: proto_err::ACK,
            tx_err_count: 130,
            rx_err_count: 0,
            back_to_active: false,
        };
        let mut out = [0; 80];
        assert_eq!(encode_error(&mut out, &state, false, 2, 9, true), 24);
        assert_eq!(get_u32(&out, 0), ECHO_RX_DATA);
        assert_eq!(
            get_u32(&out, 4),
            CAN_ID_ERROR | erid::NO_ACK | erid::TX_TIMEOUT | erid::CONTROLLER_PROBLEM
        );
        assert_eq!(out[8], 8);
        assert_eq!(out[9], 2);
        assert_eq!(out[13], er1::TX_PASSIVE | er1::RX_OVERFLOW);
        assert_eq!(out[17], state.app_flags);
    }

    #[test]
    fn back_to_active_is_reported() {
        let state = ErrorState { back_to_active: true, ..Default::default() };
        let mut out = [0; 80];
        encode_error(&mut out, &state, true, 0, 0, false);
        assert_eq!(out[7], er1::BACK_ACTIVE);
    }

    #[test]
    fn parse_elmue_frames() {
        let frame = [10, msg::TX_FRAME, FRM_FDF | FRM_BRS, 0x45, 0x03, 0, 0, 0x77, 1, 2];
        let host = parse_tx_elmue(&frame).unwrap();
        assert_eq!(host.can_id, 0x345);
        assert_eq!(host.marker, 0x77);
        assert_eq!(host.dlc, 2);
        assert_eq!(host.payload, &[1, 2]);

        assert!(parse_tx_elmue(&[7, msg::TX_FRAME, 0, 0, 0, 0, 0]).is_none(), "shorter than the header");
        assert!(parse_tx_elmue(&[10, msg::TX_FRAME, 0, 0, 0, 0, 0, 0]).is_none(), "truncated transfer");
        assert!(parse_tx_elmue(&[8, msg::ERROR, 0, 0, 0, 0, 0, 0]).is_none(), "wrong message");
        assert!(parse_tx_elmue(&[]).is_none());
    }

    #[test]
    fn elmue_remote_frame_dlc_from_first_data_byte() {
        let id = (0x123 | CAN_ID_RTR).to_le_bytes();
        let frame = [9, msg::TX_FRAME, 0, id[0], id[1], id[2], id[3], 0, 12];
        assert_eq!(parse_tx_elmue(&frame).unwrap().dlc, 8);
        let frame = [8, msg::TX_FRAME, 0, id[0], id[1], id[2], id[3], 0];
        assert_eq!(parse_tx_elmue(&frame).unwrap().dlc, 0);
    }

    #[test]
    fn converting_host_frames() {
        let id = (0x1234_5678u32 | CAN_ID_29BIT).to_le_bytes();
        let mut frame = [0u8; 24];
        frame[0] = 9; // echo id
        frame[4..8].copy_from_slice(&id);
        frame[8] = 8; // DLC
        frame[9] = 1; // channel
        frame[12] = 0xAB;
        let host = parse_tx_legacy(&frame).unwrap();
        assert_eq!(host.channel, Some(1));
        let tx = to_tx_frame(&host, false, true).unwrap();
        assert!(tx.extended && tx.esi && !tx.fd);
        assert_eq!(tx.id, 0x1234_5678);
        assert_eq!(tx.marker, 9);
        assert_eq!(tx.data[0], 0xAB);

        // DLC > 8 implies CAN FD
        let mut fd = host;
        fd.dlc = 9;
        assert_eq!(to_tx_frame(&fd, false, false).err(), Some(TxReject::FdNotEnabled));
        let tx = to_tx_frame(&fd, true, false).unwrap();
        assert!(tx.fd && !tx.brs);

        let mut bad = host;
        bad.dlc = 16;
        assert_eq!(to_tx_frame(&bad, true, false).err(), Some(TxReject::InvalidDlc));
        assert!(parse_tx_legacy(&frame[..11]).is_none());

        // A too short payload does not read outside of the buffer and is filled with zeros
        let mut short = host;
        short.dlc = 15;
        short.payload = &[1, 2, 3];
        let tx = to_tx_frame(&short, true, false).unwrap();
        assert_eq!(tx.data[2], 3);
        assert_eq!(tx.data[3], 0);
    }

    #[test]
    fn blob_splitting() {
        let frame_a = [8, msg::TX_FRAME, 0, 1, 0, 0, 0, 0];
        let frame_b = [9, msg::TX_FRAME, 0, 2, 0, 0, 0, 0, 0x55];
        let mut transfer = [0u8; 2 + 8 + 9];
        transfer[0] = 2;
        transfer[1] = msg::TX_BLOB;
        transfer[2..10].copy_from_slice(&frame_a);
        transfer[10..19].copy_from_slice(&frame_b);

        assert_eq!(blob_frame_count(&transfer), Some(2));
        assert_eq!(blob_frame_count(&frame_a), None);

        let mut offset = 0;
        assert_eq!(next_blob_frame(&transfer, &mut offset), Some(frame_a.as_slice()));
        assert_eq!(next_blob_frame(&transfer, &mut offset), Some(frame_b.as_slice()));
        assert_eq!(next_blob_frame(&transfer, &mut offset), None, "end of the transfer");

        // A frame that is longer than the transfer, and a frame with size 0
        let mut offset = 0;
        assert_eq!(next_blob_frame(&[1, msg::TX_BLOB, 8, 0], &mut offset), None);
        assert_eq!(next_blob_frame(&[1, msg::TX_BLOB, 0, 0], &mut offset), None);
    }

    #[test]
    fn capability_layout() {
        let out = capability(0x1234, 160_000_000);
        assert_eq!(get_u32(&out, 0), 0x1234);
        assert_eq!(get_u32(&out, 4), 160_000_000);
        assert_eq!(get_u32(&out, 8), 1, "seg1 min");
        assert_eq!(get_u32(&out, 12), 256, "seg1 max");
        assert_eq!(get_u32(&out, 24), 128, "sjw max");
        assert_eq!(get_u32(&out, 32), 512, "brp max");
        assert_eq!(get_u32(&out, 44), 32, "data seg1 max");
        assert_eq!(get_u32(&out, 56), 16, "data sjw max");
        assert_eq!(get_u32(&out, 68), 1, "data brp inc");
    }

    #[test]
    fn version_and_board_info() {
        let out = device_version([1, 2, 5], 3, 0x261001);
        assert_eq!(out[..4], [1, 2, 5, 2]);
        assert_eq!(get_u32(&out, 4), 0x261001);
        assert_eq!(get_u32(&out, 8), 0x200);

        let out = board_info(0x468, "STM32G431", "Multiboard", BRD_QUARTZ_IN_USE);
        assert_eq!(get_u16(&out, 0), 0x468);
        assert_eq!(&out[2..12], b"STM32G431\0");
        assert_eq!(&out[27..38], b"Multiboard\0");
        assert_eq!(get_u32(&out, 52), 1);
    }

    #[test]
    fn bit_timing_adds_prop_to_seg1() {
        let mut data = [0; SIZE_BIT_TIMING];
        data[0] = 1; // prop
        data[4] = 238; // seg1
        data[8] = 80; // seg2
        data[12] = 79; // sjw
        data[16] = 2; // brp
        assert_eq!(parse_bit_timing(&data), (2, 239, 80, 79));
    }

    #[test]
    fn ms_descriptors_match_the_c_tables() {
        let mut out = [0; MS_FEATURE_MAX];
        let len = ms_feature_descriptor(&mut out, 2);
        assert_eq!(len, 64);
        assert_eq!(out[0], 64);
        assert_eq!(out[6], 4);
        assert_eq!(out[8], 2);
        assert_eq!(out[16], 0);
        assert_eq!(out[17], 1);
        assert_eq!(&out[18..26], b"WINUSB\0\0");
        assert_eq!(out[40], 1);

        let mut out = [0; MS_EXT_PROPERTY_LEN];
        ms_ext_property_descriptor(&mut out, false);
        assert_eq!(out[0], 0x92);
        assert_eq!(out[6], 5);
        assert_eq!(out[10], 0x88);
        assert_eq!(out[14], 7);
        assert_eq!(out[18], 0x2A);
        assert_eq!(&out[20..24], &[b'D', 0, b'e', 0]);
        assert_eq!(out[62], 0x50);
        assert_eq!(out[66], b'{');
        assert_eq!(out[70], b'1');
        assert_eq!(out[140], b'}');
        assert_eq!(&out[141..146], &[0; 5]);
        ms_ext_property_descriptor(&mut out, true);
        assert_eq!(out[70], b'2', "the DFU interface has its own GUID");
    }
}
