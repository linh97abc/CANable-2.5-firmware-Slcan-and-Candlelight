//! Enums and flags shared by Slcan and Candlelight (port of `settings.h` and `utils.h`).

/// Result of a command. Slcan sends errors as `"#1\r"`, Candlelight with `ELM_ReqGetLastError`.
/// The values are part of the host protocol and must never change.
#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Feedback {
    /// The response has already been sent over USB, no additional feedback (used only internally).
    RetString = 1,
    Success = 2,
    InvalidCommand = b'1',
    InvalidParameter = b'2',
    AdapterMustBeOpen = b'3',
    AdapterMustBeClosed = b'4',
    ErrorFromHal = b'5',
    UnsupportedFeature = b'6',
    TxBufferFull = b'7',
    BusIsOff = b'8',
    NoTxInSilentMode = b'9',
    BaudrateNotSet = b':',
    OptBytesProgrFailed = b';',
    ResetRequired = b'<',
    ParamOutOfRange = b'=',
}

/// Bus status, sent in the upper 4 bits of the first byte of the Slcan error report.
pub mod bus_status {
    pub const ACTIVE: u8 = 0x00;
    pub const WARNING: u8 = 0x10;
    pub const PASSIVE: u8 = 0x20;
    pub const OFF: u8 = 0x30;
}

/// Errors detected by the firmware (`eErrorAppFlags`).
pub mod app_flags {
    /// CAN packets arrive faster than the firmware can process them.
    pub const CAN_RX_FAIL: u8 = 0x01;
    /// Sending while silent, bus off, not open, or an invalid Tx packet.
    pub const CAN_TX_FAIL: u8 = 0x02;
    /// A packet could not be sent because the Tx FIFO and the buffer are full.
    pub const CAN_TX_OVERFLOW: u8 = 0x04;
    /// A USB IN packet could not be sent because CAN traffic is faster than USB.
    pub const USB_IN_OVERFLOW: u8 = 0x08;
    /// A packet in the Tx FIFO was not acknowledged during 500 ms.
    pub const CAN_TX_TIMEOUT: u8 = 0x10;
}

/// Protocol error codes as found in the register `FDCAN_PSR` (fields LEC and DLEC).
pub mod proto_err {
    pub const NONE: u8 = 0;
    pub const STUFF: u8 = 1;
    pub const FORM: u8 = 2;
    pub const ACK: u8 = 3;
    pub const BIT1: u8 = 4;
    pub const BIT0: u8 = 5;
    pub const CRC: u8 = 6;
    pub const NO_CHANGE: u8 = 7;
}

/// Settings that the user can enable or disable (`eUserFlags`). Not sent over USB.
pub mod user_flags {
    pub const RETRANSMIT: u8 = 0x01;
    pub const TX_ECHO: u8 = 0x02;
    pub const REPORT_ESI: u8 = 0x04;
    pub const ERROR_REPORT: u8 = 0x08;
    pub const DEBUG_REPORT: u8 = 0x10;
    pub const FEEDBACK: u8 = 0x20;
    pub const TIMESTAMP: u8 = 0x40;
    pub const SEND_BLOBS: u8 = 0x80;

    /// Never modify these defaults: they would break all applications written for CANable adapters.
    pub const SLCAN_DEFAULT: u8 = RETRANSMIT;
    pub const CANDLE_DEFAULT: u8 = RETRANSMIT | TX_ECHO | ERROR_REPORT | REPORT_ESI;
}

/// FDCAN operating mode.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum CanMode {
    Normal,
    BusMonitoring,
    InternalLoopback,
    ExternalLoopback,
}

/// The user can define 8 mask filters for 11 bit or 29 bit packets.
pub const MAX_HOST_FILTERS: usize = 8;
/// Bridge filters are not handled by the processor, so this is only a RAM limit.
pub const MAX_BRIDGE_FILTERS: usize = 20;
/// A flash segment has 2 kB, 2 bytes are used for the length. The protocol limit is 2000 bytes.
pub const MAX_FLASH_DATA_LEN: usize = 2000;
pub const MASK_11: u32 = 0x0000_07FF;
pub const MASK_29: u32 = 0x1FFF_FFFF;
