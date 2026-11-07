//! CAN frames as they are passed around inside the firmware.

/// A frame to be sent to the CAN bus.
#[derive(Clone, Copy)]
pub struct TxFrame {
    pub id: u32,
    pub extended: bool,
    pub remote: bool,
    pub fd: bool,
    pub brs: bool,
    pub esi: bool,
    pub dlc: u8,
    /// Sent back to the host when the frame was acknowledged. Zero means: no echo.
    pub marker: u8,
    pub data: [u8; 64],
}

impl TxFrame {
    pub const fn new() -> Self {
        Self {
            id: 0,
            extended: false,
            remote: false,
            fd: false,
            brs: false,
            esi: false,
            dlc: 0,
            marker: 0,
            data: [0; 64],
        }
    }
}

impl Default for TxFrame {
    fn default() -> Self {
        Self::new()
    }
}

/// A frame received from the CAN bus.
#[derive(Clone, Copy)]
pub struct RxFrame {
    pub id: u32,
    /// 1 µs timestamp, taken in the FDCAN interrupt when the frame was read.
    pub timestamp: u32,
    pub extended: bool,
    pub remote: bool,
    pub fd: bool,
    pub brs: bool,
    pub esi: bool,
    pub dlc: u8,
    /// true: from Rx FIFO 0 (passed the filters), false: from Rx FIFO 1 (only flashes the LED).
    pub to_host: bool,
    pub data: [u8; 64],
}

impl RxFrame {
    pub const fn new() -> Self {
        Self {
            id: 0,
            timestamp: 0,
            extended: false,
            remote: false,
            fd: false,
            brs: false,
            esi: false,
            dlc: 0,
            to_host: false,
            data: [0; 64],
        }
    }

    /// The legacy Candlelight protocol sends a copy of each Tx frame back to the host.
    pub fn from_tx(tx: &TxFrame, timestamp: u32) -> Self {
        Self {
            id: tx.id,
            timestamp,
            extended: tx.extended,
            remote: tx.remote,
            fd: tx.fd,
            brs: tx.brs,
            esi: tx.esi,
            dlc: tx.dlc,
            to_host: true,
            data: tx.data,
        }
    }
}

impl Default for RxFrame {
    fn default() -> Self {
        Self::new()
    }
}

/// The FDCAN reports that a frame in the Tx FIFO has really been sent.
#[derive(Clone, Copy, Default)]
pub struct TxEvent {
    pub timestamp: u32,
    pub extended: bool,
    pub remote: bool,
    pub fd: bool,
    pub brs: bool,
    pub dlc: u8,
    pub marker: u8,
}
