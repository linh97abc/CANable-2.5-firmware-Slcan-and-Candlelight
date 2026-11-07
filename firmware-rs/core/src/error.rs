//! Error state of one CAN channel and when to report it to the host (port of `error.c`).

use crate::types::{bus_status, proto_err};

/// The error state that is reported to the host.
#[derive(Clone, Copy, PartialEq, Eq, Default, Debug)]
pub struct ErrorState {
    pub bus_status: u8,
    pub app_flags: u8,
    pub last_proto_err: u8,
    pub tx_err_count: u8,
    pub rx_err_count: u8,
    /// The bus has returned from a previous Warning, Passive or Off state to Active.
    pub back_to_active: bool,
}

impl ErrorState {
    const EMPTY: Self =
        Self { bus_status: 0, app_flags: 0, last_proto_err: 0, tx_err_count: 0, rx_err_count: 0, back_to_active: false };
}

/// A snapshot of the registers `FDCAN_PSR` and `FDCAN_ECR`.
#[derive(Clone, Copy, Default, Debug)]
pub struct BusSnapshot {
    pub warning: bool,
    pub passive: bool,
    pub bus_off: bool,
    pub last_error: u8,
    pub data_last_error: u8,
    pub tdc_value: u8,
    pub tx_err_count: u8,
    pub rx_err_count: u8,
}

pub struct ErrorTracker {
    report_now: bool,
    last_tick: u32,
    cur: ErrorState,
    last: ErrorState,
}

impl ErrorTracker {
    pub const fn new() -> Self {
        Self { report_now: false, last_tick: 0, cur: ErrorState::EMPTY, last: ErrorState::EMPTY }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Sets an error flag. Use `report_now = true` only if it is a very important error,
    /// otherwise it is reported in the usual intervals of 100 ms or 3 seconds.
    pub fn assert(&mut self, flag: u8, report_now: bool) {
        self.cur.app_flags |= flag;
        if report_now {
            self.report_now = true;
        }
    }

    pub const fn state(&self) -> &ErrorState {
        &self.cur
    }

    /// Clears all errors. If they are still present they are set again by the next call of [`Self::is_report_due`].
    pub fn clear(&mut self) {
        self.cur = ErrorState::EMPTY;
    }

    /// If the error state has changed it is reported every 100 ms.
    /// If it did not change the same state is reported only every 3 seconds.
    pub fn is_report_due(&mut self, report_enabled: bool, is_open: bool, bus: &BusSnapshot, tick_now: u32) -> bool {
        if !report_enabled || !is_open {
            return false;
        }

        if bus.warning {
            self.cur.bus_status = bus_status::WARNING;
        }
        if bus.passive {
            self.cur.bus_status = bus_status::PASSIVE;
        }
        if bus.bus_off {
            self.cur.bus_status = bus_status::OFF;
        }

        if self.cur.bus_status == bus_status::ACTIVE && self.last.bus_status != bus_status::ACTIVE {
            self.cur.back_to_active = true;
        }

        self.cur.tx_err_count = bus.tx_err_count;
        self.cur.rx_err_count = bus.rx_err_count;

        // Set last_proto_err to the very first error that occurred (e.g. No ACK received).
        // It is reported once to the host and then cleared, otherwise it would repeat eternally.
        if self.cur.last_proto_err == proto_err::NONE {
            if bus.data_last_error != proto_err::NONE && bus.data_last_error != proto_err::NO_CHANGE {
                self.cur.last_proto_err = bus.data_last_error;
            }
            if bus.last_error != proto_err::NONE && bus.last_error != proto_err::NO_CHANGE {
                self.cur.last_proto_err = bus.last_error;
            }
        }

        let due = self.decide(tick_now);
        if due {
            self.last_tick = tick_now;
            self.last = self.cur;
        }
        due
    }

    fn decide(&mut self, tick_now: u32) -> bool {
        // Urgent error Tx buffer overflow: inform the host immediately so it stops sending packets.
        if self.report_now {
            self.report_now = false;
            return true;
        }

        // Not a single error is present
        if self.cur == ErrorState::EMPTY {
            return false;
        }

        // A change to Bus Off is reported immediately, before the message "Start recovery from Bus Off".
        if self.cur.bus_status == bus_status::OFF && self.last.bus_status != bus_status::OFF {
            return true;
        }

        // Do not flood the host with thousands of errors as the legacy Candlelight firmware did.
        let elapsed = tick_now.wrapping_sub(self.last_tick);
        if elapsed < 100 {
            return false;
        }
        if self.cur != self.last {
            return true;
        }
        elapsed >= 3000
    }
}

impl Default for ErrorTracker {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::app_flags;

    fn due(tracker: &mut ErrorTracker, bus: &BusSnapshot, tick: u32) -> bool {
        tracker.is_report_due(true, true, bus, tick)
    }

    #[test]
    fn nothing_is_reported_without_errors() {
        let mut tracker = ErrorTracker::new();
        assert!(!due(&mut tracker, &BusSnapshot::default(), 5000));
    }

    #[test]
    fn disabled_or_closed() {
        let mut tracker = ErrorTracker::new();
        tracker.assert(app_flags::CAN_TX_FAIL, true);
        assert!(!tracker.is_report_due(false, true, &BusSnapshot::default(), 5000));
        assert!(!tracker.is_report_due(true, false, &BusSnapshot::default(), 5000));
    }

    #[test]
    fn urgent_error_is_reported_immediately() {
        let mut tracker = ErrorTracker::new();
        tracker.assert(app_flags::CAN_TX_OVERFLOW, true);
        assert!(due(&mut tracker, &BusSnapshot::default(), 1));
        assert_eq!(tracker.state().app_flags, app_flags::CAN_TX_OVERFLOW);
    }

    #[test]
    fn change_is_reported_after_100_ms_and_unchanged_state_after_3_s() {
        let mut tracker = ErrorTracker::new();
        tracker.assert(app_flags::CAN_RX_FAIL, false);
        assert!(!due(&mut tracker, &BusSnapshot::default(), 99));
        assert!(due(&mut tracker, &BusSnapshot::default(), 100));

        // The caller clears after reporting. The error is still present.
        tracker.clear();
        tracker.assert(app_flags::CAN_RX_FAIL, false);
        assert!(!due(&mut tracker, &BusSnapshot::default(), 300));
        assert!(!due(&mut tracker, &BusSnapshot::default(), 3099));
        assert!(due(&mut tracker, &BusSnapshot::default(), 3100));
    }

    #[test]
    fn bus_off_is_immediate_and_back_to_active_is_reported() {
        let mut tracker = ErrorTracker::new();
        let bus_off = BusSnapshot { bus_off: true, ..Default::default() };
        assert!(due(&mut tracker, &bus_off, 1));
        assert_eq!(tracker.state().bus_status, bus_status::OFF);
        tracker.clear();

        // Recovered: reported once after the 100 ms limit
        assert!(!due(&mut tracker, &BusSnapshot::default(), 50));
        assert!(tracker.state().back_to_active);
        assert!(due(&mut tracker, &BusSnapshot::default(), 200));
        tracker.clear();
        assert!(!due(&mut tracker, &BusSnapshot::default(), 5000));
    }

    #[test]
    fn first_protocol_error_is_kept() {
        let mut tracker = ErrorTracker::new();
        let ack = BusSnapshot { last_error: proto_err::ACK, ..Default::default() };
        let crc = BusSnapshot { last_error: proto_err::CRC, ..Default::default() };
        let no_change = BusSnapshot { last_error: proto_err::NO_CHANGE, ..Default::default() };
        due(&mut tracker, &no_change, 1);
        assert_eq!(tracker.state().last_proto_err, proto_err::NONE);
        due(&mut tracker, &ack, 2);
        due(&mut tracker, &crc, 3);
        assert_eq!(tracker.state().last_proto_err, proto_err::ACK);
    }

    #[test]
    fn tick_overflow() {
        let mut tracker = ErrorTracker::new();
        tracker.assert(app_flags::CAN_RX_FAIL, true);
        assert!(due(&mut tracker, &BusSnapshot::default(), u32::MAX - 10));
        tracker.assert(app_flags::CAN_TX_FAIL, false);
        assert!(!due(&mut tracker, &BusSnapshot::default(), 5));
        assert!(due(&mut tracker, &BusSnapshot::default(), 100));
    }
}
