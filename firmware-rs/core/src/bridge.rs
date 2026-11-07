//! Bridge filters: forward CAN frames from one channel to another without USB traffic.

use crate::types::{Feedback, MASK_11, MASK_29, MAX_BRIDGE_FILTERS};

#[derive(Clone, Copy, Default)]
struct BridgeFilter {
    enabled: bool,
    block: bool,
    extended: bool,
    dest_chan: u8,
    filter: u32,
    mask: u32,
}

/// All bridge filters of one source channel.
pub struct BridgeTable {
    filters: [BridgeFilter; MAX_BRIDGE_FILTERS],
    active: bool,
}

impl BridgeTable {
    pub const fn new() -> Self {
        const EMPTY: BridgeFilter =
            BridgeFilter { enabled: false, block: false, extended: false, dest_chan: 0, filter: 0, mask: 0 };
        Self { filters: [EMPTY; MAX_BRIDGE_FILTERS], active: false }
    }

    /// Speed optimization if the bridge is not used.
    pub const fn is_active(&self) -> bool {
        self.active
    }

    pub fn clear(&mut self) {
        *self = Self::new();
    }

    /// To clear all filters at once set `enable = false` and `index = 0xFF`.
    #[allow(clippy::too_many_arguments)]
    pub fn set(
        &mut self,
        src_channel: u8,
        dest_channel: u8,
        index: u8,
        enable: bool,
        extended: bool,
        block: bool,
        filter: u32,
        mask: u32,
        channel_count: u8,
    ) -> Feedback {
        if enable {
            if dest_channel == src_channel || dest_channel >= channel_count {
                return Feedback::ParamOutOfRange;
            }
            let maximum = if extended { MASK_29 } else { MASK_11 };
            if filter > maximum || mask > maximum {
                return Feedback::ParamOutOfRange;
            }
        } else if index == 0xFF {
            self.clear();
            return Feedback::Success;
        }

        let Some(cur) = self.filters.get_mut(index as usize) else {
            return Feedback::ParamOutOfRange;
        };
        *cur = BridgeFilter { enabled: enable, block, extended, dest_chan: dest_channel, filter: filter & mask, mask };

        self.active = self.filters.iter().any(|f| f.enabled && !f.block);
        Feedback::Success
    }

    /// Returns a bit mask of the channels to which a frame must be forwarded.
    pub fn destinations(&self, id: u32, extended: bool) -> u8 {
        let mut pass = 0u8;
        let mut block = 0u8;
        for f in &self.filters {
            if f.enabled && f.extended == extended && id & f.mask == f.filter {
                if f.block {
                    block |= 1 << f.dest_chan;
                } else {
                    pass |= 1 << f.dest_chan;
                }
            }
        }
        pass & !block
    }
}

impl Default for BridgeTable {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn set(table: &mut BridgeTable, index: u8, enable: bool, extended: bool, block: bool, filter: u32, mask: u32, dest: u8) -> Feedback {
        table.set(0, dest, index, enable, extended, block, filter, mask, 3)
    }

    #[test]
    fn pass_and_block() {
        let mut table = BridgeTable::new();
        assert!(!table.is_active());
        assert_eq!(set(&mut table, 0, true, false, false, 0x7E0, 0x7F0, 2), Feedback::Success);
        assert!(table.is_active());
        assert_eq!(table.destinations(0x7E5, false), 0b100);
        assert_eq!(table.destinations(0x7E5, true), 0, "wrong ID type");
        assert_eq!(table.destinations(0x123, false), 0);

        assert_eq!(set(&mut table, 1, true, false, true, 0x7E5, 0x7FF, 2), Feedback::Success);
        assert_eq!(table.destinations(0x7E5, false), 0, "block wins");
        assert_eq!(table.destinations(0x7E6, false), 0b100);
    }

    #[test]
    fn invalid_parameters() {
        let mut table = BridgeTable::new();
        assert_eq!(set(&mut table, 0, true, false, false, 0, 0, 0), Feedback::ParamOutOfRange, "same channel");
        assert_eq!(set(&mut table, 0, true, false, false, 0, 0, 3), Feedback::ParamOutOfRange, "no such channel");
        assert_eq!(set(&mut table, 0, true, false, false, 0x800, 0, 1), Feedback::ParamOutOfRange);
        assert_eq!(set(&mut table, 20, true, false, false, 0, 0, 1), Feedback::ParamOutOfRange);
        assert_eq!(set(&mut table, 20, false, false, false, 0, 0, 1), Feedback::ParamOutOfRange);
    }

    #[test]
    fn clearing() {
        let mut table = BridgeTable::new();
        set(&mut table, 3, true, false, false, 1, 0x7FF, 1);
        assert_eq!(set(&mut table, 3, false, false, false, 0, 0, 0), Feedback::Success);
        assert!(!table.is_active());

        set(&mut table, 3, true, false, false, 1, 0x7FF, 1);
        assert_eq!(set(&mut table, 0xFF, false, false, false, 0, 0, 0), Feedback::Success);
        assert!(!table.is_active());
        assert_eq!(table.destinations(1, false), 0);
    }
}
