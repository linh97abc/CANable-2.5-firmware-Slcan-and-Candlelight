//! Settings of each board (port of `settings.h`). The boards are selected with a cargo feature.

use embassy_stm32::pac::{GPIOA, GPIOB, GPIOC};

use crate::gpio::Pin;

/// BCD version: 0x261001 = 1st October 2026. Returned by Slcan command "V" and `GS_ReqGetDeviceVersion`.
pub const FIRMWARE_VERSION_BCD: u32 = 0x261001;

/// The hardware of a CAN channel.
#[derive(Clone, Copy)]
pub struct CanHw {
    /// 1 = FDCAN1, 2 = FDCAN2, 3 = FDCAN3. The channel number is not always the FDCAN number.
    pub instance: u8,
    pub pins: [Pin; 2],
    /// Switches the pin multiplexer to the CAN module.
    pub af: u8,
}

#[allow(dead_code)]
pub const fn pa(n: u8) -> Pin {
    Pin::new(GPIOA, n)
}
pub const fn pb(n: u8) -> Pin {
    Pin::new(GPIOB, n)
}
#[allow(dead_code)] // only used by some boards
pub const fn pc(n: u8) -> Pin {
    Pin::new(GPIOC, n)
}

#[cfg(feature = "stm32g431")]
pub const MCU_NAME: &str = "STM32G431";
#[cfg(feature = "stm32g473")]
pub const MCU_NAME: &str = "STM32G473";
#[cfg(feature = "stm32g0b1")]
pub const MCU_NAME: &str = "STM32G0B1";

/// The default of most boards: FDCAN1 at PB8 + PB9. This is the stupid STM32G431 design where FDCAN1
/// and BOOT0 use the same pin.
#[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
#[allow(dead_code)]
const DEFAULT_CAN: CanHw = CanHw { instance: 1, pins: [pb(8), pb(9)], af: 9 };

pub use config::*;

// Boards which are only available with a specific processor
#[cfg(all(any(feature = "board-weact-v1", feature = "board-bigtreetech-u2c"), not(feature = "stm32g0b1")))]
compile_error!("This board has a STM32G0B1 processor");
#[cfg(all(
    any(feature = "board-weact-v2", feature = "board-openlightlabs", feature = "board-jhoinrch",
        feature = "board-oleksii-solo", feature = "board-dsd-tech-c32a"),
    not(feature = "stm32g431")
))]
compile_error!("This board has a STM32G431 processor");
#[cfg(all(any(feature = "board-oleksii-dual", feature = "board-oleksii-can-bridge"), not(feature = "stm32g473")))]
compile_error!("This board has a STM32G473 processor");
#[cfg(all(feature = "board-multiboard", feature = "stm32g0b1"))]
compile_error!("This board has a STM32G431 or STM32G473 processor");

// The value in the comments is the transceiver chip that limits the baudrate.

/// MKS Makerbase + Walfront + DSD Tech + Jhoinrch before 2026. There is no quartz.
#[cfg(feature = "board-multiboard")]
mod config {
    use super::*;
    pub const ADAPTER_NAME: &str = "Multiboard";
    pub const QUARTZ_HZ: u32 = 0;
    pub const CHANNEL_COUNT: usize = 1;
    pub const CAN: [CanHw; CHANNEL_COUNT] = [DEFAULT_CAN];
    pub const LED_TX: [Option<Pin>; CHANNEL_COUNT] = [Some(pa(0))];
    pub const LED_RX: [Option<Pin>; CHANNEL_COUNT] = [Some(pa(15))];
    pub const LED_PWR: Option<Pin> = None;
    pub const LED_ACTIVE_HIGH: bool = false;
    pub const CAN_TRX_ENABLE: Option<(Pin, bool)> = None;
    pub const MAX_CAN_BAUDRATE_MHZ: u32 = 10; // Makerbase supports 10 Mbaud, Walfront and DS-Tech only 5 Mbaud
    pub const ALLOW_DISABLE_BOOT0: bool = true;
}

/// Jhoinrch puts a 25 MHz quartz on all their boards since 2026.
#[cfg(feature = "board-jhoinrch")]
mod config {
    use super::*;
    pub const ADAPTER_NAME: &str = "Jhoinrch";
    pub const QUARTZ_HZ: u32 = 25_000_000;
    pub const CHANNEL_COUNT: usize = 1;
    pub const CAN: [CanHw; CHANNEL_COUNT] = [DEFAULT_CAN];
    pub const LED_TX: [Option<Pin>; CHANNEL_COUNT] = [Some(pa(0))];
    pub const LED_RX: [Option<Pin>; CHANNEL_COUNT] = [Some(pa(15))];
    pub const LED_PWR: Option<Pin> = None;
    pub const LED_ACTIVE_HIGH: bool = false;
    pub const CAN_TRX_ENABLE: Option<(Pin, bool)> = None;
    pub const MAX_CAN_BAUDRATE_MHZ: u32 = 10; // ADM 3050 in the RH02
    pub const ALLOW_DISABLE_BOOT0: bool = true;
}

#[cfg(feature = "board-openlightlabs")]
mod config {
    use super::*;
    pub const ADAPTER_NAME: &str = "Openlight Labs";
    pub const QUARTZ_HZ: u32 = 0;
    pub const CHANNEL_COUNT: usize = 1;
    pub const CAN: [CanHw; CHANNEL_COUNT] = [DEFAULT_CAN];
    pub const LED_TX: [Option<Pin>; CHANNEL_COUNT] = [Some(pb(11))];
    pub const LED_RX: [Option<Pin>; CHANNEL_COUNT] = [Some(pa(15))];
    pub const LED_PWR: Option<Pin> = None;
    pub const LED_ACTIVE_HIGH: bool = false;
    pub const CAN_TRX_ENABLE: Option<(Pin, bool)> = None;
    pub const MAX_CAN_BAUDRATE_MHZ: u32 = 5; // TJA 1051
    pub const ALLOW_DISABLE_BOOT0: bool = true;
}

#[cfg(feature = "board-oleksii-solo")]
mod config {
    use super::*;
    pub const ADAPTER_NAME: &str = "Oleksii Solo";
    pub const QUARTZ_HZ: u32 = 8_000_000;
    pub const CHANNEL_COUNT: usize = 1;
    pub const CAN: [CanHw; CHANNEL_COUNT] = [DEFAULT_CAN];
    pub const LED_TX: [Option<Pin>; CHANNEL_COUNT] = [Some(pa(5))];
    pub const LED_RX: [Option<Pin>; CHANNEL_COUNT] = [Some(pa(6))];
    pub const LED_PWR: Option<Pin> = None;
    pub const LED_ACTIVE_HIGH: bool = true; // The LED's cathode is connected to ground
    pub const CAN_TRX_ENABLE: Option<(Pin, bool)> = None;
    pub const MAX_CAN_BAUDRATE_MHZ: u32 = 5; // TJA 1044
    pub const ALLOW_DISABLE_BOOT0: bool = true; // indispensable for correct operation
}

/// 2 CAN connectors and 2 independent Candlelight USB interfaces.
#[cfg(feature = "board-oleksii-dual")]
mod config {
    use super::*;
    pub const ADAPTER_NAME: &str = "Oleksii Dual";
    pub const QUARTZ_HZ: u32 = 8_000_000;
    pub const CHANNEL_COUNT: usize = 2;
    pub const CAN: [CanHw; CHANNEL_COUNT] = [
        CanHw { instance: 1, pins: [pb(8), pb(9)], af: 9 },
        CanHw { instance: 2, pins: [pb(5), pb(6)], af: 9 },
    ];
    pub const LED_TX: [Option<Pin>; CHANNEL_COUNT] = [Some(pa(5)), Some(pa(3))];
    pub const LED_RX: [Option<Pin>; CHANNEL_COUNT] = [Some(pa(6)), Some(pa(4))];
    pub const LED_PWR: Option<Pin> = None;
    pub const LED_ACTIVE_HIGH: bool = true;
    pub const CAN_TRX_ENABLE: Option<(Pin, bool)> = None;
    pub const MAX_CAN_BAUDRATE_MHZ: u32 = 5; // TJA 1044
    pub const ALLOW_DISABLE_BOOT0: bool = true;
}

/// 3 CAN channels and only one LED per channel, which flashes for Rx and for Tx.
#[cfg(feature = "board-oleksii-can-bridge")]
mod config {
    use super::*;
    pub const ADAPTER_NAME: &str = "Oleksii CAN Bridge";
    pub const QUARTZ_HZ: u32 = 8_000_000;
    pub const CHANNEL_COUNT: usize = 3;
    pub const CAN: [CanHw; CHANNEL_COUNT] = [
        CanHw { instance: 1, pins: [pb(8), pb(9)], af: 9 },
        CanHw { instance: 2, pins: [pb(5), pb(6)], af: 9 },
        CanHw { instance: 3, pins: [pb(4), pb(3)], af: 11 },
    ];
    pub const LED_TX: [Option<Pin>; CHANNEL_COUNT] = [Some(pc(13)), Some(pb(7)), Some(pa(15))];
    pub const LED_RX: [Option<Pin>; CHANNEL_COUNT] = LED_TX;
    pub const LED_PWR: Option<Pin> = Some(pa(5));
    pub const LED_ACTIVE_HIGH: bool = true;
    pub const CAN_TRX_ENABLE: Option<(Pin, bool)> = None;
    pub const MAX_CAN_BAUDRATE_MHZ: u32 = 5; // TJA 1051
    pub const ALLOW_DISABLE_BOOT0: bool = true;
}

/// USB2CANFD v1: STM32G0B1 with a 16 MHz quartz.
#[cfg(feature = "board-weact-v1")]
mod config {
    use super::*;
    pub const ADAPTER_NAME: &str = "WeAct Studio v1";
    pub const QUARTZ_HZ: u32 = 16_000_000;
    pub const CHANNEL_COUNT: usize = 1;
    pub const CAN: [CanHw; CHANNEL_COUNT] = [CanHw { instance: 1, pins: [pb(8), pb(9)], af: 3 }];
    pub const LED_TX: [Option<Pin>; CHANNEL_COUNT] = [Some(pa(1))]; // blue
    pub const LED_RX: [Option<Pin>; CHANNEL_COUNT] = [Some(pa(0))]; // green
    pub const LED_PWR: Option<Pin> = Some(pa(2)); // red: shows that the firmware is running (off in DFU mode)
    pub const LED_ACTIVE_HIGH: bool = false;
    pub const CAN_TRX_ENABLE: Option<(Pin, bool)> = None;
    pub const MAX_CAN_BAUDRATE_MHZ: u32 = 5; // SIT 1044
    pub const ALLOW_DISABLE_BOOT0: bool = false; // not required for this processor
}

/// USB2CANFD v2: STM32G431 with a 16 MHz quartz.
/// The shared pin CAN RXD + BOOT0 is held low by hardware. The firmware must enable the transceiver with PB7 = low.
#[cfg(feature = "board-weact-v2")]
mod config {
    use super::*;
    pub const ADAPTER_NAME: &str = "WeAct Studio v2";
    pub const QUARTZ_HZ: u32 = 16_000_000;
    pub const CHANNEL_COUNT: usize = 1;
    pub const CAN: [CanHw; CHANNEL_COUNT] = [DEFAULT_CAN];
    pub const LED_TX: [Option<Pin>; CHANNEL_COUNT] = [Some(pa(1))];
    pub const LED_RX: [Option<Pin>; CHANNEL_COUNT] = [Some(pa(0))];
    pub const LED_PWR: Option<Pin> = Some(pa(2));
    pub const LED_ACTIVE_HIGH: bool = false;
    pub const CAN_TRX_ENABLE: Option<(Pin, bool)> = Some((pb(7), false));
    pub const MAX_CAN_BAUDRATE_MHZ: u32 = 5; // CA-IS2062A
    pub const ALLOW_DISABLE_BOOT0: bool = false; // not required due to correct hardware design
}

/// U2C v2: STM32G0B1 with a 8 MHz quartz and only a Status LED, which is on in DFU mode and off in application mode.
#[cfg(feature = "board-bigtreetech-u2c")]
mod config {
    use super::*;
    pub const ADAPTER_NAME: &str = "Bigtreetech U2C v2";
    pub const QUARTZ_HZ: u32 = 8_000_000;
    pub const CHANNEL_COUNT: usize = 1;
    pub const CAN: [CanHw; CHANNEL_COUNT] = [CanHw { instance: 2, pins: [pb(5), pb(6)], af: 3 }];
    pub const LED_TX: [Option<Pin>; CHANNEL_COUNT] = [None];
    pub const LED_RX: [Option<Pin>; CHANNEL_COUNT] = [None];
    pub const LED_PWR: Option<Pin> = Some(pa(13));
    pub const LED_ACTIVE_HIGH: bool = false;
    pub const CAN_TRX_ENABLE: Option<(Pin, bool)> = None;
    pub const MAX_CAN_BAUDRATE_MHZ: u32 = 1; // TJA 1050
    pub const ALLOW_DISABLE_BOOT0: bool = false;
}

/// SH-C32A with a 25 MHz quartz. The firmware must enable the transceiver with PB7 = low.
#[cfg(feature = "board-dsd-tech-c32a")]
mod config {
    use super::*;
    pub const ADAPTER_NAME: &str = "DSD Tech C32A";
    pub const QUARTZ_HZ: u32 = 25_000_000;
    pub const CHANNEL_COUNT: usize = 1;
    pub const CAN: [CanHw; CHANNEL_COUNT] = [DEFAULT_CAN];
    pub const LED_TX: [Option<Pin>; CHANNEL_COUNT] = [Some(pa(3))];
    pub const LED_RX: [Option<Pin>; CHANNEL_COUNT] = [Some(pa(4))];
    pub const LED_PWR: Option<Pin> = None;
    pub const LED_ACTIVE_HIGH: bool = false;
    pub const CAN_TRX_ENABLE: Option<(Pin, bool)> = Some((pb(7), false));
    pub const MAX_CAN_BAUDRATE_MHZ: u32 = 5; // TJA 1051
    pub const ALLOW_DISABLE_BOOT0: bool = false;
}

/// Some boards have a 120 Ohm termination resistor that can be enabled by a GPIO pin. No board so far.
pub const TERMINATION: [Option<Pin>; CHANNEL_COUNT] = [None; CHANNEL_COUNT];
/// GPIO level which turns the termination resistor on.
pub const TERMINATION_ON_HIGH: bool = true;
