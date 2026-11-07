//! What the USB device of Slcan and Candlelight have in common.

use core::fmt::Write;

use canable_core::hex::TextBuf;
use embassy_stm32::usb::Driver;
use embassy_stm32::{bind_interrupts, peripherals, usb};
use embassy_usb::Config;
use static_cell::StaticCell;

use crate::board;
use crate::system;

pub type UsbDriver = Driver<'static, peripherals::USB>;

pub const EP_DATA_PACKET_SIZE: u16 = 64;

#[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
bind_interrupts!(pub struct Irqs {
    USB_LP => usb::InterruptHandler<peripherals::USB>;
});
#[cfg(feature = "stm32g0b1")]
bind_interrupts!(pub struct Irqs {
    USB_UCPD1_2 => usb::InterruptHandler<peripherals::USB>;
});

/// The FDCAN interrupt must have a higher priority than USB.
pub fn set_interrupt_priority() {
    use embassy_stm32::interrupt::{self, InterruptExt, Priority};
    #[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
    interrupt::USB_LP.set_priority(Priority::P2);
    #[cfg(feature = "stm32g0b1")]
    interrupt::USB_UCPD1_2.set_priority(Priority::P2);
}

/// The USB descriptors of both protocols use the same strings and values.
pub fn device_config(vendor_id: u16, product_id: u16, product_prefix: &str, interface_count_in_serial: bool) -> Config<'static> {
    static PRODUCT: StaticCell<TextBuf<64>> = StaticCell::new();
    let product = PRODUCT.init(TextBuf::new());
    let _ = write!(product, "{product_prefix}{}", board::ADAPTER_NAME);

    // Depending on the firmware that the user uploads the same device may have one or multiple Candlelight
    // interfaces. The operating system must install different drivers per interface depending on the
    // interface count, so the serial number contains the interface count.
    static SERIAL: StaticCell<TextBuf<20>> = StaticCell::new();
    let serial = SERIAL.init(TextBuf::new());
    for digit in system::serial_number() {
        serial.push(digit);
    }
    if interface_count_in_serial {
        let _ = write!(serial, "{}", board::CHANNEL_COUNT + 1);
    }

    let mut config = Config::new(vendor_id, product_id);
    config.manufacturer = Some("ElmueSoft (netcult.ch/elmue)");
    config.product = Some(core::str::from_utf8(product.as_bytes()).unwrap_or("CANable"));
    config.serial_number = Some(core::str::from_utf8(serial.as_bytes()).unwrap_or("0"));
    config.device_release = (board::FIRMWARE_VERSION_BCD >> 8) as u16;
    config.max_packet_size_0 = 64;
    config.max_power = 150;
    config.self_powered = false;
    config.supports_remote_wakeup = false;
    config
}
