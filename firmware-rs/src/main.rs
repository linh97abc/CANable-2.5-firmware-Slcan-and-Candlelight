//! CANable 2.5 firmware: Slcan and Candlelight for STM32G431, STM32G473 and STM32G0B1.
//!
//! This is a port of the C firmware in the folder `Firmware` to Rust with Embassy.
//! See README.md for the differences.
#![no_std]
#![no_main]

mod app;
mod board;
mod can;
mod clocks;
mod dfu;
mod fdcan;
mod gpio;
mod led;
mod system;
mod usb_common;

#[cfg(feature = "candlelight")]
#[path = "candle/mod.rs"]
mod proto;
#[cfg(feature = "slcan")]
#[path = "slcan/mod.rs"]
mod proto;

use embassy_executor::Spawner;
use embassy_futures::select::select;
use embassy_stm32::usb::Driver;
use embassy_time::{Duration, Ticker};
use panic_halt as _;

use app::with_app;
use system::OptionByte;
use usb_common::Irqs;

/// The version of the HAL that the host can read: embassy-stm32
pub const HAL_VERSION: [u8; 3] = [0, 6, 0];

/// Replaces the main loop of the C firmware. The FDCAN interrupt and the USB tasks wake up this task
/// as soon as there is work to do. The ticker is for everything that depends on time (LEDs, timeouts, reports).
#[embassy_executor::task]
async fn process_task() {
    let mut ticker = Ticker::every(Duration::from_millis(1));
    loop {
        select(ticker.next(), can::WAKE.wait()).await;
        let tick_now = system::tick_ms();
        with_app(|app| app.process(tick_now));
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let peripherals = embassy_stm32::init(clocks::config());

    // If the following initialization fails, the Rx + Tx LEDs are permanently ON.
    led::init_hardware();
    can::init_hardware();

    with_app(|app| {
        app.proto_init();
        for channel in 0..board::CHANNEL_COUNT as u8 {
            app.can_reset(channel);
        }
        app.led_start_power_on_blink(system::tick_ms());
    });

    // Errors are ignored here
    let _ = system::set_option_bytes(OptionByte::BorLevel4, false);

    usb_common::set_interrupt_priority();
    let driver = Driver::new(peripherals.USB, Irqs, peripherals.PA12, peripherals.PA11);
    proto::usb::start(spawner, driver);

    spawner.spawn(process_task().unwrap());
}
