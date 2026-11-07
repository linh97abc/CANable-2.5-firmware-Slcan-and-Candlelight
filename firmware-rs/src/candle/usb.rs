//! The USB device with Candlelight interfaces (port of `Candlelight/usb_class.c`).
//!
//! interface 0 = CAN channel 1, interface 1 = Firmware Update, interface 2 and 3 = CAN channel 2 and 3.

use canable_core::gs::{MAX_BLOB_SIZE, MS_OS_STRING};
use embassy_executor::Spawner;
use embassy_usb::control::{InResponse, OutResponse, Request};
use embassy_usb::driver::{Endpoint as _, EndpointAddress, EndpointIn as _, EndpointOut as _};
use embassy_usb::types::StringIndex;
use embassy_usb::{Builder, Handler, UsbDevice};
use static_cell::StaticCell;

use super::buffer::HOST_WAKE;
use super::control::{FIRMWARE_UPDATE_INTERFACE, INTERFACE_COUNT};
use crate::app::with_app;
use crate::board::CHANNEL_COUNT;
use crate::can::WAKE;
use crate::usb_common::{self, UsbDriver, EP_DATA_PACKET_SIZE};

const VENDOR_ID: u16 = 0x1D50; // OpenMoko
const PRODUCT_ID: u16 = 0x606F; // CANable Candlelight

// ATTENTION: The Linux driver of old kernels expects 0x81 and 0x02 for the first channel.
const ENDPOINTS_IN: [u8; 3] = [0x81, 0x83, 0x85];
const ENDPOINTS_OUT: [u8; 3] = [0x02, 0x04, 0x06];

/// SETUP requests can transport 2000 bytes for the user data in flash.
const USB_CONTROL_BUF_SIZE: usize = 2048;

const _: () = assert!(INTERFACE_COUNT <= 4);
const _: () = assert!(FIRMWARE_UPDATE_INTERFACE == 1);

type EpIn = <UsbDriver as embassy_usb::driver::Driver<'static>>::EndpointIn;
type EpOut = <UsbDriver as embassy_usb::driver::Driver<'static>>::EndpointOut;

struct CandleHandler {
    channel_strings: [StringIndex; CHANNEL_COUNT],
    dfu_string: StringIndex,
}

impl Handler for CandleHandler {
    fn reset(&mut self) {
        with_app(|app| {
            app.dfu_reset_status();
            app.on_usb_resume();
        });
    }

    fn suspended(&mut self, suspended: bool) {
        with_app(|app| if suspended { app.on_usb_suspend() } else { app.on_usb_resume() });
    }

    fn control_in<'a>(&'a mut self, req: Request, buf: &'a mut [u8]) -> Option<InResponse<'a>> {
        with_app(|app| app.on_control_in(req, buf))
    }

    fn control_out(&mut self, req: Request, data: &[u8]) -> Option<OutResponse> {
        with_app(|app| app.on_control_out(req, data))
    }

    /// The interface name is important: Windows displays it while the driver is installed.
    fn get_string(&mut self, index: StringIndex, _lang_id: u16) -> Option<&str> {
        const CHANNEL_NAMES: [&str; 3] = ["CAN FD Interface 1", "CAN FD Interface 2", "CAN FD Interface 3"];
        if u8::from(index) == 0xEE {
            return Some(MS_OS_STRING); // Microsoft OS String Descriptor Request
        }
        if index == self.dfu_string {
            return Some("Firmware Update Interface");
        }
        let channel = self.channel_strings.iter().position(|string| *string == index)?;
        Some(if CHANNEL_COUNT > 1 { CHANNEL_NAMES[channel] } else { "CAN FD Interface" })
    }
}

fn add_channel_interface(builder: &mut Builder<'static, UsbDriver>, channel: usize, string: StringIndex) -> (EpIn, EpOut) {
    let mut function = builder.function(0xFF, 0xFF, 0xFF);
    let mut interface = function.interface();
    let mut alt = interface.alt_setting(0xFF, 0xFF, 0xFF, Some(string));
    let ep_in = alt.endpoint_bulk_in(Some(EndpointAddress::from(ENDPOINTS_IN[channel])), EP_DATA_PACKET_SIZE);
    let ep_out = alt.endpoint_bulk_out(Some(EndpointAddress::from(ENDPOINTS_OUT[channel])), EP_DATA_PACKET_SIZE);
    (ep_in, ep_out)
}

/// Sends the frames to the host. The legacy protocol uses only the endpoint of channel 0.
#[embassy_executor::task(pool_size = CHANNEL_COUNT)]
async fn in_task(channel: u8, mut endpoint: EpIn) {
    // This buffer must remain unchanged until the send process has finished.
    let mut buffer = [0u8; MAX_BLOB_SIZE];
    loop {
        endpoint.wait_enabled().await;
        loop {
            let len = with_app(|app| app.take_host_data(channel, &mut buffer));
            if len == 0 {
                HOST_WAKE[channel as usize].wait().await;
                continue;
            }
            if write_transfer(&mut endpoint, &buffer[..len]).await.is_err() {
                break; // USB reset or disconnected
            }
        }
    }
}

/// After sending exactly 64 bytes a zero length packet (ZLP) must follow, otherwise the host could not
/// know if more data will follow.
async fn write_transfer(endpoint: &mut EpIn, data: &[u8]) -> Result<(), embassy_usb::driver::EndpointError> {
    for packet in data.chunks(EP_DATA_PACKET_SIZE as usize) {
        endpoint.write(packet).await?;
    }
    if data.len().is_multiple_of(EP_DATA_PACKET_SIZE as usize) {
        endpoint.write(&[]).await?;
    }
    Ok(())
}

/// Receives the transfers from the host: a transfer ends with a packet shorter than 64 bytes.
#[embassy_executor::task(pool_size = CHANNEL_COUNT)]
async fn out_task(channel: u8, mut endpoint: EpOut) {
    let mut buffer = [0u8; MAX_BLOB_SIZE];
    loop {
        endpoint.wait_enabled().await;
        let mut len = 0;
        loop {
            let free = &mut buffer[len..];
            let packet = free.len().min(EP_DATA_PACKET_SIZE as usize);
            let Ok(count) = endpoint.read(&mut free[..packet]).await else {
                break; // USB reset or disconnected
            };
            len += count;
            if count < EP_DATA_PACKET_SIZE as usize || len == buffer.len() {
                // Legacy routes all traffic through interface 0.
                with_app(|app| {
                    let frame_channel = if app.proto.proto_elmue { channel } else { 0 };
                    app.store_host_transfer(frame_channel, &buffer[..len]);
                });
                WAKE.signal(());
                len = 0;
            }
        }
    }
}

#[embassy_executor::task]
async fn usb_task(mut device: UsbDevice<'static, UsbDriver>) {
    device.run().await
}

pub fn start(spawner: Spawner, driver: UsbDriver) {
    let mut config = usb_common::device_config(VENDOR_ID, PRODUCT_ID, "Candlelight 2.5 - ", true);
    config.device_class = 0x00; // Class info in interface descriptors
    config.device_sub_class = 0x00;
    config.device_protocol = 0x00;
    config.composite_with_iads = false;

    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 16]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; USB_CONTROL_BUF_SIZE]> = StaticCell::new();
    let mut builder = Builder::new(
        driver,
        config,
        CONFIG_DESC.init([0; 256]),
        BOS_DESC.init([0; 16]),
        &mut [],
        CONTROL_BUF.init([0; USB_CONTROL_BUF_SIZE]),
    );

    let channel_strings: [StringIndex; CHANNEL_COUNT] = core::array::from_fn(|_| builder.string());
    let dfu_string = builder.string();

    // Interface numbers are assigned in this order. Interface 1 must be the Firmware Update.
    let (ep_in_0, ep_out_0) = add_channel_interface(&mut builder, 0, channel_strings[0]);
    {
        let mut function = builder.function(0xFE, 0x01, 0x01);
        let mut interface = function.interface();
        let mut alt = interface.alt_setting(0xFE, 0x01, 0x01, Some(dfu_string));
        // DFU Functional descriptor: detach + upload + download, wDetachTimeOut, wTransferSize, bcdDFUVersion 1.1a
        alt.descriptor(0x21, &[0x0B, 0xFF, 0x00, 0x00, 0x08, 0x1A, 0x01]);
    }
    spawner.spawn(in_task(0, ep_in_0).unwrap());
    spawner.spawn(out_task(0, ep_out_0).unwrap());

    for (channel, string) in channel_strings.iter().enumerate().skip(1) {
        let (ep_in, ep_out) = add_channel_interface(&mut builder, channel, *string);
        spawner.spawn(in_task(channel as u8, ep_in).unwrap());
        spawner.spawn(out_task(channel as u8, ep_out).unwrap());
    }

    static HANDLER: StaticCell<CandleHandler> = StaticCell::new();
    builder.handler(HANDLER.init(CandleHandler { channel_strings, dfu_string }));

    spawner.spawn(usb_task(builder.build()).unwrap());
}
