//! The USB device with a virtual COM port (port of `Slcan/usb_class.c` and `Slcan/usb_interface.c`).

use canable_core::slcan::{self, SLCAN_MTU};
use embassy_executor::Spawner;
use embassy_usb::class::cdc_acm::{CdcAcmClass, Receiver, Sender, State as CdcState};
use embassy_usb::{Builder, Handler, UsbDevice};
use static_cell::StaticCell;

use super::CDC_TX_WAKE;
use crate::app::with_app;
use crate::can::WAKE;
use crate::usb_common::{self, UsbDriver, EP_DATA_PACKET_SIZE};

const VENDOR_ID: u16 = 0x16D0; // MCS
const PRODUCT_ID: u16 = 0x117E; // CANable Slcan

struct SlcanHandler;

impl Handler for SlcanHandler {
    fn reset(&mut self) {
        with_app(|app| app.on_usb_resume());
    }

    fn suspended(&mut self, suspended: bool) {
        with_app(|app| if suspended { app.on_usb_suspend() } else { app.on_usb_resume() });
    }
}

/// Sends the ASCII data to the host.
#[embassy_executor::task]
async fn in_task(mut sender: Sender<'static, UsbDriver>) {
    let mut packet = [0u8; EP_DATA_PACKET_SIZE as usize];
    loop {
        sender.wait_connection().await;
        loop {
            let (len, empty) = with_app(|app| {
                let len = app.proto.cdc_tx.pop_into(&mut packet);
                (len, app.proto.cdc_tx.is_empty())
            });
            if len == 0 {
                CDC_TX_WAKE.wait().await;
                continue;
            }
            if sender.write_packet(&packet[..len]).await.is_err() {
                break; // USB reset or disconnected
            }
            // The last packet of a transfer has exactly the maximum packet size --> a zero length packet must follow.
            if empty && len == packet.len() && sender.write_packet(&[]).await.is_err() {
                break;
            }
        }
    }
}

/// Collects characters until a carriage return is found, then parses the command.
#[embassy_executor::task]
async fn out_task(mut receiver: Receiver<'static, UsbDriver>) {
    let mut packet = [0u8; EP_DATA_PACKET_SIZE as usize];
    let mut line = [0u8; SLCAN_MTU];
    let mut line_len = 0;
    loop {
        receiver.wait_connection().await;
        loop {
            let Ok(count) = receiver.read_packet(&mut packet).await else {
                break; // USB reset or disconnected
            };
            with_app(|app| {
                for &byte in &packet[..count] {
                    if byte == b'\r' {
                        slcan::parse_command(app, &line[..line_len]);
                        line_len = 0;
                    } else {
                        // Check for an overflow of the buffer
                        if line_len >= line.len() {
                            app.report_line_overflow();
                            line_len = 0;
                        }
                        line[line_len] = byte;
                        line_len += 1;
                    }
                }
            });
            WAKE.signal(());
        }
    }
}

#[embassy_executor::task]
async fn usb_task(mut device: UsbDevice<'static, UsbDriver>) {
    device.run().await
}

pub fn start(spawner: Spawner, driver: UsbDriver) {
    let mut config = usb_common::device_config(VENDOR_ID, PRODUCT_ID, "Slcan 2.5 - ", false);
    config.device_class = 0x02; // CDC Control (virtual COM port)
    config.device_sub_class = 0x02; // Abstract Control Model
    config.device_protocol = 0x00;
    config.composite_with_iads = false;

    static CONFIG_DESC: StaticCell<[u8; 128]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 16]> = StaticCell::new();
    // embassy-usb panics if a string descriptor does not fit into this buffer
    static CONTROL_BUF: StaticCell<[u8; 256]> = StaticCell::new();
    static CDC_STATE: StaticCell<CdcState> = StaticCell::new();
    let mut builder = Builder::new(
        driver,
        config,
        CONFIG_DESC.init([0; 128]),
        BOS_DESC.init([0; 16]),
        &mut [],
        CONTROL_BUF.init([0; 256]),
    );

    let class = CdcAcmClass::new(&mut builder, CDC_STATE.init(CdcState::new()), EP_DATA_PACKET_SIZE);
    let (sender, receiver) = class.split();

    static HANDLER: StaticCell<SlcanHandler> = StaticCell::new();
    builder.handler(HANDLER.init(SlcanHandler));

    spawner.spawn(in_task(sender).unwrap());
    spawner.spawn(out_task(receiver).unwrap());
    spawner.spawn(usb_task(builder.build()).unwrap());
}
