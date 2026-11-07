//! The LEDs (port of `led.c`).

use canable_core::types::bus_status;

use crate::app::App;
use crate::board::{CHANNEL_COUNT, LED_ACTIVE_HIGH, LED_PWR, LED_RX, LED_TX};
use crate::gpio::Pin;
use crate::system;

// Duration in ms of a short flash when a CAN packet was received / sent.
// The LEDs are very bright. If the ON time is too long it seems as if it does not go off.
const FLASH_ON_DURATION: u32 = 15;
const FLASH_OFF_DURATION: u32 = 40;
/// Duration in ms of the power-on blink sequence
const POWER_ON_DURATION: u32 = 75;
/// Duration in ms of the device identification blink sequence
const IDENTIFY_DURATION: u32 = 80;
/// Turn the LEDs 8 times on and 8 times off.
const POWER_ON_COUNT: u8 = 8;

pub struct LedChannel {
    rx_last_on: u32,
    tx_last_on: u32,
    rx_last_off: u32,
    tx_last_off: u32,
    error_was_indicating: bool,
    next_blink: u32,
    blink_count: u32,
    identify: bool,
    can_open: bool,
}

impl LedChannel {
    pub const fn new() -> Self {
        Self {
            rx_last_on: 0,
            tx_last_on: 0,
            rx_last_off: 0,
            tx_last_off: 0,
            error_was_indicating: false,
            next_blink: 0,
            blink_count: 0,
            identify: false,
            can_open: false,
        }
    }
}

/// The blink sequence after power-on and after wake-up from sleep mode.
/// In the C firmware this is a blocking function, here USB and CAN continue while the LEDs blink.
pub struct BlinkState {
    active: bool,
    step: u8,
    next_tick: u32,
}

impl BlinkState {
    pub const fn new() -> Self {
        Self { active: false, step: 0, next_tick: 0 }
    }
}

fn write_led(pin: Option<Pin>, on: bool) {
    if let Some(pin) = pin {
        pin.write(on == LED_ACTIVE_HIGH);
    }
}

fn set_rx(channel: u8, on: bool) {
    write_led(LED_RX[channel as usize], on);
}

fn set_tx(channel: u8, on: bool) {
    write_led(LED_TX[channel as usize], on);
}

fn set_both(channel: u8, on: bool) {
    set_rx(channel, on);
    set_tx(channel, on);
}

/// A board which has only one LED for Rx and Tx
fn has_common_pin(channel: u8) -> bool {
    match (LED_RX[channel as usize], LED_TX[channel as usize]) {
        (Some(rx), Some(tx)) => rx.same_as(&tx),
        _ => false,
    }
}

/// Turn one LED on and the other off
fn set_alternate(channel: u8, status: bool) {
    set_rx(channel, status);
    if !has_common_pin(channel) {
        set_tx(channel, !status);
    }
}

/// Initializes the GPIOs. If the firmware crashes during the following initialization all LEDs are ON.
pub fn init_hardware() {
    for channel in 0..CHANNEL_COUNT {
        for pin in [LED_RX[channel], LED_TX[channel]].into_iter().flatten() {
            pin.set_output(LED_ACTIVE_HIGH);
        }
    }
    // The Power LED shows that the firmware is running. It is OFF in DFU mode on the WeAct Studio boards.
    // The BigTreeTech U2C has an inverted logic: the LED is on in DFU mode because of the internal pull up.
    if let Some(pin) = LED_PWR {
        pin.set_output(LED_ACTIVE_HIGH);
    }
}

impl App {
    /// When the operating system goes into sleep mode --> USB suspended --> turn off all LEDs.
    pub fn led_power_down(&mut self) {
        for channel in 0..CHANNEL_COUNT as u8 {
            set_both(channel, false);
        }
    }

    pub fn led_start_power_on_blink(&mut self, tick_now: u32) {
        self.blink = BlinkState { active: true, step: 0, next_tick: tick_now };
    }

    /// Blinks Rx + Tx LEDs of all channels alternatingly. Returns true while the sequence is running.
    pub fn led_process_power_on_blink(&mut self, tick_now: u32) -> bool {
        if !self.blink.active {
            return false;
        }
        if tick_now.wrapping_sub(self.blink.next_tick) as i32 >= 0 {
            if self.blink.step >= POWER_ON_COUNT * 2 {
                self.blink.active = false;
                return false;
            }
            for channel in 0..CHANNEL_COUNT as u8 {
                set_alternate(channel, self.blink.step.is_multiple_of(2));
            }
            self.blink.step += 1;
            self.blink.next_tick = tick_now.wrapping_add(POWER_ON_DURATION);
        }
        true
    }

    /// Blinks Rx + Tx of one channel alternatingly to identify a device if multiple devices are connected.
    /// Opening a CAN channel stops the blinking.
    pub fn led_blink_identify(&mut self, channel: u8, enable: bool) {
        let inst = &mut self.leds[channel as usize];
        if inst.identify == enable {
            return;
        }
        inst.identify = enable;
        inst.next_blink = system::tick_ms();
        if !enable {
            set_both(channel, false);
        }
    }

    /// Turn the Tx LED on for a short duration: a CAN frame has been sent.
    pub fn led_flash_tx(&mut self, channel: u8) {
        // A board with one common LED uses only the Rx variables, otherwise the LED is permanently ON at high traffic.
        if has_common_pin(channel) {
            self.led_flash_rx(channel);
            return;
        }
        let inst = &mut self.leds[channel as usize];
        if inst.identify {
            return;
        }
        // The LED must have been off for at least FLASH_OFF_DURATION. This prevents a solid LED on a busy CAN bus.
        let now = system::tick_ms();
        if inst.tx_last_on == 0 && now.wrapping_sub(inst.tx_last_off) > FLASH_OFF_DURATION {
            set_tx(channel, true);
            inst.tx_last_on = now;
        }
    }

    /// Turn the Rx LED on for a short duration: a CAN frame has been received.
    pub fn led_flash_rx(&mut self, channel: u8) {
        let inst = &mut self.leds[channel as usize];
        if inst.identify {
            return;
        }
        let now = system::tick_ms();
        if inst.rx_last_on == 0 && now.wrapping_sub(inst.rx_last_off) > FLASH_OFF_DURATION {
            set_rx(channel, true);
            inst.rx_last_on = now;
        }
    }

    pub fn led_process(&mut self, channel: u8, tick_now: u32) {
        let index = channel as usize;
        let state = self.errors[index].state();
        let severe_error = state.bus_status == bus_status::OFF || state.app_flags != 0;
        let is_open = self.can_is_open(channel);
        let inst = &mut self.leds[index];

        // --- 1.) user blink (highest priority)

        if inst.identify {
            if tick_now.wrapping_sub(inst.next_blink) as i32 >= 0 {
                inst.blink_count = inst.blink_count.wrapping_add(1);
                inst.next_blink = inst.next_blink.wrapping_add(IDENTIFY_DURATION);

                // Blink pattern: Both OFF, Rx ON, Both OFF, Tx ON, ...
                set_tx(channel, inst.blink_count & 3 == 1);
                set_rx(channel, inst.blink_count & 3 == 3);
            }
            return;
        }

        // --- 2.) severe CAN errors (second highest priority)

        // Severe errors displayed by the LEDs are: Bus Off, Rx failed, Tx failed, Buffer Overflow.
        // Bus Passive is NOT a severe error.
        if severe_error {
            set_both(channel, true);
            inst.error_was_indicating = true;
            return;
        }

        if inst.error_was_indicating {
            set_both(channel, false);
            inst.error_was_indicating = false;
        }

        // --- 3.) CAN Rx/Tx packets

        if inst.rx_last_on > 0 && tick_now.wrapping_sub(inst.rx_last_on) > FLASH_ON_DURATION {
            set_rx(channel, false);
            inst.rx_last_on = 0;
            inst.rx_last_off = tick_now;
        }
        if inst.tx_last_on > 0 && tick_now.wrapping_sub(inst.tx_last_on) > FLASH_ON_DURATION {
            set_tx(channel, false);
            inst.tx_last_on = 0;
            inst.tx_last_off = tick_now;
        }

        // --- 4.) CAN open/closed status

        if is_open {
            // Turn the Tx LED off when the CAN channel has been opened
            if !inst.can_open {
                set_tx(channel, false);
            }
            inst.can_open = true;
        } else {
            // The Tx LED is permanently on while the bus is closed
            set_tx(channel, true);
            inst.can_open = false;
        }
    }
}
