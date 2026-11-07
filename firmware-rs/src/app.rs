//! The state of the firmware.
//!
//! All tasks run in the same thread mode executor and never hold the state across an `.await`, so
//! the access is exclusive. Only the FDCAN interrupt runs concurrently. It communicates exclusively
//! through the lock free ring buffers in `can.rs`.
//!
//! ATTENTION: `App::new()` must only produce zero bytes. Then the state is stored in .bss.
//! Otherwise all the buffers would additionally occupy flash memory.

use core::cell::RefCell;

use canable_core::error::ErrorTracker;
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::blocking_mutex::Mutex;

use crate::board::CHANNEL_COUNT;
use crate::can::CanChannel;
use crate::dfu::DfuState;
use crate::led::{BlinkState, LedChannel};
use crate::proto;

pub struct App {
    pub can: [CanChannel; CHANNEL_COUNT],
    pub errors: [ErrorTracker; CHANNEL_COUNT],
    pub leds: [LedChannel; CHANNEL_COUNT],
    pub user_flags: [u8; CHANNEL_COUNT],
    pub proto: proto::State,
    pub dfu: DfuState,
    pub blink: BlinkState,
    pub tick_last_100ms: u32,
    /// The computer is in sleep mode (USB off)
    pub usb_suspended: bool,
    /// USB was suspended in the last cycle
    pub was_suspended: bool,
}

impl App {
    const fn new() -> Self {
        Self {
            can: [const { CanChannel::new() }; CHANNEL_COUNT],
            errors: [const { ErrorTracker::new() }; CHANNEL_COUNT],
            leds: [const { LedChannel::new() }; CHANNEL_COUNT],
            user_flags: [0; CHANNEL_COUNT],
            proto: proto::State::new(),
            dfu: DfuState::new(),
            blink: BlinkState::new(),
            tick_last_100ms: 0,
            usb_suspended: false,
            was_suspended: false,
        }
    }

    /// This runs approx every millisecond, and immediately when the FDCAN or USB has new data.
    pub fn process(&mut self, tick_now: u32) {
        if self.usb_suspended {
            self.led_power_down(); // only the power LED is on
            self.was_suspended = true;
            return;
        }
        // blink the LEDs after power-on and after wake-up from sleep mode
        if self.was_suspended {
            self.was_suspended = false;
            self.led_start_power_on_blink(tick_now);
        }
        let blinking = self.led_process_power_on_blink(tick_now);

        for channel in 0..CHANNEL_COUNT as u8 {
            if !blinking {
                self.led_process(channel, tick_now);
            }
            self.buf_process(channel);
            self.can_process(channel, tick_now);
        }

        if tick_now.wrapping_sub(self.tick_last_100ms) >= 100 {
            self.tick_last_100ms = tick_now;
            self.can_timer_100ms();
            self.dfu_timer_100ms(tick_now);
        }
    }

    /// The computer goes into sleep mode.
    pub fn on_usb_suspend(&mut self) {
        self.usb_suspended = true;
        self.can_close_all();
    }

    pub fn on_usb_resume(&mut self) {
        self.usb_suspended = false;
    }
}

static APP: Mutex<ThreadModeRawMutex, RefCell<App>> = Mutex::new(RefCell::new(App::new()));

/// Gives access to the state. Must be called in a task.
pub fn with_app<R>(f: impl FnOnce(&mut App) -> R) -> R {
    APP.lock(|app| f(&mut app.borrow_mut()))
}
