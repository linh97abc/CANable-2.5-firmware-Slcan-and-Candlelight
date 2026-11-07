//! Direct GPIO access. The Embassy GPIO driver takes ownership of each pin, but here several LEDs may
//! be the same pin, the pin table is constant, and the LEDs are controlled from the shared state.

use embassy_stm32::pac;
use pac::gpio::vals;

#[derive(Clone, Copy)]
pub struct Pin {
    port: pac::gpio::Gpio,
    number: u8,
}

impl Pin {
    pub const fn new(port: pac::gpio::Gpio, number: u8) -> Self {
        Self { port, number }
    }

    pub fn same_as(&self, other: &Pin) -> bool {
        self.port.as_ptr() == other.port.as_ptr() && self.number == other.number
    }

    pub fn write(&self, high: bool) {
        let n = self.number as usize;
        self.port.bsrr().write(|w| {
            if high {
                w.set_bs(n, true);
            } else {
                w.set_br(n, true);
            }
        });
    }

    /// Push/pull output with low speed and no pull resistor.
    pub fn set_output(&self, high: bool) {
        self.write(high);
        let n = self.number as usize;
        self.port.pupdr().modify(|w| w.set_pupdr(n, vals::Pupdr::FLOATING));
        self.port.otyper().modify(|w| w.set_ot(n, vals::Ot::PUSH_PULL));
        self.port.ospeedr().modify(|w| w.set_ospeedr(n, vals::Ospeedr::LOW_SPEED));
        self.port.moder().modify(|w| w.set_moder(n, vals::Moder::OUTPUT));
    }

    /// Alternate function, push/pull with very high speed and no pull resistor.
    pub fn set_alternate(&self, af: u8) {
        let n = self.number as usize;
        self.port.pupdr().modify(|w| w.set_pupdr(n, vals::Pupdr::FLOATING));
        self.port.otyper().modify(|w| w.set_ot(n, vals::Ot::PUSH_PULL));
        self.port.ospeedr().modify(|w| w.set_ospeedr(n, vals::Ospeedr::VERY_HIGH_SPEED));
        self.port.afr(n / 8).modify(|w| w.set_afr(n % 8, af));
        self.port.moder().modify(|w| w.set_moder(n, vals::Moder::ALTERNATE));
    }
}
