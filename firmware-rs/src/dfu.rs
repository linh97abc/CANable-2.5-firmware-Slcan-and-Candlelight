//! Switch into the DFU bootloader of the processor (port of `dfu.c`).

use canable_core::types::Feedback;
use embassy_stm32::pac;

use crate::app::App;
use crate::system::{self, OptionByte};

/// The start of the system memory, which contains the DFU bootloader (the same for G0 and G4).
const SYSTEM_MEMORY: u32 = 0x1FFF_0000;

#[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
const NVIC_REGISTERS: usize = 4; // 4 x 32 = 128 interrupt lines
#[cfg(feature = "stm32g0b1")]
const NVIC_REGISTERS: usize = 1; // 1 x 32 = 32 interrupt lines

pub struct DfuState {
    pending: bool,
    delay_start: u32,
    /// This stays true until the USB cable is reconnected.
    require_reset: bool,
}

impl DfuState {
    pub const fn new() -> Self {
        Self { pending: false, delay_start: 0, require_reset: false }
    }
}

impl App {
    /// Runs the bootloader after a delay of 300 ms to assure that a response has been sent over USB to the host.
    pub fn dfu_switch_to_bootloader(&mut self) -> Feedback {
        self.can_close_all();

        // If the pin BOOT0 is disabled, and then enabled below, and then the bootloader is called, it will
        // always boot again into flash until the USB cable is reconnected.
        // In this case a hardware reset is required for the modified option bytes to become active.
        if system::is_option_enabled(OptionByte::Boot0Disable) {
            self.dfu.require_reset = true;
        }

        // ================================================================================================
        // ATTENTION: The processor will not enter boot mode if the pin BOOT0 is disabled in the option
        // bytes, not even with the Boot jumper set. If you remove the following line and the pin is
        // disabled, you will never ever be able to update the firmware again!
        // ================================================================================================
        let result = system::set_option_bytes(OptionByte::Boot0Enable, false);
        if result != Feedback::Success && result != Feedback::UnsupportedFeature {
            return result;
        }

        if self.dfu.require_reset {
            return Feedback::ResetRequired;
        }
        if !system::is_correct_mcu_serie() {
            return Feedback::UnsupportedFeature;
        }

        self.dfu.delay_start = system::tick_ms();
        self.dfu.pending = true;
        Feedback::Success
    }

    pub fn dfu_timer_100ms(&mut self, tick_now: u32) {
        if self.dfu.pending && tick_now.wrapping_sub(self.dfu.delay_start) >= 300 {
            // SAFETY: Nothing of the firmware continues to run after this.
            unsafe { jump_to_bootloader() }
        }
    }
}

/// Brings the processor back into a state like after a reset and starts the bootloader.
///
/// # Safety
/// This function never returns and resets all the peripherals.
unsafe fn jump_to_bootloader() -> ! {
    cortex_m::interrupt::disable();

    // SAFETY: All interrupts are disabled and this code never returns to the rest of the firmware.
    unsafe {
        let peripherals = cortex_m::Peripherals::steal();

        // Disable the SysTick timer
        peripherals.SYST.csr.write(0);
        peripherals.SYST.rvr.write(0);
        peripherals.SYST.cvr.write(0);

        // Clear any pending interrupt flags in the NVIC
        for i in 0..NVIC_REGISTERS {
            peripherals.NVIC.icer[i].write(0xFFFF_FFFF);
            peripherals.NVIC.icpr[i].write(0xFFFF_FFFF);
        }
    }

    // The C firmware resets the peripherals first. Here the clock is switched to the internal oscillator
    // first, because the reset also includes the flash interface, which sets the wait states to zero.
    deinit_clocks();
    reset_all_peripherals();

    // Set the vector table of the bootloader
    #[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
    // SAFETY: See above
    unsafe {
        cortex_m::Peripherals::steal().SCB.vtor.write(SYSTEM_MEMORY);
    }
    #[cfg(feature = "stm32g0b1")]
    {
        // Remap the system memory to the address 0x00000000
        pac::RCC.apbenr2().modify(|w| w.set_syscfgen(true));
        pac::SYSCFG.cfgr1().modify(|w| w.set_mem_mode(pac::syscfg::vals::MemMode::SYSTEM_FLASH));
    }

    // SAFETY: The vector table of the bootloader contains the stack pointer and the reset vector.
    unsafe { cortex_m::asm::bootload(SYSTEM_MEMORY as *const u32) }
}

/// `HAL_RCC_DeInit()`: HSI is the system clock and the PLL + HSE are off.
fn deinit_clocks() {
    let rcc = pac::RCC;
    rcc.cr().modify(|w| w.set_hsion(true));
    while !rcc.cr().read().hsirdy() {}

    #[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
    {
        rcc.icscr().modify(|w| w.set_hsitrim(64));
        // Reset value: HSI is selected as system clock source
        rcc.cfgr().write_value(pac::rcc::regs::Cfgr(0x0000_0001));
        while rcc.cfgr().read().0 & 0b1100 != 0b0100 {}
    }
    #[cfg(feature = "stm32g0b1")]
    {
        rcc.icscr().write_value(pac::rcc::regs::Icscr(64 << 8));
        rcc.cfgr().write_value(pac::rcc::regs::Cfgr(0));
        while rcc.cfgr().read().0 & (0b111 << 3) != 0 {}
    }

    // Clear the register in 2 steps: first HSEON in case the bypass was enabled, then HSEBYP.
    let hsi_on = {
        let mut value = pac::rcc::regs::Cr(0);
        value.set_hsion(true);
        value
    };
    rcc.cr().write_value(hsi_on);
    rcc.cr().write_value(hsi_on);
    while rcc.cr().read().pllrdy() {}

    rcc.pllcfgr().write_value(pac::rcc::regs::Pllcfgr(0x0000_1000));
    rcc.cier().write_value(pac::rcc::regs::Cier(0));
    rcc.cicr().write_value(pac::rcc::regs::Cicr(0xFFFF_FFFF));

    #[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
    rcc.csr().modify(|w| w.set_rmvf(true));
}

/// `HAL_DeInit()`: This also disconnects from USB, because the pull up resistor is turned off.
fn reset_all_peripherals() {
    let rcc = pac::RCC;
    #[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
    {
        use pac::rcc::regs::{Ahb1rstr, Ahb2rstr, Ahb3rstr, Apb1rstr1, Apb1rstr2, Apb2rstr};
        rcc.apb1rstr1().write_value(Apb1rstr1(0xFFFF_FFFF));
        rcc.apb1rstr2().write_value(Apb1rstr2(0xFFFF_FFFF));
        rcc.apb1rstr1().write_value(Apb1rstr1(0));
        rcc.apb1rstr2().write_value(Apb1rstr2(0));
        rcc.apb2rstr().write_value(Apb2rstr(0xFFFF_FFFF));
        rcc.apb2rstr().write_value(Apb2rstr(0));
        rcc.ahb1rstr().write_value(Ahb1rstr(0xFFFF_FFFF));
        rcc.ahb1rstr().write_value(Ahb1rstr(0));
        rcc.ahb2rstr().write_value(Ahb2rstr(0xFFFF_FFFF));
        rcc.ahb2rstr().write_value(Ahb2rstr(0));
        rcc.ahb3rstr().write_value(Ahb3rstr(0xFFFF_FFFF));
        rcc.ahb3rstr().write_value(Ahb3rstr(0));
    }
    #[cfg(feature = "stm32g0b1")]
    {
        use pac::rcc::regs::{Ahbrstr, Apbrstr1, Apbrstr2, Gpiorstr};
        rcc.apbrstr1().write_value(Apbrstr1(0xFFFF_FFFF));
        rcc.apbrstr1().write_value(Apbrstr1(0));
        rcc.apbrstr2().write_value(Apbrstr2(0xFFFF_FFFF));
        rcc.apbrstr2().write_value(Apbrstr2(0));
        rcc.ahbrstr().write_value(Ahbrstr(0xFFFF_FFFF));
        rcc.ahbrstr().write_value(Ahbrstr(0));
        rcc.gpiorstr().write_value(Gpiorstr(0xFFFF_FFFF));
        rcc.gpiorstr().write_value(Gpiorstr(0));
    }
}
