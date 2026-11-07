//! Clock configuration. See "STM32G4/G0 Series - Clock Generation.png" in the subfolder "Documentation".

use embassy_stm32::rcc;
use embassy_stm32::time::Hertz;

use crate::board::QUARTZ_HZ;

#[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
pub const CAN_CLOCK_HZ: u32 = 160_000_000;
#[cfg(feature = "stm32g0b1")]
pub const CAN_CLOCK_HZ: u32 = 60_000_000;

#[cfg(all(feature = "slcan", any(feature = "stm32g431", feature = "stm32g473")))]
pub const SERIES: canable_core::bitrate::Series = canable_core::bitrate::Series::G4;
#[cfg(all(feature = "slcan", feature = "stm32g0b1"))]
pub const SERIES: canable_core::bitrate::Series = canable_core::bitrate::Series::G0;

/// VCO = 320 MHz. SYSCLK = FDCAN clock = 160 MHz, PCLK1 = PCLK2 = 80 MHz.
/// The USB uses the internal 48 MHz oscillator, which is synchronized with the USB SOF packets.
#[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
pub fn config() -> embassy_stm32::Config {
    use rcc::*;

    let mut config = embassy_stm32::Config::default();
    let (prediv, mul) = match QUARTZ_HZ {
        0 | 16_000_000 => (PllPreDiv::DIV1, PllMul::MUL20),
        8_000_000 => (PllPreDiv::DIV1, PllMul::MUL40),
        25_000_000 => (PllPreDiv::DIV5, PllMul::MUL64),
        _ => panic!("Quartz frequency not implemented"),
    };
    let source = if QUARTZ_HZ == 0 {
        config.rcc.hsi = true;
        PllSource::HSI
    } else {
        config.rcc.hse = Some(Hse { freq: Hertz(QUARTZ_HZ), mode: HseMode::Oscillator });
        PllSource::HSE
    };
    config.rcc.pll = Some(Pll {
        source,
        prediv,
        mul,
        divp: Some(PllPDiv::DIV2),
        divq: Some(PllQDiv::DIV2),
        divr: Some(PllRDiv::DIV2),
    });
    config.rcc.sys = Sysclk::PLL1_R;
    config.rcc.ahb_pre = AHBPrescaler::DIV1;
    config.rcc.apb1_pre = APBPrescaler::DIV2;
    config.rcc.apb2_pre = APBPrescaler::DIV2;
    config.rcc.boost = true; // Scale 1 Boost = 1.28 Volt for clock >= 150 MHz
    config.rcc.hsi48 = Some(Hsi48Config { sync_from_usb: true });
    config.rcc.mux.clk48sel = mux::Clk48sel::HSI48;
    config.rcc.mux.fdcansel = mux::Fdcansel::PLL1_Q;
    config
}

/// VCO = 240 MHz. SYSCLK = PCLK = FDCAN clock = 60 MHz.
/// This processor must not run at the maximum frequency of 64 MHz, because this would not allow to generate 5 Mbaud.
#[cfg(feature = "stm32g0b1")]
pub fn config() -> embassy_stm32::Config {
    use rcc::*;

    let mut config = embassy_stm32::Config::default();
    let mul = match QUARTZ_HZ {
        0 | 16_000_000 => PllMul::MUL15,
        8_000_000 => PllMul::MUL30,
        _ => panic!("Quartz frequency not implemented"),
    };
    let source = if QUARTZ_HZ == 0 {
        config.rcc.hsi = Some(Hsi { sys_div: HsiSysDiv::DIV1 });
        PllSource::HSI
    } else {
        config.rcc.hse = Some(Hse { freq: Hertz(QUARTZ_HZ), mode: HseMode::Oscillator });
        PllSource::HSE
    };
    config.rcc.pll = Some(Pll {
        source,
        prediv: PllPreDiv::DIV1,
        mul,
        divp: Some(PllPDiv::DIV4),
        divq: Some(PllQDiv::DIV4),
        divr: Some(PllRDiv::DIV4),
    });
    config.rcc.sys = Sysclk::PLL1_R;
    config.rcc.ahb_pre = AHBPrescaler::DIV1;
    config.rcc.apb1_pre = APBPrescaler::DIV1;
    config.rcc.hsi48 = Some(Hsi48Config { sync_from_usb: true });
    config.rcc.mux.usbsel = mux::Usbsel::HSI48;
    config.rcc.mux.fdcansel = mux::Fdcansel::PLL1_Q;
    config
}
