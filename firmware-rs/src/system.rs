//! Timestamps, option bytes and user data in flash (port of `system.c`).

use canable_core::types::{Feedback, MAX_FLASH_DATA_LEN};
use embassy_stm32::pac;
use embassy_time::{Duration, Instant};

use crate::board::ALLOW_DISABLE_BOOT0;

const FLASH_BASE: u32 = 0x0800_0000;
const FLASH_PAGE_SIZE: u32 = 2048;
const FLASHSIZE_BASE: usize = 0x1FFF_75E0;
const UID_BASE: usize = 0x1FFF_7590;

const FLASH_KEY1: u32 = 0x4567_0123;
const FLASH_KEY2: u32 = 0xCDEF_89AB;
const FLASH_OPTKEY1: u32 = 0x0819_2A3B;
const FLASH_OPTKEY2: u32 = 0x4C5D_6E7F;
const FLASH_TIMEOUT: Duration = Duration::from_secs(1);

// The bits in FLASH_SR are the same for G0 and G4
const SR_EOP: u32 = 1 << 0;
/// OPERR, PROGERR, WRPERR, PGAERR, SIZERR, PGSERR, MISERR, FASTERR, RDERR, OPTVERR
const SR_ERRORS: u32 = (1 << 1) | (1 << 3) | (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 14) | (1 << 15);

/// Timestamp with a precision of 1 µs. Needs a roll over detection in the host: roll over after one hour.
pub fn timestamp_us() -> u32 {
    Instant::now().as_micros() as u32
}

pub fn tick_ms() -> u32 {
    Instant::now().as_millis() as u32
}

/// A 12 bit identifier (DBG_IDCODE) that is unique for each processor family.
pub fn device_id() -> u16 {
    pac::DBGMCU.idcode().read().dev_id()
}

/// While the features define for which processor the code was COMPILED,
/// this function returns if the code is actually RUNNING on the correct family.
/// The user may have uploaded the firmware to the wrong processor.
pub fn is_correct_mcu_serie() -> bool {
    let id = device_id();
    #[cfg(feature = "stm32g0b1")]
    return matches!(id, 0x456 | 0x460 | 0x466 | 0x467);
    #[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
    return matches!(id, 0x468 | 0x469 | 0x479);
}

/// The 96 bit serial number reduced to 64 bit: 16 hex digits
pub fn serial_number() -> [u8; 16] {
    // SAFETY: These are the factory programmed values of the processor.
    let (serial_0, serial_1, serial_2) = unsafe {
        (
            core::ptr::read_volatile(UID_BASE as *const u32),
            core::ptr::read_volatile((UID_BASE + 4) as *const u32),
            core::ptr::read_volatile((UID_BASE + 8) as *const u32),
        )
    };
    let serial_0 = serial_0.wrapping_add(serial_2);

    let mut out = [0; 16];
    for (i, slot) in out.iter_mut().enumerate() {
        let value = if i < 8 { serial_0 } else { serial_1 };
        let nibble = (value >> (28 - (i % 8) * 4)) & 0xF;
        *slot = canable_core::hex::nibble_to_ascii(nibble as u8);
    }
    out
}

// ----------------------------- Option Bytes ----------------------------------

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum OptionByte {
    /// Set the Brown-Out Reset level to 2.8 Volt
    BorLevel4,
    /// The pin BOOT0 defines what is booted (flash or bootloader)
    Boot0Enable,
    /// Always boot into flash memory
    Boot0Disable,
}

/// Is the option set in the option bytes?
pub fn is_option_enabled(option: OptionByte) -> bool {
    let optr = pac::FLASH.optr().read();

    #[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
    return match option {
        OptionByte::BorLevel4 => optr.bor_lev() == 4,
        OptionByte::Boot0Enable => optr.n_swboot0(),
        OptionByte::Boot0Disable => !optr.n_swboot0(),
    };

    // The polarity of the bit nBOOT_SEL is the opposite of nSWBOOT0.
    #[cfg(feature = "stm32g0b1")]
    {
        use pac::flash::vals::{BorfLev, BorrLev};
        match option {
            OptionByte::BorLevel4 => optr.borr_lev() == BorrLev::RISING_3 && optr.borf_lev() == BorfLev::FALLING_3,
            OptionByte::Boot0Enable => !optr.n_boot_sel(),
            OptionByte::Boot0Disable => optr.n_boot_sel(),
        }
    }
}

/// Modifies the option bytes. The new values become active after the next hardware reset.
///
/// BOR level 4: A reset is generated when the voltage falls below 2.8V. This eliminates an issue with
/// poor quality USB hubs where the processor would enter boot mode incorrectly.
///
/// The pin BOOT0: In the STM32G431 this pin is stupidly the same as the CAN RX pin. By only restarting
/// the computer the CANable goes into bootloader mode. So the user can decide to ignore the pin.
///
/// ====================================================================================================
/// IMPORTANT: Modifying the option bytes is very critical!
/// If you introduce a bug here you may end up in a frozen firmware that cannot be updated anymore!
/// ====================================================================================================
pub fn set_option_bytes(option: OptionByte, any_channel_open: bool) -> Feedback {
    // It does not make sense to allow disabling BOOT0 on a board where this is not required.
    if option == OptionByte::Boot0Disable && !ALLOW_DISABLE_BOOT0 {
        return Feedback::UnsupportedFeature;
    }
    if any_channel_open {
        return Feedback::AdapterMustBeClosed;
    }
    // IMPORTANT: The user may have uploaded the wrong firmware to the processor.
    // The STM32G0xx has totally different bits in the OPTR register than the STM32G4xx.
    // It is VERY important not to execute the following code on the wrong processor!
    if !is_correct_mcu_serie() {
        return Feedback::UnsupportedFeature;
    }
    if is_option_enabled(option) {
        return Feedback::Success; // nothing to do
    }

    // The following flash programming procedure takes approx 25 ms.

    // If previous errors are not cleared, programming will fail.
    clear_flash_errors();

    if unlock_flash().is_err() {
        return Feedback::OptBytesProgrFailed;
    }
    pac::FLASH.optkeyr().write_value(FLASH_OPTKEY1);
    pac::FLASH.optkeyr().write_value(FLASH_OPTKEY2);
    if pac::FLASH.cr().read().optlock() {
        lock_flash();
        return Feedback::OptBytesProgrFailed;
    }

    let result = program_option_register(option);

    // always lock, even if programming should have failed
    pac::FLASH.cr().modify(|w| w.set_optlock(true));
    lock_flash();

    let cr = pac::FLASH.cr().read();
    if result.is_err() || !cr.optlock() || !cr.lock() {
        return Feedback::OptBytesProgrFailed;
    }

    // NOTE: A launch of the option bytes does not work here to activate the new values.
    // Therefore the DFU code handles this special case with a required hardware reset.
    Feedback::Success
}

fn program_option_register(option: OptionByte) -> Result<(), ()> {
    wait_flash()?;

    // Only the bits of this option are modified. The RDP level must stay as it is!
    #[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
    pac::FLASH.optr().modify(|w| match option {
        OptionByte::BorLevel4 => w.set_bor_lev(4),
        OptionByte::Boot0Enable => {
            w.set_n_swboot0(true);
            w.set_n_boot0(true);
            w.set_n_boot1(true);
        }
        OptionByte::Boot0Disable => {
            w.set_n_swboot0(false);
            w.set_n_boot0(true);
            w.set_n_boot1(true);
        }
    });
    #[cfg(feature = "stm32g0b1")]
    pac::FLASH.optr().modify(|w| {
        use pac::flash::vals::{BorfLev, BorrLev};
        match option {
            OptionByte::BorLevel4 => {
                w.set_borr_lev(BorrLev::RISING_3);
                w.set_borf_lev(BorfLev::FALLING_3);
            }
            OptionByte::Boot0Enable => {
                w.set_n_boot_sel(false);
                w.set_n_boot0(true);
                w.set_n_boot1(true);
            }
            OptionByte::Boot0Disable => {
                w.set_n_boot_sel(true);
                w.set_n_boot0(true);
                w.set_n_boot1(true);
            }
        }
    });

    wait_flash()?;
    pac::FLASH.cr().modify(|w| w.set_optstrt(true));
    let result = wait_flash();
    pac::FLASH.cr().modify(|w| w.set_optstrt(false));
    result
}

fn clear_flash_errors() {
    pac::FLASH.sr().write_value(pac::flash::regs::Sr(SR_ERRORS | SR_EOP));
}

fn unlock_flash() -> Result<(), ()> {
    if pac::FLASH.cr().read().lock() {
        pac::FLASH.keyr().write_value(FLASH_KEY1);
        pac::FLASH.keyr().write_value(FLASH_KEY2);
        if pac::FLASH.cr().read().lock() {
            return Err(());
        }
    }
    Ok(())
}

fn lock_flash() {
    pac::FLASH.cr().modify(|w| w.set_lock(true));
}

/// Waits for the end of the last operation and clears the flags. Returns Err if the operation failed.
fn wait_flash() -> Result<(), ()> {
    let start = Instant::now();

    #[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
    let busy = || pac::FLASH.sr().read().bsy();
    #[cfg(feature = "stm32g0b1")]
    let busy = || {
        let sr = pac::FLASH.sr().read();
        sr.bsy() || sr.bsy2()
    };

    while busy() {
        if start.elapsed() > FLASH_TIMEOUT {
            return Err(());
        }
    }

    let sr = pac::FLASH.sr().read().0;
    let error = sr & SR_ERRORS;
    pac::FLASH.sr().write_value(pac::flash::regs::Sr(error | (sr & SR_EOP)));
    if error != 0 {
        return Err(());
    }

    #[cfg(feature = "stm32g0b1")]
    while pac::FLASH.sr().read().cfgbsy() {
        if start.elapsed() > FLASH_TIMEOUT {
            return Err(());
        }
    }
    Ok(())
}

// ----------------------------- R/W Flash Memory ----------------------------------

// The firmware is stored at the begin of the flash memory and the user data at the end.
// This avoids that uploading a bigger firmware would corrupt the user data.
// Example: STM32G431 with 128 kB flash memory = 64 segments of 2 kB

fn flash_size() -> u32 {
    #[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
    {
        // SAFETY: This is the factory programmed flash size of the processor.
        let size = unsafe { core::ptr::read_volatile(FLASHSIZE_BASE as *const u16) };
        if size == 0xFFFF {
            return if cfg!(feature = "stm32g473") { 512 * 1024 } else { 128 * 1024 };
        }
        size as u32 * 1024
    }
    #[cfg(feature = "stm32g0b1")]
    {
        // SAFETY: This is the factory programmed flash size of the processor.
        let size = unsafe { core::ptr::read_volatile(FLASHSIZE_BASE as *const u32) };
        (size & 0x3FF) << 10
    }
}

/// The end of the firmware in flash: the end of the initial values of .data
fn firmware_end() -> u32 {
    extern "C" {
        static __sidata: u8;
        static __sdata: u8;
        static __edata: u8;
    }
    // Only the addresses of the linker symbols are used.
    let start = core::ptr::addr_of!(__sidata) as u32;
    let data_len = core::ptr::addr_of!(__edata) as u32 - core::ptr::addr_of!(__sdata) as u32;
    start + data_len
}

/// Gets the start address of a segment. Segment 0 is the last segment at the end of the flash memory.
/// Returns `None` if the segment is occupied by the firmware.
pub fn flash_addr(segment: u8) -> Option<u32> {
    let offset = (segment as u32 + 1) * FLASH_PAGE_SIZE;
    let address = (FLASH_BASE + flash_size()).checked_sub(offset)?;
    (address >= firmware_end()).then_some(address)
}

/// Returns the user data that are stored in a segment.
pub fn flash_read(segment: u8) -> Option<&'static [u8]> {
    let address = flash_addr(segment)?;
    // SAFETY: The address is in the flash memory. The first 2 bytes contain the length of the data.
    unsafe {
        let len = core::ptr::read_volatile(address as *const u16);
        let len = if len == 0xFFFF { 0 } else { (len as usize).min(MAX_FLASH_DATA_LEN) };
        Some(core::slice::from_raw_parts((address + 2) as *const u8, len))
    }
}

/// Erases a segment and writes user data to it (this takes approx. 22 ms).
/// If the same data is already stored, nothing is done, which avoids wearing off the flash memory.
pub fn flash_write(segment: u8, data: &[u8]) -> Feedback {
    let Some(address) = flash_addr(segment) else {
        return Feedback::ParamOutOfRange;
    };
    if data.len() > MAX_FLASH_DATA_LEN {
        return Feedback::ParamOutOfRange;
    }
    if flash_read(segment) == Some(data) {
        return Feedback::Success;
    }

    clear_flash_errors();
    if unlock_flash().is_err() {
        return Feedback::ErrorFromHal;
    }
    let (icache, dcache) = disable_caches();
    let result = erase_and_program(address, data);
    restore_caches(icache, dcache);
    lock_flash();

    match result {
        Ok(()) => Feedback::Success,
        Err(()) => Feedback::ErrorFromHal,
    }
}

fn erase_and_program(address: u32, data: &[u8]) -> Result<(), ()> {
    wait_flash()?;

    // Erase the entire 2 kB flash segment. Like the C firmware this always uses bank 1.
    let page = ((address - FLASH_BASE) / FLASH_PAGE_SIZE) as u8;
    pac::FLASH.cr().modify(|w| {
        w.set_pnb(page);
        w.set_per(true);
    });
    pac::FLASH.cr().modify(|w| w.set_strt(true));
    let result = wait_flash();
    pac::FLASH.cr().modify(|w| {
        w.set_per(false);
        w.set_pnb(0);
    });
    result?;

    // If the user passes a length of zero --> only erase the segment (entirely FF FF FF ...)
    if data.is_empty() {
        return Ok(());
    }

    // The flash is written with 64 bit double words. The first 2 bytes store the length of the data.
    let len_bytes = (data.len() as u16).to_le_bytes();
    let mut stream = len_bytes.iter().chain(data.iter()).copied();
    let total = data.len() + 2;
    let mut offset = 0;

    while offset < total {
        let mut word = [0xFF; 8];
        for slot in &mut word {
            if let Some(byte) = stream.next() {
                *slot = byte;
            }
        }
        wait_flash()?;
        pac::FLASH.cr().modify(|w| w.set_pg(true));
        let target = address as usize + offset;
        // SAFETY: The address is inside of an erased user data page. Flash needs 2 ordered 32 bit writes.
        unsafe {
            core::ptr::write_volatile(target as *mut u32, u32::from_le_bytes([word[0], word[1], word[2], word[3]]));
            cortex_m::asm::isb();
            core::ptr::write_volatile((target + 4) as *mut u32, u32::from_le_bytes([word[4], word[5], word[6], word[7]]));
        }
        let result = wait_flash();
        pac::FLASH.cr().modify(|w| w.set_pg(false));
        result?;
        offset += 8;
    }
    Ok(())
}

/// The caches must not contain old content after writing to flash. Returns which caches were enabled.
fn disable_caches() -> (bool, bool) {
    let acr = pac::FLASH.acr().read();
    #[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
    {
        pac::FLASH.acr().modify(|w| {
            w.set_icen(false);
            w.set_dcen(false);
        });
        (acr.icen(), acr.dcen())
    }
    #[cfg(feature = "stm32g0b1")]
    {
        pac::FLASH.acr().modify(|w| w.set_icen(false));
        (acr.icen(), false)
    }
}

fn restore_caches(icache: bool, _dcache: bool) {
    pac::FLASH.acr().modify(|w| w.set_icrst(true));
    pac::FLASH.acr().modify(|w| w.set_icrst(false));
    #[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
    {
        pac::FLASH.acr().modify(|w| w.set_dcrst(true));
        pac::FLASH.acr().modify(|w| w.set_dcrst(false));
        pac::FLASH.acr().modify(|w| w.set_dcen(_dcache));
    }
    pac::FLASH.acr().modify(|w| w.set_icen(icache));
}
