//! Register level driver for the FDCAN of the STM32G4 and STM32G0 (fixed Message RAM).
//!
//! The FDCAN driver of Embassy cannot be used here. This firmware needs the 2 Rx FIFOs (filtered
//! frames go to the host, the others only flash the LED), the marker in the Tx Event FIFO, the
//! Transceiver Delay Compensation, cancellation of Tx requests and the protocol status.
//!
//! The functions are a port of the used functions of the ST HAL (stm32g4xx_hal_fdcan.c).

use canable_core::bitrate::BitTiming;
use canable_core::dlc::dlc_to_bytes;
use canable_core::error::BusSnapshot;
use canable_core::frame::{RxFrame, TxEvent, TxFrame};
use canable_core::types::CanMode;
use embassy_stm32::pac;
use pac::can::vals;

// The layout of the fixed Message RAM of each FDCAN instance
const SRAMCAN_SIZE: usize = 0x350;
const FLS_OFFSET: usize = 0x000; // 28 standard filters, 4 bytes each
const FLE_OFFSET: usize = 0x070; // 8 extended filters, 8 bytes each
const RF0_OFFSET: usize = 0x0B0; // 3 elements, 72 bytes each
const RF1_OFFSET: usize = 0x188; // 3 elements, 72 bytes each
const TEF_OFFSET: usize = 0x260; // 3 elements, 8 bytes each
const TFQ_OFFSET: usize = 0x278; // 3 elements, 72 bytes each
const RX_ELEMENT_SIZE: usize = 72;
const TEF_ELEMENT_SIZE: usize = 8;
const TFQ_ELEMENT_SIZE: usize = 72;

// Bits in the header words of the elements
const W1_ESI: u32 = 1 << 31;
const W1_XTD: u32 = 1 << 30;
const W1_RTR: u32 = 1 << 29;
const W1_EXT_ID: u32 = 0x1FFF_FFFF;
const W1_STD_SHIFT: u32 = 18;
const W2_MM_SHIFT: u32 = 24;
const W2_EFC: u32 = 1 << 23;
const W2_FDF: u32 = 1 << 21;
const W2_BRS: u32 = 1 << 20;
const W2_DLC_SHIFT: u32 = 16;

const FILTER_TYPE_MASK: u32 = 2; // FDCAN_FILTER_MASK
const FILTER_TO_RXFIFO0: u32 = 1; // FDCAN_FILTER_TO_RXFIFO0

/// Spin loops for the mode changes of the FDCAN. They need only a few CAN clocks.
const TIMEOUT_LOOPS: u32 = 100_000;

fn regs(instance: u8) -> pac::can::Fdcan {
    match instance {
        #[cfg(any(feature = "stm32g473", feature = "stm32g0b1"))]
        2 => pac::FDCAN2,
        #[cfg(feature = "stm32g473")]
        3 => pac::FDCAN3,
        _ => pac::FDCAN1,
    }
}

/// The Message RAM of FDCAN2 follows after FDCAN1 and FDCAN3 after FDCAN2.
fn ram_base(instance: u8) -> usize {
    pac::FDCANRAM1.as_ptr() as usize + (instance as usize - 1) * SRAMCAN_SIZE
}

fn ram_write(address: usize, value: u32) {
    // SAFETY: All addresses are calculated from the constants above and are inside of the Message RAM.
    unsafe { core::ptr::write_volatile(address as *mut u32, value) }
}

fn ram_read(address: usize) -> u32 {
    // SAFETY: All addresses are calculated from the constants above and are inside of the Message RAM.
    unsafe { core::ptr::read_volatile(address as *const u32) }
}

fn wait(mut condition: impl FnMut() -> bool) -> Result<(), ()> {
    for _ in 0..TIMEOUT_LOOPS {
        if condition() {
            return Ok(());
        }
    }
    Err(())
}

pub fn enable_clock() {
    #[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
    pac::RCC.apb1enr1().modify(|w| w.set_fdcanen(true));
    #[cfg(feature = "stm32g0b1")]
    pac::RCC.apbenr1().modify(|w| w.set_fdcanen(true));
}

/// Resets all FDCAN instances. Only allowed if no channel is open.
pub fn reset_all() {
    #[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
    {
        pac::RCC.apb1rstr1().modify(|w| w.set_fdcanrst(true));
        pac::RCC.apb1rstr1().modify(|w| w.set_fdcanrst(false));
    }
    #[cfg(feature = "stm32g0b1")]
    {
        pac::RCC.apbrstr1().modify(|w| w.set_fdcanrst(true));
        pac::RCC.apbrstr1().modify(|w| w.set_fdcanrst(false));
    }
}

/// What is required to initialize an instance.
pub struct InitConfig {
    pub mode: CanMode,
    pub retransmit: bool,
    pub nominal: BitTiming,
    pub data: BitTiming,
    pub fd: bool,
    pub brs: bool,
    pub std_filters: u8,
    pub ext_filters: u8,
    /// Transceiver Delay Compensation: secondary sample point offset. 0 = off.
    pub tdc_offset: u8,
}

/// Puts the instance into the initialization state and configures it (`HAL_FDCAN_Init()`).
/// The clock divider stays at its reset value 1.
pub fn init(instance: u8, config: &InitConfig) -> Result<(), ()> {
    let can = regs(instance);

    // Exit from Sleep mode
    can.cccr().modify(|w| w.set_csr(false));
    wait(|| !can.cccr().read().csa())?;

    // Request initialisation
    can.cccr().modify(|w| w.set_init(true));
    wait(|| can.cccr().read().init())?;

    // Enable configuration change
    can.cccr().modify(|w| w.set_cce(true));

    can.cccr().modify(|w| {
        w.set_dar(!config.retransmit);
        w.set_txp(false);
        w.set_pxhd(false); // Protocol Exception Handling enabled
        w.set_fdoe(config.fd);
        w.set_brse(config.brs);
        w.set_test(false);
        w.set_mon(false);
        w.set_asm(false);
    });
    can.test().modify(|w| w.set_lbck(false));

    //           | Normal | Bus Monitoring | Internal LoopBack | External LoopBack
    // CCCR.TEST |   0    |      0         |        1          |        1
    // CCCR.MON  |   0    |      1         |        1          |        0
    // TEST.LBCK |   0    |      0         |        1          |        1
    match config.mode {
        CanMode::Normal => {}
        CanMode::BusMonitoring => can.cccr().modify(|w| w.set_mon(true)),
        CanMode::InternalLoopback | CanMode::ExternalLoopback => {
            can.cccr().modify(|w| w.set_test(true)); // write access to the TEST register
            can.test().modify(|w| w.set_lbck(true));
            if config.mode == CanMode::InternalLoopback {
                can.cccr().modify(|w| w.set_mon(true));
            }
        }
    }

    let nominal = config.nominal;
    can.nbtp().write(|w| {
        w.set_nsjw((nominal.sjw - 1) as u8);
        w.set_ntseg1((nominal.seg1 - 1) as u8);
        w.set_ntseg2((nominal.seg2 - 1) as u8);
        w.set_nbrp((nominal.brp - 1) as u16);
    });

    if config.brs {
        let data = config.data;
        can.dbtp().write(|w| {
            w.set_dsjw((data.sjw - 1) as u8);
            w.set_dtseg1((data.seg1 - 1) as u8);
            w.set_dtseg2((data.seg2 - 1) as u8);
            w.set_dbrp((data.brp - 1) as u8);
        });
    }

    can.txbc().modify(|w| w.set_tfqm(vals::Tfqm::FIFO));

    can.rxgfc().modify(|w| {
        w.set_lss(config.std_filters);
        w.set_lse(config.ext_filters);
    });

    // Flush the Message RAM
    let base = ram_base(instance);
    for offset in (0..SRAMCAN_SIZE).step_by(4) {
        ram_write(base + offset, 0);
    }

    // The Transceiver Delay Compensation (see the comment in can_open())
    can.dbtp().modify(|w| w.set_tdc(false));
    if config.tdc_offset > 0 {
        can.tdcr().write(|w| {
            w.set_tdcf(0);
            w.set_tdco(config.tdc_offset);
        });
        can.dbtp().modify(|w| w.set_tdc(true));
    }
    Ok(())
}

/// Stores a standard mask filter that passes frames to Rx FIFO 0.
pub fn set_std_filter(instance: u8, index: u8, filter: u32, mask: u32) {
    let word = (FILTER_TYPE_MASK << 30) | (FILTER_TO_RXFIFO0 << 27) | (filter << 16) | mask;
    ram_write(ram_base(instance) + FLS_OFFSET + index as usize * 4, word);
}

/// Stores an extended mask filter that passes frames to Rx FIFO 0.
pub fn set_ext_filter(instance: u8, index: u8, filter: u32, mask: u32) {
    let address = ram_base(instance) + FLE_OFFSET + index as usize * 8;
    ram_write(address, (FILTER_TO_RXFIFO0 << 29) | filter);
    ram_write(address + 4, (FILTER_TYPE_MASK << 30) | mask);
}

/// Frames that do not match a filter go to Rx FIFO 1 if `non_matching_fifo1` is set, otherwise to Rx FIFO 0.
pub fn set_global_filter(instance: u8, non_matching_fifo1: bool) {
    let (std, ext) = if non_matching_fifo1 {
        (vals::Anfs::ACCEPT_FIFO_1, vals::Anfe::ACCEPT_FIFO_1)
    } else {
        (vals::Anfs::ACCEPT_FIFO_0, vals::Anfe::ACCEPT_FIFO_0)
    };
    regs(instance).rxgfc().modify(|w| {
        w.set_anfs(std);
        w.set_anfe(ext);
        w.set_rrfs(false);
        w.set_rrfe(false);
    });
}

/// All interrupts are routed to interrupt line 0.
pub fn enable_interrupts(instance: u8) {
    let can = regs(instance);
    can.ils().write(|_| {});
    can.ie().modify(|w| {
        w.set_rfne(0, true);
        w.set_rfne(1, true);
        w.set_tefne(true);
    });
    can.ile().modify(|w| w.set_eint0(true));
}

pub fn disable_interrupts(instance: u8) {
    let can = regs(instance);
    can.ie().write(|_| {});
    can.ile().write(|_| {});
}

/// Clears the flags before reading the FIFOs, so a packet that arrives meanwhile triggers a new interrupt.
pub fn clear_interrupt_flags(instance: u8) {
    regs(instance).ir().write(|w| {
        w.set_rfn(0, true);
        w.set_rfn(1, true);
        w.set_tefn(true);
    });
}

/// Leaves the initialization state (`HAL_FDCAN_Start()`).
pub fn start(instance: u8) {
    regs(instance).cccr().modify(|w| w.set_init(false));
}

/// Enters the initialization state (`HAL_FDCAN_Stop()`).
pub fn stop(instance: u8) -> Result<(), ()> {
    let can = regs(instance);
    can.cccr().modify(|w| w.set_init(true));
    wait(|| can.cccr().read().init())?;
    can.cccr().modify(|w| w.set_csr(false));
    wait(|| !can.cccr().read().csa())?;
    can.cccr().modify(|w| w.set_cce(true));
    Ok(())
}

/// Cancels the requests of all 3 Tx buffers.
pub fn abort_tx(instance: u8) {
    regs(instance).txbcr().write(|w| {
        w.set_cr(0, true);
        w.set_cr(1, true);
        w.set_cr(2, true);
    });
}

pub fn tx_fifo_free(instance: u8) -> bool {
    regs(instance).txfqs().read().tffl() > 0
}

/// Stores a frame in the Tx FIFO. Returns false if the FIFO is full.
pub fn send(instance: u8, frame: &TxFrame) -> bool {
    let can = regs(instance);
    let status = can.txfqs().read();
    if status.tfqf() {
        return false;
    }
    let put_index = status.tfqpi() as usize;
    let address = ram_base(instance) + TFQ_OFFSET + put_index * TFQ_ELEMENT_SIZE;

    let mut word1 = if frame.extended { W1_XTD | (frame.id & W1_EXT_ID) } else { frame.id << W1_STD_SHIFT };
    if frame.esi {
        word1 |= W1_ESI;
    }
    if frame.remote {
        word1 |= W1_RTR;
    }

    // The Tx Event is always stored, it flashes the Tx LED.
    let mut word2 = ((frame.marker as u32) << W2_MM_SHIFT) | W2_EFC | ((frame.dlc as u32) << W2_DLC_SHIFT);
    if frame.fd {
        word2 |= W2_FDF;
    }
    if frame.brs {
        word2 |= W2_BRS;
    }

    ram_write(address, word1);
    ram_write(address + 4, word2);
    for (i, chunk) in frame.data[..dlc_to_bytes(frame.dlc)].chunks(4).enumerate() {
        let mut word = [0; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        ram_write(address + 8 + i * 4, u32::from_le_bytes(word));
    }

    can.txbar().write(|w| w.set_ar(put_index, true));
    true
}

/// Is an element in the Tx Event FIFO?
pub fn tx_event_pending(instance: u8) -> bool {
    regs(instance).txefs().read().effl() > 0
}

/// Reads the oldest element of the Tx Event FIFO. There must be an element.
pub fn read_tx_event(instance: u8, event: &mut TxEvent) {
    let can = regs(instance);
    let index = can.txefs().read().efgi();
    let address = ram_base(instance) + TEF_OFFSET + index as usize * TEF_ELEMENT_SIZE;
    let word1 = ram_read(address);
    let word2 = ram_read(address + 4);

    event.extended = word1 & W1_XTD != 0;
    event.remote = word1 & W1_RTR != 0;
    event.dlc = ((word2 >> W2_DLC_SHIFT) & 0xF) as u8;
    event.brs = word2 & W2_BRS != 0;
    event.fd = word2 & W2_FDF != 0;
    event.marker = (word2 >> W2_MM_SHIFT) as u8;

    can.txefa().write(|w| w.set_efai(index));
}

/// Is an element in the Rx FIFO?
pub fn rx_pending(instance: u8, fifo: usize) -> bool {
    regs(instance).rxfs(fifo).read().ffl() > 0
}

/// Reads the oldest element of the Rx FIFO. There must be an element.
pub fn read_rx(instance: u8, fifo: usize, frame: &mut RxFrame) {
    let can = regs(instance);
    let index = can.rxfs(fifo).read().fgi();
    let start = if fifo == 0 { RF0_OFFSET } else { RF1_OFFSET };
    let address = ram_base(instance) + start + index as usize * RX_ELEMENT_SIZE;
    let word1 = ram_read(address);
    let word2 = ram_read(address + 4);

    frame.extended = word1 & W1_XTD != 0;
    frame.id = if frame.extended { word1 & W1_EXT_ID } else { (word1 >> W1_STD_SHIFT) & 0x7FF };
    frame.remote = word1 & W1_RTR != 0;
    frame.esi = word1 & W1_ESI != 0;
    frame.dlc = ((word2 >> W2_DLC_SHIFT) & 0xF) as u8;
    frame.brs = word2 & W2_BRS != 0;
    frame.fd = word2 & W2_FDF != 0;

    for (i, chunk) in frame.data[..dlc_to_bytes(frame.dlc)].chunks_mut(4).enumerate() {
        let word = ram_read(address + 8 + i * 4).to_le_bytes();
        chunk.copy_from_slice(&word[..chunk.len()]);
    }

    can.rxfa(fifo).write(|w| w.set_fai(index));
}

/// Returns the flags which report that an element has been lost and clears them: (Tx Event, Rx FIFO 0, Rx FIFO 1)
pub fn take_lost_flags(instance: u8) -> (bool, bool, bool) {
    let can = regs(instance);
    let ir = can.ir().read();
    let flags = (ir.tefl(), ir.rfl(0), ir.rfl(1));
    if flags != (false, false, false) {
        can.ir().write(|w| {
            w.set_tefl(flags.0);
            w.set_rfl(0, flags.1);
            w.set_rfl(1, flags.2);
        });
    }
    flags
}

/// Reads the registers PSR and ECR.
///
/// ATTENTION: Reading PSR resets the fields LEC and DLEC to "no change". So this must be read only
/// once per cycle, otherwise protocol errors get lost.
pub fn read_status(instance: u8) -> BusSnapshot {
    let can = regs(instance);
    let psr = can.psr().read();
    let ecr = can.ecr().read();
    BusSnapshot {
        warning: psr.ew(),
        passive: psr.ep(),
        bus_off: psr.bo(),
        last_error: psr.lec() as u8,
        data_last_error: psr.dlec(),
        tdc_value: psr.tdcv(),
        tx_err_count: ecr.tec(),
        rx_err_count: ecr.rec(),
    }
}
