//! The CAN channels (port of `can.c`).

use core::fmt::Write;
use core::sync::atomic::{AtomicBool, Ordering};

use canable_core::bitrate::{BitLimits, BitTiming};
use canable_core::bridge::BridgeTable;
use canable_core::busload::{bits_in_frame, brs_factor, busload_percent};
use canable_core::error::BusSnapshot;
use canable_core::frame::{RxFrame, TxEvent, TxFrame};
use canable_core::hex::TextBuf;
use canable_core::spsc::SpscRing;
use canable_core::types::{app_flags, user_flags, CanMode, Feedback, MASK_11, MASK_29, MAX_HOST_FILTERS};
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;

use crate::app::App;
use crate::board::{self, CAN, CHANNEL_COUNT, TERMINATION, TERMINATION_ON_HIGH};
use crate::clocks::CAN_CLOCK_HZ;
use crate::{fdcan, system};

/// Secondary Sample Point at 50% of the data bit for the transceiver delay compensation
const SECOND_SAMPLE_POINT_PERCENT: u32 = 50;
/// After 500 ms cancel the pending Tx requests --> clear the FIFO and the buffer
const CAN_TX_TIMEOUT: u32 = 500;

// The FDCAN of the STM32G4 / STM32G0 has only 3 elements in each hardware FIFO.
// The interrupt moves the frames immediately into these larger ring buffers. The size must be a power of 2.
#[cfg(feature = "stm32g473")]
const CAN_RX_RING_SIZE: usize = 32; // 128 kB RAM
#[cfg(not(feature = "stm32g473"))]
const CAN_RX_RING_SIZE: usize = 16; // STM32G431: 32 kB RAM, STM32G0B1: 36 kB RAM
const CAN_TEV_RING_SIZE: usize = 8; // There are never more than 3 packets in the hardware Tx FIFO

/// Is used by the FDCAN interrupt and by thread mode.
pub struct ChannelIrq {
    rx: SpscRing<RxFrame, CAN_RX_RING_SIZE>,
    tev: SpscRing<TxEvent, CAN_TEV_RING_SIZE>,
    /// A ring was full, the interrupt has left packets in the hardware FIFO.
    stalled: AtomicBool,
    /// The interrupt must only touch the Tx Event FIFO and the Rx FIFOs if the channel is open.
    running: AtomicBool,
}

static IRQ: [ChannelIrq; CHANNEL_COUNT] = [const {
    ChannelIrq {
        rx: SpscRing::new(RxFrame::new()),
        tev: SpscRing::new(TxEvent { timestamp: 0, extended: false, remote: false, fd: false, brs: false, dlc: 0, marker: 0 }),
        stalled: AtomicBool::new(false),
        running: AtomicBool::new(false),
    }
}; CHANNEL_COUNT];

/// Wakes up the processing task. Signaled by the FDCAN interrupt and when frames have been received from USB.
pub static WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

#[derive(Clone, Copy)]
struct HostFilter {
    extended: bool,
    index: u8,
    filter: u32,
    mask: u32,
}

pub struct CanChannel {
    host_filters: [HostFilter; MAX_HOST_FILTERS],
    status: BusSnapshot,
    nominal: BitTiming,
    data: BitTiming,
    mode: CanMode,
    retransmit: bool,

    is_open: bool,
    recover_bus_off: bool,
    termination_on: bool,
    bitrate_printed_once: bool,
    delay_printed_once: bool,

    std_filter_count: u8,
    ext_filter_count: u8,
    /// For the bus load: the total count of all bits, converted to the nominal baudrate.
    bit_count_total: u32,
    /// For the bus load: the length of one nominal bit in ns
    nom_bit_len_ns: u32,
    /// For the bus load: the length of a data bit in nominal bits, multiplied with 1 million.
    brs_factor: u32,
    old_busload_pct: u8,
    /// Report interval in steps of 100 ms. 0 = off
    busload_interval: u32,
    busload_counter: u32,
    tdc_offset: u8,
    last_tx_tick: u32,
    tx_pending: u32,

    bridge: BridgeTable,
}

impl CanChannel {
    pub const fn new() -> Self {
        const NO_FILTER: HostFilter = HostFilter { extended: false, index: 0, filter: 0, mask: 0 };
        Self {
            host_filters: [NO_FILTER; MAX_HOST_FILTERS],
            status: BusSnapshot {
                warning: false,
                passive: false,
                bus_off: false,
                last_error: 0,
                data_last_error: 0,
                tdc_value: 0,
                tx_err_count: 0,
                rx_err_count: 0,
            },
            nominal: BitTiming::UNSET,
            data: BitTiming::UNSET,
            mode: CanMode::Normal,
            retransmit: false,
            is_open: false,
            recover_bus_off: false,
            termination_on: false,
            bitrate_printed_once: false,
            delay_printed_once: false,
            std_filter_count: 0,
            ext_filter_count: 0,
            bit_count_total: 0,
            nom_bit_len_ns: 0,
            brs_factor: 0,
            old_busload_pct: 0,
            busload_interval: 0,
            busload_counter: 0,
            tdc_offset: 0,
            last_tx_tick: 0,
            tx_pending: 0,
            bridge: BridgeTable::new(),
        }
    }

    fn using_fd(&self) -> bool {
        self.data.is_set()
    }

    fn using_brs(&self) -> bool {
        self.data.baud(CAN_CLOCK_HZ) > self.nominal.baud(CAN_CLOCK_HZ)
    }
}

/// Initializes the pins and the clock, but does not start the peripheral.
pub fn init_hardware() {
    fdcan::enable_clock();

    for channel in 0..CHANNEL_COUNT {
        if let Some(pin) = TERMINATION[channel] {
            pin.set_output(!TERMINATION_ON_HIGH);
        }
        for pin in CAN[channel].pins {
            pin.set_alternate(CAN[channel].af);
        }
    }

    // Enable the CAN transceiver chip, if required by the board
    if let Some((pin, on_level)) = board::CAN_TRX_ENABLE {
        pin.set_output(on_level);
    }

    // The FDCAN interrupt must have a higher priority than USB (priority 2),
    // otherwise a long USB interrupt delays reading the 3 element hardware FIFOs.
    // No interrupt is generated until the interrupts are enabled in the FDCAN.
    #[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
    {
        interrupt::FDCAN1_IT0.set_priority(Priority::P1);
        // SAFETY: The handler only uses the ring buffers and the registers of the FDCAN.
        unsafe { interrupt::FDCAN1_IT0.enable() };
    }
    #[cfg(feature = "stm32g473")]
    {
        interrupt::FDCAN2_IT0.set_priority(Priority::P1);
        interrupt::FDCAN3_IT0.set_priority(Priority::P1);
        // SAFETY: See above
        unsafe {
            interrupt::FDCAN2_IT0.enable();
            interrupt::FDCAN3_IT0.enable();
        }
    }
    #[cfg(feature = "stm32g0b1")]
    {
        interrupt::TIM16_FDCAN_IT0.set_priority(Priority::P1);
        // SAFETY: See above
        unsafe { interrupt::TIM16_FDCAN_IT0.enable() };
    }
}

impl App {
    /// Called from init and close: reset the variables for the next open.
    /// Resets only the variables here that cannot be reset in `can_open()`.
    pub fn can_reset(&mut self, channel: u8) {
        let inst = &mut self.can[channel as usize];
        inst.nominal = BitTiming::UNSET;
        inst.data = BitTiming::UNSET;
        inst.std_filter_count = 0;
        inst.ext_filter_count = 0;
        inst.busload_interval = 0;
        inst.is_open = false;
        inst.bridge.clear();

        // This is indispensable, otherwise Slcan is dead after a Tx buffer overflow and closing the adapter.
        self.clear_fifos(channel, true, true);
    }

    /// Starts the FDCAN. Set all user flags before opening.
    pub fn can_open(&mut self, channel: u8, mode: CanMode) -> Feedback {
        let index = channel as usize;
        if self.can[index].is_open {
            return Feedback::AdapterMustBeClosed;
        }
        // The nominal baudrate is mandatory
        if !self.can[index].nominal.is_set() {
            return Feedback::BaudrateNotSet;
        }

        // Reset all CAN instances FDCAN1, FDCAN2, FDCAN3 only if no channel is open
        if !self.can_is_any_open() {
            fdcan::reset_all();
        }

        self.clear_fifos(channel, true, true);
        self.errors[index].reset();

        // stop identify blinking on all channels
        for c in 0..CHANNEL_COUNT as u8 {
            self.led_blink_identify(c, false);
        }

        let retransmit = self.user_flags[index] & user_flags::RETRANSMIT != 0;
        let inst = &mut self.can[index];
        inst.bitrate_printed_once = false;
        inst.delay_printed_once = false;
        inst.recover_bus_off = false;
        inst.bit_count_total = 0;
        inst.busload_counter = 0;
        inst.old_busload_pct = 0;
        inst.tx_pending = 0;
        inst.mode = mode;
        inst.retransmit = retransmit;

        // The length of 1 nominal CAN bus bit in nanoseconds (500 kBaud --> 2000)
        let clock_mhz = CAN_CLOCK_HZ / 1_000_000;
        inst.nom_bit_len_ns = inst.nominal.quanta() * inst.nominal.brp * 1000 / clock_mhz;
        inst.brs_factor = brs_factor(&inst.nominal, &inst.data);

        // The Transceiver Delay Compensation (TDC) compensates for the delay between the CAN Tx pin and the
        // CAN Rx pin of the processor. The processor measures the delay of the transceiver chip while a
        // CAN FD packet with BRS is sent to CAN bus. The secondary samplepoint (SSP) is only used to verify
        // that the data bits are sent without error. Here a fix SSP at 50% of a data bit is calculated in
        // mtq (minimum time quantums = one period of the CAN clock).
        //  2.0 M baud --> 40 mtq, 4.0 M baud --> 20 mtq, 5.0 M baud --> 16 mtq, 10.0 M baud --> 8 mtq
        // The SSP offset + measured transceiver delay must not exceed 127 mtq.
        // If the offset is >= 64 (baudrate < 2 Mbaud) the compensation is turned off.
        inst.tdc_offset = 0;
        if inst.using_fd() {
            let data_bit_len = inst.data.brp * inst.data.quanta();
            let offset = data_bit_len * SECOND_SAMPLE_POINT_PERCENT / 100;
            if offset > 0 && offset < 64 {
                inst.tdc_offset = offset as u8;
            }
        }

        let hw = CAN[index];
        let config = fdcan::InitConfig {
            mode,
            retransmit,
            nominal: inst.nominal,
            data: inst.data,
            fd: inst.using_fd(),
            brs: inst.using_brs(),
            std_filters: inst.std_filter_count,
            ext_filters: inst.ext_filter_count,
            tdc_offset: inst.tdc_offset,
        };
        if fdcan::init(hw.instance, &config).is_err() {
            return Feedback::ErrorFromHal;
        }

        // Store all user filters into the processor's memory
        apply_host_filters(hw.instance, inst);

        // If no user filters are defined, accept all packets in FIFO 0 where they are sent over USB to the host.
        // Otherwise all packets that do not pass the user filters go to FIFO 1 where they only flash the Rx LED.
        fdcan::set_global_filter(hw.instance, inst.std_filter_count + inst.ext_filter_count > 0);

        // At 1 MBaud / 5 MBaud a short CAN FD frame lasts only approx 36 µs, so a FIFO is full after approx 110 µs.
        // The interrupt copies them immediately into the ring buffers.
        let irq = &IRQ[index];
        irq.rx.reset();
        irq.tev.reset();
        irq.stalled.store(false, Ordering::Relaxed);
        irq.running.store(true, Ordering::Release);
        fdcan::enable_interrupts(hw.instance);

        fdcan::start(hw.instance);
        self.can[index].is_open = true;
        Feedback::Success
    }

    /// Called when the computer enters sleep mode and before switching to DFU mode.
    pub fn can_close_all(&mut self) {
        for channel in 0..CHANNEL_COUNT as u8 {
            self.can_close(channel);
        }
    }

    /// Disables the CAN peripheral and goes off-bus. It is no error if the adapter is closed twice.
    pub fn can_close(&mut self, channel: u8) {
        let index = channel as usize;
        if !self.can[index].is_open {
            return;
        }
        let instance = CAN[index].instance;

        // The NVIC interrupt stays enabled because on the STM32G0 FDCAN1 and FDCAN2 share one interrupt.
        fdcan::disable_interrupts(instance);
        IRQ[index].running.store(false, Ordering::Release);
        let _ = fdcan::stop(instance);

        self.can_reset(channel);
    }

    /// Stores a packet in the Tx FIFO. The caller has checked that the FIFO is free and sending is allowed.
    pub fn can_send_packet(&mut self, channel: u8, frame: &mut TxFrame) {
        let index = channel as usize;
        // Sending a message with BRS flag, but nominal and data baudrate are the same --> send without BRS.
        if !self.can[index].using_brs() {
            frame.brs = false;
        }

        if !fdcan::send(CAN[index].instance, frame) {
            self.errors[index].assert(app_flags::CAN_TX_FAIL, true);
            return;
        }

        // Do not flash the Tx LED here! The packet will stay in the Tx FIFO until an ACK is received.
        let inst = &mut self.can[index];
        if inst.retransmit {
            inst.last_tx_tick = system::tick_ms();
            inst.tx_pending += 1;
        }
    }

    pub fn can_process(&mut self, channel: u8, tick_now: u32) {
        let index = channel as usize;
        if !self.can[index].is_open {
            return;
        }
        let instance = CAN[index].instance;
        let irq = &IRQ[index];

        // -------------------------- Tx Event ------------------------------------

        // The Tx events have been read by the FDCAN interrupt.
        // The legacy firmware sent a fake event, no matter if the packet was really sent or not.
        // SAFETY: This is the only consumer, in thread mode.
        while let Some(event) = unsafe { irq.tev.pop() } {
            // A marker of zero must not send an echo to the host (forwarded bridge packets)
            if self.user_flags[index] & user_flags::TX_ECHO != 0 && event.marker > 0 {
                self.store_tx_echo(channel, &event);
            }

            let inst = &mut self.can[index];
            // In loopback mode do not count the same packet twice (Tx == Rx at the same time).
            if inst.mode == CanMode::Normal && inst.busload_interval > 0 {
                inst.bit_count_total = inst.bit_count_total.wrapping_add(bits_in_frame(
                    event.dlc,
                    event.remote,
                    event.extended,
                    event.fd,
                    event.brs,
                    inst.brs_factor,
                ));
            }
            if inst.tx_pending > 0 {
                inst.last_tx_tick = tick_now;
                inst.tx_pending -= 1;
            }
            self.led_flash_tx(channel);
        }

        // -------------------------- Rx Packet ------------------------------------

        // Rx FIFO 0 receives all packets that have been accepted by the filters -> write to the USB buffer
        // Rx FIFO 1 receives all packets that have been rejected by the filters -> only flash the Rx LED
        // SAFETY: This is the only consumer, in thread mode.
        while let Some(frame) = unsafe { irq.rx.pop() } {
            if frame.to_host {
                self.store_rx_packet(channel, &frame);
            }
            if CHANNEL_COUNT > 1 && self.can[index].bridge.is_active() {
                self.can_forward_bridge_packet(channel, &frame);
            }

            let inst = &mut self.can[index];
            if inst.busload_interval > 0 {
                inst.bit_count_total = inst.bit_count_total.wrapping_add(bits_in_frame(
                    frame.dlc,
                    frame.remote,
                    frame.extended,
                    frame.fd,
                    frame.brs,
                    inst.brs_factor,
                ));
            }
            self.led_flash_rx(channel);
        }

        // If the interrupt found a ring full, it has left packets in the hardware FIFO.
        // Now there is space again --> trigger the interrupt to read them.
        if irq.stalled.load(Ordering::Relaxed) {
            irq.stalled.store(false, Ordering::Relaxed);
            pend_irq(instance);
        }

        // -------------------------- Rx / Tx Errors ------------------------------------

        let (tx_event_lost, rx0_lost, rx1_lost) = fdcan::take_lost_flags(instance);
        if tx_event_lost {
            self.errors[index].assert(app_flags::CAN_TX_FAIL, false);
        }
        if rx0_lost || rx1_lost {
            self.errors[index].assert(app_flags::CAN_RX_FAIL, false);
        }

        // ------------------------- Refresh Bus Status ---------------------------------

        self.can[index].status = fdcan::read_status(instance);

        // ----------------------------- Transmit Timeout -----------------------------

        // If a message hangs longer than a few milliseconds in the Tx FIFO it was not acknowledged.
        // The processor continues to send the message ETERNALLY producing a bus load of 95%.
        let inst = &mut self.can[index];
        if inst.tx_pending > 0 && tick_now.wrapping_sub(inst.last_tx_tick) as i32 >= CAN_TX_TIMEOUT as i32 {
            inst.tx_pending = 0;
            fdcan::abort_tx(instance);
            self.clear_fifos(channel, true, false);
            self.errors[index].assert(app_flags::CAN_TX_TIMEOUT, false);
        }

        // ------------------------ print bitrate ---------------------------------

        // This must be called here, not from can_open(),
        // otherwise the debug message is sent to the host before the response to the command Open.
        if !self.can[index].bitrate_printed_once {
            self.can[index].bitrate_printed_once = true;
            self.can_print_info(channel);
        }

        // ------------------- print transceiver delay ----------------------------

        // The measurement is available after the first CAN FD message with BRS has been sent.
        // TDC value = measured delay + TDC offset. The unit is mtq. If it is 127 it is at the upper limit.
        let inst = &mut self.can[index];
        let tdc_value = inst.status.tdc_value as u32;
        let tdc_offset = inst.tdc_offset as u32;
        if !inst.delay_printed_once && tdc_offset > 0 && tdc_value > tdc_offset && tdc_value < 127 {
            inst.delay_printed_once = true;
            let mut message = TextBuf::<60>::new();
            let delay_ns = (tdc_value - tdc_offset) * 1000 / (CAN_CLOCK_HZ / 1_000_000);
            let _ = write!(message, "Measured transceiver chip delay: {delay_ns} ns");
            self.send_debug_bytes(channel, message.as_bytes());
        }

        // Report pending errors to the host, if they are due.
        self.report_errors(channel, tick_now);

        // Recover from Bus Off AFTER printing the error Bus Off to the debug output!
        self.can_recover_bus_off(channel);
    }

    /// The state Bus Off (after 248 Tx errors) is a fatal situation where the CAN module is completely
    /// blocked. It will never recover alone from this situation. The recovery may take up to 200 ms for low
    /// baudrates. The adapter easily goes into this state with a wrong baudrate.
    fn can_recover_bus_off(&mut self, channel: u8) {
        let index = channel as usize;
        let inst = &mut self.can[index];
        if !inst.is_open {
            return;
        }
        if inst.status.bus_off {
            if !inst.recover_bus_off {
                inst.recover_bus_off = true;
                self.send_debug(channel, ">> Start recovery from Bus Off");

                let instance = CAN[index].instance;
                fdcan::abort_tx(instance);
                let _ = fdcan::stop(instance);
                fdcan::start(instance);
            }
        } else if inst.recover_bus_off {
            inst.recover_bus_off = false;
            self.send_debug(channel, "<< Successfully recovered from Bus Off");

            // Clear errors that are still stored in the error handler, but that are outdated now.
            self.errors[index].clear();
        }
    }

    /// Called every 100 ms: calculates the bus load.
    pub fn can_timer_100ms(&mut self) {
        for channel in 0..CHANNEL_COUNT as u8 {
            let inst = &mut self.can[channel as usize];
            if !inst.is_open || inst.busload_interval == 0 {
                continue;
            }
            if inst.busload_counter >= inst.busload_interval {
                let new_busload = busload_percent(inst.bit_count_total, inst.nom_bit_len_ns, inst.busload_interval);
                let report = new_busload > 0 || inst.old_busload_pct > 0; // suppress "0%" eternally

                inst.old_busload_pct = new_busload;
                inst.bit_count_total = 0;
                inst.busload_counter = 0;

                if report {
                    self.report_busload(channel, new_busload);
                }
            }
            self.can[channel as usize].busload_counter += 1;
        }
    }

    /// `data = false`: sets the nominal bitrate, `data = true`: sets the data bitrate.
    /// If all 4 nominal values are identical to the data values, CAN FD is enabled and
    /// packets up to 64 byte can be sent without BRS.
    pub fn can_set_bit_timing(&mut self, channel: u8, data: bool, timing: BitTiming) -> Feedback {
        let inst = &mut self.can[channel as usize];
        if inst.is_open {
            return Feedback::AdapterMustBeClosed;
        }
        if !BitLimits::get(data).accepts(&timing) {
            return Feedback::ParamOutOfRange;
        }
        if data {
            inst.data = timing;
        } else {
            inst.nominal = timing;
        }
        if timing.baud(CAN_CLOCK_HZ) > board::MAX_CAN_BAUDRATE_MHZ * 1_000_000 {
            return Feedback::ParamOutOfRange;
        }
        Feedback::Success
    }

    /// Prints the baudrate and samplepoint to the debug output, so the user can verify the settings:
    /// "Nominal: 500k baud, 87.5%; Data: 2M baud, 75.0%; Perfect match: Yes"
    fn can_print_info(&mut self, channel: u8) {
        if self.user_flags[channel as usize] & user_flags::DEBUG_REPORT == 0 {
            return;
        }
        let inst = &self.can[channel as usize];
        let (mode, nominal, data, using_fd) = (inst.mode, inst.nominal, inst.data, inst.using_fd());

        let name = match mode {
            CanMode::Normal => None,
            CanMode::BusMonitoring => Some("Operation Mode: Monitoring"),
            CanMode::InternalLoopback => Some("Operation Mode: Internal Loopback"),
            CanMode::ExternalLoopback => Some("Operation Mode: External Loopback"),
        };
        if let Some(name) = name {
            self.send_debug(channel, name);
        }

        let mut text = TextBuf::<120>::new();
        format_bitrate(&mut text, "Nominal", &nominal);
        format_bitrate(&mut text, "; Data", &data);
        if using_fd {
            let _ = write!(text, "; Perfect match: {}", if nominal.brp == data.brp { "Yes" } else { "No" });
        }
        self.send_debug_bytes(channel, text.as_bytes());
    }

    // ------------------------------------- HOST FILTER -------------------------------------------

    /// Rx FIFO 0 receives all packets that pass. They are sent to the host application over USB.
    /// Rx FIFO 1 receives all packets that are rejected, they only flash the Rx LED.
    ///
    /// The filter counts cannot be modified anymore after opening the adapter.
    /// So the only possible modification after opening is to modify ONE existing filter of the same type.
    pub fn can_add_host_filter(&mut self, channel: u8, extended: bool, filter: u32, mask: u32) -> Feedback {
        let index = channel as usize;
        let inst = &mut self.can[index];
        let mut total = inst.std_filter_count as usize + inst.ext_filter_count as usize;
        if total >= MAX_HOST_FILTERS {
            return Feedback::ParamOutOfRange;
        }
        let maximum = if extended { MASK_29 } else { MASK_11 };
        if filter > maximum || mask > maximum {
            return Feedback::ParamOutOfRange;
        }

        if inst.is_open {
            // only one existing filter can be modified if the adapter is already open
            if total != 1 || extended != (inst.ext_filter_count == 1) {
                return Feedback::AdapterMustBeClosed;
            }
            inst.ext_filter_count = 0;
            inst.std_filter_count = 0;
            total = 0;
        }

        let filter_index = if extended { inst.ext_filter_count } else { inst.std_filter_count };
        inst.host_filters[total] = HostFilter { extended, index: filter_index, filter, mask };
        if extended {
            inst.ext_filter_count += 1;
        } else {
            inst.std_filter_count += 1;
        }

        if inst.is_open {
            apply_host_filters(CAN[index].instance, inst);
        }
        Feedback::Success
    }

    pub fn can_clear_host_filters(&mut self, channel: u8) -> Feedback {
        let inst = &mut self.can[channel as usize];
        if inst.is_open {
            return Feedback::AdapterMustBeClosed;
        }
        inst.ext_filter_count = 0;
        inst.std_filter_count = 0;
        Feedback::Success
    }

    // -------------------------------------- BRIDGE FILTER ------------------------------------------

    /// Sets or removes a bridge filter. This is also possible after opening the adapter.
    #[allow(clippy::too_many_arguments)]
    pub fn can_set_bridge_filter(
        &mut self,
        src_channel: u8,
        dest_channel: u8,
        index: u8,
        enable: bool,
        extended: bool,
        block: bool,
        filter: u32,
        mask: u32,
    ) -> Feedback {
        if CHANNEL_COUNT == 1 {
            return Feedback::UnsupportedFeature; // not a multi-channel adapter
        }
        self.can[src_channel as usize].bridge.set(
            src_channel,
            dest_channel,
            index,
            enable,
            extended,
            block,
            filter,
            mask,
            CHANNEL_COUNT as u8,
        )
    }

    /// Forwards a Rx packet to the channel(s) that are defined in the bridge filter(s).
    fn can_forward_bridge_packet(&mut self, channel: u8, rx: &RxFrame) {
        let destinations = self.can[channel as usize].bridge.destinations(rx.id, rx.extended);
        if destinations == 0 {
            return;
        }

        let mut tx = TxFrame::new();
        tx.id = rx.id;
        tx.extended = rx.extended;
        tx.remote = rx.remote;
        tx.dlc = rx.dlc;
        tx.esi = rx.esi;
        tx.marker = 0; // no Tx echo for forwarded packets possible
        tx.data = rx.data;

        for dest in 0..CHANNEL_COUNT as u8 {
            if destinations & (1 << dest) == 0 || !self.can_is_open(dest) {
                continue;
            }
            if self.can[dest as usize].using_fd() {
                tx.fd = rx.fd;
                tx.brs = rx.brs;
            } else {
                // A packet with more than 8 data bytes cannot be forwarded to a classic CAN bus.
                if tx.dlc > 8 {
                    continue;
                }
                tx.fd = false;
                tx.brs = false;
            }
            let _ = self.store_tx_packet(dest, &tx);
        }
    }

    // ----------------------------------------------------------------------------------------------

    /// Returns false if the board has no pin for the 120 Ohm termination resistor.
    pub fn can_set_termination(&mut self, channel: u8, enable: bool) -> bool {
        let Some(pin) = TERMINATION[channel as usize] else {
            return false;
        };
        pin.write(enable == TERMINATION_ON_HIGH);
        self.can[channel as usize].termination_on = enable;
        true
    }

    #[cfg_attr(not(feature = "candlelight"), allow(dead_code))]
    pub fn can_get_termination(&self, channel: u8) -> Option<bool> {
        TERMINATION[channel as usize].map(|_| self.can[channel as usize].termination_on)
    }

    /// interval = 0: off, 1: every 100 ms (minimum), 100: every 10 seconds (maximum)
    pub fn can_enable_busload(&mut self, channel: u8, interval: u32) -> Feedback {
        if interval > 100 {
            return Feedback::ParamOutOfRange;
        }
        self.can[channel as usize].busload_interval = interval;
        Feedback::Success
    }

    pub fn can_is_any_open(&self) -> bool {
        self.can.iter().any(|inst| inst.is_open)
    }

    pub fn can_is_open(&self, channel: u8) -> bool {
        self.can[channel as usize].is_open
    }

    /// > 128 errors have occurred
    pub fn can_is_passive(&self, channel: u8) -> bool {
        self.can[channel as usize].status.passive
    }

    /// true if a data baudrate has been set, otherwise CAN classic
    pub fn can_using_fd(&self, channel: u8) -> bool {
        self.can[channel as usize].using_fd()
    }

    pub fn can_status(&self, channel: u8) -> &BusSnapshot {
        &self.can[channel as usize].status
    }

    pub fn can_is_tx_fifo_free(&self, channel: u8) -> bool {
        fdcan::tx_fifo_free(CAN[channel as usize].instance)
    }

    pub fn can_is_tx_allowed(&self, channel: u8) -> Feedback {
        let inst = &self.can[channel as usize];
        if !inst.is_open {
            Feedback::AdapterMustBeOpen
        } else if inst.mode == CanMode::BusMonitoring {
            Feedback::NoTxInSilentMode
        } else if inst.status.bus_off {
            Feedback::BusIsOff
        } else {
            Feedback::Success
        }
    }
}

fn apply_host_filters(instance: u8, inst: &CanChannel) {
    let total = inst.std_filter_count as usize + inst.ext_filter_count as usize;
    for f in &inst.host_filters[..total] {
        if f.extended {
            fdcan::set_ext_filter(instance, f.index, f.filter, f.mask);
        } else {
            fdcan::set_std_filter(instance, f.index, f.filter, f.mask);
        }
    }
}

/// `"Nominal: 500k baud, 87.5%"`. Do not display 83333 baud as "83k".
fn format_bitrate<const N: usize>(out: &mut TextBuf<N>, prefix: &str, timing: &BitTiming) {
    if !timing.is_set() {
        let _ = write!(out, "{prefix}: No baudrate set");
        return;
    }
    let sample = timing.sample_permille();
    let baud = timing.baud(CAN_CLOCK_HZ);
    let (value, unit) = if baud >= 1_000_000 && baud.is_multiple_of(1_000_000) {
        (baud / 1_000_000, "M")
    } else if baud >= 1000 && baud.is_multiple_of(1000) {
        (baud / 1000, "k")
    } else {
        (baud, "")
    };
    let _ = write!(out, "{prefix}: {value}{unit} baud, {}.{}%", sample / 10, sample % 10);
}

// ===================================================================================================

/// Triggers the interrupt by software.
fn pend_irq(instance: u8) {
    match instance {
        #[cfg(feature = "stm32g473")]
        2 => interrupt::FDCAN2_IT0.pend(),
        #[cfg(feature = "stm32g473")]
        3 => interrupt::FDCAN3_IT0.pend(),
        #[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
        _ => interrupt::FDCAN1_IT0.pend(),
        #[cfg(feature = "stm32g0b1")]
        _ => interrupt::TIM16_FDCAN_IT0.pend(),
    }
}

/// Copies all elements of the hardware Tx Event FIFO and the hardware Rx FIFOs into the ring buffers.
/// On the STM32G0 one interrupt is shared by FDCAN1 and FDCAN2.
fn on_interrupt(instance: u8) {
    for (index, hw) in CAN.iter().enumerate() {
        if hw.instance != instance {
            continue;
        }
        let irq = &IRQ[index];
        if !irq.running.load(Ordering::Acquire) {
            continue;
        }
        fdcan::clear_interrupt_flags(instance);

        while fdcan::tx_event_pending(instance) {
            // SAFETY: This interrupt is the only producer of this ring.
            let pushed = unsafe {
                irq.tev.push_with(|event| {
                    fdcan::read_tx_event(instance, event);
                    event.timestamp = system::timestamp_us();
                    true
                })
            };
            if !pushed {
                // Leave the event in the hardware FIFO, can_process() triggers the interrupt again.
                irq.stalled.store(true, Ordering::Relaxed);
                break;
            }
        }
        read_rx_fifo(instance, irq, 0, true);
        read_rx_fifo(instance, irq, 1, false);
        WAKE.signal(());
    }
}

fn read_rx_fifo(instance: u8, irq: &ChannelIrq, fifo: usize, to_host: bool) {
    while fdcan::rx_pending(instance, fifo) {
        // SAFETY: This function is only called from the FDCAN interrupt, the only producer of this ring.
        let pushed = unsafe {
            irq.rx.push_with(|frame| {
                frame.timestamp = system::timestamp_us();
                fdcan::read_rx(instance, fifo, frame);
                frame.to_host = to_host;
                true
            })
        };
        if !pushed {
            // Leave the packet in the hardware FIFO, can_process() triggers the interrupt again.
            // If the hardware FIFO overflows meanwhile, can_process() reports CAN_RX_FAIL.
            irq.stalled.store(true, Ordering::Relaxed);
            return;
        }
    }
}

#[cfg(any(feature = "stm32g431", feature = "stm32g473"))]
#[interrupt]
fn FDCAN1_IT0() {
    on_interrupt(1);
}

#[cfg(feature = "stm32g473")]
#[interrupt]
fn FDCAN2_IT0() {
    on_interrupt(2);
}

#[cfg(feature = "stm32g473")]
#[interrupt]
fn FDCAN3_IT0() {
    on_interrupt(3);
}

/// One interrupt shared by TIM16, FDCAN1 and FDCAN2
#[cfg(feature = "stm32g0b1")]
#[interrupt]
fn TIM16_FDCAN_IT0() {
    on_interrupt(1);
    on_interrupt(2);
}
