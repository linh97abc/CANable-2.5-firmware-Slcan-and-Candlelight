# CANable 2.5 firmware in Rust (Embassy)

A port of the C firmware in [`../Firmware`](../Firmware) to Rust with [Embassy](https://embassy.dev).
It has the same two protocols (Slcan and Candlelight), the same boards and the same USB IDs.

> **Status: not tested on hardware.** All 22 firmware files compile and the protocol logic passes its
> host tests, but no file has run on a real adapter yet. See [Before flashing](#before-flashing).

## Building

Rust targets, once:

```sh
rustup target add thumbv7em-none-eabihf thumbv6m-none-eabi
```

Build:

```sh
./build.sh                                           # all firmware files into output/
./build.sh list                                      # all valid combinations
./build.sh candlelight stm32g431 board-multiboard    # one firmware
```

Each file combines one protocol, one processor and one board, selected with cargo features.
The target depends on the processor: `thumbv6m-none-eabi` for the STM32G0B1 and
`thumbv7em-none-eabihf` for the others. `build.sh` handles this.

Flash a file with the DFU bootloader, the same way as the C firmware:

```sh
dfu-util -w -d 0483:df11 -c 1 -i 0 -a 0 -s 0x08000000:leave -D output/candlelight_multiboard_stm32g431.bin
```

## Tests

The logic without hardware access is in the crate `core` and runs on the development machine:

```sh
cargo test -p canable-core --target x86_64-unknown-linux-gnu
```

It covers the Slcan parser and encoders, the Candlelight wire format, the error report timing, bridge
filters, bus load, baudrate tables and the FIFOs. Register access, USB and timing are not covered.

## Structure

| Path | Content | C source |
|---|---|---|
| `core/src/slcan.rs` | Slcan parser and encoders | `Slcan/control.c`, `Slcan/buffer.c` |
| `core/src/gs.rs` | Candlelight wire format | `Candlelight/candlelight_def.h`, `Candlelight/buffer.c` |
| `core/src/error.rs` | When to report errors | `error.c` |
| `core/src/bitrate.rs`, `busload.rs`, `bridge.rs`, `fifo.rs`, `spsc.rs` | Helpers | `can.c`, `utils.c`, `buffer.c` |
| `src/board.rs` | Pins and settings of each board | `settings.h` |
| `src/clocks.rs` | Clock configuration | `system.c` |
| `src/fdcan.rs` | FDCAN registers and Message RAM | ST HAL |
| `src/can.rs` | CAN channels and the FDCAN interrupt | `can.c` |
| `src/led.rs`, `src/dfu.rs`, `src/system.rs` | LEDs, bootloader, option bytes, user flash | `led.c`, `dfu.c`, `system.c` |
| `src/candle/` | Candlelight USB interfaces and SETUP requests | `Candlelight/` |
| `src/slcan/` | Virtual COM port | `Slcan/` |
| `src/app.rs`, `src/main.rs` | Shared state and tasks | `main.c` |

### What runs where

- The FDCAN interrupt (priority 1) copies frames and Tx events into lock free ring buffers.
- `process_task` replaces the main loop. It runs every millisecond and immediately when the interrupt or USB has new data.
- USB runs in its own tasks. In the C firmware it ran inside the USB interrupt.
- All tasks share the state in `App` (`with_app()`) and never hold it across an `.await`.

### What uses Embassy, and what does not

Embassy provides the executor, timers, clock setup and USB. These parts access registers directly:

- **FDCAN:** the Embassy driver has no Tx marker or Tx Event FIFO, does not tell from which Rx FIFO a frame
  comes, ignores its transceiver delay compensation flag, silently drops frames when its buffer is full, and
  has no public way to cancel Tx requests. All of these are needed here.
- **GPIO:** several LEDs can be the same pin, and the pin tables are constants.
- **Option bytes, user data in flash and the jump to the bootloader.**

## Differences from the C firmware

### Behavior the host can see

- `HAL` in Slcan `V` and the HAL version in `GS_ReqGetDeviceVersion` report the embassy-stm32 version (0.6.0).
- Slcan: the CDC endpoints have other addresses (allocated by embassy-usb).
- Candlelight: the string descriptor indexes differ. Endpoint addresses and interface numbers are the same.
- Candlelight: a SETUP request with OUT data that is rejected early (invalid channel, too short) stalls in the
  status stage, not at the start of the data stage. The host sees a failed transfer in both cases.
- More protocol errors are reported. Reading `FDCAN_PSR` clears the error code and the C firmware read it twice
  per cycle, so an error seen by the first read was lost for the report. Here it is read once per cycle.

### Performance

- USB OUT endpoints are not double buffered, because the Embassy driver does not support this for bulk
  endpoints. **The throughput from host to CAN may be lower than in the C firmware.**
- CAN and USB are processed in tasks, not in a loop that runs 100 times per millisecond. The FDCAN interrupt
  wakes the processing task, so the latency should be low, but this has not been measured at 100% bus load.

### Internal

- The timestamps come from the Embassy time driver (TIM3, 1 MHz) instead of TIM2. The wire format and the roll over are the same.
- The LED blink sequence after power-on no longer blocks. CAN and USB continue meanwhile.
- The Slcan data to the host is in one ring of 12 kB instead of 3 buffers of 4 kB.
- The CRS (clock recovery for USB) uses the Embassy default values.
- Before the jump to the bootloader the clock is switched to HSI first, and then the peripherals are reset.
  The C firmware does this the other way round.

### Bugs of the C firmware which are fixed here

- Legacy Candlelight: a frame with an invalid channel number wrote outside of an array.
- A DLC above 15 from the host corrupted the Tx header. It is now rejected.
- ElmüSoft frames shorter than their header, or longer than the transfer, read outside of the frame. They are now rejected.
- Missing data bytes of a Tx frame contained random bytes. They are now zero.
- An Slcan command of exactly the maximum length wrote one byte behind the buffer.
- The check for free flash segments only considered the code, not the constants and initial values behind it.
- The bus load calculation overflowed at low baudrates with long report intervals.

## Before flashing

These points need a test on real hardware:

1. **Option bytes.** Like the C firmware, this firmware sets the BOR level at each start if it is not yet level 4,
   and `*DFU` / `DFU_DETACH` enables the pin BOOT0. A bug here can make an adapter hard to recover.
   `src/system.rs` was ported carefully from the ST HAL, but it has not run yet. Have an ST-Link at hand for the
   first tests, and test `*Boot0:Off` last.
2. **Going back to DFU mode.** Check the jump to the bootloader before you rely on it for firmware updates.
3. **USB enumeration on Windows and Linux**, including the automatic WinUSB driver installation and `gs_usb`.
4. **Bus load.** Repeat the 100% bus load demo of the C firmware.
5. **STM32G473 user flash.** As in the C firmware, a segment is always erased in bank 1. If a processor reports
   more than 256 kB of flash in dual bank mode, the last segments are in bank 2. Check the commands
   `*Flash` and `ELM_ReqWriteFlash` before you use them on such a processor.
