#!/bin/sh
# Builds all firmware files. The combinations are the same as in the folder Build of the C firmware,
# plus the 2 boards from settings.h which do not have a makefile there.
#
#   ./build.sh                   builds everything into the folder "output"
#   ./build.sh list              lists all the combinations
#   ./build.sh candlelight stm32g431 board-multiboard    builds one firmware
set -e
cd "$(dirname "$0")"

COMBINATIONS="
stm32g431 board-multiboard
stm32g431 board-jhoinrch
stm32g431 board-openlightlabs
stm32g431 board-oleksii-solo
stm32g431 board-weact-v2
stm32g431 board-dsd-tech-c32a
stm32g473 board-multiboard
stm32g473 board-oleksii-dual
stm32g473 board-oleksii-can-bridge
stm32g0b1 board-weact-v1
stm32g0b1 board-bigtreetech-u2c
"

build_one() {
    protocol=$1; mcu=$2; board=$3
    case "$mcu" in
        stm32g0b1) target=thumbv6m-none-eabi ;;
        *)         target=thumbv7em-none-eabihf ;;
    esac
    name="${protocol}_${board#board-}_${mcu}"
    echo "=== $name"
    cargo build --release --target "$target" --features "$protocol,$mcu,$board"
    mkdir -p output
    elf="target/$target/release/canable-firmware"
    cp "$elf" "output/$name.elf"
    # rust-objcopy is part of the Rust toolchain
    sysroot=$(rustc --print sysroot)
    LD_LIBRARY_PATH="$sysroot/lib" "$sysroot/lib/rustlib/$(rustc -vV | sed -n 's/^host: //p')/bin/rust-objcopy" -O binary "$elf" "output/$name.bin"
}

if [ "$1" = "list" ]; then
    echo "$COMBINATIONS" | while read -r mcu board; do
        if [ -n "$mcu" ]; then
            echo "candlelight $mcu $board"
            echo "slcan $mcu $board"
        fi
    done
elif [ $# -eq 3 ]; then
    build_one "$1" "$2" "$3"
else
    echo "$COMBINATIONS" | while read -r mcu board; do
        if [ -n "$mcu" ]; then
            build_one candlelight "$mcu" "$board"
            build_one slcan "$mcu" "$board"
        fi
    done
fi
