#!/bin/sh
# Build only. This script never invokes an upload target.
set -eu
cd "$(dirname "$0")/.."
src=hoverboard-firmware-hack-FOC-ROS
rev=24955d63511e94472ebccb52a4d9700667b7b278
out=.build/automo-uart
test "$(git -C "$src" rev-parse HEAD)" = "$rev" || {
    echo "Expected pinned FOC submodule $rev. Run git submodule update --init." >&2
    exit 1
}
mkdir -p "$out"
stage=$(mktemp -d "$out/src.XXXXXX")
trap 'rm -rf "$stage"' EXIT
git -C "$src" archive "$rev" Inc Src STM32F103RCTx_FLASH.ld LICENSE > "$stage/source.tar"
tar -xf "$stage/source.tar" -C "$stage"
cp foc/automo.h foc/uart_profile.h "$stage/Inc/"
cp foc/automo_uart.ini "$stage/platformio.ini"
cp foc/check_image.py "$stage/"
patch -s -d "$stage" -p1 < foc/usart.patch
pio run -d "$stage" -e automo_uart
artifacts=$stage/.pio/build/automo_uart
cp "$artifacts/firmware.bin" "$artifacts/firmware.elf" "$out/"
echo "Built $out/firmware.bin and $out/firmware.elf"
