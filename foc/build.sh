#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
src=hoverboard-firmware-hack-FOC-ROS
rev=24955d63511e94472ebccb52a4d9700667b7b278
out=.build/automo-foc
test "$(git -C "$src" rev-parse HEAD)" = "$rev" || {
    echo "Expected pinned FOC submodule $rev. Run git submodule update --init." >&2
    exit 1
}
mkdir -p "$out"
git -C "$src" archive "$rev" > .build/automo-foc.tar
tar -xf .build/automo-foc.tar -C "$out"
cp foc/automo.h "$out/Inc/"
(cd "$out" && patch -s -p1 < ../../foc/usart.patch)
pio run -d "$out" -e VARIANT_USART
