#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

set -euo pipefail
cd "$(dirname "$0")/.."
target=${1:?Specify m3, m4f, m7f, nucleo_f446re or nucleo_f746zg}
out=${2:-build/cortex-$target-measure}
: "${MICROUTIL_INCLUDE:?Set MICROUTIL_INCLUDE to the microUtil include directory}"
case "$target" in
    m3) cpu=(-mcpu=cortex-m3 -mfloat-abi=soft); machine=lm3s6965evb ;;
    m4f|nucleo_f446re) cpu=(-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=softfp); machine=mps2-an386 ;;
    m7f|nucleo_f746zg) cpu=(-mcpu=cortex-m7 -mfpu=fpv5-sp-d16 -mfloat-abi=softfp); machine=mps2-an500 ;;
    *) echo "Unknown Cortex-M target $target" >&2; exit 1 ;;
esac
if [[ "$target" == nucleo_* ]]; then
    cpu+=(-DMICROLA_BOARD_PROBE -Wl,--defsym=stm32_flash=1)
fi
mkdir -p "$out"
arm-none-eabi-g++ "${cpu[@]}" -mthumb -Os -std=c++20 \
    -fno-exceptions -fno-rtti -ffunction-sections -fdata-sections -DNDEBUG \
    -DMICROLA_EMBEDDED -DMICROLA_NO_EXCEPTIONS -DMICROLA_NO_DYNAMIC_ALLOC \
    -Iinclude -I"$MICROUTIL_INCLUDE" -nostartfiles -Wl,--gc-sections,-Map="$out/probe.map" \
    -Ttools/cortex_m/measure.ld tools/cortex_m/measure.cpp tools/target_smoke.cpp \
    -o "$out/probe.elf"
if [[ "$target" == nucleo_* ]]; then
    arm-none-eabi-size "$out/probe.elf"
    echo "Built $target for debugger semihosting. No board programmed."
    exit 0
fi
{
    arm-none-eabi-size "$out/probe.elf"
    timeout 30 qemu-system-arm -M "$machine" -nographic -icount shift=0,sleep=off \
        -semihosting-config enable=on,target=native -kernel "$out/probe.elf"
} 2>&1 | tee "$out/measurements.txt"
