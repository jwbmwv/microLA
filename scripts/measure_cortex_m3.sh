#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
cd "$(dirname "$0")/.."
out=${1:-build/cortex-m3-measure}
mkdir -p "$out"
: "${MICROUTIL_INCLUDE:?Set MICROUTIL_INCLUDE to the microUtil include directory}"
arm-none-eabi-g++ -mcpu=cortex-m3 -mthumb -mfloat-abi=soft -Os -std=c++20 \
    -fno-exceptions -fno-rtti -ffunction-sections -fdata-sections -DNDEBUG \
    -DMICROLA_EMBEDDED -DMICROLA_NO_EXCEPTIONS -DMICROLA_NO_DYNAMIC_ALLOC \
    -Iinclude -I"$MICROUTIL_INCLUDE" -nostartfiles -Wl,--gc-sections,-Map="$out/probe.map" \
    -Ttools/cortex_m3/measure.ld tools/cortex_m3/measure.cpp tools/target_smoke.cpp \
    -o "$out/probe.elf"
{
    arm-none-eabi-size "$out/probe.elf"
    timeout 30 qemu-system-arm -M lm3s6965evb -nographic -icount shift=0,sleep=off \
        -semihosting-config enable=on,target=native -kernel "$out/probe.elf"
} 2>&1 | tee "$out/measurements.txt"
