# MicroLA Zephyr test commands

Run from the microLA root in a configured west workspace with
[both Zephyr modules](../../zephyr/README.md) available. The root manifest
uses Zephyr v4.5.1. See [testcase.yaml](testcase.yaml) for the complete
platform and configuration matrix.

## Linux native simulation

```bash
west build -p always -b native_sim -d build/native tests/zephyr -- -DCONF_FILE=prj_native_sim.conf
west build -d build/native -t run
```

## QEMU Cortex-M3

```bash
west build -p always -b qemu_cortex_m3 -d build/qemu tests/zephyr
west build -d build/qemu -t run
```

## Twister

```bash
west twister -T tests/zephyr -p native_sim -p qemu_cortex_m3
```

The native scenario uses `prj_native_sim.conf`. The standard Cortex-M3
scenario uses `prj.conf`. Neither command flashes a board. For the
nRF52840 Renode scenario and troubleshooting see the [test guide](README.md).
