# QEMU with a Raspberry Pi Pico 2 (RP2350) machine: a Copper and Code fork

This repository is a fork of [2xs/qemu-rp2040-pico](https://github.com/2xs/qemu-rp2040-pico), a
QEMU with an RP2040 / Raspberry Pi Pico machine, taken from its branch
`rp2040-pico-v4-validation` at commit `89fa0d8a55` (2026-08-29). The fork's work is on the branch
`rp2350`, the default one.

**What it adds.** The `raspi-pico2` machine ([hw/arm/rp2350.c](hw/arm/rp2350.c)): a functional
model of the RP2350, Arm side, for running Pico SDK firmware, MicroPython in particular, without
the chip's mask ROM. Core 0 (a Cortex-M33 with FPU), 520 KiB of SRAM, 16 MiB of XIP flash loaded
from `-kernel` (UF2 or raw image), UART0 and UART1, I2C0 and I2C1, the timers, the SIO, the
watchdog, the pads' pulls and the GPIO interrupts; a peripheral it does not model is register
storage with the bits the SDK waits on. Two machine options: `psram=on` for 8 MiB of PSRAM on the second QMI chip select, and
`panel-file=`, a file shared with a host program that holds the picture of a panel of up to
480x480, the touches of its GT911 and the state of the pads (level, direction, PWM duty, pulls, an
edge log).
It also has a few fixes to the RP2040 machine, for MicroPython.

**What it is for.** The [Copper and Code fork of Velxio](https://github.com/Copper-And-Code/velxio),
whose Waveshare RP2350-Touch-LCD-4 board runs on `raspi-pico2`.

**Releases.** [One per tag `velxio-*`](https://github.com/Copper-And-Code/qemu-rp2040-pico/releases):
an archive for Linux x86_64 with `qemu-system-arm`, built by
[`.github/workflows/velxio-release.yml`](.github/workflows/velxio-release.yml). The source of a
release is this repository at its tag.

**Licence.** GPL-2.0, as QEMU: [COPYING](COPYING). The fork's decisions are in
[docs/decisions.md](docs/decisions.md).

> A personal, experimental project. It is not affiliated with, sponsored or endorsed by the QEMU
> project, Raspberry Pi Ltd, Waveshare or the authors of the upstream repository; their names only
> identify the software and the hardware it builds on.

QEMU's own README is [README.rst](README.rst), unchanged.
