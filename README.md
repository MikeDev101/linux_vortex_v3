[![AI Assisted](https://www.aihonestybadge.com/badges/ai-assisted-small.svg)](https://www.aihonestybadge.com/ai-assisted-badge)

# Linux for the Vortex V3

A mainline Linux kernel, with drivers and patches, for one phone: the Vortex V3 flip phone (MediaTek MT6739).
It is a complete replacement for the vendor kernel provided by Vortex.

This is an independent project. It is not made or supported by Vortex or MediaTek.

> [!WARNING]
> **Your warranty is now void.**
>
> I am not responsible for bricked devices, dead SD cards, thermonuclear war, or you getting fired because the alarm app
> failed. Please do some research if you have any concerns about features included in this kernel before flashing it! YOU
> are choosing to make these modifications, and if you point the finger at me for messing up your device, I will laugh at
> you.

## The phone

| Part | Hardware |
|---|---|
| Processor | MediaTek MT6739, four Cortex-A53 cores |
| Memory and storage | 2 GB RAM, 16 GB eMMC |
| Graphics | PowerVR GE8100 |
| Screens | 240x320 inside, 128x128 outside |
| Power chip | MediaTek MT6357 |
| Camera | 2-megapixel C2599 |
| Radio | LTE modem, Wi-Fi, Bluetooth |

## What works in the development kernel

| Area | State |
|---|---|
| Boot, eMMC, USB, keypad, lid switch | Works |
| Both screens and their backlights | Works; the inner screen reaches about 58 frames a second |
| Battery level and charging | Works, with a safety loop in the kernel |
| Speaker, earpiece, microphone, call audio | Works |
| Modem | Calls over LTE and Wi-Fi, texts and mobile data; needs separate programs outside the kernel |
| Wi-Fi, hotspot, Bluetooth | Works, from modules built after the kernel |
| Camera | Photos and live preview; no video recording |
| Graphics chip | Works for chosen programs; not every test passes |
| Processor sleep states | Works |
| Frequency scaling | Works but saves no measurable power, so it is off |
| System sleep | Not done |

## What is here

| Part | Where |
|---|---|
| Drivers and changes, by area | the commits after v6.18.67 |
| Modem driver, `vortex_ccci` | `drivers/net/wwan/vortex-ccci/` |
| Device trees | `arch/arm64/boot/dts/mediatek/vortex-v3/` |
| Wi-Fi and Bluetooth modules | [`vortex-v3/wireless/`](vortex-v3/wireless/README.md) |
| Kernel configuration | `arch/arm64/configs/vortex_v3_defconfig` |

Not here:

- **The base source of the Wi-Fi modules.** Many of its files carry no license notice, so the build fetches it from
  [its own repository](https://github.com/pminervini/mt6750-connsys) and applies the patches that are here.
- **Firmware, stock images, calibration data, or anything read from a phone.** Wi-Fi, Bluetooth and modem firmware must
  come from your own phone. The start-up commands of the outer screen, a small file that driver loads as firmware, are
  left out too.
- **The start-up files (initramfs) and the tool that packs a boot image.** They are in
  [flip-debian-v3](https://github.com/MikeDev101/flip-debian-v3), with the interface and services. Its
  [`build-boot.sh`](https://github.com/MikeDev101/flip-debian-v3/blob/main/build/targets/vortex-v3/build-boot.sh) fetches
  this kernel and joins it with them into a boot image.

## Building

You need an AArch64 cross compiler, the usual kernel build tools, and `dtc`. The device tree is built into the kernel, so
it comes first:

```sh
export ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu-
make vortex_v3_defconfig
dtc -I dts -O dtb -i arch/arm64/boot/dts/mediatek/vortex-v3 \
    -o arch/arm64/boot/vortex-v3-arm64.dtb arch/arm64/boot/dts/mediatek/vortex-v3/vortex-v3.dts
make -j"$(nproc)" Image.gz modules
```

Then the Wi-Fi and Bluetooth modules (the kernel's build folder, then a folder for the result):

```sh
vortex-v3/wireless/build.sh . ../vortex-v3-wireless
```

This gives a kernel, not something to flash: a boot image for the phone also needs the parts named above.

## Credits

This kernel stands on the work of others:

| Work | By |
|---|---|
| The Linux kernel | Linus Torvalds and the kernel's contributors |
| [linux-mt6739](https://github.com/LumiPlayground/linux-mt6739), the first mainline kernel this port ran on, and the source of its pin controller driver | Nguyễn Long (LumiPlayground), on MT6735 work by Yassine Oudjana and others |
| The MT6739 kernel sources that several drivers follow or are ported from | MediaTek Inc. |
| [mt6750-connsys](https://github.com/pminervini/mt6750-connsys), the base of the Wi-Fi and Bluetooth modules | pminervini, the mt6572-connsys-modules project and MediaTek Inc. |
| [gki_world](https://github.com/phhusson/gki_world), GE8100 support for the `powervr` driver | Pierre-Hugues Husson |
| Fixes to the `powervr` driver | Thalles Campagnani |

## License

`GPL-2.0 WITH Linux-syscall-note`, the same as the Linux kernel. See [COPYING](COPYING),
[LICENSES/preferred/GPL-2.0](LICENSES/preferred/GPL-2.0) and
[LICENSES/exceptions/Linux-syscall-note](LICENSES/exceptions/Linux-syscall-note). A file with its own SPDX line follows
that line.
