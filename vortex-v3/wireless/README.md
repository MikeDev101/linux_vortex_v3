# Wi-Fi and Bluetooth on the Vortex V3

The radio chip inside the MT6739 (CONSYS, 0x0699) has no driver in the mainline kernel. These are out-of-tree modules:

| Part | Where | License |
|---|---|---|
| Wi-Fi, hotspot and the chip's control: MediaTek's `conn_soc` drivers | fetched by `build.sh`: [mt6750-connsys](https://github.com/pminervini/mt6750-connsys) at `3c9b9884` | see below |
| Changes for the MT6739 and this phone | `patches/` | GPL-2.0, as the files they change |
| `vortex_btstp`, the Bluetooth driver for BlueZ | [`vortex_btstp/`](vortex_btstp/README.md) | GPL-2.0 |

| Patch | What it does |
|---|---|
| `0001-mt6739-connsys` | the MT6739's power, clocks, interrupts, memory and firmware; current kernel interfaces |
| `0002-vortex-lte-coexistence-ipc` | messages with the modem, so that LTE and Wi-Fi share the air; needs `vortex_ccci` |
| `0003-hotspot-rsn-as-offered` | the hotspot answers with the security it offered |
| `0004-vortex-stop-without-hanging` | turning the chip off ends instead of hanging |

**The base source is not in this repository.** Its README names GPL-2.0, but it has no license file, and many of its files
carry no license notice.

## Building

After the kernel and its modules (see the main README):

```sh
vortex-v3/wireless/build.sh KERNEL_BUILD_FOLDER OUTPUT_FOLDER
```

It needs git, the network for the first run, and an AArch64 compiler with a static C library. The output is
`modules/lib/modules/RELEASE/extra/` and `mtk_stp_launcher`, which starts the chip. Use modules only with the kernel they
were built for: all builds have the same version string.

The firmware (`WIFI_RAM_CODE`, `ROMv2_lm_patch`, `WMT_SOC.cfg`) and the calibration are not here. They have to come from
your own phone. The services that load all this are in
[flip-debian-v3](https://github.com/MikeDev101/flip-debian-v3).
