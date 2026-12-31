# vortex_btstp: Bluetooth on the Vortex V3 (MT6739 CONSYS, chip 0x0699)

Status, 2026-12-30: works on the phone. Pairing, music and calls on a headset, receiving files and tethering were used
there; background LE scans slow Wi-Fi. The rest of this page is the design of 2026-12-16; paths under `docs/`, `scripts/`
and `build/` are in [flip-debian-v3](https://github.com/MikeDev101/flip-debian-v3). It needs `/etc/firmware/nvram/BT_Addr` on the phone (`scripts/vortex-nvram.py`; without it BlueZ shows the
controller as unconfigured) and a kernel and Wi-Fi modules newer than Kernel #148:

- `kernel.config` has `CONFIG_BT=m` since the Kernel #149 build;
  earlier kernels have no HCI core and the module cannot load there.
- Earlier builds of the WMT module cut Wi-Fi's 3.3 V supply when Bluetooth is
  turned off (section 5, power).

## 1. How Bluetooth is wired on this SoC

```
 BlueZ (bluetoothd, btmgmt)
   |  HCI socket
 hci_dev  <-- this driver (vortex_btstp.ko)
   |  H:4 frames (type byte + packet)
 STP core, channel BT_TASK_INDX = 0     (ported vendor module, already up)
   |  STP framing, multiplexed with WMT / Wi-Fi / GPS / FM channels
 BTIF  (UART-like FIFO, MMIO)           (ported vendor module, already up)
   |
 CONSYS BGF subsystem (BT/GPS/FM core, runs from ROM + ROM patch)
```

The key point: **on a combo CONSYS chip, BTIF and STP are shared.** WMT
(chip control, power, firmware patch, Wi-Fi on/off) talks over the same
BTIF link on its own STP channel. Bluetooth is just one more STP channel.

## 2. Options compared

| | A. Vendor `stp_chrdev_bt` | B. Mainline `btmtkuart` over serdev on BTIF | C. **HCI driver on top of vendor STP (this module)** |
|---|---|---|---|
| What it is | `/dev/stpbt` char device; Android `libbluetooth_mtk` does H:4 + vendor init in userspace | MT7622 path: `8250_of` binds BTIF (`mediatek,mtk-btif`), `btmtkuart` is a serdev child doing STP framing + WMT itself | `hci_dev` that sends/receives H:4 on STP channel 0 and asks WMT to power BT |
| Works with BlueZ | No (needs an Android HAL or a custom shim) | Yes | Yes |
| Can share the link with Wi-Fi | Yes | **No**: serdev would take BTIF away from the vendor STP/WMT stack that Wi-Fi depends on | Yes, by design; supply handling host-tested only (section 5) |
| Firmware / power | WMT | btmtkuart sends its own WMT patch download + func ctrl; assumes it owns the chip | WMT (unchanged) |
| Code size | already ported (`mtk_stp_bt_soc.ko`) | Large rework: needs a mainline WMT/STP mux first | ~580 lines |
| Upstreamable | No | Partially (as a long-term goal) | No (depends on vendor modules) |

**D. The TCL Flip 2 route already in this repo** (`build/tools/flip-bt-chip.c`
+ `build/tools/stpbt-vhci.c`): the stock `libbt-vendor.so` runs under the
bionic shim, opens `/dev/stpbt`, sends the NVRAM-driven FW_CFG, then
`stpbt-vhci` bridges the descriptor to `/dev/vhci` for BlueZ. It is proven on
the Flip 2, but on Vortex it would need the vendor `stp_chrdev_bt` module, the
Vortex stock Bluetooth HAL libraries and the bionic runtime. Option C needs
none of those, only the init values that `flip-bt-chip` gets from the stock
library (see section 5).

Why B does not fit today: `btmtkuart`'s MT7622 support assumes the BT core is
the *only* thing behind BTIF (MT7622 Wi-Fi is a separate PCIe chip). Its STP
handling is a thin header/trailer strip with a fixed type, and it downloads its
own patch and sends WMT `FUNC_CTRL` itself. On MT6739, Wi-Fi, GPS and FM share
the link and WMT, so a mainline version would first need a real STP
multiplexer (an in-kernel "MFD/serdev mux" owning BTIF, with BT and Wi-Fi as
clients). That is the right long-term upstream shape, but it is a project of
its own.

No merged upstream driver for MT6739 / MT6765 / MT8167 CONSYS Bluetooth was
found. The closest upstream code is the MT7622 series (`btmtkuart`, 2018) and
`btmtk.c` helpers (`btmtk_set_bdaddr`, WMT command definitions).

## 3. Recommendation

**Go with C now, keep B as the long-term plan.**

1. Load `vortex_btstp.ko` after the WMT/STP/BTIF modules. It registers `hci0`
   and BlueZ sees it as a normal controller.
2. `hciconfig hci0 up` / `btmgmt power on` calls `mtk_wcn_wmt_func_on(BT)`, the
   same call `stp_chrdev_bt`'s `open()` makes, so the BGF power sequence, BGF
   wake EINT and ROM patch all stay in the already-working WMT code.
3. The driver sends the stock vendor setup itself at every power on (section 5).
4. D is not needed: the setup was read from the stock library.
5. The port also builds the vendor `stp_chrdev_bt` (`mtk_stp_bt_soc.ko`).
   Don't open `/dev/stpbt` while `hci0` is up: both register the same STP BT
   event callback.

The design copies MediaTek's own old `hci_stp.c` (a BlueZ HCI driver over STP
that MediaTek shipped for MT66xx combo chips), modernised for current
`hci_dev` APIs and using the `stp_chrdev_bt` rx model (`set_bluez(0)` + rx
queue + event callback) instead of the global `if_rx` hook.

## 4. Files

- `vortex_btstp.c`: the driver (platform driver + `hci_dev`)
- `connsys_stp_api.h`: the 10 vendor WMT/STP symbols it uses, re-declared
  with plain C types. Checked against the ported `stp_exp.h` and `wmt_exp.h`;
  check again when that tree changes.
- `Makefile`, `Kbuild`: out-of-tree build

Build:

```sh
make KDIR=/path/to/vortex/kernel/build \
     WMT_SYMVERS=/path/to/mt6750-connsys/Module.symvers
```

`KDIR` must be a full arm64 build (`vmlinux modules`) with `CONFIG_BT=m`;
with it off modpost stops at the undefined `hci_*` symbols. `ARCH` and `CROSS_COMPILE` default to arm64 and
`aarch64-linux-gnu-`.

`../build.sh` builds this module with the others; `vortex-radios.service` loads it
(docs/platform/vortex-v3/IMAGE.md).

Load (no DT change needed, `standalone=1` is the default):

```sh
modprobe vortex_btstp            # or insmod after the WMT modules
btmgmt --index 0 power on
btmgmt --index 0 info
```

Module parameter: `standalone` (register our own platform device, default on).

Optional DT node, for when you want `local-bd-address` from the bootloader
(set `standalone=0`):

```dts
bluetooth {
	compatible = "mediatek,mt6739-consys-bt";   /* local, not upstream */
	local-bd-address = [ 00 00 00 00 00 00 ];
};
```

## 5. Open questions

### Firmware and patch files
- **Does BT need anything beyond the CONSYS ROM patch WMT already loads?**
  On SoC CONSYS parts the BT core runs from ROM and its fixes are in the
  combined ROM patch that WMT downloads at power-on (the one the Wi-Fi
  bring-up found was mandatory). The skeleton assumes nothing else is needed.
  Check the ported WMT for a per-function patch or a "BT patch section" path.
- **Vendor setup (answered).** Read from the Vortex stock `libbluetooth_mtk.so` (vendor partition of the owner's
  `super.img`; static reading, the library was not run). For chip `0x6739` its "consys" script is: BD address
  (`0xfc1a`), radio (`0xfc79`), TX power offset (`0xfc93`), sleep mode (`0xfc7a`), HCI Reset, `0x1804`. The parameters
  come from the NVRAM record `BT_Addr`; on this phone they equal the library's defaults. The coexistence values
  in `BT_FW.cfg` are all 0. The driver sends the same, except `0x1804`: that is Write Simple Pairing Debug Mode,
  which pairs with the publicly known debug key.
  The settings have no visible effect on scans: LE works without them too. Their RF effect was not measured.
- **BD address (answered).** Without setup the controller reports a fixed default, `00:00:46:...`. The driver gives it the
  address in the NVRAM record, which `scripts/vortex-nvram.py` installs.
- **LE commands (answered).** The controller has all LE commands of Bluetooth 4.0 but does not name them in Read Local
  Supported Commands. The HCI core then masks the LE advertising and connection events. The driver adds them to
  the answer. Each was sent by hand first: all were known, except the LE tests (not tried). The newer ones tried (data
  length, P-256, PHY, extended scan) answer Unknown HCI Command.

### BGF power sequence
- The skeleton relies on `mtk_wcn_wmt_func_on(WMTDRV_TYPE_BT)` doing the whole
  BGF power-on (CONSYS top power, BGF on, `FUNC_CTRL` BT over STP). The BT
  branch is compiled in (`CFG_FUNC_BT_SUPPORT` is 1) and has no chip check, so
  0x0699 takes it. Not exercised through this driver.
- **VCN33 supply (fixed in the port, verified on the phone).** BT and Wi-Fi
  share one supply: VCN33 is a single MT6357 LDO on a single pin, with an enable
  bit for each. An earlier version of this file wrongly called `vcn33-bt` a
  separate output. The port used only the Wi-Fi bit and one flag for both, so
  either one turning off cut the other's 3.3 V. Each now has its own bit and
  flag, and the LDO stays on while either bit is set.
- STP sleep/wake (PSM): BT traffic is the main thing that will exercise BGF
  sleep and wake. Watch for lost first packets after idle; if seen, try
  `mtk_wcn_wmt_psm_hold()` as a test.
- Teardown: the BGF wake IRQ and BTIF class teardown fixes from the Wi-Fi work
  should cover `func_off`, but `hci0 down/up` loops and `rmmod` with BT on
  have not been exercised.

### IRQs
- The driver uses no IRQs itself. BTIF rx IRQ, BGF wake EINT and the CONSYS
  watchdog IRQ all belong to the vendor modules.
- **Callback context (answered):** the STP event callback runs in the BTIF rx
  thread (`btif_rxd`). The driver only queues work from it.
- **STP tx semantics (answered):** `mtk_wcn_stp_send_data()` never writes part
  of a frame: it returns the full length, or 0 when the window or ring is full
  (retry). While the chip sleeps it holds the frame and returns the full
  length. During a firmware core dump or the last WMT close it drops the frame
  and still returns the full length, so such a frame counts as sent.
- **Whole-chip reset:** a WMT reset message makes the driver call
  `hci_reset_dev()`, which makes BlueZ close and reopen `hci0`. Untested.

## 6. Suggested test plan on the phone (once approved)

1. Build, `modprobe`, check `dmesg` for `registered hci0`.
2. `btmgmt power on`: expect WMT logs for BT func on, then HCI Reset /
   Read Local Version succeeding.
3. `btmgmt info`: check version, manufacturer 70 (MediaTek), address.
4. `bluetoothctl scan on`: rx path. Then pair a device: ACL tx/rx path.
5. `hciconfig hci0 down/up` x20 and `rmmod`: teardown.
6. With Wi-Fi associated, scan and pair at the same time: STP mux and coex.

## Sources

- Mainline `drivers/bluetooth/btmtkuart.c`, `btmtk.c`, `hci_h4.c`,
  `arch/arm64/boot/dts/mediatek/mt7622.dtsi`, `drivers/tty/serial/8250/8250_of.c`
  (torvalds/linux master)
- MT7622 Bluetooth series by Sean Wang, v5 cover letter:
  https://lore.kernel.org/all/20180716095018.GA11078@kroah.com/t/
- MediaTek vendor `stp_chrdev_bt.c` (mt66xx, e.g. HelloVolla
  android_kernel_volla_mt6763) and `stp_exp.h` / `wmt_exp.h` (common_main,
  dguidipc gemini-android-kernel-3.18)
- MediaTek vendor `hci_stp.c` (combo drv_bt, e.g. meizuosc/m75)
