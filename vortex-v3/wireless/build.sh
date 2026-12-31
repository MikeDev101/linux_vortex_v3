#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0
# Builds the Vortex V3's Wi-Fi and Bluetooth modules and the chip's launcher against a built kernel.
#
#   vortex-v3/wireless/build.sh KERNEL_OUT OUT
#
# KERNEL_OUT  the kernel's build folder, after "make Image.gz modules" (make's O=, or this tree)
# OUT         gets the source (mt6750-connsys), modules/lib/modules/RELEASE/extra/*.ko and mtk_stp_launcher
#
# The base source is fetched at a pinned commit (CONNSYS_UPSTREAM: another address or a local clone), then patches/ is
# applied. Nothing here touches a phone. JOBS: how many at once (default: all processors but two).
set -euo pipefail
[ $# = 2 ] || { sed -n '3,/^set/s/^# \{0,1\}//p' "$0" >&2; exit 2; }
HERE=$(cd "$(dirname "$0")" && pwd)
KOUT=$(realpath "$1")
mkdir -p "$2"; OUT=$(realpath "$2")
SRC=$OUT/mt6750-connsys
UPSTREAM=${CONNSYS_UPSTREAM:-https://github.com/pminervini/mt6750-connsys.git}
BASE=3c9b9884681a6d0eca7fac750dc1d5d267a5d4af
JOBS=${JOBS:-$(n=$(nproc); echo $((n > 2 ? n - 2 : 1)))}
PATCHES=("$HERE"/patches/*.patch)
[ -s "$KOUT/Module.symvers" ] || { echo "$KOUT has no Module.symvers: build the kernel and its modules first" >&2; exit 1; }

if [ ! -e "$SRC" ]; then
	tmp=$(mktemp -d "$OUT/source.XXXXXX")
	trap 'rm -rf "$tmp"' EXIT
	git clone -q "$UPSTREAM" "$tmp"
	git -C "$tmp" checkout -q --detach "$BASE"
	for patch in "${PATCHES[@]}"; do git -C "$tmp" apply "$patch"; done
	mv "$tmp" "$SRC"
fi
# The source is the pinned commit with exactly these patches, new files included (its own index stays as it is).
(
	index=$(mktemp); trap 'rm -f "$index"' EXIT
	export GIT_INDEX_FILE=$index
	git -C "$SRC" read-tree "$BASE"
	git -C "$SRC" add -A
	for ((i = ${#PATCHES[@]} - 1; i >= 0; i--)); do git -C "$SRC" apply --cached --reverse "${PATCHES[i]}"; done
	test "$(git -C "$SRC" write-tree)" = "$(git -C "$SRC" rev-parse "$BASE^{tree}")"
) || { echo "$SRC is not the pinned source with these patches: delete it and run again" >&2; exit 1; }

kbuild=(make -C "$KOUT" ARCH=arm64 CROSS_COMPILE="${CROSS_COMPILE:-aarch64-linux-gnu-}" -j"$JOBS"
	INSTALL_MOD_PATH="$OUT/modules" INSTALL_MOD_STRIP=1 INSTALL_MOD_DIR=extra)
"${kbuild[@]}" M="$SRC" CONSYS_PLAT=mt6755 modules
"${kbuild[@]}" M="$SRC" CONSYS_PLAT=mt6755 modules_install
# Bluetooth uses the Wi-Fi modules' symbols. Built in a copy: this tree stays clean.
mkdir -p "$OUT/vortex_btstp"
cp "$HERE"/vortex_btstp/{Kbuild,*.c,*.h} "$OUT/vortex_btstp/"
"${kbuild[@]}" M="$OUT/vortex_btstp" KBUILD_EXTRA_SYMBOLS="$SRC/Module.symvers" modules
"${kbuild[@]}" M="$OUT/vortex_btstp" KBUILD_EXTRA_SYMBOLS="$SRC/Module.symvers" modules_install
"${CROSS_COMPILE:-aarch64-linux-gnu-}gcc" -O2 -static -I"$SRC/tools/launcher" -o "$OUT/mtk_stp_launcher" \
	"$SRC/tools/launcher/stp_uart_launcher.c" -lpthread
echo "Built in $OUT: $(find "$OUT/modules" -name '*.ko' | wc -l) modules and mtk_stp_launcher"
