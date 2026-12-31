# SPDX-License-Identifier: GPL-2.0
#
# Out-of-tree build of vortex_btstp.ko.
#
#   make KDIR=/path/to/kernel/build \
#        WMT_SYMVERS=/path/to/ported/wmt/Module.symvers
#
# KDIR         kernel build tree (O= directory of the Vortex kernel build),
#              configured with CONFIG_BT (see README.md)
# WMT_SYMVERS  Module.symvers of the ported WMT/STP modules, so modpost can
#              resolve mtk_wcn_stp_* / mtk_wcn_wmt_* and record the
#              dependency (modprobe then loads the WMT modules first).
#              Space-separate several files if the symbols are split.

KDIR          ?= /lib/modules/$(shell uname -r)/build
ARCH          ?= arm64
CROSS_COMPILE ?= aarch64-linux-gnu-
WMT_SYMVERS   ?=

export ARCH CROSS_COMPILE

ifneq ($(WMT_SYMVERS),)
EXTRA := KBUILD_EXTRA_SYMBOLS="$(abspath $(WMT_SYMVERS))"
endif

all: modules

modules:
	$(MAKE) -C $(KDIR) M=$(CURDIR) $(EXTRA) modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean

.PHONY: all modules clean
