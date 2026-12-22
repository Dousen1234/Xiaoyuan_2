# SPDX-License-Identifier: LGPL-2.1-only
#
# 根 Makefile —— 仅做子目录转发，供 build.sh 调用。
#
# 本文件在封装时由上游 KH-UCANFD_Linux_SDK-1.4.2/Makefile 裁剪而来：
#   - 保留 driver/ 与 tools/fw_tool/ 的转发
#   - 删除 KH-socket-can-test/ 的转发（该目录未纳入本交付树）
#
# 注意：build.sh 在 src/kunhong/ 目录下裸调用 make clean / make netdev /
# make install / make install_with_dkms / make uninstall，全部由本文件转发。

define do-make-driver
@$(MAKE) -C driver $1
endef

define do-make-fwtool
@$(MAKE) -C tools/fw_tool $1
endef

define pcan-unload
@echo "Disabling automatic loading driver..."
-sudo rmmod peak_usb 2>/dev/null || true
-sudo rmmod pcan 2>/dev/null || true
@mkdir -p /etc/modprobe.d/
@echo "blacklist peak_usb" > /etc/modprobe.d/peak_usb_blacklist.conf
@echo "blacklist pcan" > /etc/modprobe.d/pcan_blacklist.conf
@echo "Automatic loading disabled."
endef

define kcan-load
-sudo modprobe kcan 2>/dev/null || true
endef

define blacklist-clean
@echo "Removing blacklist files..."
-sudo rm -f /etc/modprobe.d/peak_usb_blacklist.conf
-sudo rm -f /etc/modprobe.d/pcan_blacklist.conf
@echo "Blacklist files removed."
endef

.PHONY: all netdev clean install install_with_dkms uninstall

all:
	$(call do-make-driver, all)
	$(call do-make-driver, tools)
	$(call do-make-fwtool, all)

netdev: all

clean:
	$(call do-make-driver, clean)
	$(call do-make-fwtool, clean)

install:
	$(pcan-unload)
	$(call do-make-driver, install)
	$(call do-make-fwtool, install)
	$(kcan-load)

install_with_dkms:
	$(pcan-unload)
	$(call do-make-driver, install_with_dkms)
	$(call do-make-fwtool, install)
	$(kcan-load)

uninstall:
	$(call do-make-driver, uninstall)
	$(call do-make-fwtool, uninstall)
	$(blacklist-clean)