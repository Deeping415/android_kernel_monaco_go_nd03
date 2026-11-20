# SPDX-License-Identifier: GPL-2.0
# Makefile for TMS devices

obj-$(CONFIG_TMS_NFC_DEVICE) += tms_device_modules.o

tms_device_modules-y := tms_common.o
tms_device_modules-$(CONFIG_TMS_NFC_DEVICE) += nfc/nfc_common.o nfc/nfc_driver.o
tms_device_modules-$(CONFIG_TMS_GUIDE_DEVICE) += guidev/guide_driver.o
tms_device_modules-$(CONFIG_TMS_ESE_DEVICE) += ese/ese_common.o ese/ese_driver.o
