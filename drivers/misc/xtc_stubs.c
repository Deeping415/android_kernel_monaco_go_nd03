// SPDX-License-Identifier: GPL-2.0-only
/*
 * Stubs for vendor (BBK/XTC) symbols referenced by the stock vendor modules.
 * The vendor modules were built against the OEM kernel tree which exports
 * these symbols; the public CodeLinaro tree does not contain them.  Provide
 * harmless implementations so the vendor modules can be loaded.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/types.h>
#include <linux/jiffies.h>
#include <linux/mmc/host.h>

int xtc_bigdata_printf(const char *fmt, ...)
{
	return 0;
}
EXPORT_SYMBOL(xtc_bigdata_printf);

int snd_soc_codec_smartPA_type(void)
{
	/* 3 = FS19xx, 4 = AW882xx; this board has the AW882xx amplifier */
	return 4;
}
EXPORT_SYMBOL(snd_soc_codec_smartPA_type);

#define DHD_WLAN_MEM_SECTIONS	13
#define DHD_WLAN_MEM_SIZE	0x28000
static void *dhd_wlan_mem_ptr[DHD_WLAN_MEM_SECTIONS];

void *dhd_wlan_mem_prealloc(int section, unsigned long size)
{
	if (section < 0 || section >= DHD_WLAN_MEM_SECTIONS)
		return NULL;
	if (size > DHD_WLAN_MEM_SIZE) {
		pr_err("dhd_wlan_mem_prealloc: section %d size %lu too large\n",
		       section, size);
		return NULL;
	}
	return dhd_wlan_mem_ptr[section];
}
EXPORT_SYMBOL(dhd_wlan_mem_prealloc);

static int __init dhd_wlan_mem_init(void)
{
	int i;

	for (i = 0; i < DHD_WLAN_MEM_SECTIONS; i++)
		dhd_wlan_mem_ptr[i] = kzalloc(DHD_WLAN_MEM_SIZE, GFP_KERNEL);

	return 0;
}
late_initcall(dhd_wlan_mem_init);

int set_wifi_crash_count(void)
{
	return 0;
}
EXPORT_SYMBOL(set_wifi_crash_count);

int get_wifi_crash_count(void)
{
	return 0;
}
EXPORT_SYMBOL(get_wifi_crash_count);

extern struct mmc_host *xtc_wifi_mmc_host;
extern bool xtc_wifi_rescan_req;

int sdhci_msm_card_detect(int slot, int cd)
{
	if (xtc_wifi_mmc_host) {
		xtc_wifi_rescan_req = true;
		mmc_detect_change(xtc_wifi_mmc_host,
				  cd > 0 ? msecs_to_jiffies(cd) : 0);
	}
	return 0;
}
EXPORT_SYMBOL(sdhci_msm_card_detect);

int wifi_fw_flag;
EXPORT_SYMBOL(wifi_fw_flag);

int wifi_custom_scan_param;
EXPORT_SYMBOL(wifi_custom_scan_param);

unsigned char bcm_get_wifi_mac[64];
EXPORT_SYMBOL(bcm_get_wifi_mac);

unsigned long ch_time;
EXPORT_SYMBOL(ch_time);
