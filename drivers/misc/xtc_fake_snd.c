// SPDX-License-Identifier: GPL-2.0-only
/*
 * Boot the ADSP early, like the vendor userspace flow does, so that the
 * vendor sound card and the AGM service become ready before the Android
 * audio framework starts.  On this kernel init's write to
 * /sys/kernel/boot_adsp/boot does not trigger the load, so do it here.
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/workqueue.h>
#include <soc/qcom/subsystem_restart.h>

static void xtc_adsp_boot_work(struct work_struct *work)
{
	void *h;

	h = subsystem_get_with_fwname("adsp", NULL);
	if (IS_ERR(h))
		pr_err("xtc-adsp: subsystem_get(adsp) failed: %ld\n",
		       PTR_ERR(h));
	else
		pr_info("xtc-adsp: adsp booted early\n");
}

static DECLARE_DELAYED_WORK(xtc_adsp_boot_dw, xtc_adsp_boot_work);

static int __init xtc_adsp_boot_init(void)
{
	schedule_delayed_work(&xtc_adsp_boot_dw, msecs_to_jiffies(60000));
	return 0;
}
late_initcall(xtc_adsp_boot_init);
