// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal smartpa codec component.  The vendor kernel has a built-in driver
 * that registers a component named "smartpa_codec" with the DAI "smartpa-aif";
 * the public kernel lacks it, so the machine driver card stays in
 * -EPROBE_DEFER forever.  Register a stub with the same names so the vendor
 * sound card can bind; actual audio processing is left to the vendor modules.
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <sound/soc.h>

static struct snd_soc_dai_driver xtc_smartpa_dai = {
	.name = "smartpa-aif",
	.playback = {
		.stream_name = "SmartPA Playback",
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE,
	},
};

static const struct snd_soc_component_driver xtc_smartpa_component = {
	.name = "smartpa_codec",
};

static int xtc_smartpa_probe(struct platform_device *pdev)
{
	return devm_snd_soc_register_component(&pdev->dev,
					       &xtc_smartpa_component,
					       &xtc_smartpa_dai, 1);
}

static struct platform_driver xtc_smartpa_driver = {
	.probe = xtc_smartpa_probe,
	.driver = {
		.name = "smartpa_codec",
	},
};

static int __init xtc_smartpa_init(void)
{
	int ret;

	ret = platform_driver_register(&xtc_smartpa_driver);
	if (ret)
		return ret;

	platform_device_register_simple("smartpa_codec", -1, NULL, 0);
	return 0;
}
late_initcall(xtc_smartpa_init);
