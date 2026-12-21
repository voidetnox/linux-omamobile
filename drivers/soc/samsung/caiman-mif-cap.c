// SPDX-License-Identifier: GPL-2.0-only
/*
 * Pixel 9 Pro (caiman) bring-up: set the memory (MIF) rate through ACPM's
 * clock while awake. ACPM leaves MIF at 2028 MHz from boot; this holds it
 * at rate_khz from load until unload, then puts the old rate back.
 */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of.h>

static unsigned int rate_khz;
module_param(rate_khz, uint, 0444);
MODULE_PARM_DESC(rate_khz, "MIF rate in kHz to set at load (0 = leave as is)");

static struct clk *mif;
static unsigned long orig_hz;

static int __init caiman_mif_cap_init(void)
{
	struct of_phandle_args args = { .args_count = 1, .args = { 0 } };
	int ret;

	if (!rate_khz)
		return -EINVAL;

	args.np = of_find_compatible_node(NULL, NULL, "google,zumapro-acpm-ipc");
	if (!args.np)
		return -ENODEV;
	mif = of_clk_get_from_provider(&args);
	of_node_put(args.np);
	if (IS_ERR(mif))
		return PTR_ERR(mif);

	orig_hz = clk_get_rate(mif);
	ret = clk_set_rate(mif, rate_khz * 1000UL);
	if (ret) {
		clk_put(mif);
		return ret;
	}
	pr_info("caiman-mif-cap: MIF %lu -> %lu Hz\n", orig_hz,
		clk_get_rate(mif));
	return 0;
}

static void __exit caiman_mif_cap_exit(void)
{
	if (orig_hz)
		clk_set_rate(mif, orig_hz);
	pr_info("caiman-mif-cap: MIF back to %lu Hz\n", clk_get_rate(mif));
	clk_put(mif);
}

module_init(caiman_mif_cap_init);
module_exit(caiman_mif_cap_exit);
MODULE_DESCRIPTION("Pixel 9 Pro bring-up: memory rate while awake");
MODULE_LICENSE("GPL");
