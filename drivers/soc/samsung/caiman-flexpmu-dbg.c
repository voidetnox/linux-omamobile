// SPDX-License-Identifier: GPL-2.0-only
/*
 * Pixel 9 Pro (caiman) bring-up: read-only view of the FlexPMU debug
 * counters ACPM keeps in its SRAM. The buffer is found the way Google's
 * acpm_get_buffer() does: initdata -> plugins -> plugin_ops -> named
 * buffer list. Everything is a 32-bit offset into the SRAM.
 */
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/seq_file.h>
#include <linux/string.h>

#define ACPM_ZUMAPRO_INITDATA_BASE	0xa000

/* struct acpm_framework: plugins, num_plugins */
#define FW_PLUGINS		0x0
#define FW_NUM_PLUGINS		0x4
/* struct plugin (48 bytes): id, base_addr, acpm_ops, plugin_ops, ... */
#define PLUGIN_SIZE		48
#define PLUGIN_OPS		12
/* struct plugin_ops: 4 callbacks, build_info{version[48],major,minor}, buffers */
#define OPS_VERSION_LAST	(16 + 47)
#define OPS_MAJOR		(16 + 48)
#define OPS_BUFFERS		68
/* struct plugin_buffer: size, address, next, name[12] */
#define BUF_SIZE		0
#define BUF_ADDR		4
#define BUF_NEXT		8
#define BUF_NAME		12
#define BUF_NAME_LEN		12

#define DATA_LINE		16
#define DATA_IDX		8

enum {
	DID_MIF_ALWAYS_ON	= 21,
	DID_AP_COUNT_SLEEP,
	DID_MIF_COUNT_SLEEP,
	DID_AP_COUNT_SICD,
	DID_MIF_COUNT_SICD,
	DID_CUR_PMD,
	DID_CPU_INFORM01,
	DID_CPU_INFORM23,
	DID_CPU_INFORM45,
	DID_CPU_INFORM67,
};
#define DID_SW_FLAG		10

static void __iomem *sram;
static resource_size_t sram_size;
static void __iomem *dbg;
static struct dentry *root;

static bool in_sram(u32 off, u32 len)
{
	return off <= sram_size && len <= sram_size - off;
}

static u32 sw(u32 off)
{
	return readl_relaxed(sram + off);
}

static u32 word(unsigned int did, unsigned int i)
{
	return readl_relaxed(dbg + DATA_LINE * did + DATA_IDX + i * 4);
}

static int find_buffer(const char *want, u32 *addr, u32 *size)
{
	u32 plugins = sw(ACPM_ZUMAPRO_INITDATA_BASE + FW_PLUGINS);
	u32 num = sw(ACPM_ZUMAPRO_INITDATA_BASE + FW_NUM_PLUGINS);
	char name[BUF_NAME_LEN + 1] = "";
	bool found = false;
	u32 i;

	if (!in_sram(plugins, num * PLUGIN_SIZE) || num > 64)
		return -ENODEV;

	for (i = 0; i < num; i++) {
		u32 ops = sw(plugins + i * PLUGIN_SIZE + PLUGIN_OPS);
		u32 next, hops = 0;

		if (!ops || !in_sram(ops, OPS_BUFFERS + 4))
			continue;
		if (readb_relaxed(sram + ops + OPS_VERSION_LAST))
			continue;
		if (readb_relaxed(sram + ops + OPS_MAJOR) < 1)
			continue;

		next = sw(ops + OPS_BUFFERS);
		while (next && in_sram(next, BUF_NAME + BUF_NAME_LEN) &&
		       hops++ < 64) {
			memcpy_fromio(name, sram + next + BUF_NAME, BUF_NAME_LEN);
			name[BUF_NAME_LEN] = 0;
			if (!strcmp(name, want)) {
				*addr = sw(next + BUF_ADDR);
				*size = sw(next + BUF_SIZE);
				return 0;
			}
			pr_err("caiman-flexpmu: plugin %u has buffer \"%s\"\n",
			       i, name);
			found = true;
			next = sw(next + BUF_NEXT);
		}
	}
	return found ? -ENODEV : -ENOENT;
}

static int counters_show(struct seq_file *m, void *unused)
{
	static const char * const inf[] = { "cpu_inform01", "cpu_inform23",
					    "cpu_inform45", "cpu_inform67" };
	unsigned int i;

	seq_printf(m, "ap_sleep %u\n", word(DID_AP_COUNT_SLEEP, 1));
	seq_printf(m, "early_wakeup %u\n", word(DID_AP_COUNT_SLEEP, 0));
	seq_printf(m, "mif_sleep %u\n", word(DID_MIF_COUNT_SLEEP, 1));
	seq_printf(m, "mif_sleep_w0 %u\n", word(DID_MIF_COUNT_SLEEP, 0));
	seq_printf(m, "ap_sicd %u %u\n", word(DID_AP_COUNT_SICD, 0),
		   word(DID_AP_COUNT_SICD, 1));
	seq_printf(m, "mif_sicd %u %u\n", word(DID_MIF_COUNT_SICD, 0),
		   word(DID_MIF_COUNT_SICD, 1));
	seq_printf(m, "cur_pmd 0x%x 0x%x\n", word(DID_CUR_PMD, 0),
		   word(DID_CUR_PMD, 1));
	for (i = 0; i < ARRAY_SIZE(inf); i++)
		seq_printf(m, "%s 0x%x 0x%x\n", inf[i],
			   word(DID_CPU_INFORM01 + i, 0),
			   word(DID_CPU_INFORM01 + i, 1));
	seq_printf(m, "mif_always_on 0x%x 0x%x\n", word(DID_MIF_ALWAYS_ON, 0),
		   word(DID_MIF_ALWAYS_ON, 1));
	seq_printf(m, "sw_flag 0x%x 0x%x\n", word(DID_SW_FLAG, 0),
		   word(DID_SW_FLAG, 1));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(counters);

static int __init caiman_flexpmu_init(void)
{
	struct device_node *np, *shmem;
	struct resource res;
	u32 addr, size;
	int ret;

	np = of_find_compatible_node(NULL, NULL, "google,zumapro-acpm-ipc");
	if (!np)
		return -ENODEV;
	shmem = of_parse_phandle(np, "shmem", 0);
	of_node_put(np);
	if (!shmem)
		return -ENODEV;
	ret = of_address_to_resource(shmem, 0, &res);
	of_node_put(shmem);
	if (ret)
		return ret;

	sram_size = resource_size(&res);
	sram = ioremap(res.start, sram_size);
	if (!sram)
		return -ENOMEM;

	ret = find_buffer("FLEXPMU_DBG", &addr, &size);
	if (!ret && !in_sram(addr, 32 * DATA_LINE))
		ret = -ERANGE;
	if (ret) {
		pr_err("caiman-flexpmu: no FLEXPMU_DBG buffer (%d)\n", ret);
		iounmap(sram);
		return ret == -ENOENT ? -ENODEV : ret;
	}
	pr_info("caiman-flexpmu: FLEXPMU_DBG at SRAM+0x%x, %u bytes\n", addr, size);

	dbg = sram + addr;
	root = debugfs_create_dir("caiman-flexpmu", NULL);
	debugfs_create_file("counters", 0444, root, NULL, &counters_fops);
	return 0;
}

static void __exit caiman_flexpmu_exit(void)
{
	debugfs_remove_recursive(root);
	iounmap(sram);
}

module_init(caiman_flexpmu_init);
module_exit(caiman_flexpmu_exit);
MODULE_DESCRIPTION("Pixel 9 Pro bring-up: FlexPMU counters from ACPM SRAM");
MODULE_LICENSE("GPL");
