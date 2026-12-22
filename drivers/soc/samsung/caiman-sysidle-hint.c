// SPDX-License-Identifier: GPL-2.0-only
/*
 * Pixel 9 Pro (caiman) bring-up: during s2idle, tell the FlexPMU (ACPM) via
 * the PMU CPU_INFORM registers that the CPUs want SICD/SLEEP, the way
 * Google's cal_pm_enter()/cpupm does, and check whether it then powers
 * the SoC/MIF down. PMU registers are reached only through the EL3 SMC
 * Google's set_priv_reg()/get_priv_reg() use.
 */
#include <linux/arm-smccc.h>
#include <linux/cpumask.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/suspend.h>
#include <linux/syscore_ops.h>

#define SMC_CMD_PRIV_REG	0x82000504
#define PRIV_REG_READ		0
#define PRIV_REG_WRITE		1

#define PMU_ALIVE_BASE		0x15460000UL
#define PMU_INFORM0		0x800
#define CPU_INFORM(cpu)		(0x860 + 4 * (cpu))
#define WAKEUP_INT_EN		0x3944
#define WAKEUP_STAT		0x3950
#define WAKEUP2_INT_EN		0x3964
#define WAKEUP2_STAT		0x3970
#define NR_CPU_INFORM		9	/* dump */
#define NR_CPU_HINT		8	/* written, cpu0..7 */

static unsigned int mode;
module_param(mode, uint, 0444);
MODULE_PARM_DESC(mode, "0 read only, 3 SICD, 4 SLEEP, 6 SLEEP_HSI1ON");
static unsigned int mask0 = 0x0ff00000;
module_param(mask0, uint, 0444);
MODULE_PARM_DESC(mask0, "WAKEUP_INT_EN (0x3944) while hinted");
static unsigned int mask1;
module_param(mask1, uint, 0444);
MODULE_PARM_DESC(mask1, "WAKEUP2_INT_EN (0x3964) while hinted");

static bool deep;
module_param(deep, bool, 0444);
MODULE_PARM_DESC(deep, "hint from syscore (mem_sleep deep, cpu0 last) instead of noirq");
static unsigned int ncpu = NR_CPU_HINT;
module_param(ncpu, uint, 0444);
MODULE_PARM_DESC(ncpu, "CPU_INFORM slots written, from cpu0");

static DEFINE_MUTEX(lock);
static bool pending;
static u32 saved_en0, saved_en1, saved_inform[NR_CPU_HINT];

/* The value comes back in a0; a0 above 32 bits is an SMCCC error code. */
static int pmu_read(u32 off, u32 *val)
{
	struct arm_smccc_res res;

	arm_smccc_smc(SMC_CMD_PRIV_REG, PMU_ALIVE_BASE + off, PRIV_REG_READ,
		      0, 0, 0, 0, 0, &res);
	if (res.a0 > U32_MAX)
		return -EIO;
	*val = res.a0;
	return 0;
}

static int pmu_write(u32 off, u32 val)
{
	struct arm_smccc_res res;

	arm_smccc_smc(SMC_CMD_PRIV_REG, PMU_ALIVE_BASE + off, PRIV_REG_WRITE,
		      val, 0, 0, 0, 0, &res);
	pr_debug("caiman-sysidle: write 0x%x = 0x%x -> 0x%lx\n", off, val,
		 (unsigned long)res.a0);
	return res.a0 ? -EIO : 0;
}

static int pmu_dump(const char *tag, bool fatal)
{
	static const u32 regs[] = { PMU_INFORM0, WAKEUP_INT_EN, WAKEUP_STAT,
		WAKEUP2_INT_EN, WAKEUP2_STAT, 0x3a80, 0x3a84 };
	int i, ret = 0;
	u32 v;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		if (pmu_read(regs[i], &v)) {
			pr_err("caiman-sysidle: %s read 0x%x failed\n", tag, regs[i]);
			ret = -EIO;
			continue;
		}
		pr_info("caiman-sysidle: %s 0x%04x = 0x%08x\n", tag, regs[i], v);
	}
	for (i = 0; i < NR_CPU_INFORM; i++) {
		if (pmu_read(CPU_INFORM(i), &v)) {
			pr_err("caiman-sysidle: %s read cpu_inform%d failed\n", tag, i);
			ret = -EIO;
			continue;
		}
		pr_info("caiman-sysidle: %s cpu_inform%d = 0x%x\n", tag, i, v);
	}
	return fatal ? ret : 0;
}

static void restore(void)
{
	int i, err = 0;

	for (i = 0; i < ncpu; i++)
		err |= pmu_write(CPU_INFORM(i), saved_inform[i]);
	err |= pmu_write(WAKEUP_INT_EN, saved_en0);
	err |= pmu_write(WAKEUP2_INT_EN, saved_en1);
	pending = false;
	pr_info("caiman-sysidle: restored cpu_inform and wakeup masks (%s)\n",
		err ? "with errors" : "ok");
}

static int prepare(void)
{
	int i, err;

	for (i = 0; i < ncpu; i++)
		if (pmu_read(CPU_INFORM(i), &saved_inform[i]))
			return -EIO;
	if (pmu_read(WAKEUP_INT_EN, &saved_en0) ||
	    pmu_read(WAKEUP2_INT_EN, &saved_en1))
		return -EIO;
	pending = true;

	err = pmu_write(WAKEUP_STAT, 0);
	err |= pmu_write(WAKEUP2_STAT, 0);
	err |= pmu_write(WAKEUP_INT_EN, mask0);
	err |= pmu_write(WAKEUP2_INT_EN, mask1);
	for (i = 0; i < ncpu; i++)
		err |= pmu_write(CPU_INFORM(i), mode);
	pr_info("caiman-sysidle: hint mode %u, en0 0x%x en1 0x%x (was 0x%x/0x%x) (%s)\n",
		mode, mask0, mask1, saved_en0, saved_en1,
		err ? "with errors" : "ok");
	if (err)
		restore();
	return err;
}

/* noirq: devices are quiesced, so SICD cannot catch UFS/I2C mid-transfer */
static int hint_suspend_noirq(struct device *dev)
{
	mutex_lock(&lock);
	if (pending)
		restore();
	prepare();
	mutex_unlock(&lock);
	return 0;
}

static int hint_resume_noirq(struct device *dev)
{
	mutex_lock(&lock);
	if (pending) {
		pmu_dump("post", false);
		restore();
	}
	mutex_unlock(&lock);
	return 0;
}

static const struct dev_pm_ops hint_pm = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(hint_suspend_noirq, hint_resume_noirq)
};

static struct platform_driver hint_drv = {
	.driver = { .name = "caiman-sysidle-hint", .pm = &hint_pm },
};

static struct platform_device *hint_pdev;

/* syscore: one CPU, irqs off, right before PSCI SYSTEM_SUSPEND; no lock */
static int hint_syscore_suspend(void *data)
{
	if (pm_suspend_target_state != PM_SUSPEND_MEM)
		return 0;
	prepare();
	return 0;
}

static void hint_syscore_resume(void *data)
{
	if (!pending)
		return;
	pmu_dump("post", false);
	restore();
}

static const struct syscore_ops hint_sc_ops = {
	.suspend = hint_syscore_suspend,
	.resume = hint_syscore_resume,
};

static struct syscore hint_sc = { .ops = &hint_sc_ops };

static int __init caiman_sysidle_init(void)
{
	int ret = pmu_dump("load", mode != 0);

	if (ret && mode)
		return -EIO;
	if (!mode)
		return 0;
	if (ncpu < 1 || ncpu > NR_CPU_HINT)
		return -EINVAL;
	if (deep) {
		register_syscore(&hint_sc);
		return 0;
	}
	ret = platform_driver_register(&hint_drv);
	if (ret)
		return ret;
	hint_pdev = platform_device_register_simple("caiman-sysidle-hint", -1,
						    NULL, 0);
	if (IS_ERR(hint_pdev)) {
		platform_driver_unregister(&hint_drv);
		return PTR_ERR(hint_pdev);
	}
	return 0;
}

static void __exit caiman_sysidle_exit(void)
{
	if (!mode)
		return;
	if (deep) {
		unregister_syscore(&hint_sc);
		if (pending)
			restore();
		return;
	}
	platform_device_unregister(hint_pdev);
	platform_driver_unregister(&hint_drv);
	mutex_lock(&lock);
	if (pending)
		restore();
	mutex_unlock(&lock);
}

module_init(caiman_sysidle_init);
module_exit(caiman_sysidle_exit);
MODULE_DESCRIPTION("Pixel 9 Pro bring-up: FlexPMU sleep hint during s2idle");
MODULE_LICENSE("GPL");
