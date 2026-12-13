// SPDX-License-Identifier: GPL-2.0-only
/*
 * Huawei Bach2 system suspend. Based on the Hi6250 protocol in Huawei
 * 4.4 drivers/hisi/pm/pm.c and drivers/hisi/ap/platform/hi6250/pm_def.h.
 * Firmware interprets the cluster power-down request as system suspend
 * when the last CPU sets AP_SUSPEND_FLAG in its cluster's backup word.
 */
#define pr_fmt(fmt) "bach2-suspend: " fmt

#include <linux/arm-smccc.h>
#include <linux/cpu.h>
#include <linux/init.h>
#include <linux/iopoll.h>
#include <linux/of_address.h>
#include <linux/psci.h>
#include <linux/suspend.h>
#include <uapi/linux/psci.h>

#include <asm/cputype.h>

#define PERPWRACK		0x15c
#define CORE_ACKS		GENMASK(18, 11)
#define SCBAKDATA8		0x42c
#define AP_SUSPEND_FLAG		BIT(16)
#define CLUSTER_POWER_DOWN	0x01010000

static void __iomem *sysctrl;
static void __iomem *crg;
static bool enabled __initdata;

static int __init bach2_setup(char *str)
{
	enabled = !strcmp(str, "1");
	return 1;
}
__setup("bach2_suspend=", bach2_setup);

static int bach2_enter(suspend_state_t state)
{
	u64 mpidr = read_cpuid_mpidr();
	unsigned int cluster = MPIDR_AFFINITY_LEVEL(mpidr, 1);
	unsigned int core = MPIDR_AFFINITY_LEVEL(mpidr, 0);
	void __iomem *flag;
	u32 boot_ack, val;
	int ret;

	if (state != PM_SUSPEND_MEM || cluster > 1 || core > 3 ||
	    num_online_cpus() != 1)
		return -EINVAL;

	/* A stopped timekeeper rules out a wall-clock based timeout here. */
	boot_ack = BIT(11 + 4 * cluster + core);
	ret = readl_poll_timeout_atomic(crg + PERPWRACK, val,
				       (val & CORE_ACKS) == boot_ack, 1, 10000);
	if (ret) {
		pr_err("core power acknowledgment timed out (%#x)\n", val);
		return ret;
	}

	flag = sysctrl + SCBAKDATA8 + cluster * sizeof(u32);
	val = readl(flag);
	if (val & AP_SUSPEND_FLAG)
		return -EBUSY;
	if (pm_wakeup_pending())
		return -EAGAIN;

	writel(val | AP_SUSPEND_FLAG, flag);
	if (readl(flag) & AP_SUSPEND_FLAG) {
		/*
		 * Linux 7 already issues CPU and cluster PM notifications in
		 * cpu_pm_syscore. PSCI supplies the physical cpu_resume entry.
		 */
		ret = psci_cpu_suspend_enter(CLUSTER_POWER_DOWN);
	} else {
		ret = -EIO;
	}

	/* Preserve unrelated changes by firmware, including on refusal. */
	writel(readl(flag) & ~AP_SUSPEND_FLAG, flag);
	if (readl(flag) & AP_SUSPEND_FLAG)
		return -EIO;
	return ret;
}

static const struct platform_suspend_ops bach2_ops = {
	.valid = suspend_valid_only_mem,
	.enter = bach2_enter,
};

static void __iomem *__init bach2_map(const char *compatible)
{
	struct device_node *np;
	void __iomem *base;

	np = of_find_compatible_node(NULL, NULL, compatible);
	if (!np)
		return NULL;
	base = of_iomap(np, 0);
	of_node_put(np);
	return base;
}

static int __init bach2_suspend_init(void)
{
	struct arm_smccc_res res;

	if (!enabled || !of_machine_is_compatible("huawei,bach2"))
		return 0;
	/* suspend_set_ops otherwise implicitly selects deep for "mem". */
	if (mem_sleep_default != PM_SUSPEND_TO_IDLE) {
		pr_err("requires mem_sleep_default=s2idle\n");
		return -EINVAL;
	}
	if (!psci_ops.cpu_suspend ||
	    arm_smccc_1_1_get_conduit() != SMCCC_CONDUIT_SMC)
		return -ENODEV;

	/*
	 * Keep native SYSTEM_SUSPEND when supported. Only use the legacy
	 * StateID format with platform-coordinated CPU_SUSPEND on Bach2.
	 */
	arm_smccc_1_1_invoke(PSCI_1_0_FN_PSCI_FEATURES,
			     PSCI_1_0_FN64_SYSTEM_SUSPEND, 0, 0, &res);
	if ((int)res.a0 != PSCI_RET_NOT_SUPPORTED)
		return 0;
	arm_smccc_1_1_invoke(PSCI_1_0_FN_PSCI_FEATURES,
			     PSCI_0_2_FN64_CPU_SUSPEND, 0, 0, &res);
	if ((int)res.a0 != 0)
		return -EOPNOTSUPP;

	sysctrl = bach2_map("hisilicon,hi6250-sysctrl");
	if (!sysctrl)
		return -ENODEV;
	crg = bach2_map("hisilicon,hi6250-crgctrl");
	if (!crg) {
		iounmap(sysctrl);
		return -ENODEV;
	}

	suspend_set_ops(&bach2_ops);
	pr_info("experimental deep suspend registered, default s2idle\n");
	return 0;
}
late_initcall(bach2_suspend_init);
