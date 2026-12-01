// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hi6250 (Kirin 659) on-die temperature sensors, read through the secure monitor.
 *
 * The stock 4.4 kernel never touches the tsensor block itself: its hisi_tsens driver asks BL31
 * with SMC 0xc5009900 (x1 = sensor register number, x2 = x3 = 0) and gets the raw ADC code back in
 * x0. There is no init call: the stock probe only parses the DT, and every read is that one call
 * (stock Image: one smc helper, two callers). The code maps linearly onto -40..125 degC between
 * two calibration codes (stock DT tsens@0: hisi,tsensor_adc_start_value 0x74, _end_value 0x39a).
 * Stock register numbers: 0 = cluster0 (cpu0-3), 1 = cluster1 (cpu4-7), 2 = GPU.
 *
 * Two ways to bind, and neither issues a call before someone asks for one:
 *  - DT: a "hisilicon,hi6250-tsensor-smc" node; thermal-zones reference it with one cell, the
 *    stock register number.
 *  - Manual test: "insmod hi6250_tsens.ko live=1" creates a device without a DT node, which reads
 *    each sensor once at probe and registers trip-less zones tsens-cluster0/-cluster1/-gpu. They
 *    are left disabled, so the thermal core never polls them: only a read of their sysfs temp
 *    issues a call. rmmod removes them.
 * Calls are serialized; the driver issues nothing but the stock read.
 */

#include <linux/arm-smccc.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

#define HI6250_TSENS_SMC_READ	0xc5009900UL
#define HI6250_TSENS_NR		3		/* stock regno 0, 1, 2 */
#define HI6250_TSENS_T_START	(-40000)	/* mdegC at adc_start */
#define HI6250_TSENS_T_END	125000		/* mdegC at adc_end */
#define HI6250_TSENS_STOCK_ADC_START	0x74	/* live mode only: stock tsens@0 values */
#define HI6250_TSENS_STOCK_ADC_END	0x39a

static bool live;
module_param(live, bool, 0444);
MODULE_PARM_DESC(live, "manual test: create a device without a DT node (trip-less, unpolled zones tsens-*)");

static const char * const hi6250_tsens_live_type[HI6250_TSENS_NR] = {
	"tsens-cluster0", "tsens-cluster1", "tsens-gpu",
};

struct hi6250_tsens;

struct hi6250_tsens_sensor {
	struct hi6250_tsens *ts;
	unsigned int id;
};

struct hi6250_tsens {
	struct device *dev;
	struct mutex lock;		/* one secure call at a time */
	u32 adc_start, adc_end;
	struct hi6250_tsens_sensor sensor[HI6250_TSENS_NR];
};

static int hi6250_tsens_raw(struct hi6250_tsens *ts, unsigned int id)
{
	struct arm_smccc_res res;

	mutex_lock(&ts->lock);
	arm_smccc_smc(HI6250_TSENS_SMC_READ, id, 0, 0, 0, 0, 0, 0, &res);
	mutex_unlock(&ts->lock);

	return (int)res.a0;	/* stock: (int)x0; an unknown call returns -1 */
}

static int hi6250_tsens_code_to_mdegc(const struct hi6250_tsens *ts, int code, int *temp)
{
	if (code < (int)ts->adc_start || code > (int)ts->adc_end)
		return -ENODATA;

	*temp = HI6250_TSENS_T_START + (int)div_s64((s64)(code - ts->adc_start) *
				(HI6250_TSENS_T_END - HI6250_TSENS_T_START),
				ts->adc_end - ts->adc_start);
	return 0;
}

static int hi6250_tsens_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct hi6250_tsens_sensor *s = thermal_zone_device_priv(tz);
	struct hi6250_tsens *ts = s->ts;
	int code = hi6250_tsens_raw(ts, s->id);
	int ret = hi6250_tsens_code_to_mdegc(ts, code, temp);

	if (ret)
		dev_warn_ratelimited(ts->dev, "sensor %u: code 0x%x outside [0x%x, 0x%x]\n",
				     s->id, code, ts->adc_start, ts->adc_end);
	return ret;
}

static const struct thermal_zone_device_ops hi6250_tsens_ops = {
	.get_temp = hi6250_tsens_get_temp,
};

static const struct thermal_zone_params hi6250_tsens_live_tzp = {
	.no_hwmon = true,	/* nothing but an explicit sysfs read may issue a call */
};

static void hi6250_tsens_unregister(void *tz)
{
	thermal_zone_device_unregister(tz);
}

static int hi6250_tsens_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	bool dt = dev->of_node;
	struct thermal_zone_device *tz;
	struct hi6250_tsens *ts;
	unsigned int i;
	int ret;

	if (!of_machine_is_compatible("hisilicon,hi6250"))
		return dev_err_probe(dev, -ENODEV, "not a hi6250: no secure call\n");

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->dev = dev;
	ret = devm_mutex_init(dev, &ts->lock);
	if (ret)
		return ret;

	if (dt) {
		ret = of_property_read_u32(dev->of_node, "hisilicon,adc-start", &ts->adc_start);
		if (!ret)
			ret = of_property_read_u32(dev->of_node, "hisilicon,adc-end", &ts->adc_end);
		if (ret || ts->adc_start >= ts->adc_end)
			return dev_err_probe(dev, -EINVAL, "bad or missing hisilicon,adc-start/-end\n");
	} else {
		ts->adc_start = HI6250_TSENS_STOCK_ADC_START;
		ts->adc_end = HI6250_TSENS_STOCK_ADC_END;
		dev_info(dev, "live mode: no DT node, stock calibration [0x%x, 0x%x], zones disabled (sysfs reads only)\n",
			 ts->adc_start, ts->adc_end);
	}

	for (i = 0; i < HI6250_TSENS_NR; i++) {
		int code, t = 0;

		ts->sensor[i].ts = ts;
		ts->sensor[i].id = i;
		code = hi6250_tsens_raw(ts, i);
		ret = hi6250_tsens_code_to_mdegc(ts, code, &t);
		dev_info(dev, "sensor %u: code 0x%x -> %s%d mdegC\n", i, code,
			 ret ? "INVALID " : "", t);

		if (dt) {
			tz = devm_thermal_of_zone_register(dev, i, &ts->sensor[i], &hi6250_tsens_ops);
			if (IS_ERR(tz)) {
				if (PTR_ERR(tz) == -ENODEV)	/* no zone in the DT uses this sensor */
					continue;
				return dev_err_probe(dev, PTR_ERR(tz), "sensor %u: zone\n", i);
			}
		} else {
			if (ret)	/* a sensor that misreads at once gets no zone in a manual test */
				continue;
			tz = thermal_tripless_zone_device_register(hi6250_tsens_live_type[i],
								   &ts->sensor[i], &hi6250_tsens_ops,
								   &hi6250_tsens_live_tzp);
			if (IS_ERR(tz))
				return dev_err_probe(dev, PTR_ERR(tz), "sensor %u: zone\n", i);
			ret = devm_add_action_or_reset(dev, hi6250_tsens_unregister, tz);
			if (ret)
				return ret;
		}
		dev_info(dev, "sensor %u: zone %s\n", i, thermal_zone_device_type(tz));
	}

	return 0;
}

static const struct of_device_id hi6250_tsens_of_match[] = {
	{ .compatible = "hisilicon,hi6250-tsensor-smc" },
	{ }
};
MODULE_DEVICE_TABLE(of, hi6250_tsens_of_match);

static struct platform_driver hi6250_tsens_driver = {
	.probe = hi6250_tsens_probe,
	.driver = {
		.name = "hi6250-tsens",
		.of_match_table = hi6250_tsens_of_match,
	},
};

static struct platform_device *hi6250_tsens_live_pdev;

static int __init hi6250_tsens_init(void)
{
	struct platform_device *pdev;
	struct device_node *np;
	int ret;

	ret = platform_driver_register(&hi6250_tsens_driver);
	if (ret || !live)
		return ret;

	np = of_find_compatible_node(NULL, NULL, "hisilicon,hi6250-tsensor-smc");
	if (of_device_is_available(np)) {
		of_node_put(np);
		pr_info("hi6250-tsens: the DT has a sensor node, live=1 ignored\n");
		return 0;
	}
	of_node_put(np);

	pdev = platform_device_register_simple("hi6250-tsens", PLATFORM_DEVID_NONE, NULL, 0);
	if (IS_ERR(pdev)) {
		ret = PTR_ERR(pdev);
	} else if (!device_is_bound(&pdev->dev)) {	/* probe ran synchronously and failed */
		platform_device_unregister(pdev);
		ret = -ENODEV;
	} else {
		hi6250_tsens_live_pdev = pdev;
		return 0;
	}
	platform_driver_unregister(&hi6250_tsens_driver);
	return ret;
}
module_init(hi6250_tsens_init);

static void __exit hi6250_tsens_exit(void)
{
	platform_device_unregister(hi6250_tsens_live_pdev);	/* NULL: nothing */
	platform_driver_unregister(&hi6250_tsens_driver);
}
module_exit(hi6250_tsens_exit);

MODULE_DESCRIPTION("Hi6250 tsensor via secure monitor");
MODULE_LICENSE("GPL");
