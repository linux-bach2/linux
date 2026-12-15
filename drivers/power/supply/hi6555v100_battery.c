// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read-only battery monitor for the HI6555V100 coulomb counter in the Hi6250 (Kirin 659) PMIC,
 * as on the Huawei MediaPad M5 lite 10 (bach2).
 *
 * The PMIC is reached through the pmu_ctrl syscon window: 8-bit registers at a 4-byte stride.
 * Register map and conversions follow the vendor 4.9 driver
 * (drivers/power/hisi/coul/hi6555v100/hisi_hi6555v100_coul.[ch]):
 *
 *   0x1f2/0x1f3  CURRENT  s16, 1 LSB = 5/10661 A across the 10 mOhm sense resistor,
 *                         negative while charging (the vendor's "in" direction)
 *   0x1f4/0x1f5  V_OUT    s16, 1 LSB = 4.8/21322 V, then * a / 1e6 + b (trim)
 *   0x1f6        CLJ_CTRL coulomb counter control (only read here)
 *   0x1f8-0x1fb  CL_OUT   u32 LE, charge out; 0x1fc-0x1ff CL_IN, charge in.
 *                         1 LSB = 143127e-7 uAh (32 kHz mode; 143153e-7 with the DCXO clock)
 *   0x182/0x183  OTP      ATE voltage trim a (9 bits) and b (bits 6:1)
 *
 * This driver never writes a register: it does not start, stop, calibrate or clear the
 * counter. It only takes differences of CL_IN/CL_OUT between its own samples, so whatever
 * absolute value the bootloader or the stock kernel left there does not matter.
 *
 * Capacity: every POLL_S the open-circuit voltage is estimated as V + I_discharge * R
 * (factory-internal-resistance-micro-ohms of the monitored battery) and looked up in the
 * battery's ocv-capacity table nearest 25 C (one table only, not temperature-corrected).
 * The state starts at that OCV estimate and is then propagated by coulomb counting and pulled
 * towards the OCV estimate with a time constant of TAU_REST_S at low current and TAU_LOAD_S
 * otherwise (a complementary filter). Nothing persists across boots: each boot re-anchors on
 * the OCV estimate.
 *
 * Temperature (optional): with io-channels = <HKADC battery-NTC channel> named "batt-temp" and
 * hisilicon,ntc-table = <code decidegC>... (code descending), every POLL_S the NTC code is read
 * and interpolated like the vendor coul_core adc_to_temp(); hisilicon,ntc-compensation =
 * <uA decidegC>... (current descending) then subtracts the first entry whose current is <= |I|
 * (vendor coul_ntc_temperature_compensation()). The result is POWER_SUPPLY_PROP_TEMP.
 *
 * current_now is the instantaneous CURRENT register (it updates about once a second), current_avg the
 * coulomb-counter average over ~120 s; both in uA, > 0 while charging. STATUS follows the "charger"
 * supply (Charging / Full / Not charging) when there is one and it is online, Discharging when it is
 * offline or the load takes more than 50 mA from the battery; otherwise the current decides as before.
 */
#include <linux/devm-helpers.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define PMIC_REG(r)		((r) << 2)
#define COUL_VERSION4		0x004
#define COUL_VERSION5		0x005
#define COUL_OTP2_2		0x182	/* ATE a, low 8 bits */
#define COUL_OTP2_3		0x183	/* ATE a bit 8 = bit 7; ATE b = bits 6:1 */
#define COUL_CURRENT_0		0x1f2
#define COUL_V_OUT_0		0x1f4
#define COUL_CLJ_CTRL		0x1f6
#define COUL_CL_OUT_0		0x1f8
#define COUL_CL_IN_0		0x1fc

#define VOL_OFFSET_A_BASE	974400
#define VOL_OFFSET_A_STEP	100
#define VOL_OFFSET_B_BASE	(-31500)
#define VOL_OFFSET_B_STEP	500
#define CC_UAH_NUM		143127	/* uAh per LSB * 1e7 */
#define CC_UAH_DEN		10000000

#define POLL_S			10
#define TAU_REST_S		1800	/* |I| < REST_UA: trust the OCV estimate within ~30 min */
#define TAU_LOAD_S		7200
#define REST_UA			100000
#define STATUS_DEADBAND_UA	20000
#define OCV_TEMP_C		25
#define MPCT			1000	/* state is kept in milli-percent */
#define REPORT_HYST		700	/* reported capacity moves only after 0.7 % of change */
#define NTC_MAX			32
#define NTC_COMP_MAX		8
#define TEMP_FAIL_MAX		3	/* consecutive failed reads before TEMP reports -ENODATA */
#define AVG_SAMPLES		13	/* current_avg over the last 12 polls (~120 s), see hi6555v100_bat_update() */
#define AVG_MIN_MS		30000
#define STATUS_DISCHG_UA	50000	/* charger online, but the load takes this much from the battery */

struct hi6555v100_bat {
	struct device *dev;
	struct regmap *map;
	struct power_supply *psy;
	struct delayed_work work;
	struct mutex lock;
	int v_a;		/* ppm */
	int v_b;		/* uV */
	int c_a;		/* ppm */
	int c_b;		/* uA, discharge positive (vendor convention) */
	int r_uohm;
	int fcc_uah;
	struct iio_channel *temp_chan;
	int ntc_n, comp_n;
	int ntc_code[NTC_MAX], ntc_temp[NTC_MAX];	/* code descending */
	int comp_ua[NTC_COMP_MAX], comp_dc[NTC_COMP_MAX];
	/* state, under lock */
	bool have_state;
	u32 cl_in, cl_out;
	ktime_t t_last;
	int soc;		/* milli-percent */
	int capacity;		/* reported percent */
	int i_avg_ua;		/* power_supply convention: > 0 charging */
	/* CL_IN/CL_OUT history for i_avg_ua (ring, h_n valid entries, h_i next slot) */
	ktime_t h_t[AVG_SAMPLES];
	u32 h_in[AVG_SAMPLES], h_out[AVG_SAMPLES];
	int h_n, h_i;
	bool charging;
	int ocv_uv;
	int status;
	int temp_dc;		/* 0.1 C */
	int temp_fails;
	bool have_temp;
};

static int coul_read8(struct hi6555v100_bat *b, unsigned int reg, u8 *v)
{
	unsigned int x;
	int ret = regmap_read(b->map, PMIC_REG(reg), &x);

	if (!ret)
		*v = x & 0xff;
	return ret;
}

/* A multi-byte sample is several registers; re-read until two passes agree. */
static int coul_read_le(struct hi6555v100_bat *b, unsigned int reg, int n, u32 *v)
{
	u32 a, prev = 0;
	int tries, i, ret;
	u8 x;

	for (tries = 0; tries < 4; tries++) {
		a = 0;
		for (i = n - 1; i >= 0; i--) {
			ret = coul_read8(b, reg + i, &x);
			if (ret)
				return ret;
			a = (a << 8) | x;
		}
		if (tries && a == prev)
			break;
		prev = a;
	}
	*v = a;
	return 0;
}

static int coul_voltage_uv(struct hi6555v100_bat *b, int *uv)
{
	u32 raw;
	s64 t;
	int ret = coul_read_le(b, COUL_V_OUT_0, 2, &raw);

	if (ret)
		return ret;
	t = div_s64((s64)(s16)raw * 2400000, 10661);
	t = div_s64(t * b->v_a, 1000000);
	*uv = (int)t + b->v_b;
	return 0;
}

/* power_supply convention: positive while charging. */
static int coul_current_ua(struct hi6555v100_bat *b, int *ua)
{
	u32 raw;
	s64 t;
	int ret = coul_read_le(b, COUL_CURRENT_0, 2, &raw);

	if (ret)
		return ret;
	t = div_s64((s64)(s16)raw * 5000000, 10661);
	*ua = -((int)div_s64(t * b->c_a, 1000000) + b->c_b);
	return 0;
}

/* OCV (uV) -> milli-percent, linear between the battery's table points nearest 25 C. */
static int ocv_to_mpct(struct hi6555v100_bat *b, int ocv)
{
	struct power_supply_battery_info *info = b->psy->battery_info;
	const struct power_supply_battery_ocv_table *t;
	int len, i;

	t = info ? power_supply_find_ocv2cap_table(info, OCV_TEMP_C, &len) : NULL;
	if (!t || len < 2)
		return -ENODATA;
	if (ocv >= t[0].ocv)
		return t[0].capacity * MPCT;
	for (i = 1; i < len; i++) {
		if (ocv >= t[i].ocv)
			return t[i].capacity * MPCT +
			       (int)div_s64((s64)(ocv - t[i].ocv) *
					    (t[i - 1].capacity - t[i].capacity) * MPCT,
					    t[i - 1].ocv - t[i].ocv);
	}
	return t[len - 1].capacity * MPCT;
}

/* NTC code -> 0.1 C, linear between the table points, clamped at both ends (vendor adc_to_temp()). */
static int ntc_code_to_dc(struct hi6555v100_bat *b, int code)
{
	int i;

	if (code >= b->ntc_code[0])
		return b->ntc_temp[0];
	for (i = 1; i < b->ntc_n; i++) {
		if (code >= b->ntc_code[i])
			return b->ntc_temp[i] + (b->ntc_temp[i - 1] - b->ntc_temp[i]) *
			       (code - b->ntc_code[i]) / (b->ntc_code[i - 1] - b->ntc_code[i]);
	}
	return b->ntc_temp[b->ntc_n - 1];
}

/* Called from the poll work only, outside b->lock (the HKADC read sleeps for a few ms). */
static void hi6555v100_bat_read_temp(struct hi6555v100_bat *b, int ua)
{
	int code, dc, ret, i;

	if (!b->temp_chan)
		return;
	ret = iio_read_channel_raw(b->temp_chan, &code);
	if (ret < 0) {
		dev_warn_ratelimited(b->dev, "battery NTC read failed (%d)\n", ret);
		mutex_lock(&b->lock);
		if (++b->temp_fails >= TEMP_FAIL_MAX)
			b->have_temp = false;
		mutex_unlock(&b->lock);
		return;
	}
	dc = ntc_code_to_dc(b, code);
	for (i = 0; i < b->comp_n; i++) {
		if (abs(ua) >= b->comp_ua[i]) {
			dc -= b->comp_dc[i];
			break;
		}
	}
	dev_dbg(b->dev, "ntc code=%d i=%d -> %d dC\n", code, ua, dc);
	mutex_lock(&b->lock);
	b->temp_dc = dc;
	b->temp_fails = 0;
	b->have_temp = true;
	mutex_unlock(&b->lock);
}

/* CL_IN/CL_OUT difference -> uAh (> 0 = net discharge), with the vendor a/b trim over @dt_ms. */
static s64 coul_dq_uah(struct hi6555v100_bat *b, u32 in0, u32 out0, u32 in1, u32 out1, s64 dt_ms)
{
	/* u32 wrap-around differences */
	s64 dq = div_s64(((s64)(u32)(out1 - out0) - (s64)(u32)(in1 - in0)) * CC_UAH_NUM, CC_UAH_DEN);

	/* vendor hi6555v100_coul_calculate_cc_uah(): scale by a, offset b over time */
	return div_s64(dq * b->c_a, 1000000) + div_s64((s64)b->c_b * dt_ms, 3600000);
}

/*
 * Charger state for STATUS: the charger knows whether it charges; the battery current only says which
 * way the net charge goes. "charger" is the hi6523-charger supply (the charger looks up "battery" the
 * same way). Returns -ENODEV without one. Called outside b->lock (the charger reads I2C).
 */
static int hi6555v100_charger_state(int *online, int *status)
{
	struct power_supply *chg = power_supply_get_by_name("charger");
	union power_supply_propval on, st;
	int ret;

	if (!chg)
		return -ENODEV;
	ret = power_supply_get_property(chg, POWER_SUPPLY_PROP_ONLINE, &on) ?:
	      power_supply_get_property(chg, POWER_SUPPLY_PROP_STATUS, &st);
	power_supply_put(chg);
	if (!ret) {
		*online = on.intval;
		*status = st.intval;
	}
	return ret;
}

static void hi6555v100_bat_update(struct hi6555v100_bat *b)
{
	int uv, ua, ocv, soc_ocv, tau, status, old_cap, old_status, chg_online = 0, chg_status = 0, o;
	bool have_chg;
	u32 cl_in, cl_out;
	ktime_t now = ktime_get_boottime();
	s64 dq_uah = 0, dt_ms, win_ms;

	if (coul_voltage_uv(b, &uv) || coul_current_ua(b, &ua) ||
	    coul_read_le(b, COUL_CL_IN_0, 4, &cl_in) || coul_read_le(b, COUL_CL_OUT_0, 4, &cl_out)) {
		dev_err_ratelimited(b->dev, "coul read failed\n");
		return;
	}
	/* Discharge current raises the OCV above the terminal voltage, charge lowers it. */
	hi6555v100_bat_read_temp(b, ua);
	ocv = uv - (int)div_s64((s64)ua * b->r_uohm, 1000000);
	soc_ocv = ocv_to_mpct(b, ocv);
	have_chg = !hi6555v100_charger_state(&chg_online, &chg_status);

	mutex_lock(&b->lock);
	old_cap = b->capacity;
	old_status = b->status;
	b->ocv_uv = ocv;
	if (!b->have_state) {
		if (soc_ocv >= 0) {
			b->soc = soc_ocv;
			b->capacity = DIV_ROUND_CLOSEST(b->soc, MPCT);
			b->have_state = true;
		}
	} else {
		dt_ms = ktime_ms_delta(now, b->t_last);
		dq_uah = coul_dq_uah(b, b->cl_in, b->cl_out, cl_in, cl_out, dt_ms);
		if (b->fcc_uah > 0)
			b->soc -= (int)div_s64(dq_uah * 100 * MPCT, b->fcc_uah);
		if (soc_ocv >= 0 && dt_ms > 0) {
			tau = abs(b->i_avg_ua) < REST_UA ? TAU_REST_S : TAU_LOAD_S;
			b->soc += (int)div_s64((s64)(soc_ocv - b->soc) * min_t(s64, dt_ms, tau * 1000LL),
					       tau * 1000LL);
		}
		b->soc = clamp(b->soc, 0, 100 * MPCT);
		if (abs(b->soc - b->capacity * MPCT) > REPORT_HYST)
			b->capacity = DIV_ROUND_CLOSEST(b->soc, MPCT);
	}
	b->cl_in = cl_in;
	b->cl_out = cl_out;
	b->t_last = now;

	/*
	 * current_avg: CL_IN/CL_OUT advance only every ~10.4 s [V, 2026-12-11], so a 10 s poll saw 0, 1 or 2
	 * steps (and more after a late, starved poll): current_avg read 0, then 2-5x the real current, and
	 * STATUS flapped between Charging and Not charging. Average over the oldest sample in a ~120 s ring
	 * instead (one counter step is then <= 9 % of it); the instantaneous current until 30 s are covered.
	 */
	/* Don't let two minutes of unplugged load mask a new charge, or
	 * carry charge current into discharge estimates. Keep the capacity
	 * integrator above continuous, including across these transitions.
	 */
	if (have_chg) {
		bool charging = chg_online && chg_status == POWER_SUPPLY_STATUS_CHARGING;

		if (charging != b->charging) {
			b->charging = charging;
			b->h_n = 0;
			b->h_i = 0;
		}
	}
	o = b->h_n == AVG_SAMPLES ? b->h_i : 0;
	win_ms = b->h_n ? ktime_ms_delta(now, b->h_t[o]) : 0;
	if (win_ms >= AVG_MIN_MS)
		b->i_avg_ua = -(int)div_s64(coul_dq_uah(b, b->h_in[o], b->h_out[o], cl_in, cl_out, win_ms) *
					    3600000, win_ms);
	else
		b->i_avg_ua = ua;
	b->h_t[b->h_i] = now;
	b->h_in[b->h_i] = cl_in;
	b->h_out[b->h_i] = cl_out;
	b->h_i = (b->h_i + 1) % AVG_SAMPLES;
	if (b->h_n < AVG_SAMPLES)
		b->h_n++;

	if (have_chg && !chg_online)
		status = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (have_chg && b->i_avg_ua < -STATUS_DISCHG_UA)
		status = POWER_SUPPLY_STATUS_DISCHARGING;	/* the load exceeds the input */
	else if (have_chg)
		status = chg_status;		/* Charging, Full or Not charging */
	else if (b->i_avg_ua > STATUS_DEADBAND_UA)
		status = POWER_SUPPLY_STATUS_CHARGING;
	else if (b->i_avg_ua < -STATUS_DEADBAND_UA)
		status = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (b->capacity >= 99)
		status = POWER_SUPPLY_STATUS_FULL;
	else
		status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	b->status = status;
	mutex_unlock(&b->lock);

	dev_dbg(b->dev, "v=%d ocv=%d i=%d iavg=%d dq=%lld soc_ocv=%d soc=%d cap=%d chg=%d/%d\n",
		uv, ocv, ua, b->i_avg_ua, dq_uah, soc_ocv, b->soc, b->capacity, have_chg ? chg_online : -1,
		chg_status);
	if (old_cap != b->capacity || old_status != status)
		power_supply_changed(b->psy);
}

static void hi6555v100_bat_work(struct work_struct *work)
{
	struct hi6555v100_bat *b = container_of(work, struct hi6555v100_bat, work.work);

	hi6555v100_bat_update(b);
	queue_delayed_work(system_freezable_wq, &b->work, POLL_S * HZ);
}

static const enum power_supply_property hi6555v100_bat_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_TEMP,
};

static int hi6555v100_bat_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct hi6555v100_bat *b = power_supply_get_drvdata(psy);
	int ret = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return coul_voltage_uv(b, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return coul_current_ua(b, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		if (b->fcc_uah <= 0)
			return -ENODATA;
		val->intval = b->fcc_uah;
		return 0;
	case POWER_SUPPLY_PROP_TEMP:
		mutex_lock(&b->lock);
		ret = b->have_temp ? 0 : -ENODATA;
		val->intval = b->temp_dc;
		mutex_unlock(&b->lock);
		return ret;
	default:
		break;
	}

	mutex_lock(&b->lock);
	if (!b->have_state) {
		ret = -ENODATA;
	} else {
		switch (psp) {
		case POWER_SUPPLY_PROP_STATUS:
			val->intval = b->status;
			break;
		case POWER_SUPPLY_PROP_CAPACITY:
			val->intval = b->capacity;
			break;
		case POWER_SUPPLY_PROP_VOLTAGE_OCV:
			val->intval = b->ocv_uv;
			break;
		case POWER_SUPPLY_PROP_CURRENT_AVG:
			val->intval = b->i_avg_ua;
			break;
		default:
			ret = -EINVAL;
		}
	}
	mutex_unlock(&b->lock);
	return ret;
}

static const struct power_supply_desc hi6555v100_bat_desc = {
	.name		= "battery",
	.type		= POWER_SUPPLY_TYPE_BATTERY,
	.properties	= hi6555v100_bat_props,
	.num_properties	= ARRAY_SIZE(hi6555v100_bat_props),
	.get_property	= hi6555v100_bat_get_property,
};

static int hi6555v100_bat_parse_temp(struct hi6555v100_bat *b)
{
	struct device_node *np = b->dev->of_node;
	u32 t[2 * NTC_MAX];
	int n, i;

	b->temp_chan = devm_iio_channel_get(b->dev, "batt-temp");
	if (IS_ERR(b->temp_chan)) {
		n = PTR_ERR(b->temp_chan);
		b->temp_chan = NULL;
		if (n == -ENODEV)
			return 0;	/* no battery temperature */
		return dev_err_probe(b->dev, n, "batt-temp channel\n");
	}

	n = of_property_count_u32_elems(np, "hisilicon,ntc-table");
	if (n < 4 || n > 2 * NTC_MAX || n % 2 ||
	    of_property_read_u32_array(np, "hisilicon,ntc-table", t, n))
		return dev_err_probe(b->dev, -EINVAL, "batt-temp needs hisilicon,ntc-table\n");
	b->ntc_n = n / 2;
	for (i = 0; i < b->ntc_n; i++) {
		b->ntc_code[i] = t[2 * i];
		b->ntc_temp[i] = (s32)t[2 * i + 1];
		if (i && b->ntc_code[i] >= b->ntc_code[i - 1])
			return dev_err_probe(b->dev, -EINVAL, "ntc-table codes must descend\n");
	}

	n = of_property_count_u32_elems(np, "hisilicon,ntc-compensation");
	if (n > 0) {
		if (n > 2 * NTC_COMP_MAX || n % 2 ||
		    of_property_read_u32_array(np, "hisilicon,ntc-compensation", t, n))
			return dev_err_probe(b->dev, -EINVAL, "bad hisilicon,ntc-compensation\n");
		b->comp_n = n / 2;
		for (i = 0; i < b->comp_n; i++) {
			b->comp_ua[i] = t[2 * i];
			b->comp_dc[i] = (s32)t[2 * i + 1];
		}
	}
	dev_info(b->dev, "battery temperature: NTC table %d points, %d compensation steps\n",
		 b->ntc_n, b->comp_n);
	return 0;
}

static int hi6555v100_bat_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config cfg = {};
	struct power_supply_battery_info *info;
	struct hi6555v100_bat *b;
	u8 ver4, ver5, otp2, otp3, ctrl;
	u32 raw_v, raw_i, v;
	int uv, ua, ret;

	b = devm_kzalloc(dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->dev = dev;
	mutex_init(&b->lock);
	b->status = POWER_SUPPLY_STATUS_UNKNOWN;
	b->map = syscon_regmap_lookup_by_phandle(dev->of_node, "hisilicon,pmic-syscon");
	if (IS_ERR(b->map))
		return dev_err_probe(dev, PTR_ERR(b->map), "no pmic syscon\n");

	ret = coul_read8(b, COUL_VERSION4, &ver4) ?: coul_read8(b, COUL_VERSION5, &ver5) ?:
	      coul_read8(b, COUL_OTP2_2, &otp2) ?: coul_read8(b, COUL_OTP2_3, &otp3) ?:
	      coul_read8(b, COUL_CLJ_CTRL, &ctrl) ?:
	      coul_read_le(b, COUL_V_OUT_0, 2, &raw_v) ?: coul_read_le(b, COUL_CURRENT_0, 2, &raw_i);
	if (ret)
		return dev_err_probe(dev, ret, "register read failed\n");

	/* Vendor hi6555v100_coul_get_ate_a/_b; DT may override with the stock in-use values. */
	b->v_a = VOL_OFFSET_A_BASE +
		 ((otp2 | ((otp3 & 0x80) << 1)) & 0x1ff) * VOL_OFFSET_A_STEP;
	b->v_b = VOL_OFFSET_B_BASE + (otp3 & 0x7e) * VOL_OFFSET_B_STEP;
	if (!of_property_read_u32(dev->of_node, "hisilicon,v-offset-a", &v))
		b->v_a = v;
	if (!of_property_read_u32(dev->of_node, "hisilicon,v-offset-b-microvolt", &v))
		b->v_b = (s32)v;
	b->c_a = 1000000;	/* stock DT coul_core current_offset_a */
	if (!of_property_read_u32(dev->of_node, "hisilicon,c-offset-a", &v))
		b->c_a = v;
	if (!of_property_read_u32(dev->of_node, "hisilicon,c-offset-b-microamp", &v))
		b->c_b = (s32)v;
	if (of_property_read_u32(dev->of_node, "hisilicon,charge-full-microamp-hours", &v))
		v = 0;
	b->fcc_uah = v;

	ret = hi6555v100_bat_parse_temp(b);
	if (ret)
		return ret;

	coul_voltage_uv(b, &uv);
	coul_current_ua(b, &ua);
	dev_info(dev, "coul: ver=%02x,%02x otp=%02x,%02x a=%d b=%d c_a=%d c_b=%d ctrl=%02x raw_v=%d raw_i=%d -> %d uV %d uA (read-only)\n",
		 ver4, ver5, otp2, otp3, b->v_a, b->v_b, b->c_a, b->c_b, ctrl, (s16)raw_v, (s16)raw_i, uv, ua);

	cfg.drv_data = b;
	cfg.fwnode = dev_fwnode(dev);
	b->psy = devm_power_supply_register(dev, &hi6555v100_bat_desc, &cfg);
	if (IS_ERR(b->psy))
		return dev_err_probe(dev, PTR_ERR(b->psy), "power_supply register failed\n");
	info = b->psy->battery_info;
	if (!info)
		return dev_err_probe(dev, -ENODEV, "monitored-battery is required\n");
	if (!b->fcc_uah)
		b->fcc_uah = info->charge_full_design_uah;
	b->r_uohm = info->factory_internal_resistance_uohm > 0 ?
		    info->factory_internal_resistance_uohm : 0;
	if (ocv_to_mpct(b, uv) < 0)
		dev_warn(dev, "battery has no ocv-capacity table: capacity unavailable\n");

	ret = devm_delayed_work_autocancel(dev, &b->work, hi6555v100_bat_work);
	if (ret)
		return ret;
	hi6555v100_bat_update(b);
	dev_info(dev, "capacity: ocv=%d uV -> %d %% (R=%d uohm, fcc=%d uAh, poll %d s)\n",
		 b->ocv_uv, b->capacity, b->r_uohm, b->fcc_uah, POLL_S);
	if (b->have_temp)
		dev_info(dev, "temperature: %d.%d C\n", b->temp_dc / 10, abs(b->temp_dc % 10));
	queue_delayed_work(system_freezable_wq, &b->work, POLL_S * HZ);
	return 0;
}

static const struct of_device_id hi6555v100_bat_of_match[] = {
	{ .compatible = "hisilicon,hi6555v100-coul" },
	{ }
};
MODULE_DEVICE_TABLE(of, hi6555v100_bat_of_match);

static struct platform_driver hi6555v100_bat_driver = {
	.probe = hi6555v100_bat_probe,
	.driver = {
		.name = "hi6555v100-battery",
		.of_match_table = hi6555v100_bat_of_match,
	},
};
module_platform_driver(hi6555v100_bat_driver);

MODULE_DESCRIPTION("HI6555V100 coulomb counter, read-only battery monitor");
MODULE_LICENSE("GPL");
